# ROS 2 walkthrough: how the GELLO moves the Panda

What happens between the GELLO in the user's hand and the Panda, in the
simulator and on the real robot. This explains the "why" behind
[TELEOP.md](TELEOP.md); to run a session, follow that file.

It has three parts:

1. [The big picture](#the-big-picture): the programs and what they send.
2. [A session, step by step](#a-session-step-by-step): simulator, then
   real robot, and what changes between them.
3. [Reference](#reference): every topic and service, with the file and
   function that publishes, serves or calls it.

Paths are relative to `tower/panda_sim/`. Everything was read from the
code in `ros2_ws/`.

## The big picture

The GELLO is a replica of the Panda's arm. Teleoperation means: read the
GELLO's angles, and tell the Panda to go to the same angles.

```mermaid
flowchart LR
    HW[("GELLO<br/>(servos on USB)")]
    subgraph gello["make gello"]
        GD[gello_driver]
        GC["gello_calibrator<br/>(safety checks)"]
    end
    EN(["make gello-enable<br/>make gello-disable"])
    DR["panda_arm driver<br/>(one of the two)"]
    subgraph impl[" "]
        direction TB
        RS["simulator<br/>make sim-teleop<br/>ns /sim_asimilar_01"]
        RR["real<br/>make real-driver<br/>ns /asimilar"]
    end
    RV[RViz]
    P[("Panda")]

    HW -->|serial| GD
    GD -->|"GELLO joint angles<br/>+ trigger"| GC
    EN -->|"/gello/enable"| GC
    GC -->|"posref, gripper"| DR
    DR -->|"state, status"| GC
    DR -.- RS
    DR -.- RR
    RS --> RV
    RR -->|libfranka, every 1 ms| P
```

Four programs:

- **`gello_driver`** reads the servos over USB and publishes the GELLO's
  joint angles and the trigger, about 30 times per second.
- **`gello_calibrator`** turns those angles into a target pose for the
  Panda. It refuses to start until the GELLO is in the same pose as the
  Panda, and it stops by itself when something looks wrong.
- **The Panda driver** receives target poses and moves the arm towards
  them smoothly (ruckig limits the speed, acceleration and jerk). There
  are two: the simulator and the real driver. Both have the **same
  topics and services**, so the GELLO programs don't change. Only the
  namespace does: `/sim_asimilar_01` or `/asimilar`.
- **`gello_enable.py`** is what `make gello-enable` and
  `make gello-disable` run: one service call to the calibrator.

Everything they exchange goes through five names. `<ns>` is the
namespace above.

| Name | Direction | What travels |
|---|---|---|
| `<ns>/panda_arm/posref` | calibrator → driver | The target pose: 7 joint angles in radians. |
| `<ns>/panda_arm/gripper` | calibrator → driver | One gripper command: `move`, `grasp` or `stop`, with a width. |
| `<ns>/panda_arm/state` | driver → calibrator | Where the arm is, and where the driver told it to go. |
| `<ns>/panda_arm/status` | driver → calibrator | Whether the driver is enabled or in emergency stop. |
| `<ns>/panda_arm/control` | tools → driver | Service that enables or disables the driver. **Real robot only** (the simulator starts enabled). |

### What one GELLO movement goes through

1. The servos report their angles. `gello_driver` applies the unit's
   calibration (offsets and signs) and publishes `/gello/joint_states`.
2. `gello_calibrator` receives them. If it is enabled: clip each angle
   to the Panda's limits minus 0.1 rad, apply the joint mask if one is
   set, ignore changes under 0.25° (servo flicker), publish `posref`.
3. The driver stores the new target. Its control loop, 1000 times per
   second, asks ruckig for the next step towards it and sends that step
   to the arm.
4. The driver publishes `state`. The calibrator keeps checking that data
   keeps arriving and that the driver is still enabled.

The trigger does the same in parallel: `/gello/gripper` (0 open, 1
closed) becomes a width, and the calibrator calls the `gripper` service
in 1 mm steps, one call at a time.

### Why "enable" exists

The mapping is absolute: the Panda goes wherever the GELLO is. If the
GELLO were 40° away when control starts, the arm would travel those
40° at once. So the calibrator does nothing until **every joint matches
within a tolerance** (0.1 rad in the simulator, 1° on the real robot),
and `make gello-enable` is refused with the reason otherwise. Once
enabled, the first target equals the current pose: nothing jumps.

## A session, step by step

### Simulator

```mermaid
sequenceDiagram
    participant U as User
    participant S as make sim-teleop
    participant R as panda_arm (simulator)
    participant G as make gello
    participant E as make gello-enable

    U->>S: make sim-teleop
    S->>R: launch (teleop mode, see below)
    Note over R: starts enabled, arm at zero
    S->>R: posref: home pose, 50 times
    Note over R: arm at home

    U->>G: make gello
    G->>G: reads servos, publishes /gello/joint_states
    R-->>G: state, status
    Note over G: shows which joint to move, until all match

    U->>E: make gello-enable
    E->>G: /gello/enable {data: true}
    G->>G: fresh data? driver enabled? pose matches?<br/>trigger matches? nobody else on posref?
    G-->>E: GELLO ENABLED

    loop ~30 Hz
        G->>R: posref
        R->>R: ruckig, 1 kHz
        R-->>G: state, status
    end

    U->>E: make gello-disable
    E->>G: /gello/enable {data: false}
    Note over R: holds the last target
```

1. **`make sim-teleop`** starts the simulator in teleop mode (what
   that means is explained right after these steps). The simulated arm
   starts at all zeros and already enabled, so the script waits until
   the driver is up and sends it home:

   ```bash
   ros2 topic pub --times 50 --rate 10 /sim_asimilar_01/panda_arm/posref \
     impedance_control_msgs/msg/PosRef "{position: [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.71]}"
   ```

   The real robot never gets this: a jump to home would be a reflex.

2. **`make gello`** starts `gello_driver` and `gello_calibrator`. The
   calibrator listens to the driver and shows, per joint, how far the
   GELLO is and which way to move it. It sends nothing yet.

3. **`make gello-enable`** calls:

   ```bash
   timeout 5 ros2 service call /gello/enable std_srvs/srv/SetBool "{data: true}"
   ```

   Refused unless: GELLO and Panda data are fresh (0.3 s), the driver
   reports itself enabled, nobody else publishes `posref`, every joint
   is within tolerance, and the trigger is within 15 mm of the
   gripper's width.

4. **While enabled**, each GELLO reading becomes one `posref` (step
   list above). A 20 Hz timer **disables control** if GELLO or Panda
   data stops for 0.3 s, the driver reports disabled or emergency stop,
   another publisher appears on `posref`, or a GELLO joint jumps more
   than 0.5 rad between two readings. Disabling only stops publishing:
   the driver holds the last target.

5. **`make gello-disable`** is the same service with `false`. The arm
   brakes and stays. Ctrl+C and `make stop` end the session.

#### What "teleop mode" changes in the simulator

The simulator's normal launch (`make sim`) also starts **RBC** (Robot
Body Coupler), the layer that usually commands the arm: programs ask it
to reach a pose, and it publishes `posref` 100 times per second, all
the time, even when nothing is being reached. Two publishers on the same
`posref` would fight, so teleoperation runs the same launch with RBC
off (`use_rbc:=false`): the calibrator is then the only thing commanding
the arm. The launch for the real robot never starts RBC, so this only
matters in the simulator.

The same launch arguments also set the simulator's ruckig limits to the
real driver's values (0.8 rad/s, 1.0 rad/s², 50 rad/s³). The launch's
own defaults are faster (1.0 rad/s, 2.0 rad/s²); with the real values,
what is seen in RViz is how the real arm will move.

### Real Panda

Same GELLO programs, same topics, a different driver underneath, and a
person confirming each step that can move the arm.

```mermaid
sequenceDiagram
    participant U as User
    participant D as panda_arm (real driver)
    participant F as libfranka → Panda
    participant M as make robot-enable
    participant G as make gello ROBOT=real
    participant E as make gello-enable

    U->>D: make real-driver, "yes"
    D->>F: connect, home the gripper
    Note over D: arm still, driver disabled

    U->>M: make robot-enable, "yes"
    M->>D: control {enable: [true ×8]}
    D->>F: control loop starts, target = current pose
    M->>M: watches state 0.5 s: did it move?

    U->>G: make gello ROBOT=real GRIPPER=off JOINTS=7 RANGE=5
    D-->>G: state, status
    Note over G: match within 1°, listed joints only

    U->>E: make gello-enable
    E->>G: /gello/enable {data: true}

    loop ~30 Hz
        G->>D: posref
        D->>F: every 1 ms: ruckig step
        F->>F: rate limiter, reflexes
        D-->>G: state, status
    end

    U->>E: make gello-disable
    U->>M: make robot-disable (arm still), "yes"
    M->>D: control {enable: [false ×8]}
    Note over D,F: target frozen at q_d; the loop keeps holding it
```

1. **`make real-driver`** starts `panda_driver_topics`. It connects to
   the Panda at 172.16.0.2 and homes the gripper (the fingers open and
   close), which is why it asks for `yes`. The arm doesn't move: the
   driver is disabled until told otherwise.

2. **`make robot-enable`** calls the `control` service with eight
   `true` values (seven joints and the gripper; the driver reads all
   eight):

   ```bash
   timeout 10 ros2 service call /asimilar/panda_arm/control impedance_control_msgs/srv/Modes \
     "{enable: [true, true, true, true, true, true, true, true], mode: 0}"
   ```

   The driver starts libfranka's control loop with the arm's current
   pose as the target, so it holds still. The tool then watches `state`
   for half a second and says if anything moved.

3. **`make gello ROBOT=real ...`** is the same launch with
   `config/panda_real.yaml` on top: topics under `/asimilar`, 1°
   tolerance, the real gripper settings. On the first sessions,
   `JOINTS=7 RANGE=5` lets only joint 7 follow, at most 5° from where it
   was at enable; the others hold. `GRIPPER=off` leaves the gripper
   alone.

4. **`make gello-enable`**, the loop, and **`make gello-disable`** work
   exactly as in the simulator.

5. **`make robot-disable`**, only with the arm still, sends eight
   `false` values. The driver stops following `posref` and freezes its
   target at the current commanded pose; libfranka's loop keeps running
   and holds it. It refuses while the GELLO is enabled or the arm moves:
   freezing a moving target is a velocity step, which the robot treats
   as a reflex.

### What changes on the real robot

| | Simulator | Real Panda | Why |
|---|---|---|---|
| Container | `make run` | `make run REAL=1` | The real image has libfranka; the container needs real-time limits and the host a PREEMPT_RT kernel. |
| Namespace | `/sim_asimilar_01` | `/asimilar` | Set by `config/panda_real.yaml`. |
| Enabling the driver | automatic | `make robot-enable`, asks `yes` | A person confirms before the control loop starts. |
| Home pose | sent at start | never | The arm starts wherever it was left; the GELLO must go there. |
| Enable tolerance | 0.1 rad (5.7°) | 1° | Enabling with a gap makes the arm cross it at once. On J1/J2 that tips the whole arm. |
| Joint mask | optional | `JOINTS=7 RANGE=5` at first | Prove one joint at a time. |
| Gripper | `move` only | `grasp` past half the trigger | The real Hand's `move` fails on contact, and a failed gripper call can take the driver down. |
| Timing | nothing is lost | 1 ms deadline over Ethernet | The robot extrapolates during lost packets and stops on violations (reflex). |
| Stop | Ctrl+C | white button → `gello-disable` → `robot-disable` | See below. |

### Stopping, and why the order matters

1. **White button**: cuts motor power through the robot's own safety
   circuit. The only stop that doesn't depend on software.
2. **`make gello-disable`**: the calibrator stops publishing. The driver
   keeps the last target and the arm stays. The normal end of a session.
3. **`make robot-disable`**: freezes the driver's target where it is;
   libfranka's loop keeps holding that pose. Safe only with the arm
   still.

When the robot stops itself (a reflex), the driver reports
`emergencystop` in `status` and the calibrator disables within 50 ms.
After that, the next `make robot-enable` can move the arm by itself (the
driver keeps the velocity it had, up to ~19° in tests): area clear,
hand on the white button.

## Reference

### From a `make` command to a ROS 2 call

Each `make` command runs a script in `ros2_ws/`, which makes the ROS 2
call. The blocks below show the three: what the user types, what runs,
and the ROS 2 equivalent, as it could be typed inside the container
(`make debug`).

#### Start the simulator

```bash
make sim-teleop
# runs: scripts/start_sim.sh teleop
ros2 launch arcos-lab-asimilar-robot-startup arcos-lab-asimilar-robot-startup-sim.launch.py \
  use_rbc:=false arm_max_velocity:=0.8 arm_max_acceleration:=1.0 arm_max_jerk:=50
# then, once the driver is up:
ros2 topic pub --times 50 --rate 10 /sim_asimilar_01/panda_arm/posref \
  impedance_control_msgs/msg/PosRef "{position: [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.71]}"
```

#### Start the GELLO

```bash
make gello                                             # simulator
make gello ROBOT=real GRIPPER=off JOINTS=7 RANGE=5     # real robot, one joint
# runs: scripts/start_gello.sh dynamixel <port> <robot> <gripper> <joints> <range>
ros2 launch gello_teleop gello.launch.py \
  backend:=dynamixel port:=/dev/ttyUSB0 robot:=real gripper:=off joints:=7 range:=5
```

`robot:=real` loads `config/panda_real.yaml` on top of
`config/gello_panda.yaml`.

#### Enable and disable the GELLO

```bash
make gello-enable
make gello-disable
# runs: python3 -m gello_teleop.gello_enable on|off
timeout 5 ros2 service call /gello/enable std_srvs/srv/SetBool "{data: true}"
timeout 5 ros2 service call /gello/enable std_srvs/srv/SetBool "{data: false}"
```

#### Start the real driver

```bash
make real-driver
# runs: tools/real_robot/run_driver.sh  (asks for 'yes': it homes the gripper)
/ros2_ws/build/_real_robot/driver/panda_driver_topics --ros-args \
  -r __ns:=/asimilar -r __node:=panda_arm \
  -r /asimilar/panda_arm/joint_states:=/asimilar/joint_states \
  -p robot_name:=panda -p frame_id_basename:=_base -p cycle_freq:=300.0
```

No ROS 2 call here: this *is* the driver node.

#### Enable and disable the real driver

```bash
make robot-enable
make robot-disable
# runs: tools/real_robot/robot_mode.py enable|disable --ns /asimilar/panda_arm
timeout 10 ros2 service call /asimilar/panda_arm/control impedance_control_msgs/srv/Modes \
  "{enable: [true, true, true, true, true, true, true, true], mode: 0}"
timeout 10 ros2 service call /asimilar/panda_arm/control impedance_control_msgs/srv/Modes \
  "{enable: [false, false, false, false, false, false, false, false], mode: 0}"
```

Eight values: seven joints and the gripper, the driver reads all eight.
The tool adds what a bare call doesn't: it asks for `yes`, refuses if
`/gello/enabled` is true or the arm moves, and reads `state` for 0.5 s
afterwards to report whether anything moved.

#### One gripper command

```bash
make robot-gripper CMD=move WIDTH=0.06
make robot-gripper CMD=grasp FORCE=20
make robot-gripper CMD=stop
# runs: tools/real_robot/robot_gripper.py <cmd> [--width W] [--force F] --ns /asimilar/panda_arm
timeout 20 ros2 service call /asimilar/panda_arm/gripper panda_topics_msgs_srvs/srv/Pandagripper \
  "{cmd: 'move', width: 0.06, speed: 0.05, force: 0.0, epsilon_inner: 0.005, epsilon_outer: 0.005}"
```

The tool refuses if the GELLO is enabled or the driver isn't, and
prints the width before and after.

#### Move one joint through the driver

```bash
make robot-nudge VIA=driver JOINT=7 DEG=2
# runs: tools/real_robot/driver_nudge.py 7 2 --ns /asimilar/panda_arm
```

It publishes `/asimilar/panda_arm/posref` at 20 Hz along a smooth
curve (out in 3 s, hold, back in 3 s) and logs `state` to a CSV. The
single-message version, for the idea only (the tool never sends one
jump like this):

```bash
ros2 topic pub --once /asimilar/panda_arm/posref impedance_control_msgs/msg/PosRef \
  "{position: [q1, q2, q3, q4, q5, q6, q7]}"
```

#### Without ROS 2

```bash
make robot-echo                    # tools/real_robot/examples.sh echo   -> echo_robot_state (libfranka)
make robot-nudge JOINT=7 DEG=2     # tools/real_robot/nudge.sh libfranka -> nudge.cpp
```

Both talk to the robot with libfranka directly, with the driver
stopped. They exist to test the robot and the link before any ROS 2
node is involved.

### Topics and services, one by one

Eleven names in total: three commands into the driver, three things
the driver reports, and five on the GELLO side. For each: what it
carries, who sends it and who receives it (file and function), and
how often. `<ns>` is `/sim_asimilar_01` or `/asimilar`.

The driver code: simulator
`src/virtual-robot/virtual_robot/src/impedance_control_virtual_robot.cpp`,
real `src/panda-driver-topics/ros2_panda_driver_topics/src/ros2_panda_driver_topics.cpp`.
Both implement the same six names below. The GELLO code is in
`ros2_ws/gello_teleop/gello_teleop/`.

#### Commands into the driver

**`<ns>/panda_arm/control`**, service `impedance_control_msgs/srv/Modes`.
Turns the driver's control on or off.

```
request:   enable: bool[8]   (7 joints + gripper; the driver reads all 8)
           mode:   int8      (0)
response:  result: "Success" | "Failure" | "Invalid"
           enabled: bool[8]
```

- Served by: `modes_callback`. In the simulator it only echoes the
  request (the simulator is always enabled).
- Called by: `tools/real_robot/robot_mode.py` (`make robot-enable` /
  `robot-disable`).

**`<ns>/panda_arm/posref`**, topic `impedance_control_msgs/msg/PosRef`.
The target pose. The driver smooths it with ruckig and follows it.

```
position: float32[7]   rad, J1..J7
```

- Received by: `posref_callback`. Ignored while the driver is
  disabled. **Not clipped**: an out-of-range target reaches the robot.
- Published by: `gello_calibrator.py` (`publish_posref`, ~30 Hz while
  enabled); `scripts/start_sim.sh` (the home pose, simulator only);
  `tools/real_robot/driver_nudge.py` (20 Hz).

**`<ns>/panda_arm/gripper`**, service `panda_topics_msgs_srvs/srv/Pandagripper`.
One command to the Franka Hand. Blocks until the fingers finish.

```
request:   cmd: "move" | "grasp" | "stop"
           width, speed, force, epsilon_inner, epsilon_outer: float32
response:  result: "Success" | "Failure" | "Invalid"
```

- Served by: `gripper_callback`. The real driver answers `Failure`
  while disabled.
- Called by: `gello_calibrator.py` (`send_gripper`, one call at a
  time); `tools/real_robot/robot_gripper.py`; `scripts/test_gripper.sh`.

#### What the driver reports

**`<ns>/panda_arm/state`**, topic `impedance_control_msgs/msg/State`.
Where the arm is and where it was told to go.

```
position:      float32[]   measured joint angles, rad
cmdedposition: float32[]   last commanded (the robot's q_d)
effort:        float32[]
```

- Published by: simulator `control_loop` (1 kHz); real `timer_callback`
  (300 Hz).
- Read by: `gello_calibrator.py` (`panda_callback`: pose match, data
  timeout); `robot_mode.py` (did the arm move after enable?);
  `driver_nudge.py` (logged to CSV).

**`<ns>/panda_arm/status`**, topic `impedance_control_msgs/msg/Status`.
Whether the driver is in control.

```
enabled:       bool[8]
emergencystop: bool[8]   true after a reflex
mode:          int8
(temp, flags1..flags4: not used here)
```

- Published by: simulator `status_callback` (10 Hz); real
  `timer_callback` (300 Hz).
- Read by: `gello_calibrator.py` (`status_callback`: disables on a
  reflex or when the driver reports disabled); `robot_mode.py`,
  `robot_gripper.py`, `driver_nudge.py` (refuse if the driver isn't
  enabled).

**`<ns>/joint_states`**, topic `sensor_msgs/msg/JointState`.
The standard joint state, for RViz and the gripper check. Remapped
from `<ns>/panda_arm/joint_states` by the launch (simulator) and
`run_driver.sh` (real).

```
name:     panda_j0 .. panda_j6, panda_j7
position: J1..J7, then half the gripper width (panda_j7)
```

- Published by: simulator `joint_state_timer_callback` (100 Hz); real
  `timer_callback` (300 Hz).
- Read by: RViz; `gello_calibrator.py` (`gripper_state_callback`:
  trigger must match the width to enable); `robot_gripper.py` (width
  before and after).

#### GELLO side

**`/gello/joint_states`**, topic `sensor_msgs/msg/JointState`.
The GELLO's joint angles, already in Panda convention (offsets and
signs applied).

- Published by: `gello_driver.py` (`read_loop`, ~30 Hz with real
  servos, 200 Hz fake).
- Read by: `gello_calibrator.py` (`gello_callback`).

**`/gello/gripper`**, topic `std_msgs/msg/Float32`.
The trigger: 0 open to 1 closed.

- Published by: `gello_driver.py`.
- Read by: `gello_calibrator.py` (`gripper_callback`).

**`/gello/target_joint_states`**, topic `sensor_msgs/msg/JointState`.
The targets the calibrator computed, the same values it puts in
`posref`, kept as a standard message for logging.

- Published by: `gello_calibrator.py` (`gello_callback`).
- Read by: bags, `tools/latency.py`, `scripts/test_gello.sh`.

**`/gello/enable`**, service `std_srvs/srv/SetBool`.
Start or stop commanding the arm. When refused, `message` says why.

```
request:   data: true | false
response:  success: bool,  message: string
```

- Served by: `gello_calibrator.py` (`enable_callback`).
- Called by: `gello_enable.py` (`make gello-enable` / `gello-disable`);
  `scripts/test_gello.sh`.

**`/gello/enabled`**, topic `std_msgs/msg/Bool`, 20 Hz.
Whether the calibrator is commanding the arm right now.

- Published by: `gello_calibrator.py` (`check_safety` timer, 20 Hz).
- Read by: `robot_mode.py`, `robot_gripper.py`, `driver_nudge.py`:
  they refuse to act while it is true, so two programs never command
  the arm at once.

### Inside the real driver

From `ros2_panda_driver_topics.cpp`, for whoever needs to touch it:

- `franka::Robot robot("172.16.0.2")` is a global: it connects before
  `main`. Then `main` calls `gripper.homing()`.
- `modes_callback` with all eight `enable` true sets `reactivate`. The
  `libfranka_thread` then runs `automaticErrorRecovery`,
  `setDefaultBehavior` (collision thresholds, joint impedance 500 on
  J1-J5 and 200 on J6-J7) and `robot.control(my_motion_generator,
  kJointImpedance, limit_rate=true, 1000)`.
- `my_motion_generator` runs every 1 ms. On the first cycle after an
  enable, target = the robot's `q_d` (hold). Otherwise ruckig steps
  from `q_d` towards the last `posref` with 0.8 rad/s, 1.0 rad/s²,
  50 rad/s³.
- `posref_callback` only stores the target while `total_enabled`. No
  clipping: the calibrator is the only thing keeping targets in range.
- On a reflex `robot.control` throws; the thread sets `emergency`,
  which `timer_callback` publishes as `emergencystop`.
- `modes_callback` with `false` doesn't end the loop: from the next
  cycle the generator takes the "first loop" branch and returns the
  robot's `q_d` unchanged, so the target freezes in one step. With the
  arm moving that is a velocity discontinuity, a reflex. That is why
  `make robot-disable` is not a brake. `MotionFinished` is only
  returned after `max_time` (15000 s).

### Watching it live

From `make debug`, with `<ns>` replaced:

```bash
timeout 10 ros2 topic echo --once <ns>/panda_arm/state        # measured and commanded pose
timeout 10 ros2 topic echo --once <ns>/panda_arm/status       # enabled / emergencystop
ros2 topic echo /gello/enabled                                # true while the GELLO commands
ros2 topic echo /gello/target_joint_states                    # what the calibrator sends
ros2 topic hz <ns>/panda_arm/posref                           # ~30 Hz while enabled
```

`ros2 service call` waits forever if the service doesn't exist: always
wrap it in `timeout`. `ros2 node list` can show nodes that already
died: don't use it to check whether something is running.
