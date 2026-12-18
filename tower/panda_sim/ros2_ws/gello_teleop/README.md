# gello_teleop: the GELLO ROS 2 package

Reads the GELLO and commands the Panda, simulated or real. This README
is for calibrating a GELLO, changing settings and working on the code.
To run a session, follow [TELEOP.md](../../TELEOP.md). Run every `make`
command from `tower/panda_sim/`.

## How the code is organized

`make gello` runs `launch/gello.launch.py`, which starts two nodes:

```mermaid
flowchart LR
    G[GELLO servos] --> D[gello_driver]
    D -->|"/gello/joint_states<br/>/gello/gripper"| C[gello_calibrator]
    C -->|"posref<br/>gripper service"| P[Panda]
```

| File (`gello_teleop/`) | What it does |
|---|---|
| `gello_driver.py` | Node. Reads the servos at a fixed rate, converts them to joint angles and the trigger (0 open, 1 closed) and publishes them. |
| `gello_calibrator.py` | Node. Compares the GELLO with the Panda, serves `/gello/enable`, publishes the Panda's targets (`posref`) while enabled, runs the safety checks and drives the gripper. |
| `backends.py` | Where the raw servo angles come from: the Dynamixel bus, or a fake GELLO that moves by itself (`make gello-fake`). |
| `conversion.py` | Raw servo angles to joint angles (offsets, signs, whole turns). |
| `safety.py` | Limits, pose match, jumps, timeouts. |
| `gripper.py` | Trigger to gripper `move` / `grasp` commands. |
| `status_line.py` | The status (`Move the GELLO: ...`, `READY to enable`, `ENABLED`) as a block redrawn in place on the terminal, one line per joint. Without a terminal it is logged, only when it changes. |
| `find_port.py` | Finds the GELLO's USB port (`make gello` uses it). |
| `gello_enable.py` | `make gello-enable` / `gello-disable`: calls `/gello/enable` and says in plain words whether the Panda now follows the GELLO, or why not. |
| `gello_get_offset.py` | Measures a new GELLO's offsets (`make gello-offsets`). |

`conversion.py`, `safety.py`, `gripper.py` and `status_line.py` have no
ROS in them: the nodes call them, and the unit tests in `test/` cover
them. Logic goes there; the nodes only do the ROS part.

`make gello` prints short log lines (`[INFO] message`, set in
`scripts/start_gello.sh`) and keeps the status at the bottom, refreshed
every `status_interval`; warnings and errors are printed above it, once.

Settings are in `config/gello_panda.yaml`, commented. With
`make gello ROBOT=real`, `config/panda_real.yaml` is loaded on top: the
real robot's topics (`/asimilar/...`), grasp mode on, slower gripper
(0.05 m/s, opens to 75 mm, grasps from half the trigger) and a 1° enable
tolerance. It may only make a safety setting stricter, never looser (`make test-unit` checks it).

## `make gello` options

| Option | Default | Meaning |
|---|---|---|
| `ROBOT=real` | `sim` | Command the real driver instead of the simulator |
| `GRIPPER=off` | `on` | Leave the Panda's gripper alone |
| `JOINTS=7` or `JOINTS=6,7` | all | Only these joints follow the GELLO and must match to enable; the others hold the pose they had at enable |
| `RANGE=5` | `10` | With `JOINTS`: degrees the listed joints may move from their pose at enable; past it they stop at the bound |
| `GELLO_PORT=/dev/ttyUSB0` | found by itself | Force a serial port |

`make sim-teleop ARM_ACC=4.0 ARM_JERK=500` gives the simulator faster
limits than the real driver (1.0 rad/s², 50 rad/s³): the delay in slow
moves drops from ~210 to ~115 ms. Only in the simulator.

## Connect the GELLO

Plug in its USB cable and power its servos, before or after `make run`.
`make gello` and `make gello-offsets` find it by themselves; if they
can't, they say whether the cable or the servos' power is missing. If
the cable comes out, plug it back and restart `make gello`.

## Without a GELLO: `make gello-fake`

`make gello-fake` runs the same two nodes with a GELLO that doesn't
exist: `gello_driver` reads from `FakeBackend` (`backends.py`) instead
of the serial port. Everything after that is the real code, so the
calibrator, the safety checks, the gripper logic and the Panda driver
see exactly what they would see with hardware.

```bash
make sim-teleop                 # terminal 1
make gello-fake                 # terminal 2, same options as make gello
make gello-enable               # terminal 3
```

What the fake GELLO does (settings in `config/gello_panda.yaml`,
`fake_*`):

- Each joint swings around `fake_home` (the simulator's home pose) with
  amplitude `fake_amplitude` (0.1 rad) at `fake_frequency` (0.1 Hz,
  one swing every 10 s), each joint out of phase with the next, so the
  arm moves slowly in all joints at once.
- The trigger opens and closes at the same rhythm, so the gripper
  follows too.
- It produces **raw servo angles**, converting its joint angles back
  with the unit's `joint_offsets` and `joint_signs`. The driver then
  converts them forward as it would with real servos: the conversion
  code is tested, not bypassed.
- It publishes at `fake_rate` (200 Hz), faster than real servos
  (~30 Hz).

Enabling works the same way: the fake must match the Panda. In the
simulator the swing (0.1 rad) never leaves the enable tolerance
(0.1 rad) around home, so the joints always match once the Panda is
home. The trigger is the one that may not: it must be within 15 mm of
the gripper's width, and it sweeps the whole range every 10 s. If
`make gello-enable` says the trigger doesn't match, try again a few
seconds later; `make test-gello` retries by itself. With `ROBOT=real`
(1° tolerance) the fake-libfranka tests lower `fake_amplitude` to
0.01 rad first.

Good for: trying the simulator without hardware, `make test-gello` and
`make test-sim`, the fake-libfranka tests, and seeing the calibrator's
status block move. Not covered: the USB port search, real servos
losing their turn count on power-up, the real calibration and the real
read rate.

## Calibrate a new GELLO (once per unit)

Each GELLO has its own joint offsets, signs and trigger angles in
`config/gello_panda.yaml`. The GELLO in use is already there. For another
one, hold it in the Panda pose `0 0 0 -1.57 0 1.57 0`, trigger
released, and run it with that unit's joint signs:

    make gello-offsets GELLO_SIGNS="1 1 1 1 1 -1 1"

Paste the printed block into the YAML file. The driver refuses to start
with real hardware until offsets are set.

The tool finds offsets in steps of 90° and assumes a 42° trigger travel.
If a servo is mounted at another angle, or the trigger travels more, set
those values by hand (the YAML explains J7 on that GELLO).

## Safety checks

Enabling (`make gello-enable`) is refused unless:

- the robot reports itself enabled, without an emergency stop;
- no other node publishes `posref`;
- every joint is within `enable_tolerance` of the Panda (0.1 rad in the
  simulator, 1° on the real Panda), and the trigger within 15 mm of the
  gripper's width. While it waits, the GELLO terminal says which joint
  to move, how far and which way, one line per joint, e.g. `J2   8.0 deg  move up`.

While enabled, targets stay `joint_limit_margin` (0.1 rad) inside the
Panda's joint limits, because the Panda driver doesn't clip what it
receives. Control disables itself, and the arm brakes and stops, if:

- GELLO or Panda data stops for 0.3 s (the message says which);
- the robot reports itself disabled or in emergency stop (a reflex), or
  its status stops for 1 s;
- another node starts publishing `posref`;
- a GELLO joint jumps more than 0.5 rad between two readings.

After that, match the pose again before enabling.

## Gripper

While enabled, the gripper follows the trigger: released is open
(0.08 m; 0.075 on the real Hand), pressed is closed. Each move must finish
before the next, so it follows in 1 mm steps; a full squeeze takes about 0.8 s.

On the real Panda (`gripper_grasp: true`), pressing past 50% grasps with
force (20 N), and holds until the trigger goes below 40%. The grasp starts
that early so the fingers never meet an object during a `move`, which
fails on contact. It's off in the simulator, where a grasp with nothing to
hold never finishes.

## Topics and services

- `/gello/joint_states`: GELLO joint angles (rad)
- `/gello/gripper`: trigger, 0.0 open, 1.0 closed
- `/gello/target_joint_states`: the Panda targets the calibrator computes
- `/gello/enabled`: whether control is on
- `/gello/enable` (`std_srvs/SetBool`): behind `make gello-enable` and
  `make gello-disable`
- `<robot>/panda_arm/posref`, `<robot>/panda_arm/gripper`: commands to
  the Panda (`<robot>` = `/sim_asimilar_01` or `/asimilar`)

## Tests

    make test-unit      # unit tests, with only the container running

They also read `config/`, so a broken calibration or a looser real-robot
setting fails too. Run them after changing the code or the YAML files.

The whole pipeline in the simulator, with `make sim-teleop` and
`make gello-fake` running:

    make test-gello     # expected: GELLO pipeline test SUCCEEDED

Or `make test-sim ONLY=teleop` with nothing running: it starts and stops
everything itself.

## Measure the delay

`ros2_ws/tools/latency.py` measures how far the Panda lags behind the
GELLO. Record a session, with `make sim-teleop` and `make gello` running
and control enabled:

    make latency-record REC=my_session DURATION=60

Replay its targets to the simulator, with GELLO control disabled. Restart
`make sim-teleop` with other limits to compare them on the same motion:

    make latency-replay REC=my_session RUN=my_run
    make latency-analyze FILES="my_session my_run"

It shows, per joint, the delay in slow and fast moves, the largest lag
and the overshoot. The GELLO's own read time (~30 ms) isn't included.
Files go to `ros2_ws/tools/data/`. `ros2_ws/tools/recordings/gello_01.csv`
is a 60 s session with the real GELLO, ready to replay without
hardware: `make latency-replay REC=gello_01 RUN=my_run`.
