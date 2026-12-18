# Real Panda: computer setup and robot tools

What the computer wired to the real Panda needs, and what each robot
command does. The session itself, with the safety rules and the order of
the first tests, is in [TELEOP.md](../../../TELEOP.md): follow it at the
robot. Run every `make` command from `tower/panda_sim/`.

## Set up the computer (once)

1. **A PREEMPT_RT kernel.** libfranka refuses to control the robot
   without one. Boot it before starting the container and check:

       uname -v                    # contains PREEMPT_RT
       cat /sys/kernel/realtime    # 1

2. **The real image and tools:**

       make setup REAL=1           # or, on a set-up machine: make .build-real
       make stop && make run REAL=1
       make real-driver-build      # the driver, rt-check and robot-nudge
       make rt-check               # must print: libfranka's real-time checks pass.

   `Real-time kernel ... NO`: the PREEMPT_RT kernel isn't booted.
   `Highest SCHED_FIFO priority: FAILED`: the container wasn't started
   with `make run REAL=1`.

3. **The network.** The cable goes to the **Control box's LAN port**,
   not the arm's base. Give that interface (here `eno1`) a fixed address
   and turn Energy-Efficient Ethernet off:

       nmcli con add type ethernet ifname eno1 con-name franka \
           ipv4.method manual ipv4.addresses 172.16.0.1/24
       nmcli con up franka
       sudo ethtool --set-eee eno1 eee off
       ping -c 5 172.16.0.2

4. **Desk** is the robot's web page: `https://172.16.0.2` (Chromium).

The real image also runs everything the simulator does (`make sim`,
`make gello`, tests).

**Laptops:** the robot expects an answer every 1 ms, and a laptop can
stall for a few ms even with PREEMPT_RT. Measure with
`sudo cyclictest -m -p 99 -i 1000 -t -a -D 2m -q` (from `rt-tests`),
plugged in, with `powerprofilesctl set performance`. The success rate
`robot-nudge` prints decides.

On the laptop used in the lab (2026-11-30) the stalls (~3 ms) came from
the Wi-Fi card waking from power save. With these, cyclictest's Max
dropped below 0.3 ms and it ran every robot test:

    iw dev wlan0 set power_save off            # persist: NetworkManager wifi.powersave = 2
    sudo ufw allow in on eno1 from 172.16.0.2  # only if ufw is on: it drops the robot's packets

Plug it into the same switch as the robot, and check `iw dev wlan0 get
power_save` says `off` before each session.

## Robot commands

None of them move the arm without asking for `yes` first, except
`robot-echo`, which never moves it. Each one below shows the base
form, an example, and what a good run prints (numbers from real
sessions; yours will differ a little). Any line starting with
`NOT DONE:` means the tool refused and nothing moved.

### `make robot-echo`: read the robot, no motion

```bash
make robot-echo
```

Reads the robot's state 100 times with libfranka alone (the driver may
be stopped or running). The output is one JSON state per line; the
fields to check, in each line:

```
"robot_mode": "Idle"
"current_errors": []
```

`last_motion_errors` keeps an old error until the next motion; it
isn't active. It also shows the load set in Desk (`m_ee`, `F_x_Cee`,
`F_T_EE`) and the estimated external force `O_F_ext_hat_K`, which
should not change much from one session to the next with the arm still.

### `make robot-nudge`: one joint a few degrees and back

```bash
make robot-nudge JOINT=<1-7> DEG=<-10..10> [NOLIMIT=1] [STIFF=1]
make robot-nudge JOINT=7 DEG=2 NOLIMIT=1     # a joint's first run
make robot-nudge JOINT=7 DEG=2               # then with the rate limiter on
```

Moves one joint from where it is and back, with libfranka alone: 3 s
out, 1 s still, 3 s back. **The driver must be stopped** (the tool
refuses otherwise). It prints the pose and the plan, then asks:

```
Pose now (deg):      0.0    0.3    0.0 -104.0    0.0  146.8   45.0
J7: 45.0 -> 47.0 deg and back (3 s each way, 1 s at the target).
Peak speed 0.022 rad/s. Joint impedance: the driver's. Only this joint is commanded. E-stop in hand.
Rate limiter: OFF (a command that jumps stops the robot: reflex, white button)
Type 'yes' to start:
```

Expected at the end:

```
Log (every cycle, all joints; J7 detailed): /ros2_ws/tools/data/nudge_J7_2deg_nolimit_20261130_183214.csv
Done. Back at the start within 0.36 deg (largest joint).
  other joints, largest measured move  J1 0.01 J2 0.30 J3 0.01 J4 0.36 J5 0.01 J6 0.02 (deg)
  measured vs commanded, largest gap   0.36 deg
  success rate                         average 0.9757, minimum 0.9000, lost packets 4
```

Passes if `Done.` is green, the move was one smooth motion out and
back, and the success rate line isn't yellow (`(LOW)` = minimum below
0.9: the connection loses too many packets). The gap and the other
joints' moves come from the soft joint impedance and the camera's load;
a few tenths of a degree are normal. The CSV has every cycle, for later
analysis. The tool never goes past the joint limits minus 0.1 rad, nor
more than 10°.

- `NOLIMIT=1`: libfranka's rate limiter off. A command that jumps stops
  the robot instead of being smoothed. Use it on each joint's first run.
- `STIFF=1`: libfranka's example joint stiffness instead of the
  driver's.

If libfranka stops the motion (a reflex), it prints `Stopped <t> s into
the motion`, the CSV path and the error in red: white button, keep the
CSV, find the cause before the next run.

### `make robot-nudge VIA=driver`: the same move through the driver

```bash
make robot-nudge VIA=driver JOINT=<1-7> DEG=<-10..10>
make robot-nudge VIA=driver JOINT=7 DEG=2
```

Needs `make real-driver` and `make robot-enable`, with the GELLO
disabled. It publishes `posref` at 20 Hz, exactly as the GELLO commands
the arm, and logs the driver's `state` to
`ros2_ws/tools/data/nudge_driver_*.csv`. Expected:

```
Pose now (deg):    0.0    0.3    0.0 -104.0    0.0  146.8   45.0
J7: 45.0 -> 47.0 deg and back, through the driver. E-stop in hand.
Type 'yes' to start: yes
out: reached; other joints moved at most 0.00 deg.
back: reached; other joints moved at most 0.00 deg.
Done. Back at the start within 0.28 deg (largest joint).
Log (1285 driver states of J7): /ros2_ws/tools/data/nudge_driver_J7_2deg_20261123_220935.csv
Summary:
  direction changes of the command     out 0, back 0
  past the goal                        0.032 deg
  measured vs commanded, largest gap   0.22 deg
Verdict: clean.
```

Passes with `Verdict: clean.` (green). Yellow: the command went some
degrees past the goal (overshoot, note it). Red `Verdict: OSCILLATION`:
the command changed direction several times: stop with the white
button if the arm still moves, keep the CSV.

### `make robot-comm-test`: libfranka's communication test (optional)

```bash
make robot-comm-test
```

**It moves the arm** to (0, -45, 0, -135, 0, 90, 45)° at half speed,
then lets it float for ~10 s, compensating gravity only: it sags if the
load in Desk is wrong. It prints the success rate and lost robot
states. `robot-nudge` already measures the same on a smaller motion.

### `make real-driver`: start the Panda driver

```bash
make real-driver              # its own terminal, leave it running
make real-driver PATCHED=1    # with patches/panda_driver_safety.patch: not tried on the robot
```

Runs `panda_driver_topics` under `/asimilar/panda_arm`. It asks for
`yes` because at startup it homes the gripper (the fingers open and
close). Expected:

```
The driver connects to the Panda at 172.16.0.2 and HOMES THE GRIPPER
(the fingers open and close). The arm stays still until enabled.
Check: nothing in the gripper, area clear, e-stop in hand.
Type 'yes' to start: yes
Starting robot control
Gripper callback: 0.0752
```

The arm doesn't move until `make robot-enable`. `Gripper callback:`
repeats every 2 s with the Hand's width in metres. Stop the driver with
Ctrl+C only after `make robot-disable`.

### `make robot-enable` / `make robot-disable`: the driver's control

```bash
make robot-enable
make robot-disable            # only with the arm still
```

Turn the driver's control on and off. `robot-enable` asks for `yes`;
the driver then holds the arm's current pose. Expected:

```
The driver starts controlling the arm: it holds its current
pose (no motion expected). E-stop in hand.
Type 'yes' to continue: yes
ROBOT ENABLED: the driver holds the arm where it is.
Next: match the GELLO's pose, then make gello-enable.
```

and for disable:

```
ROBOT DISABLED: the driver no longer commands the arm.
```

Anything else printed after the verdict is unexpected and worth
reading: `Emergency stop on ...` (a reflex is active: white button,
release, `make robot-echo`), `Status 0.5 s later: enabled on ...`, or
`No status from the driver`.

`robot-disable` refuses (`NOT DONE: the GELLO controls the arm` or
`NOT DONE: the arm moves`) because the driver stops the command in one
step, which the robot treats as a reflex. It is not a brake: use
`make gello-disable` or the white button.

**After any reflex,** the next `robot-enable` can move the arm by
itself (up to ~19°, the driver keeps the old velocity): area clear,
hand on the white button.

### `make robot-gripper`: one command to the Franka Hand

```bash
make robot-gripper CMD=move WIDTH=<0..0.08> [SPEED=0.05]
make robot-gripper CMD=grasp [FORCE=20] [SPEED=0.05]
make robot-gripper CMD=stop
make robot-gripper CMD=move WIDTH=0.06
```

For the gripper tests with the GELLO disabled. Needs
`make robot-enable` first: the driver ignores gripper commands while
disabled (it answers `Failure`). It refuses while the GELLO is enabled,
which commands the gripper too. Expected:

```
Width now: 75.2 mm
Gripper: move to 60.0 mm at 0.050 m/s.
The fingers move. Nothing in the way.
Type 'yes' to continue: yes
Driver: Success (0.4 s)
Width after: 60.0 mm
Driver alive (450 status messages in 1.5 s)
```

`move` goes to `WIDTH` and fails if the fingers meet something;
`grasp` closes on whatever is between the fingers with `FORCE` (N) and
any final width counts, the same call the GELLO sends. The last line is
the point of the first gripper tests: the driver doesn't catch a failed
gripper command, so a `Failure` may take it down with the arm enabled.
If it prints `DRIVER DOWN?` in red, white button.

## Why these versions

- **libfranka 0.8.0:** the Panda runs System Version 4.0.4, and
  libfranka 0.9 needs 4.2.1 or newer. `make .build-real` builds it from
  source with `patches/libfranka_0.8.0_gcc11.patch` (two `#include`s
  Ubuntu 22.04's GCC 11 needs).
- **Real-time limits:** `make run REAL=1` adds
  `--ulimit rtprio=99 --ulimit memlock=-1`, which libfranka's control
  thread needs.
