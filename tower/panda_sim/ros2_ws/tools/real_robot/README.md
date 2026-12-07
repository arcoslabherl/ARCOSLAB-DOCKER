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

## Robot commands

None of them move the arm without asking for `yes` first, except
`robot-echo`, which never moves it.

### `make robot-echo`

Reads the robot's state 100 times, without moving it. Check
`"robot_mode": "Idle"` and `"current_errors": []` (`last_motion_errors`
keeps an old error until the next motion; it isn't active). It also
shows the load set in Desk (`m_ee`, `F_x_Cee`, `F_T_EE`) and the
estimated external force `O_F_ext_hat_K`, which should not change much
from one session to the next with the arm still.

### `make robot-nudge JOINT=<1-7> DEG=<-10..10>`

Moves one joint from where it is and back, with libfranka alone: 3 s
out, 1 s still, 3 s back. **The driver must be stopped.** It shows the
pose and asks for `yes`. At the end it prints:

- how close the arm came back (`Done`), and how far the other joints
  moved;
- the largest gap between the commanded and the measured position;
- the communication quality: the `success rate` and lost packets (a
  minimum below 0.9 is too low: the line turns yellow, `LOW`).

Each run saves a CSV in `ros2_ws/tools/data/nudge_*.csv`. It never goes
past the joint limits minus 0.1 rad, nor more than 10°. Options:

- `NOLIMIT=1`: libfranka's rate limiter off. A command that jumps stops
  the robot instead of being smoothed. Use it on each joint's first run.
- `STIFF=1`: libfranka's example joint stiffness instead of the
  driver's.
- `VIA=driver`: the same move through the driver, as the GELLO commands
  it (`posref`). Needs `make real-driver` and `make robot-enable`, with
  the GELLO disabled. It ends with a summary and a verdict: `Verdict:
  clean.` (green), an overshoot in degrees (yellow), or `OSCILLATION`
  (red: stop with the white button). CSV: `nudge_driver_*.csv`.

### `make robot-comm-test`

libfranka's own communication test, optional. **It moves the arm** to
(0, -45, 0, -135, 0, 90, 45)° at half speed, then lets it float for
~10 s, compensating gravity only: it sags if the load in Desk is wrong.
It prints the success rate and lost robot states.

### `make real-driver`

The lab's driver, under `/asimilar/panda_arm`, in its own terminal. It
asks for `yes`: at startup it homes the gripper (the fingers open and
close). The arm doesn't move until `make robot-enable`. Stop it with
Ctrl+C only after `make robot-disable`.

`PATCHED=1` runs it with `patches/panda_driver_safety.patch`, which
hasn't been tried on the robot: don't use it there.

### `make robot-enable` / `make robot-disable`

Turn the driver's control on and off. `robot-enable` asks for `yes`; the
driver then holds the arm's current pose. `robot-disable` refuses while
the GELLO is enabled or the arm moves, because the lab's driver stops
the command in one step (a reflex). It is not a brake: use
`make gello-disable` or the white button.

**After any reflex,** the next `robot-enable` can move the arm by itself
(up to ~19°, the driver keeps the old velocity): area clear, hand on the
white button.

### `make robot-gripper CMD=move WIDTH=0.06` / `CMD=grasp` / `CMD=stop`

One command to the Franka Hand through the driver, for the gripper tests
with the GELLO disabled. Needs `make robot-enable` first: the driver
ignores gripper commands while disabled (it answers `Failure`). It refuses
while the GELLO is enabled, which commands the gripper too. `move`
goes to `WIDTH` (m, 0..0.08) and fails if the fingers meet something;
`grasp` closes on whatever is between the fingers with `FORCE` (N,
default 20) and any final width counts, the same call the GELLO sends.
`SPEED` is 0.05 m/s by default. It asks for `yes`, then prints the width
before and after and whether the driver still publishes afterwards: the
driver doesn't catch a failed gripper command, so a `Failure` may take it
down with the arm enabled. If it prints `DRIVER DOWN?`, white button.

## Why these versions

- **libfranka 0.8.0:** the lab's Panda runs System Version 4.0.4, and
  libfranka 0.9 needs 4.2.1 or newer. `make .build-real` builds it from
  source with `patches/libfranka_0.8.0_gcc11.patch` (two `#include`s
  Ubuntu 22.04's GCC 11 needs).
- **Real-time limits:** `make run REAL=1` adds
  `--ulimit rtprio=99 --ulimit memlock=-1`, which libfranka's control
  thread needs.
