# Fake libfranka: run the real Panda driver without the robot

A stand-in for the robot, so the Panda driver and the tools around it
can run and be tested on any computer.

## What libfranka is, and what a fake one means

The Panda has no ROS of its own. Its controller box (the FCI, Franka
Control Interface) talks over Ethernet, and **libfranka** is the C++
library from Franka that speaks that protocol. Any program that moves
the Panda, the Panda driver included, is built on top of it. Three
things of it matter here:

- `franka::Robot` connects to the robot at an IP. Its `control()` takes
  a function from the caller and calls it **every 1 ms** with the
  robot's state (`q`, `q_d`, `dq` ...); the function returns the next
  joint positions. The driver's whole control loop is that function.
- `franka::Gripper` sends blocking commands to the Franka Hand:
  `homing`, `move`, `grasp`, `stop`.
- libfranka enforces the robot's rules on the way: a command that
  jumps in velocity, acceleration or jerk, or a packet that arrives
  late, means a **reflex**, the robot stops and `control()` throws.

Without the robot on the network, none of this runs: `franka::Robot`
can't even be constructed. So the driver can't be started, let alone
tested, away from the lab.

**The fake libfranka** is a small library with the same classes and the
same function names (`include/franka/`, about 600 lines in `src/`).
The driver compiles against it unchanged and believes a Panda is
connected. Instead of a robot there is a loop that calls the driver's
function every 1 ms, keeps a pretend `q_d`, and checks each command
against the same rules the real robot applies.

```mermaid
flowchart LR
    T["GELLO, make robot-nudge,<br/>make robot-enable..."] -->|"posref, control, gripper"| D[panda_driver_topics]
    D -->|"robot.control(), 1 kHz"| F["fake libfranka<br/>checks every command"]
    F -->|"q_d, measured pose"| D
    F -.->|summary| L[terminal / CSV]
```

Use it to:

- check the driver and the tools (`robot-enable`, `robot-nudge`,
  `robot-gripper`) before a lab session, without the robot;
- run the whole GELLO pipeline against the real driver's code at home;
- reproduce a problem seen on the robot (lost packets, a reflex) and
  try a fix safely.

It judges the **command stream** only. It has no dynamics, no contact
and no real-time scheduling, so a clean run here is necessary but not
sufficient: the real robot can still refuse (see
[What it doesn't model](#what-it-doesnt-model)).

## Run the tests

From `tower/panda_sim/`, with the container running and nothing else
started:

```bash
make test-fake-robot              # builds, then runs the six tests
make test-fake-robot PATCHED=1    # the same with the patched driver
```

Expected at the end:

```
test-fake-robot: all passed
```

Each test prints its own `RESULT: PASS` or `RESULT: FAIL`. With the
original driver, `test-driver` **fails and that is expected**: the
driver as it is lets the command jump when it is disabled while moving,
and after a reflex (details in [Original vs patched](#original-vs-patched-driver)).
Everything else passes with both drivers.

To run one test:

```bash
make fake-driver-build            # once, or after changing the driver or the patch
make test-driver [PATCHED=1]
make test-reflex [PATCHED=1]
make test-robot-mode [PATCHED=1]
make test-nudge [PATCHED=1]
make test-joint-mask [PATCHED=1]
make test-gripper-tool [PATCHED=1]
```

| Test | What it checks |
|---|---|
| `test-driver` | The driver alone: enable, disable while a joint moves fast, re-enable, `posref` at 1 kHz. Fails if the fake saw any limit violation or stall. |
| `test-reflex` | With the fake GELLO: enabling is refused while the driver is disabled; an injected reflex disables the GELLO within 0.5 s; re-enabling the driver doesn't move the arm towards the GELLO. |
| `test-robot-mode` | `make robot-enable` / `robot-disable` print the right verdicts and refuse when they should. |
| `test-nudge` | `make robot-nudge`, libfranka alone and `VIA=driver`: completes, `Done.`, `Verdict: clean.`. |
| `test-joint-mask` | `make gello ROBOT=real JOINTS=7 RANGE=10`: only J7 follows, stops at the 10° bound; J1-J6 hold. |
| `test-gripper-tool` | `make robot-gripper` with a 30 mm object between the fingers: `move`, `grasp`, `stop`, the driver stays alive. |

The tests start the fake GELLO configured for the real robot
(`robot:=real`), swinging 0.01 rad so it stays inside the enable
tolerance.

## Use it by hand

Inside the container (`make debug`):

```bash
/ros2_ws/tools/fake_franka/build.sh                 # fake lib + driver, in /ros2_ws/build/_fake_franka
/ros2_ws/tools/fake_franka/run_driver.sh            # the driver against the fake, under /asimilar/panda_arm
/ros2_ws/tools/fake_franka/run_driver.sh --patched  # the patched driver
```

From there everything works as with the real robot, same namespace,
same commands:

```bash
make robot-enable                                   # from the host, another terminal
make robot-nudge VIA=driver JOINT=7 DEG=2
make robot-gripper CMD=move WIDTH=0.06
```

The GELLO (real or fake) against it, with the real robot's config:

```bash
make gello ROBOT=real            # or: make gello-fake ROBOT=real
make gello-enable
```

Replay a recorded session through it:

```bash
python3 /ros2_ws/tools/latency.py --ns /asimilar replay gello_01 my_run
```

Two small helpers in this folder: `monitor.py <seconds>` watches the
driver's `state` for gaps and `status` for changes; `posref.py "<q1..q7>"
<seconds>` holds one target.

## How it works

- **The 1 kHz loop.** When the driver calls `robot.control(...)`, the
  fake calls the driver's motion generator every 1 ms, as the robot
  does, and keeps the robot's commanded pose `q_d`.
- **The checks.** Each command is compared with the previous `q_d`:
  position, velocity, acceleration and jerk (finite differences over
  1 ms) against the Panda's limits. A violation is reported with
  libfranka's error name. It also counts **stalls** (the same command
  twice while moving, a velocity step) and callbacks slower than
  300 µs.
- **The rate limiter.** The command then goes through libfranka
  0.8.0's own rate limiter (`src/rate_limiting.h`, copied from the
  library), exactly as on the robot, and the limited command becomes
  the new `q_d`. The summary says how many commands it changed: with a
  good command stream, none.
- **Lost packets.** `FAKE_FRANKA_LOSE_EVERY=N` drops two packets every
  N cycles. Meanwhile the robot carries on by itself with constant
  acceleration, as Franka documents, so `q_d` moves ahead and the next
  command is judged from there. This is how the 2026-11-17 oscillation
  was reproduced at home.
- **The measured pose** is `q_d` with a first-order lag
  (`FAKE_FRANKA_TAU`). Not the arm's dynamics.
- **The gripper** blocks like the real one (`homing`, `move`, `grasp`,
  `stop`) and can have an object between the fingers
  (`FAKE_GRIPPER_OBJECT`).

Whenever `control()` ends (motion finished or a reflex), it prints a
summary to stderr:

```
[fake_franka] ---- summary (segment 1, motion finished) ----
[fake_franka] cycles 7500 (7.5 s), missed 3, callbacks > 300 us: 0, slowest 41 us, stalls 0
[fake_franka] rate limiter changed 0 commands (largest 0.000000 rad), |ddq_d| >= 90% of the limit in 0 cycles
[fake_franka] raw peak |v| rad/s   ...  (fraction of limit ...)
[fake_franka] raw peak |a| rad/s2  ...
[fake_franka] raw peak |j| rad/s3  ...
```

What to look for: violations 0, stalls 0, limiter changed 0. `missed`
counts the cycles the loop didn't serve: the host's own jitter (a laptop
without an RT kernel loses a few) plus the packets dropped on purpose
with `FAKE_FRANKA_LOSE_EVERY`; neither is the driver's fault. The
`control_command_success_rate` field of the state is never updated by
the fake, so the success rate that `robot-nudge` prints is always 1.0
here and means nothing.

## Settings

Environment variables, read when the driver starts. The first four are
the ones used most.

| Variable | Default | Meaning |
|---|---|---|
| `FAKE_FRANKA_LOSE_EVERY` | `0` | `N`: drop 2 packets every N cycles |
| `FAKE_FRANKA_STRICT` | `0` | `1`: throw a reflex on the first violation, as the robot does without the rate limiter |
| `FAKE_FRANKA_LIMIT_RATE` | as the caller | `0`/`1`: force the rate limiter off/on, to compare without changing the caller |
| `FAKE_FRANKA_LOG` | none | CSV with every cycle: raw command, measured pose, accepted `q_d` |
| `FAKE_FRANKA_Q0` | `0 0 0 -1.57 0 1.57 0.71` | start pose (rad) |
| `FAKE_FRANKA_EXTRAPOLATE` | `acceleration` | model during lost packets: `acceleration` (as libfranka documents) or `velocity` |
| `FAKE_FRANKA_TAU` | `0.01` | s, lag of the measured pose |
| `FAKE_FRANKA_REPORT_MAX` | `5` | violations printed per type; the rest are counted |
| `FAKE_FRANKA_UNREACHABLE` | `0` | `1`: the constructor fails, as with no robot on the network |
| `FAKE_FRANKA_REFLEX_FILE` | `/tmp/fake_franka_reflex` | `touch` it to inject a reflex |
| `FAKE_FRANKA_SUMMARY_FILE` | `/tmp/fake_franka_summary` | `touch` it to print the summary so far |
| `FAKE_GRIPPER_WIDTH0` | `0.04` | m, width before homing |
| `FAKE_GRIPPER_OBJECT` | `0` | m, object between the fingers (0 = none) |
| `FAKE_GRIPPER_MAX_SPEED` | `0.1` | m/s |
| `FAKE_GRIPPER_HOMING_TIME` | `2.0` | s |

The Panda limits are in `src/robot.cpp`, taken from libfranka's
`rate_limiting.h` and Franka's datasheet.

## What it doesn't model

- Dynamics, contact, payload, collision reflexes: the real robot can
  still stop on contact or with a wrong load in Desk.
- Real-time scheduling and the network: only the forced packet loss
  and the host's jitter; no 20-packet communication limit.
- libfranka's low-pass filter below 1000 Hz.
- Command/state timing on the robot's side: on 2026-11-17 the robot
  rejected rate-limited commands the fake would have accepted. No
  violations here doesn't rule that out.

Because of this, the fake missed two things the robot does, until they
were added: the extrapolation during lost packets and the rate limiter.
Treat it as a filter for driver and tool mistakes, not as proof that
the robot will accept a motion.

Known: the driver aborts with a core dump on Ctrl+C (it `exit()`s from
its signal handler while its threads run). Harmless for the tests.

## Original vs patched driver

`PATCHED=1` builds the driver with `patches/panda_driver_safety.patch`,
which is **not** applied by `make .pull` and has not been tried on the
robot. The patch: brakes with ruckig on disable instead of freezing the
command; restarts ruckig from rest after a reflex; runs ruckig every
cycle from a local copy of the goal (no `try_lock` stall); and puts the
`control` service in its own callback group so `state` keeps
publishing. Measured on the fake (2026-11-09):

| | Original driver | Patched |
|---|---|---|
| Arm moving by itself after re-enable | 0.328 rad (19°) | 0 |
| Command-stream violations (`test-driver`) | 41, up to 800 rad/s² | 0 |
| `try_lock` stalls at 1 kHz `posref` | 2 | 0 |
| State gap during the first enable | 60–804 ms | 4 ms |
| Disable while moving at 0.8 rad/s | freezes in 1 ms (reflex) | brakes in 0.86 s, 0.34 rad more |
| Replay of `gello_01`, delay slow/fast | 168 / 500 ms | 166 / 510 ms |

The lab runs the original driver. The rows above are what the
operating rules in [TELEOP.md](../../../TELEOP.md) work around (white
button, `gello-disable` before `robot-disable`, area clear after a
reflex).
