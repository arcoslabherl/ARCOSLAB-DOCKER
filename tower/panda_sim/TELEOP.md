# GELLO teleoperation, step by step

A session from start to end, in the simulator and on the real Panda.
Run every `make` command from `tower/panda_sim/`, each terminal in that
folder. Installation: [README](README.md#install).

## Stopping the arm

- **Real Panda: the white button** (external activation device). It is
  the only brake you can trust. Someone holds it the whole time.
- `make gello-disable`: the arm brakes smoothly and stays where it is.
  The normal way to end teleoperation.
- **Never `make robot-disable` or Ctrl+C on the driver to stop the
  arm:** with the lab's driver that triggers a reflex.

## Simulator

Plug in the GELLO's USB cable and power its servos. Without a GELLO,
use `make gello-fake` instead of `make gello`.

### Start

    # Terminal 1
    make run                # "name already in use": make stop && make run
    make sim-teleop         # wait for the Panda to appear in RViz

    # Terminal 2
    make gello

Move the GELLO to the Panda's pose in RViz, trigger released. Terminal 2
shows which joints to move, how far and which way (one line per joint,
updated in place), until it says `GELLO matches the Panda: READY to enable`.

    # Terminal 3
    make gello-enable       # the Panda follows the GELLO

### End

    # Terminal 3
    make gello-disable      # the Panda stops where it is

    # Terminal 2: Ctrl+C    (GELLO)
    # Terminal 1: Ctrl+C    (simulator)
    make stop

### If something happens

- **The GELLO disables itself** (the terminal says why): match the pose
  again until `READY to enable`, then `make gello-enable`.
- **The USB cable came out:** Ctrl+C in terminal 2, plug it back,
  `make gello` again.
- **Nothing shows up after the laptop changed Wi-Fi network:** restart
  `make sim-teleop` and `make gello`.

## Real Panda

The computer must be set up first, once: [real robot
README](ros2_ws/tools/real_robot/README.md) (kernel, network, image).

### Rules for every session

- On the first sessions, someone who has operated this Panda is there.
- Nobody within the arm's reach. Clear the area around the whole arm:
  the camera mount sticks out ~12 cm from the flange.
- One person at the keyboard, **a second person on the white button**,
  watching the arm.
- **Stop with the white button and keep every output** if the arm
  vibrates, goes back and forth, moves the wrong way or more than asked,
  or the robot reports a reflex or an error. Find the cause before the
  next motion.
- To move the arm by hand, use guiding mode (the buttons on the wrist).
  Pushing the arm while the robot holds it causes a reflex.

### Before each session, at the robot

1. Robot on. Cable from the computer to the **Control box's LAN port**
   (not the arm's base). `ping -c 5 172.16.0.2` answers.
2. Desk (`https://172.16.0.2`): unlock the joints and activate FCI.
   **Unlocking moves the arm slightly and opens and closes the gripper:**
   area clear, nothing in the gripper.
3. White button released: the light is blue.
4. Software:

       make stop && make run REAL=1
       make rt-check           # must print: libfranka's real-time checks pass.

### First sessions: small tests before the GELLO

Go up one level at a time; each must pass before the next. Joint by
joint, wrist first (J7, then J6 ... J1), +2° and then -2°, before
larger angles. The tests save CSVs in `ros2_ws/tools/data/`: keep them.

| Level | Command | Passes if |
|---|---|---|
| L0, no motion (every session) | `make robot-echo` | `"robot_mode": "Idle"` and `"current_errors": []` |
| L1, libfranka alone, driver stopped | `make robot-nudge JOINT=7 DEG=2 NOLIMIT=1`, then the same without `NOLIMIT=1` | one smooth move out and back, prints `Done`, no error |
| L2, the driver holds the arm | `make real-driver`, then `make robot-enable` (below) | the arm stays still for 30 s |
| L3, through the driver | `make robot-nudge VIA=driver JOINT=7 DEG=2` | prints `Verdict: clean.` |
| L4, GELLO, one joint | `make gello ROBOT=real GRIPPER=off JOINTS=7 RANGE=5` (below) | the joint follows smoothly, both directions |
| L5, GELLO, all joints | `JOINTS=1,2,3,4,5,6,7`, then without `JOINTS` | |

`NOLIMIT=1` turns off libfranka's smoothing for that test, so a bad
command stops the robot instead of shaking it: use it on each joint's
first L1 run. With `JOINTS`, only those joints follow the GELLO, at most
`RANGE` degrees (default 10) from where they were; the others hold still.

### Start

    # Terminal 1
    make real-driver        # asks for 'yes'; the gripper's fingers open and close

    # Terminal 2
    make robot-enable       # asks for 'yes'; the driver holds the arm's pose

    # Terminal 3
    make gello ROBOT=real GRIPPER=off JOINTS=7 RANGE=5   # first sessions: one joint

Move the GELLO to the **arm's** pose until terminal 3 prints
`GELLO matches the Panda: READY to enable` (within 1°; with `JOINTS`,
only those joints). `GRIPPER=off` leaves the gripper alone.

    # Terminal 2
    make gello-enable       # the arm follows the GELLO: small, slow moves

### End

    # Terminal 2
    make gello-disable      # the arm stops; the driver holds it
    make robot-disable      # only with the arm still

    # Terminal 3: Ctrl+C    (GELLO)
    # Terminal 1: Ctrl+C    (driver)
    make stop

Then press the white button, lock the joints in Desk and shut the robot
down from Desk.

### If something happens

- **A reflex** (the robot stops itself; the GELLO disables itself):
  press and release the white button (light blue again), then
  `make robot-echo` must show `Idle` and `"current_errors": []`. Find
  the cause before going on. **On the next `make robot-enable` the arm
  can move by itself (up to ~19°):** area clear, hand on the white
  button. Then `make robot-enable`, match the pose, `make gello-enable`.
- **The GELLO disconnects:** it disables itself and the driver holds
  the arm. Ctrl+C in terminal 3, plug it back, start `make gello` again
  with the same options, match the pose, `make gello-enable`.
- **The driver doesn't recover:** check Desk for errors.

Use the original driver (`make real-driver`, without `PATCHED=1`): the
patched one hasn't been tried on the robot.
