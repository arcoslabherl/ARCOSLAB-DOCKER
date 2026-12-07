# Franka Panda with a GELLO

Teleoperate the Franka Panda with a GELLO (a 1:1 replica arm made
of Dynamixel servos), in a simulator or on the real robot. Everything
runs in one Docker container and is driven by `make` commands, always
run from this folder (`tower/panda_sim/`).

## Which guide do I need?

| I want to... | Read |
|---|---|
| Install it on a computer | [Install](#install), below |
| Run a GELLO session, in the simulator or on the real Panda | [TELEOP.md](TELEOP.md) |
| Understand what runs and what is sent over ROS 2, and what changes on the real robot | [ROS2_WALKTHROUGH.md](ROS2_WALKTHROUGH.md) |
| Prepare the computer wired to the real Panda | [real robot README](ros2_ws/tools/real_robot/README.md) |
| Calibrate a GELLO, change its settings, see its safety checks | [GELLO README](ros2_ws/gello_teleop/README.md) |
| Test the real driver without the robot | [fake libfranka README](ros2_ws/tools/fake_franka/README.md) |
| Find a command | `make help` (everyday) or `make help-all` (all) |

## How it works

```mermaid
flowchart TD
    G["GELLO<br/>(USB)"] -->|servo angles| D[gello_driver]
    D -->|joint angles, trigger| C["gello_calibrator<br/>(safety checks)"]
    U(["make gello-enable<br/>make gello-disable"]) --> C
    C -->|posref, gripper| R["robot driver<br/>(simulator or real)"]
    R -->|state, status| C
    R --> P[Panda]
```

- **`gello_driver`** reads the GELLO's servos and publishes its joint
  angles and trigger.
- **`gello_calibrator`** turns them into Panda joint targets (`posref`)
  and gripper commands. All the safety checks are here: it only starts
  when the GELLO matches the Panda's pose, keeps targets inside the joint
  limits, and stops if data goes missing, the robot reports an error, a
  joint jumps or another node commands the arm.
- **The robot driver** is the existing Panda driver: the simulator
  (`make sim-teleop`) or the real driver (`make real-driver`). Both
  smooth `posref` with ruckig at the same limits. The real one sends the
  result to the Panda every 1 ms through libfranka.

The GitLab repositories are downloaded at fixed commits; the changes
made to them are the files in `patches/`. The GELLO code is `ros2_ws/gello_teleop/`
(the two nodes), `ros2_ws/scripts/` (what each `make` command runs) and
`ros2_ws/tools/` (real-robot tools, fake libfranka, delay measurement).
[Project structure](#project-structure) has the full list.

## Install

Needs: an x86_64 computer with Ubuntu (or another Linux), Docker, Git,
Make, an X11 desktop and access to the ARCoS-Lab GitLab.

    git clone -b develop https://github.com/arcoslabherl/ARCOSLAB-DOCKER.git
    cd ARCOSLAB-DOCKER/tower/panda_sim
    make setup          # computer wired to the real Panda: make setup REAL=1

`make setup` downloads the six GitLab repositories, builds the image,
starts the container and compiles the workspace (`make .pull`,
`make .build`, `make run`, `make .colcon_build`, which also work one by
one). After every `git pull`:

    make update

If `make .colcon_build` says `Permission denied` (files left by an older
version that ran as root): `make fix-owner` once, then build again.

## Simulator without the GELLO

`make sim` starts the simulated Panda with the Robot Body Coupler
(RBC) and a Joint Reacher, in RViz. In another terminal:

    make test-panda     # moves each joint 0.1 rad and back, then the gripper
                        # expected: Full Panda test SUCCEEDED

To use the GELLO, follow [TELEOP.md](TELEOP.md): it needs
`make sim-teleop` instead, the simulator without RBC (RBC commands the
arm all the time and would fight the GELLO).

## Tests

With the container running and nothing else started:

    make test-unit      # GELLO logic and config, a few seconds
    make test           # test-unit, then every simulator test (~2.5 min)
                        # expected: Simulator tests SUCCEEDED

`make test-sim ONLY=rbc` or `ONLY=teleop` runs part of them. They start
and stop the simulator themselves. The real-driver tests without the
robot are in the [fake libfranka README](ros2_ws/tools/fake_franka/README.md).

## Stop

Ctrl+C in each terminal running something, then:

    make stop           # stops the container

Closing a terminal also stops what it started. `make sim`,
`make sim-teleop` and `make gello` refuse to start twice.

## Look inside the container

    make debug                                  # a shell in the container
    ros2 topic echo --once /sim_asimilar_01/panda_arm/state
    ros2 topic echo /gello/enabled

The simulated robot is under `/sim_asimilar_01`, the real one under
`/asimilar`. The container is `panda-sim-tower`.

## Project structure

- `Makefile`: every command. Each long one calls a script in
  `ros2_ws/scripts/`.
- `TELEOP.md`: a session, step by step.
- `Dockerfile`: stage `sim` (ROS 2 Humble, RViz, ruckig, Dynamixel SDK)
  and stage `real` (`sim` + libfranka 0.8.0).
- `patches/`: changes to the GitLab repositories, applied by
  `make .pull`. Two are not: `libfranka_0.8.0_gcc11.patch` (applied by
  `make .build-real`) and `panda_driver_safety.patch` (a proposed fix to
  the real driver, only used with `PATCHED=1` in tests, not approved for
  the robot).
- `ros2_ws/src/`: the GitLab repositories, at the commits in the
  Makefile's `.pull`. Not committed.
- `ros2_ws/gello_teleop/`: the GELLO ROS 2 package (driver, calibrator,
  calibration tool, config, unit tests).
- `ros2_ws/scripts/`: build, start, stop and test scripts.
- `ros2_ws/tools/real_robot/`: real driver build and launch, `rt-check`,
  `robot-echo`, `robot-nudge`, `robot-enable`/`robot-disable`.
- `ros2_ws/tools/fake_franka/`: a fake libfranka, to run the real driver
  without the robot.
- `ros2_ws/tools/latency.py`, `recordings/`: delay measurement.
  Results go to `ros2_ws/tools/data/`, not committed.
