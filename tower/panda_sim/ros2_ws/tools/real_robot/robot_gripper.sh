#!/usr/bin/env bash
# One command to the Franka Hand through the Panda driver: see robot_gripper.py.
#   robot_gripper.sh move --width 0.06 | grasp [--force 20] | stop  [--ns ...] [--yes]
# Run inside the container (real robot, or the fake libfranka).
set -e

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

exec python3 "$(dirname "${BASH_SOURCE[0]}")/robot_gripper.py" "$@"
