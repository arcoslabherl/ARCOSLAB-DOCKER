#!/usr/bin/env bash
# Runs the real driver on the real Panda (172.16.0.2, hardcoded in the
# driver), named as in the launch used on the real robot: namespace /asimilar,
# node panda_arm, joint_states remapped to /asimilar/joint_states, cycle_freq
# 300 (state, status and joint_states at 300 Hz).
# Only the driver: no platform, RViz or robot_state_publisher.
#   run_driver.sh [--patched]   (--patched: the driver built with
#                                patches/panda_driver_safety.patch)
# Run inside the real image's container.
set -e

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

BIN=/ros2_ws/build/_real_robot/driver/panda_driver_topics
if [ "$1" == "--patched" ]; then
    BIN=/ros2_ws/build/_real_robot/driver_patched/panda_driver_topics
fi
[ -x "$BIN" ] || { echo "Build it first: make real-driver-build"; exit 1; }

# The driver connects before main() and waits a long time, silently, if the
# robot isn't there. Desk's HTTPS port answers once the controller is reachable.
if ! timeout 3 bash -c "</dev/tcp/172.16.0.2/443" 2>/dev/null; then
    echo "The Panda doesn't answer at 172.16.0.2. Check the cable (Control's"
    echo "LAN port), this computer's address (172.16.0.1/24) and that Desk opens."
    echo "If Desk works but this check doesn't, run '$BIN' directly."
    exit 1
fi

# The driver connects as soon as it starts and homes the gripper: the
# fingers open and close. The arm only moves once it's enabled.
echo "The driver connects to the Panda at 172.16.0.2 and HOMES THE GRIPPER"
echo "(the fingers open and close). The arm stays still until enabled."
echo "Check: nothing in the gripper, area clear, e-stop in hand."
read -r -p "Type 'yes' to start: " answer
[ "$answer" == "yes" ] || { echo "Not started."; exit 1; }

exec "$BIN" --ros-args \
    -r __ns:=/asimilar -r __node:=panda_arm \
    -r /asimilar/panda_arm/joint_states:=/asimilar/joint_states \
    -p robot_name:=panda -p frame_id_basename:=_base -p cycle_freq:=300.0
