#!/usr/bin/env bash
# Tests 'make robot-gripper' (tools/real_robot/robot_gripper.py) against the
# real driver on the fake libfranka, with a 30 mm object between the fingers:
#   0. refused: driver not enabled        4. grasp on the object: Success,
#   1. refused: width out of range           width 30
#   2. cancelled when not confirmed       5. move onto the object: Failure,
#   3. move 60 mm: Success, width 60,        driver alive
#      driver alive                       6. stop: Success
#                                         7. refused while the GELLO controls
# and no limit violations in the driver.
#   test_gripper_tool.sh [--patched]   (--patched: the driver with the safety patch)
# Run inside the container, with nothing else running on /asimilar or /gello.

source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
export ROS_LOG_DIR=/tmp/panda_ros_logs
mkdir -p "$ROS_LOG_DIR"

TOOLS=/ros2_ws/tools
MODE="bash $TOOLS/real_robot/robot_mode.sh"
GRIP="bash $TOOLS/real_robot/robot_gripper.sh"
OUT=/tmp/fake_franka_test
mkdir -p "$OUT"

# Each in its own process group, so cleanup stops the whole tree
FAKE_GRIPPER_OBJECT=0.03 setsid "$TOOLS/fake_franka/run_driver.sh" "$@" \
    > "$OUT/driver.out" 2>&1 &
DRIVER=$!
# The fake GELLO oscillates 0.1 rad by default, more than the real robot's
# enable tolerance: here it stays within 0.01 rad of the arm's pose.
FAKE_GELLO_CONFIG=/tmp/gello_fake_test.yaml
sed 's/^\(\s*fake_amplitude:\).*/\1 0.01/' \
    /ros2_ws/gello_teleop/config/gello_panda.yaml > "$FAKE_GELLO_CONFIG"
setsid ros2 launch gello_teleop gello.launch.py backend:=fake robot:=real \
    gripper:=off config:="$FAKE_GELLO_CONFIG" \
    > "$OUT/gello.out" 2>&1 &
GELLO=$!

cleanup() {
    kill -INT -- -"$GELLO" -"$DRIVER" 2> /dev/null
    sleep 2
    kill -KILL -- -"$GELLO" -"$DRIVER" 2> /dev/null
}
trap cleanup EXIT

FAILED=0
check() {   # check <name> <output> <expected text>
    if grep -q -- "$3" <<< "$2"; then
        echo "  PASS  $1"
    else
        echo "  FAIL  $1: expected '$3', got:"
        sed 's/^/        /' <<< "$2"
        FAILED=1
    fi
}

gello() {
    timeout 10 ros2 service call /gello/enable std_srvs/srv/SetBool "{data: $1}"
}

sleep 6

echo "0. Driver not enabled"
check "refused" "$($GRIP move --width 0.06 --yes)" "NOT DONE: the driver isn't enabled"
$MODE enable --yes > /dev/null

echo "1. Width out of range"
check "refused" "$($GRIP move --width 0.09 --yes)" "NOT DONE: width"

echo "2. Move, not confirmed"
check "cancelled" "$(echo no | $GRIP move --width 0.06)" "NOT DONE: cancelled"

echo "3. Move to 60 mm (object 30 mm: free)"
OUTPUT=$($GRIP move --width 0.06 --yes)
check "success" "$OUTPUT" "Driver: Success"
check "width 60 mm" "$OUTPUT" "Width after: 60.0 mm"
check "driver alive" "$OUTPUT" "Driver alive"

echo "4. Grasp on the object"
OUTPUT=$($GRIP grasp --yes)
check "success" "$OUTPUT" "Driver: Success"
check "width 30 mm" "$OUTPUT" "Width after: 30.0 mm"

echo "5. Move onto the object (fails)"
OUTPUT=$($GRIP move --width 0.02 --yes)
check "failure reported" "$OUTPUT" "Driver: Failure"
check "driver alive" "$OUTPUT" "Driver alive"

echo "6. Stop"
check "success" "$($GRIP stop)" "Driver: Success"

echo "7. While the GELLO controls the arm"
for _ in $(seq 15); do
    gello true | grep -q "success=True" && break
    sleep 1
done
check "refused" "$($GRIP move --width 0.06 --yes)" "NOT DONE: the GELLO controls"
gello false > /dev/null
sleep 1
$MODE disable > /dev/null

VIOLATIONS=$(grep -acE "VIOLATION|STALL" "$OUT/driver.out")
check "no limit violations in the driver" "$VIOLATIONS" "^0$"

echo "Logs: $OUT/driver.out, $OUT/gello.out"
if [ "$FAILED" -eq 0 ]; then
    echo "RESULT: PASS"
else
    echo "RESULT: FAIL"
fi
exit $FAILED
