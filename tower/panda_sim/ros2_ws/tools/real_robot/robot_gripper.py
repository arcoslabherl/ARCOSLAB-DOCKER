#!/usr/bin/env python3
"""One command to the Franka Hand through the Panda driver's gripper service.

  robot_gripper.py move --width 0.06 [--speed 0.05]
  robot_gripper.py grasp [--width 0.0] [--force 20] [--speed 0.05]
  robot_gripper.py stop
  options: [--ns /asimilar/panda_arm] [--yes]

For the gripper tests with the GELLO stopped (TELEOP.md). Service
<ns>/gripper (panda_topics_msgs_srvs/srv/Pandagripper), which blocks until
the fingers finish. It prints the width before and after (from the driver's
joint_states, where one finger is panda_j7 = half the width), the driver's
answer, and whether the driver is still alive afterwards (its status keeps
coming): the driver's gripper callback has no try/catch, so a failed command
may take it down. Exit codes: 0 answered, 1 refused or no answer, 2 driver
down.

grasp closes on whatever is between the fingers: with width 0 and
epsilon_outer at the full width, any final width counts as success
(the same call the GELLO sends). move fails on contact: use it only with
nothing between the fingers. stop doesn't ask for 'yes'.

The driver executes gripper commands only while enabled ('make
robot-enable'; otherwise it stops the gripper and answers Failure), so this
refuses before that, and while the GELLO controls the arm (it commands the
gripper too). Units: width m, speed m/s, force N. Works the same on the real
robot and on the fake libfranka.
"""

import argparse
import sys
import time

import rclpy
from impedance_control_msgs.msg import Status
from panda_topics_msgs_srvs.srv import Pandagripper
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

MAX_WIDTH = 0.08           # m, the Hand's nominal maximum
MAX_SPEED = 0.1            # m/s, the Hand's maximum
MAX_FORCE = 70.0           # N, the Hand's continuous maximum
EPSILON_INNER = 0.005      # m, as the GELLO's grasp
GELLO_WATCH = 0.5          # s (the calibrator publishes /gello/enabled at 20 Hz)
WIDTH_WAIT = 3.0           # s, the driver reads the Hand only every ~2 s
ALIVE_WATCH = 1.5          # s, status messages expected after the command
CALL_TIMEOUT = 15.0        # s, a move over the full width takes < 2 s


class RobotGripper(Node):
    """Client of <ns>/gripper that watches /gello/enabled, joint_states and status.

    joint_states is one level up from the driver's namespace
    (/asimilar/joint_states, remapped by run_driver.sh). Spun by hand
    (rclpy.spin_once loops), so callbacks only run while the tool waits.
    """

    def __init__(self, ns):
        super().__init__("robot_gripper")
        self.ns = ns
        self.gripper = self.create_client(Pandagripper, f"{ns}/gripper")
        self.gello_enabled = []
        self.width = None
        self.width_time = None
        self.status = None
        self.status_count = 0
        self.create_subscription(
            Bool, "/gello/enabled", lambda m: self.gello_enabled.append(m.data), 10)
        # The driver publishes one finger as <robot>_j7, half the width
        self.create_subscription(
            JointState, f"{ns.rsplit('/', 1)[0]}/joint_states", self.on_joint_states, 10)
        self.create_subscription(
            Status, f"{ns}/status", self.on_status, 10)

    def on_joint_states(self, msg):
        if "panda_j7" in msg.name:
            index = msg.name.index("panda_j7")
            if index < len(msg.position):
                self.width = 2.0 * msg.position[index]
                self.width_time = time.monotonic()

    def on_status(self, msg):
        self.status = msg
        self.status_count += 1

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def fresh_width(self, seconds):
        """The first width published from now on, or None after seconds.

        Only a fresh message counts: the driver reads the Hand every ~2 s
        (its gripper timer), so the last stored width may predate the command.
        """
        start = time.monotonic()
        self.width_time = None
        while time.monotonic() - start < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.width_time is not None and self.width_time >= start:
                return self.width
        return None

    def call(self, request):
        """Calls the gripper service; the response, or None after CALL_TIMEOUT s."""
        future = self.gripper.call_async(request)
        end = time.monotonic() + CALL_TIMEOUT
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None


GREEN = "\033[32m"
RED = "\033[31m"
YELLOW = "\033[33m"
BOLD = "\033[1m"
RESET = "\033[0m"


def say(text, color=""):
    """Print, in color on a terminal (plain when captured by a test)."""
    if color and sys.stdout.isatty():
        text = color + text + RESET
    print(text)


def refuse(message):
    """Prints 'NOT DONE: <message>' in red and returns the exit code 1."""
    say(f"NOT DONE: {message}", RED + BOLD)
    return 1


def confirm(lines, assume_yes):
    """Prints the lines and asks for 'yes' (skipped with --yes); EOF is no."""
    for line in lines:
        print(line)
    if assume_yes:
        return True
    try:
        return input("Type 'yes' to continue: ").strip() == "yes"
    except EOFError:
        return False


def build_request(args):
    """The service request for the arguments, ranges checked.

    grasp: width 0 unless given, epsilon_inner EPSILON_INNER, epsilon_outer
    MAX_WIDTH. Raises ValueError with the reason to print.
    """
    request = Pandagripper.Request()
    request.cmd = args.action
    request.speed = float(args.speed)
    if args.action == "move":
        if args.width is None:
            raise ValueError("move needs --width")
        request.width = float(args.width)
    elif args.action == "grasp":
        request.width = float(args.width if args.width is not None else 0.0)
        request.force = float(args.force)
        request.epsilon_inner = EPSILON_INNER
        request.epsilon_outer = MAX_WIDTH
    if not 0.0 <= request.width <= MAX_WIDTH:
        raise ValueError(f"width {request.width} m outside 0..{MAX_WIDTH} m")
    if not 0.0 < request.speed <= MAX_SPEED:
        raise ValueError(f"speed {request.speed} m/s outside 0..{MAX_SPEED} m/s")
    if args.action == "grasp" and not 0.0 < request.force <= MAX_FORCE:
        raise ValueError(f"force {request.force} N outside 0..{MAX_FORCE} N")
    return request


def describe(request):
    if request.cmd == "move":
        return f"move to {request.width * 1000:.1f} mm at {request.speed:.3f} m/s"
    if request.cmd == "grasp":
        return (f"grasp: close to {request.width * 1000:.1f} mm at "
                f"{request.speed:.3f} m/s with {request.force:.0f} N, "
                f"any final width counts")
    return "stop"


def main():
    """Checks, confirms, calls, prints the width after and whether the driver
    survived. Returns the exit code."""
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["move", "grasp", "stop"])
    parser.add_argument("--width", type=float, help="m (move: required; grasp: 0)")
    parser.add_argument("--speed", type=float, default=0.05, help="m/s")
    parser.add_argument("--force", type=float, default=20.0, help="N (grasp)")
    parser.add_argument("--ns", default="/asimilar/panda_arm")
    parser.add_argument("--yes", action="store_true",
                        help="don't ask (for tests)")
    args = parser.parse_args()

    try:
        request = build_request(args)
    except ValueError as error:
        return refuse(str(error))

    rclpy.init()
    node = RobotGripper(args.ns)
    try:
        if not node.gripper.wait_for_service(timeout_sec=3.0):
            return refuse(f"no driver: {args.ns}/gripper doesn't answer. "
                          "Start it with 'make real-driver'.")

        node.spin_for(GELLO_WATCH)
        if any(node.gello_enabled):
            return refuse("the GELLO controls the arm (and the gripper). "
                          "Run 'make gello-disable' first.")
        if node.status is None:
            return refuse(f"no status on {args.ns}/status: is the driver "
                          "running?")
        if not all(node.status.enabled):
            return refuse("the driver isn't enabled: it ignores gripper "
                          "commands (answers Failure). Run 'make "
                          "robot-enable' first.")

        before = node.fresh_width(WIDTH_WAIT)
        if before is None:
            print(f"Width now: unknown (nothing on joint_states in "
                  f"{WIDTH_WAIT:.0f} s)")
        else:
            print(f"Width now: {before * 1000:.1f} mm")

        if request.cmd != "stop" and not confirm([
            f"Gripper: {describe(request)}.",
            "The fingers move. Nothing in the way" +
            (" (grasp: the object, held)." if request.cmd == "grasp" else "."),
        ], args.yes):
            return refuse("cancelled.")

        node.status_count = 0
        started = time.monotonic()
        response = node.call(request)
        if response is None:
            say(f"Driver: no answer in {CALL_TIMEOUT:.0f} s", RED + BOLD)
        else:
            say(f"Driver: {response.result} "
                f"({time.monotonic() - started:.1f} s)",
                GREEN + BOLD if response.result == "Success" else RED + BOLD)

        after = node.fresh_width(WIDTH_WAIT)
        if after is not None:
            print(f"Width after: {after * 1000:.1f} mm")

        # The point of the first gripper tests: did the driver survive the
        # call? Its status comes at 300 Hz, so none in ALIVE_WATCH s means it
        # is gone (and the arm, if enabled, no longer commanded)
        node.status_count = 0
        node.spin_for(ALIVE_WATCH)
        if node.status_count > 0:
            say(f"Driver alive ({node.status_count} status messages in "
                f"{ALIVE_WATCH} s)", GREEN)
        else:
            say(f"DRIVER DOWN? no status in {ALIVE_WATCH} s: check its "
                "terminal. White button if the arm isn't held.", RED + BOLD)
            return 2
        return 0 if response is not None else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
