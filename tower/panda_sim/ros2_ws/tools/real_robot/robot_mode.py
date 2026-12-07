#!/usr/bin/env python3
"""Enables or disables the Panda driver's control (its 'control' service).

  robot_mode.py enable|disable [--ns /asimilar/panda_arm] [--yes]

Service <ns>/control (impedance_control_msgs/srv/Modes). The driver reads 8
enable values (7 joints and the gripper) without checking how many came, so
this always sends 8, with mode 0 (the only mode it accepts). The driver
answers once its control loop applied the change, which can take up to ~1 s
when libfranka's control() has to start.

enable asks for 'yes': the driver starts libfranka's control loop with the
robot's commanded pose (q_d) as the goal, so no motion is expected, but a
person confirms. After the call it watches <ns>/status for STATUS_WAIT s and
prints only what is unexpected (an emergency stop, enabled flags that don't
match the request).

disable refuses while the GELLO controls the arm (/gello/enabled seen true
in GELLO_WATCH s) or while the arm moves (<ns>/state watched for WATCH s).
With the unpatched driver a disable freezes the command at q_d in one cycle,
a velocity discontinuity the real robot treats as a reflex if the arm was
moving, and the next enable starts ruckig with the stale velocity: the arm
then moves by itself, up to 0.32 rad at 0.8 rad/s. Both found with the fake
libfranka. So disable is not a stop button: 'make gello-disable' or the
white button are.

Works the same on the real robot and on the fake libfranka. The simulator's
control service only echoes the request (it is always enabled).
"""

import argparse
import sys
import time

import rclpy
from impedance_control_msgs.msg import State, Status
from impedance_control_msgs.srv import Modes
from rclpy.node import Node
from std_msgs.msg import Bool

ENABLE_VALUES = 8          # 7 joints + gripper, as the driver reads them
NAMES = [f"J{i}" for i in range(1, 8)] + ["gripper"]
STILL = 0.002              # rad, largest change for the arm to count as still
WATCH = 0.5                # s, how long the arm is watched
GELLO_WATCH = 0.5          # s (the calibrator publishes /gello/enabled at 20 Hz)
CALL_TIMEOUT = 10.0        # s
STATUS_WAIT = 0.5          # s, for the driver's status after the call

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


def which(flags):
    """The joints (and gripper) whose flag is set: 'all', 'none' or a list."""
    flags = list(flags)
    if flags and all(flags):
        return "all"
    if not any(flags):
        return "none"
    return ", ".join(name for name, flag in zip(NAMES, flags) if flag)


class RobotMode(Node):
    """Client of <ns>/control that also watches /gello/enabled, state and status.

    Spun by hand (spin_for and call: rclpy.spin_once loops), so callbacks
    only run while the tool waits.
    """

    def __init__(self, ns):
        super().__init__("robot_mode")
        self.ns = ns
        self.control = self.create_client(Modes, f"{ns}/control")
        self.gello_enabled = []
        self.states = []
        self.status = None
        self.create_subscription(
            Bool, "/gello/enabled", lambda m: self.gello_enabled.append(m.data), 10)
        self.create_subscription(
            State, f"{ns}/state", lambda m: self.states.append(m), 10)
        self.create_subscription(
            Status, f"{ns}/status", self.on_status, 10)

    def on_status(self, msg):
        self.status = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def arm_motion(self):
        """Largest change (rad) of any joint over WATCH s, or None without
        enough state messages.

        Both the measured and the commanded (q_d) positions count: a ruckig
        move still in progress shows in the commanded one first, a sag or a
        push only in the measured one.
        """
        self.states = []
        self.spin_for(WATCH)
        if len(self.states) < 2:
            return None
        motion = 0.0
        for field in ("position", "cmdedposition"):
            columns = zip(*[list(getattr(s, field))[:7] for s in self.states])
            motion = max([motion] + [max(c) - min(c) for c in columns])
        return motion

    def call(self, enable):
        """Calls control with ENABLE_VALUES copies of enable and mode 0.

        Returns the response, or None after CALL_TIMEOUT s.
        """
        request = Modes.Request()
        request.enable = [enable] * ENABLE_VALUES
        request.mode = 0
        future = self.control.call_async(request)
        end = time.monotonic() + CALL_TIMEOUT
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None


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


def main():
    """Checks, confirms (enable only), calls, verifies the answer and the
    status. Returns the exit code: 0 done, 1 refused, failed or no answer."""
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["enable", "disable"])
    parser.add_argument("--ns", default="/asimilar/panda_arm")
    parser.add_argument("--yes", action="store_true",
                        help="don't ask (for tests)")
    args = parser.parse_args()

    rclpy.init()
    node = RobotMode(args.ns)
    try:
        if not node.control.wait_for_service(timeout_sec=3.0):
            return refuse(f"no driver: {args.ns}/control doesn't answer. "
                          "Start it with 'make real-driver'.")

        if args.action == "disable":
            node.spin_for(GELLO_WATCH)
            if any(node.gello_enabled):
                return refuse("the GELLO controls the arm. "
                              "Run 'make gello-disable' first.")
            motion = node.arm_motion()
            if motion is None:
                return refuse(f"no state on {args.ns}/state: can't tell "
                              "whether the arm moves.")
            if motion > STILL:
                return refuse(f"the arm moves ({motion:.4f} rad in "
                              f"{WATCH} s). Wait until it's still.")
        else:
            if not confirm([
                "The driver starts controlling the arm: it holds its current",
                "pose (no motion expected). E-stop in hand.",
            ], args.yes):
                return refuse("cancelled.")

        response = node.call(args.action == "enable")
        if response is None:
            return refuse(f"no answer from {args.ns}/control in "
                          f"{CALL_TIMEOUT:.0f} s.")
        enable = args.action == "enable"
        expected = [enable] * ENABLE_VALUES
        if response.result != "Success" or list(response.enabled) != expected:
            say(f"NOT {args.action.upper()}D: the driver answered "
                f"'{response.result}', enabled on {which(response.enabled)}.",
                RED + BOLD)
            return 1

        if enable:
            say("ROBOT ENABLED: the driver holds the arm where it is.",
                GREEN + BOLD)
        else:
            say("ROBOT DISABLED: the driver no longer commands the arm.", BOLD)

        # The driver's status a moment later: only what's unexpected
        node.status = None
        node.spin_for(STATUS_WAIT)
        if node.status is None:
            say(f"No status from the driver in {STATUS_WAIT} s.", YELLOW)
        else:
            if any(node.status.emergencystop):
                say(f"Emergency stop on {which(node.status.emergencystop)}: "
                    "release it before going on.", RED + BOLD)
            if list(node.status.enabled) != expected:
                say(f"Status {STATUS_WAIT} s later: enabled on "
                    f"{which(node.status.enabled)}.", YELLOW)
        if enable:
            say("Next: match the GELLO's pose, then make gello-enable.")
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
