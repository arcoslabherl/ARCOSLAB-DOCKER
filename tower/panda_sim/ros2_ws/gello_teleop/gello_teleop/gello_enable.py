#!/usr/bin/env python3
"""Enable or disable the GELLO's control of the Panda, in plain words.

Behind 'make gello-enable' and 'make gello-disable'. Calls the
calibrator's /gello/enable service and prints what happened, instead of
ros2's raw response; colors on a terminal. Exit code 1 if it didn't work.

Usage: gello_enable on|off
"""

import sys

import rclpy
from std_srvs.srv import SetBool

SERVICE = "/gello/enable"
SERVICE_WAIT = 3.0    # s, for the calibrator to show up
CALL_TIMEOUT = 10.0   # s, the calibrator answers at once

GREEN = "\033[32m"
RED = "\033[31m"
BOLD = "\033[1m"
RESET = "\033[0m"


def say(text, color=""):
    if color and sys.stdout.isatty():
        text = color + text + RESET
    print(text)


def main():
    """Call the service once and translate its answer.

    Waits 3 s for the calibrator's service and 10 s for the answer. The
    calibrator's `message` decides the wording ("already" means the state
    didn't change). Exit 0 if the request worked, 1 if refused or
    unanswered, 2 on bad arguments (the usage is the docstring's last line).
    """
    if len(sys.argv) != 2 or sys.argv[1] not in ("on", "off"):
        say(__doc__.strip().splitlines()[-1])
        return 2
    enable = sys.argv[1] == "on"

    rclpy.init()
    node = rclpy.create_node("gello_enable_tool")
    try:
        client = node.create_client(SetBool, SERVICE)
        if not client.wait_for_service(timeout_sec=SERVICE_WAIT):
            say(f"No GELLO running: the {SERVICE} service isn't there.", RED)
            say("Start it in another terminal: make gello (or make gello-fake).")
            return 1

        request = SetBool.Request()
        request.data = enable
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=CALL_TIMEOUT)
        if not future.done():
            say("The GELLO didn't answer. Is 'make gello' still running?", RED)
            return 1
        response = future.result()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    already = "already" in response.message
    if enable and response.success:
        if already:
            say("GELLO ALREADY ENABLED: the Panda keeps following the GELLO.",
                GREEN + BOLD)
            return 0
        say("GELLO ENABLED: the Panda follows the GELLO.", GREEN + BOLD)
        say("To stop: make gello-disable. In an emergency: the white button "
            "(keep a hand on it the whole time).")
        return 0
    if enable:
        say("NOT ENABLED: " + response.message, RED + BOLD)
        say("The Panda didn't move. The 'make gello' terminal shows what to fix.")
        return 1
    if response.success:
        say("GELLO ALREADY DISABLED: the Panda isn't following the GELLO."
            if already else "GELLO DISABLED: the Panda stops where it is.", BOLD)
        return 0
    say("NOT DISABLED: " + response.message, RED + BOLD)
    return 1


if __name__ == "__main__":
    sys.exit(main())
