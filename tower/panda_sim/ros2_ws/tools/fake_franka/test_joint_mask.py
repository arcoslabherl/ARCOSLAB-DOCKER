#!/usr/bin/env python3
"""GELLO joint mask against the driver on the fake libfranka.

The case is `make gello ROBOT=real JOINTS=7 RANGE=10`.

Expects the driver (run_driver.sh, namespace /asimilar) and the GELLO (fake
backend, every joint swinging 0.3 rad at 0.1 Hz, joints:=7 range:=10) to be
running; test_joint_mask.sh starts both. The driver is enabled first.

Checks and pass criteria:
  1. Enable with only J7 matching: /gello/enable is retried for up to 20 s
     and must succeed; no refusal message may name J1..J6 (the mask leaves
     them out of the pose check); the GELLO's J1..J6 were more than 5 deg
     from the arm at the moment it enabled.
  2. posref while enabled, watched for WATCH (12 s, more than one swing):
     more than 100 posref messages; J1..J6 in every one equal the commanded
     pose at enable within HOLD_TOLERANCE (1e-5 rad); J7 never further than
     RANGE (10 deg) from it, and at least RANGE - DEADBAND - 1e-3 rad away
     at some point (the GELLO swings 17 deg, so the bound must be reached;
     the deadband keeps the sent target one band behind the clipped one).
  3. The arm's J1..J6 measured motion stays under MAX_ARM_MOTION (0.005 rad).

Exit status 1 when a check fails or the driver's state never arrived.
"""

import math
import re
import sys
import time

import rclpy
from impedance_control_msgs.msg import PosRef, State
from impedance_control_msgs.srv import Modes
from sensor_msgs.msg import JointState
from rclpy.node import Node
from std_srvs.srv import SetBool

NS = "/asimilar"
RANGE = math.radians(10.0)
DEADBAND = 0.0044         # rad, gello_panda.yaml: targets stay this far behind
HOLD_TOLERANCE = 1e-5     # rad: held joints get the enable pose, unchanged
MAX_ARM_MOTION = 0.005    # rad, measured motion allowed on the held joints
WATCH = 12.0              # s, more than one GELLO swing (0.1 Hz)


class Test(Node):
    """Watches state, posref and the GELLO; calls the driver and GELLO services."""

    def __init__(self):
        super().__init__("fake_franka_test_joint_mask")
        self.state = None
        self.commanded = None
        self.posrefs = []
        self.gello_pose = None
        self.create_subscription(State, f"{NS}/panda_arm/state", self.on_state, 10)
        self.create_subscription(PosRef, f"{NS}/panda_arm/posref", self.on_posref, 10)
        self.create_subscription(JointState, "/gello/joint_states", self.on_gello, 10)
        self.control = self.create_client(Modes, f"{NS}/panda_arm/control")
        self.gello = self.create_client(SetBool, "/gello/enable")

    def on_state(self, msg):
        """Keeps the arm's measured and commanded (q_d) positions."""
        self.state = list(msg.position)
        self.commanded = list(msg.cmdedposition)

    def on_gello(self, msg):
        """Keeps the GELLO's pose, already in Panda convention."""
        self.gello_pose = list(msg.position)

    def on_posref(self, msg):
        """Collects every posref the calibrator publishes."""
        self.posrefs.append(list(msg.position))

    def spin_for(self, seconds):
        """Spins for `seconds`."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def call(self, client, request, timeout=10.0):
        """Calls a service and returns its response.

        Raises:
            RuntimeError: the service is missing or the call times out.
        """
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f"service {client.srv_name} unavailable")
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise RuntimeError(f"service {client.srv_name} timed out")
            rclpy.spin_once(self, timeout_sec=0.01)
        return future.result()

    def driver(self, enable):
        """Enables or disables the driver (8 flags: 7 joints + gripper).

        Returns the service's result string.
        """
        request = Modes.Request()
        request.mode = 0
        request.enable = [enable] * 8
        return self.call(self.control, request).result

    def gello_enable(self, data=True):
        """Asks the calibrator to enable (or disable); returns the SetBool response."""
        request = SetBool.Request()
        request.data = data
        return self.call(self.gello, request)


def main():
    """Runs the three checks and returns the exit status."""
    rclpy.init()
    node = Test()
    failures = []

    def check(ok, text):
        print(f"  {'PASS' if ok else 'FAIL'}  {text}")
        if not ok:
            failures.append(text)

    try:
        node.spin_for(2.0)
        if node.state is None:
            print("ERROR: no driver state. Is run_driver.sh running?")
            return 1

        check(node.driver(True) == "Success", "driver enabled")
        node.spin_for(1.5)

        print("1. Enable with only J7 matching")
        # J7 swings 0.3 rad around the arm's pose: it's within the 1 degree
        # enable tolerance (panda_real.yaml) only near each crossing; the
        # other joints are far then
        end = time.monotonic() + 20.0
        refusals = set()
        response = None
        while time.monotonic() < end:
            hold = list(node.commanded)
            arm = list(node.state)
            gello = list(node.gello_pose)
            response = node.gello_enable()
            if response.success:
                break
            refusals.add(response.message)
            node.spin_for(0.05)
        check(response.success, f"GELLO enabled: '{response.message}'")
        others = [text for text in refusals if re.search(r"\bJ[1-6]\b", text)]
        check(not others, f"no refusal names J1..J6 ({len(refusals)} refusals): {others[:2]}")
        far = max(abs(g - a) for g, a in zip(gello[:6], arm[:6]))
        check(far > math.radians(5.0),
              f"J1..J6 of the GELLO were far at enable ({math.degrees(far):.1f} deg)")
        if not response.success:
            return 1

        print("2. posref while enabled")
        node.posrefs.clear()
        moved = 0.0
        end = time.monotonic() + WATCH
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
            moved = max(moved, max(abs(a - b) for a, b in zip(node.state[:6], arm[:6])))
        node.gello_enable(False)

        check(len(node.posrefs) > 100, f"{len(node.posrefs)} posref messages")
        held = max(
            abs(ref[i] - hold[i]) for ref in node.posrefs for i in range(6))
        check(held < HOLD_TOLERANCE,
              f"J1..J6 held at the pose at enable (largest change {held:.2e} rad)")
        j7 = max(abs(ref[6] - hold[6]) for ref in node.posrefs)
        check(j7 <= RANGE + 1e-6,
              f"J7 within 10 deg of the pose at enable ({math.degrees(j7):.2f} deg)")
        # The deadband keeps the sent target one band behind the clipped one
        check(j7 >= RANGE - DEADBAND - 1e-3,
              f"J7 reached the range limit (the GELLO goes 17 deg): {math.degrees(j7):.2f} deg")

        print("3. The arm")
        check(moved < MAX_ARM_MOTION,
              f"J1..J6 measured motion {moved:.4f} rad (limit {MAX_ARM_MOTION})")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print("RESULT:", "PASS" if not failures else f"FAIL ({len(failures)})")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
