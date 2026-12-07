#!/usr/bin/env python3
"""GELLO calibrator: turns GELLO joint angles into Panda commands.

Absolute mapping: each joint's target is the GELLO's angle, clipped to the
Panda's joint limits minus a margin. Control only starts when the GELLO
matches the Panda's pose, so the robot doesn't jump. While disabled, the
status shows how to move each joint that doesn't match yet, to guide the
operator.

While enabled, the gripper follows the GELLO's trigger (0 open, 1 closed) as a
width command. The gripper service blocks until the move ends and queues
calls, so one call is sent at a time, and only when the width changed enough.
Optionally, pressing the trigger past a threshold sends a 'grasp' instead, to
hold an object with force. Enabling also needs the trigger to match the
gripper's width, so the gripper doesn't open and drop what it holds.

Joint mask (first real-robot tests): only the active joints follow the GELLO,
within active_range of the robot's commanded pose at enable; the others hold
that pose, and only the active ones must match to enable.

It also watches the robot's status (enabled, emergency stop): control only
runs while the robot reports itself enabled and without emergency. After a
reflex, the real driver keeps publishing the frozen state, so data timeouts
alone don't notice it, and re-enabling the driver would move the arm straight
to wherever the GELLO is by then.
"""

import math
import os
import time

import rclpy
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter

from sensor_msgs.msg import JointState
from impedance_control_msgs.msg import PosRef, State, Status
from panda_topics_msgs_srvs.srv import Pandagripper
from std_msgs.msg import Bool, Float32
from std_srvs.srv import SetBool

from gello_teleop import safety
from gello_teleop.gripper import GripperControl
from gello_teleop.status_line import StatusLine


JOINT_NAMES = [f"panda_j{i}" for i in range(7)]

# How to move each GELLO joint to make its angle (grow, shrink). Checked
# with the URDF's forward kinematics at the home pose (upper arm vertical,
# hand pointing down): clockwise is seen from above for J1, J3 and J7, and
# from the elbow looking at the hand for J5. J2 forward = the hand goes
# down; J4 opening the elbow = up; J6 = the hand swings forward or back.
MOVE_HINTS = [
    ("counterclockwise", "clockwise"),
    ("move down", "move up"),
    ("counterclockwise", "clockwise"),
    ("move up", "move down"),
    ("clockwise", "counterclockwise"),
    ("tilt the hand forward", "tilt the hand backward"),
    ("clockwise", "counterclockwise"),
]

class GelloCalibrator(Node):
    """ROS node: GELLO joint angles in, Panda `posref` and gripper calls out.

    Subscribes to the GELLO (`gello_topic`, `gripper_topic`) and to the
    Panda driver (`panda_state_topic`, `panda_status_topic`,
    `gripper_state_topic`), serves `/gello/enable` and publishes
    `posref_topic`, `target_topic` and `/gello/enabled`; every queue has
    depth 10. All tunable values (topics, Panda joint limits, tolerances,
    timeouts) are ROS parameters from config/gello_panda.yaml, read in
    `load_parameters`.

    Single-threaded: rclpy's default executor runs the callbacks and the
    two timers one at a time, so the state (`enabled`, `hold`, the last
    data times) needs no locks. Timers: `check_safety` every 0.05 s
    (20 Hz) and `log_status` every `status_interval` seconds.
    """

    def __init__(self):
        super().__init__("gello_calibrator")

        self.enabled = False

        self.panda_position = None
        self.panda_commanded = None
        self.panda_time = None

        self.gello_position = None
        self.gello_time = None

        # The robot's commanded pose at enable: inactive joints hold it, and
        # active ones stay within active_range of it
        self.hold = None
        # The last targets sent while enabled (deadband); None before the first
        self.last_targets = None

        self.robot_problem = None
        self.robot_status_time = None

        # Gripper service calls in progress (the decisions are in GripperControl)
        self.gripper_future = None
        self.gripper_cmd_sent = None
        self.gripper_call_time = None
        self.gripper_warned = False

        self.load_parameters()

        self.gripper = GripperControl(
            max_width=self.gripper_max_width,
            min_change=self.gripper_min_change,
            enable_tolerance=self.gripper_enable_tolerance,
            state_timeout=self.gripper_state_timeout,
            state_topic=self.gripper_state_topic,
            grasp=self.gripper_grasp,
            grasp_threshold=self.gripper_grasp_threshold,
            grasp_release=self.gripper_grasp_release,
            grasp_force=self.gripper_grasp_force,
        )

        self.target_pub = self.create_publisher(
            JointState, self.target_topic, 10
        )

        self.posref_pub = self.create_publisher(
            PosRef, self.posref_topic, 10
        )

        self.enabled_pub = self.create_publisher(
            Bool, "/gello/enabled", 10
        )

        self.create_subscription(
            JointState,
            self.gello_topic,
            self.gello_callback,
            10,
        )

        self.create_subscription(
            State,
            self.panda_state_topic,
            self.panda_callback,
            10,
        )

        if self.panda_status_topic:
            self.create_subscription(
                Status,
                self.panda_status_topic,
                self.status_callback,
                10,
            )

        self.create_service(
            SetBool,
            "/gello/enable",
            self.enable_callback,
        )

        if self.gripper_service:
            self.create_subscription(
                Float32,
                self.gripper_topic,
                self.gripper_callback,
                10,
            )

            self.create_subscription(
                JointState,
                self.gripper_state_topic,
                self.gripper_state_callback,
                10,
            )

            self.gripper_client = self.create_client(
                Pandagripper, self.gripper_service
            )

        # On a terminal (make gello) the status is a block redrawn in place;
        # start_gello.sh sets the variable. Otherwise it is logged on change.
        self.status = StatusLine(
            self.get_logger(), os.environ.get("GELLO_STATUS_TTY") == "1")

        self.create_timer(0.05, self.check_safety)
        self.create_timer(self.status_interval, self.log_status)

        self.get_logger().info(
            "GELLO calibrator ready. Control DISABLED. Move the GELLO to the "
            "Panda's pose, then enable."
        )
        self.enabled_header = "ENABLED: the Panda follows the GELLO."
        if not all(self.active) or self.active_range > 0.0:
            joints = ", ".join(
                f"J{index}" for index, follows in enumerate(self.active, 1)
                if follows)
            limit = (f"within {math.degrees(self.active_range):.0f} deg of "
                     "the pose at enable" if self.active_range > 0.0
                     else "with no range limit")
            follow = 'follows' if sum(self.active) == 1 else 'follow'
            self.get_logger().warning(
                f"Joint mask: only {joints} {follow} the GELLO, {limit}; "
                "the other joints hold the pose at enable."
            )
            self.enabled_header = (
                f"ENABLED: {joints} {follow} the GELLO, {limit}; "
                "the other joints hold.")

    def say(self, level, text):
        """Log a warning/error on a clean line (the status block goes away)."""
        self.status.clear()
        getattr(self.get_logger(), level)(text)

    def load_parameters(self):
        """Declare, read and validate every parameter.

        No defaults here: values come only from config/gello_panda.yaml
        (plus panda_real.yaml on top with robot:=real), so there is a
        single place to change them. Afterwards `panda_lower`/`panda_upper`
        are the Panda's limits already moved inward by `joint_limit_margin`
        (rad) and `active` is the joint mask as one boolean per joint.

        Raises:
            ValueError: a parameter is missing, has the wrong length or an
                impossible value (non-positive timeout or tolerance, inverted
                limits, grasp thresholds out of order).
        """
        STRING = Parameter.Type.STRING
        DOUBLE = Parameter.Type.DOUBLE
        DOUBLES = Parameter.Type.DOUBLE_ARRAY
        types = {
            "gello_topic": STRING,
            "panda_state_topic": STRING,
            "panda_status_topic": STRING,   # "": status not checked
            "status_timeout": DOUBLE,
            "target_topic": STRING,
            "posref_topic": STRING,
            "panda_joint_lower": DOUBLES,
            "panda_joint_upper": DOUBLES,
            "joint_limit_margin": DOUBLE,
            "enable_tolerance": DOUBLE,
            "max_sample_change": DOUBLE,
            "deadband": DOUBLE,
            "data_timeout": DOUBLE,
            "status_interval": DOUBLE,
            "gripper_topic": STRING,
            "gripper_service": STRING,
            "gripper_max_width": DOUBLE,
            "gripper_min_change": DOUBLE,
            "gripper_speed": DOUBLE,
            "gripper_call_timeout": DOUBLE,
            "gripper_state_topic": STRING,
            "gripper_state_joint": STRING,
            "gripper_state_timeout": DOUBLE,
            "gripper_enable_tolerance": DOUBLE,
            "gripper_grasp": Parameter.Type.BOOL,
            "gripper_grasp_threshold": DOUBLE,
            "gripper_grasp_release": DOUBLE,
            "gripper_grasp_force": DOUBLE,
            "active_joints": Parameter.Type.INTEGER_ARRAY,
            "active_range": DOUBLE,
        }

        params = {}
        for name, param_type in types.items():
            self.declare_parameter(name, param_type)
            try:
                params[name] = self.get_parameter(name).value
            except ParameterUninitializedException:
                raise ValueError(
                    f"Parameter '{name}' not set. Launch with "
                    "config/gello_panda.yaml (make gello / gello-fake)."
                ) from None

        self.gello_topic = params["gello_topic"]
        self.panda_state_topic = params["panda_state_topic"]
        self.panda_status_topic = params["panda_status_topic"]
        self.status_timeout = params["status_timeout"]
        self.target_topic = params["target_topic"]
        self.posref_topic = params["posref_topic"]
        self.panda_lower = list(params["panda_joint_lower"])
        self.panda_upper = list(params["panda_joint_upper"])
        self.enable_tolerance = params["enable_tolerance"]
        self.max_sample_change = params["max_sample_change"]
        self.deadband = params["deadband"]
        self.data_timeout = params["data_timeout"]
        self.status_interval = params["status_interval"]
        self.gripper_topic = params["gripper_topic"]
        self.gripper_service = params["gripper_service"]
        self.gripper_max_width = params["gripper_max_width"]
        self.gripper_min_change = params["gripper_min_change"]
        self.gripper_speed = params["gripper_speed"]
        self.gripper_call_timeout = params["gripper_call_timeout"]
        self.gripper_state_topic = params["gripper_state_topic"]
        self.gripper_state_joint = params["gripper_state_joint"]
        self.gripper_state_timeout = params["gripper_state_timeout"]
        self.gripper_enable_tolerance = params["gripper_enable_tolerance"]
        self.gripper_grasp = params["gripper_grasp"]
        self.gripper_grasp_threshold = params["gripper_grasp_threshold"]
        self.gripper_grasp_release = params["gripper_grasp_release"]
        self.gripper_grasp_force = params["gripper_grasp_force"]

        for name in ("panda_joint_lower", "panda_joint_upper"):
            if len(params[name]) != len(JOINT_NAMES):
                raise ValueError(f"{name} needs {len(JOINT_NAMES)} values")

        if any(low >= high
               for low, high in zip(self.panda_lower, self.panda_upper)):
            raise ValueError("panda_joint_lower must be below upper")

        # From here on, the limits the targets are clipped to
        self.panda_lower, self.panda_upper = safety.limits_with_margin(
            self.panda_lower, self.panda_upper, params["joint_limit_margin"])

        if self.enable_tolerance <= 0.0:
            raise ValueError("enable_tolerance must be positive")

        self.active = safety.active_mask(params["active_joints"],
                                         len(JOINT_NAMES))
        self.active_range = params["active_range"]
        if self.active_range < 0.0:
            raise ValueError("active_range can't be negative")

        for name in ("status_timeout", "gripper_max_width",
                     "gripper_min_change",
                     "gripper_speed", "gripper_call_timeout",
                     "gripper_state_timeout", "gripper_enable_tolerance",
                     "gripper_grasp_force"):
            if params[name] <= 0.0:
                raise ValueError(f"{name} must be positive")

        if not (0.0 < self.gripper_grasp_release
                < self.gripper_grasp_threshold <= 1.0):
            raise ValueError(
                "Need 0 < gripper_grasp_release < gripper_grasp_threshold <= 1"
            )

    def panda_callback(self, msg):
        """Store the Panda's measured and commanded pose (driver State).

        `position` (rad, J1..J7) is what the enable check compares the GELLO
        with. `cmdedposition`, the driver's last commanded pose, is what
        `disable` re-sends to stop the arm and what the joint mask anchors
        on; without seven finite commanded values the measured pose stands
        in. A State without seven finite positions is ignored. The time of
        the last message feeds the data timeout.
        """
        positions = safety.valid_joints(msg.position)
        if positions is None:
            return

        commanded = safety.valid_joints(msg.cmdedposition) or positions

        self.panda_position = positions
        self.panda_commanded = commanded
        self.panda_time = time.monotonic()

    def status_callback(self, msg):
        """Record the driver's Status: enabled and emergency stop, per joint.

        Only stores the verdict (`safety.robot_problem`) and its time;
        `check_safety` acts on it within 0.05 s. The status matters because
        after a reflex the real driver keeps publishing a frozen State, so
        the data timeout alone would never notice.
        """
        self.robot_problem = safety.robot_problem(
            list(msg.enabled), list(msg.emergencystop))
        self.robot_status_time = time.monotonic()

    def robot_check(self):
        """Whether the robot's status lets control run: (ok, problem)."""
        if not self.panda_status_topic:
            return True, None

        return safety.robot_ready(
            self.robot_problem, self.robot_status_time, time.monotonic(),
            self.status_timeout, self.panda_status_topic)

    def gello_callback(self, msg):
        """React to a GELLO reading: check for a jump, then command the Panda.

        A joint that moved more than `max_sample_change` (rad) since the
        last reading is a bad read or a lost turn, not a hand movement:
        always a warning, and control disabled if it was on.

        While enabled, each reading becomes one target: clipped to the
        Panda's limits minus the margin, masked (inactive joints hold the
        pose at enable, active ones stay within `active_range` of it), then
        the deadband (`safety.deadband`). The targets go to `target_topic`
        as a JointState (for logging) and to `posref_topic` for the driver,
        at the GELLO driver's rate. Nothing is published while disabled.
        """
        positions = safety.valid_joints(msg.position)
        if positions is None:
            return

        jumped = safety.joint_jumped(
            positions, self.gello_position, self.max_sample_change)

        self.gello_position = positions
        self.gello_time = time.monotonic()

        if jumped:
            self.say("warning", "Unexpected GELLO joint jump.")
            if self.enabled:
                self.disable()
                self.say("error",
                         "GELLO disabled. Match the Panda's pose to enable again.")
            return

        if not self.enabled:
            return

        targets = safety.deadband(
            safety.mask_targets(
                safety.clip_to_limits(
                    positions, self.panda_lower, self.panda_upper),
                self.hold, self.active, self.active_range),
            self.last_targets, self.deadband)
        self.last_targets = targets

        output = JointState()
        output.header.stamp = self.get_clock().now().to_msg()
        output.name = JOINT_NAMES
        output.position = targets

        self.target_pub.publish(output)
        self.publish_posref(targets)

    def gripper_callback(self, msg):
        """Store the trigger (0 open .. 1 closed) in GripperControl, timed."""
        if not math.isfinite(msg.data):
            return

        self.gripper.set_trigger(msg.data, time.monotonic())

    def gripper_state_callback(self, msg):
        """Read the gripper's width from the driver's JointState.

        The driver reports one finger as `gripper_state_joint` (half the
        width) next to the arm's joints, and the simulator can add a
        platform's joints to the same topic, so the joint is looked up by
        name and its position doubled. The width only serves the enable
        check: the trigger must match it.
        """
        if self.gripper_state_joint not in msg.name:
            return

        index = msg.name.index(self.gripper_state_joint)
        if index >= len(msg.position) or not math.isfinite(msg.position[index]):
            return

        self.gripper.set_width(2.0 * msg.position[index], time.monotonic())

    def gripper_check(self):
        """Whether the trigger lets control start: (ok, problem, hint)."""
        if not self.gripper_service:
            return True, None, None
        return self.gripper.enable_check(time.monotonic())

    def update_gripper(self):
        """Drive the gripper one service call at a time, from the 20 Hz timer.

        The call in flight comes first: a finished future goes to
        `gripper_done`; one older than `gripper_call_timeout` (s) is given
        up, so a driver that never answers doesn't block the trigger for
        good. Then, only while enabled and with a trigger reading fresher
        than `data_timeout`, GripperControl decides the next command and it
        is sent. An unavailable service is warned about once, until it
        comes back. No-op when `gripper_service` is "" (gripper:=off).
        """
        if not self.gripper_service:
            return

        now = time.monotonic()

        if self.gripper_future is not None:
            if self.gripper_future.done():
                self.gripper_done(self.gripper_future)
            elif now - self.gripper_call_time > self.gripper_call_timeout:
                self.say("warning", "Gripper command timed out.")
                self.gripper_future = None
            else:
                return

        if not self.enabled or not self.gripper.trigger_fresh(
                now, self.data_timeout):
            return

        if not self.gripper_client.service_is_ready():
            if not self.gripper_warned:
                self.say("warning",
                         f"Gripper service {self.gripper_service} unavailable.")
                self.gripper_warned = True
            return

        self.gripper_warned = False

        command = self.gripper.next_command()
        if command is not None:
            self.send_gripper(command)

    def send_gripper(self, command):
        """Call the Pandagripper service asynchronously with `command`.

        Width in m, `gripper_speed` (the parameter) in m/s, force in N; the
        epsilons come from the command (only 'grasp' sets them). The future
        is kept so `update_gripper` sends nothing else until it answers.
        """
        request = Pandagripper.Request()
        request.cmd = command.cmd
        request.width = float(command.width)
        request.speed = float(self.gripper_speed)
        request.force = float(command.force)
        request.epsilon_inner = float(command.epsilon_inner)
        request.epsilon_outer = float(command.epsilon_outer)

        self.gripper_future = self.gripper_client.call_async(request)
        self.gripper_cmd_sent = command.cmd
        self.gripper_call_time = time.monotonic()

    def gripper_done(self, future):
        """Finish a gripper call: free the slot and warn if it failed.

        A failure is not retried: on the real Panda 'move' fails when the
        fingers hit an object, and retrying would repeat it. The next trigger
        change sends a new command.
        """
        self.gripper_future = None

        response = future.result()
        if response is None or response.result != "Success":
            result = "no response" if response is None else response.result
            self.say("warning",
                     f"Gripper {self.gripper_cmd_sent} failed: {result}")

    def pose_differences(self):
        """Per joint, (number, GELLO's target minus the Panda), active only."""
        differences = safety.pose_differences(
            self.gello_position, self.panda_position,
            self.panda_lower, self.panda_upper)
        return [
            (index, difference)
            for index, (difference, follows)
            in enumerate(zip(differences, self.active), start=1)
            if follows
        ]

    def publish_posref(self, position):
        """Send one target pose (rad, J1..J7) to the Panda driver.

        The driver doesn't clip what it receives, so callers only pass
        targets already inside the limits (`gello_callback`) or the driver's
        own commanded pose (`disable`).
        """
        command = PosRef()
        command.position = [float(value) for value in position]
        self.posref_pub.publish(command)

    def other_commander(self):
        """Whether another node publishes on `posref_topic`.

        `count_publishers` includes this node's own publisher, hence > 1.
        Two sources on posref would fight over the robot's goal (RBC, in the
        simulator's normal launch, is one), so enabling is refused and
        control disabled while one exists.
        """
        return self.count_publishers(self.posref_topic) > 1

    def disable(self):
        """Stop commanding the Panda and leave it where it is.

        Clears `enabled` and the deadband state, then re-sends the driver's
        last commanded pose as the target: otherwise the driver keeps moving
        towards the last posref it got, and its trajectory generator (ruckig)
        brakes smoothly to the new one. Nothing is sent before the first
        State. The driver itself stays enabled.
        """
        self.enabled = False
        self.last_targets = None

        if self.panda_commanded is not None:
            self.publish_posref(self.panda_commanded)

    def stale_sources(self):
        """Which inputs are missing or older than data_timeout, and why."""
        return safety.stale_sources(
            [("GELLO", self.gello_topic, self.gello_time),
             ("Panda state", self.panda_state_topic, self.panda_time)],
            time.monotonic(), self.data_timeout)

    def data_fresh(self):
        """Whether GELLO and Panda data are younger than `data_timeout`."""
        return not self.stale_sources()

    def enable_callback(self, request, response):
        """Serve /gello/enable (std_srvs/SetBool): start or stop control.

        `data: false` always succeeds: it disables (the arm brakes) or
        reports that control already was off. `data: true` is refused, with
        the reason in `message`, unless, in this order: GELLO and Panda
        state are fresh (`data_timeout`), the driver reports itself enabled
        and not in emergency stop, nobody else publishes posref, every
        active joint is within `enable_tolerance` (rad) of the Panda, and
        the trigger matches the gripper's width (`gripper_enable_tolerance`,
        m). A second enable while enabled succeeds without touching `hold`:
        the joint mask's anchor must not move to wherever the arm is now.

        On success `hold` is the driver's commanded pose at this moment
        (inactive joints keep it, active ones stay within `active_range` of
        it), and the deadband and the gripper start over.
        """
        if not request.data:
            response.success = True
            if self.enabled:
                self.disable()
                response.message = "GELLO control disabled."
            else:
                response.message = "GELLO control already disabled."
            return response

        if self.enabled:
            # Keep the pose at enable (the joint mask's anchor): a second
            # enable must not move the allowed range to wherever the arm is
            response.success = True
            response.message = "GELLO control already enabled."
            return response

        stale = self.stale_sources()
        if stale:
            response.success = False
            response.message = f"Data unavailable: {'; '.join(stale)}."
            return response

        robot_ok, robot_problem = self.robot_check()
        if not robot_ok:
            response.success = False
            response.message = (
                f"Panda not ready: {robot_problem}. Enable the robot first."
            )
            return response

        if self.other_commander():
            response.success = False
            response.message = (
                f"Another node publishes {self.posref_topic}. "
                "Start the simulator with 'make sim-teleop' (no RBC)."
            )
            return response

        far = [
            f"J{index} {math.degrees(difference):+.1f} deg"
            for index, difference in self.pose_differences()
            if abs(difference) > self.enable_tolerance
        ]
        if far:
            response.success = False
            response.message = (
                f"GELLO doesn't match the Panda: {', '.join(far)} "
                f"(tolerance {math.degrees(self.enable_tolerance):.1f} deg)."
            )
            return response

        gripper_ok, gripper_problem, _ = self.gripper_check()
        if not gripper_ok:
            response.success = False
            response.message = gripper_problem
            return response

        # Set before `enabled`: the GELLO callback reads it as soon as enabled
        self.hold = list(self.panda_commanded)
        self.last_targets = None
        self.enabled = True
        self.gripper.reset()

        response.success = True
        response.message = "GELLO control enabled."
        return response

    def check_safety(self):
        """Timer, every 0.05 s: disable control when it is no longer safe.

        While enabled, disables (and says why) if GELLO or Panda state data
        is older than `data_timeout`, if the driver reports disabled or
        emergency stop or its status is older than `status_timeout`, or if
        another node publishes posref. Disabling only stops the targets: the
        driver holds its last commanded pose and stays enabled. Also
        publishes `/gello/enabled` at this rate (the real-robot tools refuse
        to command the arm while it is true) and runs `update_gripper`.
        """
        stale = self.stale_sources() if self.enabled else []
        if stale:
            self.disable()

            self.say("warning",
                     f"Communication timeout: {'; '.join(stale)}. GELLO disabled.")

        robot_ok, robot_problem = self.robot_check()
        if self.enabled and not robot_ok:
            self.disable()

            self.say("error",
                     f"Panda not ready: {robot_problem}. GELLO disabled. "
                     "Re-enable the robot, match its pose, then enable again.")

        if self.enabled and self.other_commander():
            self.disable()

            self.say("error",
                     f"Another node publishes {self.posref_topic}. GELLO disabled.")

        status = Bool()
        status.data = self.enabled
        self.enabled_pub.publish(status)

        self.update_gripper()

    def log_status(self):
        """Timer, every `status_interval` s: refresh the status block.

        In order of precedence: waiting for data, Panda not ready, ENABLED
        (with the joints at a limit or at the mask's range as items), or
        the per-joint move hints (`MOVE_HINTS`, active joints only, plus the
        trigger's) and READY once nothing is left to move. Without a
        terminal the block is one log line, written only when it changes.
        """
        stale = self.stale_sources()
        if stale:
            # Without the age, so the text doesn't change at every refresh
            names = [source.rsplit(": ", 1)[0] for source in stale]
            self.status.show(f"Waiting for data: {'; '.join(names)}.",
                             color="yellow")
            return

        # Until the robot is enabled its pose may be meaningless (the real
        # driver reports zeros before the first enable)
        robot_ok, robot_problem = self.robot_check()
        if not robot_ok:
            self.status.show(
                f"Panda not ready: {robot_problem}. Enable the robot first.",
                color="yellow")
            return

        if self.enabled:
            self.status.show(self.enabled_header, self.enabled_warnings(),
                             color="green", item_color="yellow")
            return

        moves = []
        for index, difference in self.pose_differences():
            if abs(difference) > self.enable_tolerance:
                # A positive difference: the GELLO's angle must shrink
                hint = MOVE_HINTS[index - 1][1 if difference > 0 else 0]
                moves.append(
                    f"J{index} {abs(math.degrees(difference)):5.1f} deg  {hint}")

        _, _, gripper_hint = self.gripper_check()
        if gripper_hint:
            moves.append(gripper_hint)

        if moves:
            self.status.show("Control DISABLED. Move the GELLO:", moves)
        else:
            self.status.show("GELLO matches the Panda: READY to enable",
                             color="green")

    def enabled_warnings(self):
        """Joints at the Panda's limit or at the joint mask's range."""
        warnings = []
        at_limit = [
            f"J{index}"
            for index, (position, low, high) in enumerate(zip(
                self.gello_position, self.panda_lower, self.panda_upper
            ), start=1)
            if not low <= position <= high
        ]
        if at_limit:
            warnings.append(
                f"At the joint limit (Panda's minus the margin): "
                f"{', '.join(at_limit)}")
        if self.active_range > 0.0:
            at_range = [
                f"J{index}"
                for index, (position, held, follows) in enumerate(zip(
                    self.gello_position, self.hold, self.active), start=1)
                if follows and abs(position - held) > self.active_range
            ]
            if at_range:
                warnings.append(
                    f"At the allowed range "
                    f"(+-{math.degrees(self.active_range):.0f} deg "
                    f"from the pose at enable): {', '.join(at_range)}")
        return warnings


def main():
    rclpy.init()
    node = GelloCalibrator()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.status.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
