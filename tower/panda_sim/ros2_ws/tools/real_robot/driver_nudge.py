#!/usr/bin/env python3
"""Moves one joint a few degrees from where it is, and back, through the Panda
driver (posref), the way the GELLO commands the arm. The step after 'nudge'
(libfranka alone, nudge.cpp).

  driver_nudge.py <joint 1-7> <degrees> [--ns /asimilar/panda_arm] [--yes]

Needs the driver running and enabled ('make real-driver', 'make
robot-enable'), and the GELLO disabled: the calibrator publishes posref too,
and two sources would fight over the goal. The driver's ruckig (0.8 rad/s,
1.0 rad/s^2, 50 rad/s^3) shapes the motion; this tool only publishes the goal
pose at RATE Hz, as the calibrator does. At most MAX_DEGREES degrees, and only
inside the joint limits minus MARGIN rad.

Under --ns: posref (published), state and status (subscribed); /gello/enabled
(subscribed). It refuses, printing 'NOT DONE: ...' with nothing moved, when
the angle is out of range, the GELLO is enabled, the driver is missing,
disabled or reports a reflex, the arm moves, or the goal is past a limit.
During the move it stops publishing as soon as the GELLO enables or the
driver reports a reflex or is disabled.

Every driver state message (300 Hz) goes to a CSV, also when it stops early
($NUDGE_LOG_DIR, default /ros2_ws/tools/data). At the end it prints a
verdict: "clean", or "OSCILLATION" when the commanded position changed
direction OSCILLATION_TURNS or more times in one way (stop and look at the
CSV). One turn at the end of a way is an overshoot of the goal, reported in
degrees: the driver's ruckig does it when a packet is lost while it brakes
(~0.1 deg in the fake libfranka). Works the same on the real robot and on the
fake libfranka.
"""

import argparse
import math
import os
import sys
import time

import rclpy
from impedance_control_msgs.msg import PosRef, State, Status
from rclpy.node import Node
from std_msgs.msg import Bool

MAX_DEGREES = 10.0
MARGIN = 0.1          # rad, as the calibrator's joint_limit_margin
STILL = 0.002         # rad, largest change for the arm to count as still
REACHED = 0.015       # rad (0.86 deg), measured position close enough to the goal:
                      # J6 (camera) stops 0.3-0.4 deg short, J2/J4 (arm load) 0.5-0.55
                      # (2026-11-23, 11-30). The gap is printed anyway.
MOVE_TIMEOUT = 10.0   # s, each way
HOLD = 1.0            # s, at the target
RATE = 20.0           # Hz, posref
GELLO_WATCH = 1.0     # s, listening for /gello/enabled after the driver shows up
SETTLE = 1.0          # s, logged after the move
TURN_SIZE = 0.001     # rad (0.06 deg): the command must go back this much to
                      # count as a turn. The 2026-11-17 oscillation swung +-0.01 rad.
OSCILLATION_TURNS = 2 # turns in one way that mean an oscillation (1 = overshoot)
OVERSHOOT_WARN = 0.5  # deg past the goal worth a warning

# Franka Panda joint position limits (rad), as in the URDF and the calibrator
LOW = [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
HIGH = [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]


class DriverNudge(Node):
    """Commands one joint through posref and records the driver's state.

    Subscribes to <ns>/state, <ns>/status and /gello/enabled from the start.
    Spun by hand (spin_for: rclpy.spin_once loops), so callbacks only run
    while the tool waits; nothing runs in the background.
    """

    def __init__(self, ns):
        super().__init__("driver_nudge")
        self.ns = ns
        # Created only after the checks: the calibrator disables the GELLO as
        # soon as it sees a second posref publisher, so an early publisher
        # would hide an enabled GELLO from the check in main()
        self.posref = None
        self.state = None
        self.status = None
        self.gello_enabled = False
        self.joint = 0
        self.phase = None     # logging while set: "still", "out", "back", "settle"
        self.goal = None
        self.log = []         # (t, phase, goal, q_d, q, effort) of the joint
        self.t0 = time.monotonic()
        self.create_subscription(State, f"{ns}/state", self.on_state, 10)
        self.create_subscription(Status, f"{ns}/status", self.on_status, 10)
        self.create_subscription(Bool, "/gello/enabled", self.on_gello, 10)

    def on_state(self, msg):
        """Keeps the last state; while a phase is set, logs the joint's row.

        Row: (t since start, phase, goal, q_d, q, effort), in s and rad;
        effort is the driver's effort field (libfranka's
        tau_ext_hat_filtered, Nm).
        """
        self.state = msg
        if self.phase is not None and len(msg.position) > self.joint:
            j = self.joint
            effort = msg.effort[j] if len(msg.effort) > j else float("nan")
            self.log.append((time.monotonic() - self.t0, self.phase,
                             self.goal[j] if self.goal else float("nan"),
                             msg.cmdedposition[j], msg.position[j], effort))

    def on_status(self, msg):
        self.status = msg

    def on_gello(self, msg):
        """Latches: once the GELLO was seen enabled, the tool won't command."""
        self.gello_enabled = self.gello_enabled or msg.data

    def spin_for(self, seconds):
        """Runs the callbacks for seconds (the tool's only form of spinning)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def measured(self):
        return list(self.state.position)[:7]

    def commanded(self):
        return list(self.state.cmdedposition)[:7]

    def problem(self):
        """Why the nudge must stop now, or None.

        Checked between posref messages: the GELLO took over, the driver
        reports an emergency stop (a reflex), or it was disabled (it then
        ignores posref, so publishing on would be pointless).
        """
        if self.gello_enabled:
            return "the GELLO was enabled."
        if self.status is not None:
            if any(list(self.status.emergencystop)[:7]):
                return "the driver reports an emergency stop (reflex)."
            if not all(list(self.status.enabled)[:7]):
                return "the driver was disabled."
        return None

    def go(self, goal, j, seconds):
        """Publishes goal at RATE Hz until joint j has been at it for HOLD s.

        'At it' is within REACHED rad of the goal, measured. Returns the
        largest move of the other joints (rad) from where they were when
        the way started, or a string with the problem (a stop condition
        from problem(), or the goal not reached in seconds).
        """
        start = self.measured()
        self.goal = list(goal)
        others = 0.0
        reached_at = None
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = PosRef()
            msg.position = [float(x) for x in goal]
            self.posref.publish(msg)
            self.spin_for(1.0 / RATE)
            problem = self.problem()
            if problem is not None:
                return problem
            q = self.measured()
            others = max([others] + [abs(q[i] - start[i]) for i in range(7) if i != j])
            if abs(q[j] - goal[j]) < REACHED:
                reached_at = reached_at or time.monotonic()
                if time.monotonic() - reached_at > HOLD:
                    return others
            else:
                reached_at = None
        return f"J{j + 1} didn't reach {math.degrees(goal[j]):.1f} deg in {seconds:.0f} s."


def write_log(node, joint, degrees):
    """Writes the logged rows to a CSV and prints its path.

    Columns t,phase,goal,q_d,q,effort (s, rad, Nm). A write error is printed,
    not raised: the verdict must still follow.
    """
    directory = os.environ.get("NUDGE_LOG_DIR", "/ros2_ws/tools/data")
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = f"{directory}/nudge_driver_J{joint}_{int(degrees)}deg_{stamp}.csv"
    try:
        os.makedirs(directory, exist_ok=True)
        with open(path, "w") as f:
            f.write("t,phase,goal,q_d,q,effort\n")
            for t, phase, goal, q_d, q, effort in node.log:
                f.write(f"{t:.4f},{phase},{goal:.9f},{q_d:.9f},{q:.9f},{effort:.4f}\n")
        print(f"Log ({len(node.log)} driver states of J{joint}): {path}")
    except OSError as error:
        print(f"(could not write the log to {path}: {error})")


def turns(values, size=TURN_SIZE):
    """Times the values changed direction by more than size.

    Hysteresis: a turn counts once they go back size from the last extreme.
    TURN_SIZE is a tenth of the 2026-11-17 oscillation's swing (+-0.01 rad).
    """
    if not values:
        return 0
    count, direction, extreme = 0, 0, values[0]
    for value in values[1:]:
        if direction == 0:
            if abs(value - extreme) > size:
                direction = 1 if value > extreme else -1
                extreme = value
        elif (value - extreme) * direction > 0:
            extreme = value
        elif abs(value - extreme) > size:
            count += 1
            direction = -direction
            extreme = value
    return count


def phase_values(log, phase):
    return [q_d for _, p, _, q_d, _, _ in log if p == phase]


def overshoot(log, phase):
    """Largest distance the command went past the phase's goal (rad).

    The move's direction comes from the first row (goal vs q_d), so a
    positive value is always 'beyond the goal'.
    """
    rows = [(goal, q_d) for _, p, goal, q_d, _, _ in log if p == phase]
    if len(rows) < 2:
        return 0.0
    sign = 1 if rows[0][0] > rows[0][1] else -1   # direction of the move
    return max([0.0] + [(q_d - goal) * sign for goal, q_d in rows])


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


def report(node, joint, degrees):
    """Writes the CSV, prints the summary and the verdict (run also on failure).

    Lag is the largest |q_d - q| of the joint over the whole run. OSCILLATION
    when either way had OSCILLATION_TURNS or more turns; a warning when the
    command went more than OVERSHOOT_WARN deg past a goal.
    """
    write_log(node, joint, degrees)
    lag = max((abs(q_d - q) for _, _, _, q_d, q, _ in node.log), default=0.0)
    past = math.degrees(max(overshoot(node.log, "out"), overshoot(node.log, "back")))
    out, back = turns(phase_values(node.log, "out")), turns(phase_values(node.log, "back"))
    print("Summary:")
    print(f"  direction changes of the command     out {out}, back {back}")
    print(f"  past the goal                        {past:.3f} deg")
    print(f"  measured vs commanded, largest gap   {math.degrees(lag):.2f} deg")
    if max(out, back) >= OSCILLATION_TURNS:
        say("Verdict: OSCILLATION. Stop (white button if it still moves) and "
            "look at the CSV before any other motion.", RED + BOLD)
    elif past > OVERSHOOT_WARN:
        say(f"Verdict: no oscillation, but the command went {past:.2f} deg past "
            "the goal. Look at the CSV before the next motion.", YELLOW + BOLD)
    else:
        say("Verdict: clean.", GREEN + BOLD)


def refuse(message):
    """Prints 'NOT DONE: <message>' in red and returns the exit code 1."""
    say(f"NOT DONE: {message}", RED + BOLD)
    return 1


def main():
    """Checks, confirms, moves out and back, reports. Returns the exit code.

    Order: wait up to 3 s for the driver's state and status, then GELLO_WATCH
    s more for /gello/enabled; refuse on any problem; watch the arm 0.5 s
    (still within STILL rad); plan the goal from the commanded pose; ask for
    'yes'; create the posref publisher (0.5 s for discovery); out, back,
    SETTLE s of logging. The report and the shutdown run in the finally, so
    the CSV is written also when a way fails.
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("joint", type=int, choices=range(1, 8), metavar="joint")
    parser.add_argument("degrees", type=float)
    parser.add_argument("--ns", default="/asimilar/panda_arm")
    parser.add_argument("--yes", action="store_true", help="don't ask (for tests)")
    args = parser.parse_args()
    if args.degrees == 0.0 or abs(args.degrees) > MAX_DEGREES:
        return refuse(f"the angle must be between -{MAX_DEGREES:.0f} and "
                      f"{MAX_DEGREES:.0f} degrees, not 0.")
    j = args.joint - 1

    rclpy.init()
    node = DriverNudge(args.ns)
    try:
        # Discovery: wait for the driver, then listen a while longer for the
        # calibrator's /gello/enabled (20 Hz), which may arrive later
        end = time.monotonic() + 3.0
        while (node.state is None or node.status is None) and time.monotonic() < end:
            node.spin_for(0.1)
        node.spin_for(GELLO_WATCH)
        if node.gello_enabled:
            return refuse("the GELLO controls the arm. Run 'make gello-disable' first.")
        if node.state is None or node.status is None:
            return refuse(f"no driver on {args.ns}. Start it with 'make real-driver'.")
        problem = node.problem()
        if problem is not None:
            return refuse(problem.replace("was disabled", "is disabled: "
                                          "run 'make robot-enable' first"))

        first = node.measured()
        node.spin_for(0.5)
        moved = max(abs(a - b) for a, b in zip(first, node.measured()))
        if moved > STILL:
            return refuse(f"the arm moves ({moved:.4f} rad in 0.5 s). Wait until it's still.")

        start = node.commanded()   # the robot's q_d: what the driver holds (the
                                   # measured pose can sit a little off, under load)
        goal = list(start)
        goal[j] += math.radians(args.degrees)
        if not LOW[j] + MARGIN <= goal[j] <= HIGH[j] - MARGIN:
            return refuse(f"J{args.joint} would end at {math.degrees(goal[j]):.1f} deg, "
                          f"past its limit minus {math.degrees(MARGIN):.1f} deg.")

        print("Pose now (deg): " + " ".join(f"{math.degrees(x):6.1f}" for x in start))
        print(f"J{args.joint}: {math.degrees(start[j]):.1f} -> "
              f"{math.degrees(goal[j]):.1f} deg and back, through the driver. "
              "E-stop in hand.")
        if not args.yes:
            try:
                if input("Type 'yes' to start: ").strip() != "yes":
                    return refuse("cancelled.")
            except EOFError:
                return refuse("cancelled.")

        node.joint = j
        node.phase = "still"
        node.posref = node.create_publisher(PosRef, f"{args.ns}/posref", 10)
        node.spin_for(0.5)   # discovery, before the first message
        for name, target in (("out", goal), ("back", start)):
            node.phase = name
            result = node.go(target, j, MOVE_TIMEOUT)
            if isinstance(result, str):
                if name == "out" and node.problem() is None:
                    node.go(start, j, MOVE_TIMEOUT)   # try to return
                return refuse(result)
            print(f"{name}: reached; other joints moved at most "
                  f"{math.degrees(result):.2f} deg.")
        node.phase = "settle"
        node.spin_for(SETTLE)
        back = max(abs(a - b) for a, b in zip(node.measured(), start))
        say(f"Done. Back at the start within {math.degrees(back):.2f} deg (largest joint).",
            GREEN + BOLD)
        return 0
    finally:
        if node.log:
            report(node, args.joint, args.degrees)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
