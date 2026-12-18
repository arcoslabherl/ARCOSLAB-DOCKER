"""Safety checks of the GELLO calibrator. Pure functions, no ROS.

Angles are in rad, J1..J7; times are seconds from a monotonic clock.
"""

import math


def valid_joints(values, count=7):
    """The values as a list if there are `count` finite ones, else None."""
    values = list(values)
    if len(values) != count or not all(math.isfinite(x) for x in values):
        return None
    return values


def limits_with_margin(lower, upper, margin):
    """The joint limits moved inward by margin (rad), as (lower, upper).

    The Panda stops with a reflex when a command reaches its joint limits, so
    the targets keep this far away from them.
    """
    if margin < 0.0:
        raise ValueError("joint_limit_margin can't be negative")
    inner_lower = [low + margin for low in lower]
    inner_upper = [high - margin for high in upper]
    narrow = [
        f"J{index}"
        for index, (low, high) in enumerate(zip(inner_lower, inner_upper), 1)
        if low >= high
    ]
    if narrow:
        raise ValueError(
            f"joint_limit_margin leaves no range on {', '.join(narrow)}")
    return inner_lower, inner_upper


def clip_to_limits(positions, lower, upper):
    """Each position clamped to its [lower, upper], per joint."""
    return [
        max(low, min(high, position))
        for position, low, high in zip(positions, lower, upper)
    ]


def pose_differences(gello, panda, lower, upper):
    """What the Panda would be commanded minus where it is, per joint."""
    return [
        target - actual
        for target, actual in zip(clip_to_limits(gello, lower, upper), panda)
    ]


def active_mask(joints, count=7):
    """Which joints follow the GELLO, from their numbers (1..count).

    For the first real-robot tests, one joint (or a few) at a time.
    """
    joints = list(joints)
    if not joints:
        raise ValueError("active_joints needs at least one joint")
    bad = [joint for joint in joints if not 1 <= joint <= count]
    if bad:
        raise ValueError(f"active_joints must be 1 to {count}, not {bad}")
    if len(set(joints)) != len(joints):
        raise ValueError(f"active_joints repeats a joint: {joints}")
    return [index + 1 in joints for index in range(count)]


def mask_targets(targets, hold, active, max_range):
    """The targets with only the active joints following the GELLO.

    targets: the GELLO's angles, already clipped to the joint limits.
    hold: the robot's commanded pose when control was enabled. Inactive
    joints stay there. Active ones stay within max_range (rad) of it; 0 means
    no range limit.
    """
    masked = []
    for target, held, follows in zip(targets, hold, active):
        if not follows:
            masked.append(held)
        elif max_range > 0.0:
            masked.append(max(held - max_range, min(held + max_range, target)))
        else:
            masked.append(target)
    return masked


def deadband(targets, last_sent, band):
    """The targets with the GELLO's reading noise taken out, per joint.

    last_sent: what was sent last (None: nothing yet, send the targets).
    Backlash model: a joint's value only moves when the target gets more
    than band (rad) away from it, and then it follows the target band
    behind, continuously. Noise within the band is ignored (the servos'
    reading flickers by +-1 tick, 0.088 deg, and the Panda followed it:
    J2 on 2026-11-30, the whole arm trembling). A move passes through
    smoothly, at most band behind. Sending the target itself whenever it
    left the band instead made the arm move in band-sized steps (felt and
    heard on J2). band 0 sends everything.
    """
    if last_sent is None or band <= 0.0:
        return list(targets)
    sent = []
    for target, last in zip(targets, last_sent):
        if target > last + band:
            sent.append(target - band)
        elif target < last - band:
            sent.append(target + band)
        else:
            sent.append(last)
    return sent


def joint_jumped(current, previous, max_change):
    """Whether any joint moved more than max_change since the last sample."""
    if previous is None:
        return False
    return any(
        abs(now - before) > max_change
        for now, before in zip(current, previous)
    )


def stale_sources(sources, now, timeout):
    """Which inputs are missing or too old, as messages.

    sources: (name, topic, time of the last message or None).
    """
    stale = []
    for name, topic, stamp in sources:
        if stamp is None:
            stale.append(f"{name} ({topic}): no data yet")
        elif now - stamp >= timeout:
            stale.append(f"{name} ({topic}): {now - stamp:.2f} s old")
    return stale


def robot_problem(enabled, emergency_stop):
    """What keeps the robot from following, from its Status message, or None.

    enabled and emergency_stop: one flag per joint (the real driver's
    Status). After a reflex the real driver keeps publishing the frozen
    state, so only the status shows it.
    """
    if not enabled:
        return "robot status is empty"
    if any(emergency_stop):
        return "robot in emergency stop (reflex or error)"
    if not all(enabled):
        return "robot driver not enabled"
    return None


def robot_ready(problem, stamp, now, timeout, topic):
    """Whether the last robot status lets control run: (ok, problem)."""
    if stamp is None:
        return False, f"no robot status on {topic} yet"
    if now - stamp >= timeout:
        return False, f"robot status ({topic}) {now - stamp:.2f} s old"
    return problem is None, problem
