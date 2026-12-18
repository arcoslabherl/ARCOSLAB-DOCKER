"""Tests of safety: the pure checks behind the calibrator.

Joint limits and margin, pose match, joint mask, deadband, jumps, data and
robot status timeouts.
"""

import math

import pytest

from config import CALIBRATOR, HOME
from gello_teleop import safety

LOWER = CALIBRATOR["panda_joint_lower"]
UPPER = CALIBRATOR["panda_joint_upper"]
MARGIN = CALIBRATOR["joint_limit_margin"]

# Where libfranka's communication_test leaves the real Panda (examples of
# libfranka 0.8.0): the first pose the GELLO may have to match at the lab.
COMM_TEST_POSE = [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2,
                  math.pi / 4]


def test_panda_limits_in_the_config_are_franka_s():
    assert LOWER == [-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973]
    assert UPPER == [2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973]


def test_limits_with_margin_moves_both_sides_inward():
    lower, upper = safety.limits_with_margin([-1.0, 0.0], [1.0, 2.0], 0.1)
    assert lower == pytest.approx([-0.9, 0.1])
    assert upper == pytest.approx([0.9, 1.9])


def test_zero_margin_keeps_the_limits():
    assert safety.limits_with_margin(LOWER, UPPER, 0.0) == (LOWER, UPPER)


def test_negative_margin_is_rejected():
    with pytest.raises(ValueError, match="negative"):
        safety.limits_with_margin(LOWER, UPPER, -0.1)


def test_margin_that_leaves_no_range_is_rejected():
    with pytest.raises(ValueError, match="J4"):
        # J4's range is 3.002 rad
        safety.limits_with_margin(LOWER, UPPER, 1.6)


def test_config_margin_keeps_away_from_franka_s_limits():
    assert 0.05 <= MARGIN <= 0.2


@pytest.mark.parametrize("pose", [HOME, COMM_TEST_POSE],
                         ids=["sim home", "communication_test"])
def test_known_poses_are_inside_the_margin(pose):
    lower, upper = safety.limits_with_margin(LOWER, UPPER, MARGIN)
    assert all(low <= q <= high for q, low, high in zip(pose, lower, upper))


def test_gello_past_a_limit_is_clipped_to_the_margin():
    lower, upper = safety.limits_with_margin(LOWER, UPPER, MARGIN)
    past = [high + 0.5 for high in UPPER]
    assert safety.clip_to_limits(past, lower, upper) == upper
    assert all(high - target == pytest.approx(MARGIN)
               for target, high in zip(upper, UPPER))


@pytest.mark.parametrize("values", [
    [0.0] * 6,
    [0.0] * 8,
    [0.0] * 6 + [math.nan],
    [0.0] * 6 + [math.inf],
])
def test_invalid_joints_are_rejected(values):
    assert safety.valid_joints(values) is None


def test_valid_joints_returns_a_list():
    assert safety.valid_joints((0.0,) * 7) == [0.0] * 7


def test_clip_to_limits():
    inside = [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0]
    assert safety.clip_to_limits(inside, LOWER, UPPER) == inside

    # J4 can't reach 0 and J6 can't go past 3.7525 on the Panda
    outside = [3.0, -2.0, 0.0, 0.0, 0.0, 4.0, 0.0]
    assert safety.clip_to_limits(outside, LOWER, UPPER) == [
        2.8973, -1.7628, 0.0, -0.0698, 0.0, 3.7525, 0.0]


def test_pose_differences():
    panda = [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.71]
    gello = [0.1, 0.0, 0.0, -1.57, 0.0, 1.57, 0.71]
    assert safety.pose_differences(gello, panda, LOWER, UPPER) == pytest.approx(
        [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])


def test_gello_past_a_limit_matches_a_panda_at_it():
    # Otherwise control could never be enabled with a joint at its limit
    panda = [0.0, 0.0, 0.0, -0.0698, 0.0, 1.57, 0.0]
    gello = [0.0, 0.0, 0.0, 0.3, 0.0, 1.57, 0.0]
    assert safety.pose_differences(gello, panda, LOWER, UPPER) == pytest.approx(
        [0.0] * 7)


def test_active_mask():
    assert safety.active_mask([7]) == [False] * 6 + [True]
    assert safety.active_mask([7, 1]) == [True] + [False] * 5 + [True]
    assert safety.active_mask(range(1, 8)) == [True] * 7


@pytest.mark.parametrize("joints, message", [
    ([], "at least one"), ([0], "1 to 7"), ([8], "1 to 7"), ([7, 7], "repeats")])
def test_active_mask_rejects(joints, message):
    with pytest.raises(ValueError, match=message):
        safety.active_mask(joints)


def test_all_joints_active_and_no_range_by_default():
    assert safety.active_mask(CALIBRATOR["active_joints"]) == [True] * 7
    assert CALIBRATOR["active_range"] == 0.0


def test_inactive_joints_hold_the_pose_at_enable():
    hold = [0.1 * i for i in range(7)]
    targets = [1.0] * 7
    masked = safety.mask_targets(targets, hold, safety.active_mask([7]), 0.0)
    assert masked == hold[:6] + [1.0]


def test_active_joints_stay_within_the_range():
    hold = [0.0] * 7
    active = safety.active_mask([6, 7])
    range_ = math.radians(10)
    masked = safety.mask_targets([0.5] * 5 + [0.5, -0.5], hold, active, range_)
    assert masked == pytest.approx([0.0] * 5 + [range_, -range_])
    inside = safety.mask_targets([0.0] * 5 + [0.1, -0.1], hold, active, range_)
    assert inside == pytest.approx([0.0] * 5 + [0.1, -0.1])


def test_no_mask_no_range_changes_nothing():
    targets = [0.3, -0.2, 0.1, -1.5, 0.0, 1.5, 0.7]
    assert safety.mask_targets(
        targets, HOME, safety.active_mask(range(1, 8)), 0.0) == targets


def test_held_joint_past_the_margin_stays_where_the_robot_is():
    # An inactive joint holds the robot's own pose, even outside the margin:
    # clipping it would move the robot
    hold = list(HOME)
    hold[3] = UPPER[3] - 0.01
    masked = safety.mask_targets(
        safety.clip_to_limits(HOME, *safety.limits_with_margin(LOWER, UPPER, MARGIN)),
        hold, safety.active_mask([7]), math.radians(10))
    assert masked[3] == hold[3]


def test_joint_jump():
    previous = [0.0] * 7
    assert not safety.joint_jumped([0.0] * 7, None, 0.5)
    assert not safety.joint_jumped([0.5] + [0.0] * 6, previous, 0.5)
    assert safety.joint_jumped([0.0] * 6 + [-0.51], previous, 0.5)


def test_stale_sources():
    sources = [("GELLO", "/gello", 9.9), ("Panda state", "/state", None)]
    assert safety.stale_sources(sources, now=10.0, timeout=0.3) == [
        "Panda state (/state): no data yet"]


def test_old_data_is_stale_from_the_timeout_on():
    # Exact binary values, so the boundary itself is tested
    assert safety.stale_sources([("GELLO", "/gello", 10.0)], 10.125, 0.25) == []
    assert safety.stale_sources([("GELLO", "/gello", 10.0)], 10.25, 0.25) == [
        "GELLO (/gello): 0.25 s old"]


# --- Robot status (enabled, emergency stop) --------------------------------

def test_robot_status_in_the_config():
    assert CALIBRATOR["panda_status_topic"].endswith("/panda_arm/status")
    assert CALIBRATOR["status_timeout"] > 0.0


@pytest.mark.parametrize("enabled, emergency, problem", [
    ([True] * 8, [False] * 8, None),
    ([], [], "robot status is empty"),
    ([True] * 7 + [False], [False] * 8, "robot driver not enabled"),
    ([False] * 8, [False] * 8, "robot driver not enabled"),
    # A reflex: the driver still reports itself enabled
    ([True] * 8, [False] * 3 + [True] + [False] * 4,
     "robot in emergency stop (reflex or error)"),
    ([False] * 8, [True] * 8, "robot in emergency stop (reflex or error)"),
])
def test_robot_problem(enabled, emergency, problem):
    assert safety.robot_problem(enabled, emergency) == problem


def test_robot_ready_needs_a_status():
    ok, problem = safety.robot_ready(None, None, 10.0, 1.0, "/status")
    assert not ok
    assert problem == "no robot status on /status yet"


def test_robot_ready_needs_a_recent_status():
    assert safety.robot_ready(None, 10.0, 10.5, 1.0, "/status") == (True, None)
    assert safety.robot_ready(None, 10.0, 11.0, 1.0, "/status") == (
        False, "robot status (/status) 1.00 s old")


def test_robot_ready_reports_the_problem():
    problem = "robot in emergency stop (reflex or error)"
    assert safety.robot_ready(problem, 10.0, 10.0, 1.0, "/status") == (False, problem)


# Deadband: the GELLO encoder's one-tick flicker (360/4096 deg) must not reach
# the robot, a real move must.
TICK = math.radians(360.0 / 4096.0)
BAND = CALIBRATOR["deadband"]


def test_deadband_covers_two_tick_swings_and_stays_small():
    # +-1 tick of reading noise means swings of 2 ticks; 0.3 deg is the
    # largest tracking error we accept from it
    assert 2 * TICK < BAND <= math.radians(0.3)


def test_deadband_ignores_plus_minus_one_tick_noise():
    last = [0.1] * 7
    assert safety.deadband([0.1 + 2 * TICK] * 7, last, BAND) == last
    assert safety.deadband([0.1 - 2 * TICK] * 7, last, BAND) == last


def test_deadband_sends_everything_before_the_first_command():
    targets = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    assert safety.deadband(targets, None, BAND) == targets


def test_deadband_ignores_a_one_tick_flicker():
    last = [0.1] * 7
    flicker = [0.1 + TICK] * 7
    assert safety.deadband(flicker, last, BAND) == last
    assert safety.deadband([0.1 - TICK] * 7, last, BAND) == last


def test_deadband_follows_a_real_move_per_joint_band_behind():
    last = [0.1] * 7
    moved = [0.1, 0.1 + 4 * TICK, 0.1 - 0.05, 0.1 + TICK, 0.1, 0.1, 0.1 + 0.5]
    sent = safety.deadband(moved, last, BAND)
    assert sent[1] == pytest.approx(moved[1] - BAND)
    assert sent[2] == pytest.approx(moved[2] + BAND)
    assert sent[6] == pytest.approx(moved[6] - BAND)
    assert sent[0] == last[0] and sent[3] == last[3]


def test_deadband_moves_continuously_not_in_band_sized_steps():
    # A slow move in 1-tick steps: once past the band, every step moves
    # the output by one tick, never by a whole band
    last = [0.0] * 7
    steps = []
    for step in range(1, 21):
        sent = safety.deadband([step * TICK] * 7, last, BAND)
        steps.append(sent[0] - last[0])
        last = sent
    assert max(steps) < 2 * TICK
    assert last[0] == pytest.approx(20 * TICK - BAND)


def test_deadband_settles_under_plus_minus_one_tick_noise():
    # After a move, +-1 tick of noise around the stop moves the output at
    # most once more (up to the noise's edge) and then never again
    last = [0.5 - BAND] * 7   # just arrived at 0.5 from below
    moves = 0
    for noise in [TICK, -TICK, TICK, 0.0, -TICK, TICK, TICK, -TICK] * 3:
        sent = safety.deadband([0.5 + noise] * 7, last, BAND)
        moves += sent[0] != last[0]
        last = sent
    assert moves <= 1


def test_deadband_zero_is_off():
    last = [0.1] * 7
    flicker = [0.1 + TICK] * 7
    assert safety.deadband(flicker, last, 0.0) == flicker


def test_deadband_tracks_a_slow_move_without_drift():
    # A move of 20 ticks in 1-tick steps: the output follows in >1-tick
    # steps and ends within one band of the input, never further
    last = None
    sent = [0.0] * 7
    for step in range(1, 21):
        targets = [step * TICK] * 7
        sent = safety.deadband(targets, last, BAND)
        last = sent
        assert all(abs(t - s) <= BAND + 1e-12 for t, s in zip(targets, sent))
