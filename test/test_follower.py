import math

import pytest

from fpv_course.follower import PathFollower, normalize_angle, yaw_from_quaternion


def make_follower():
    return PathFollower(max_speed=0.5, max_yaw_rate=0.6, yaw_tolerance=0.25, point_radius=0.3)


def test_yaw_from_quaternion():
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == pytest.approx(0.0)
    half = math.pi / 4
    yaw = yaw_from_quaternion(0.0, 0.0, math.sin(half), math.cos(half))
    assert yaw == pytest.approx(math.pi / 2)


def test_normalize_angle():
    assert normalize_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert normalize_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
    assert normalize_angle(0.5) == pytest.approx(0.5)


def test_no_path_gives_zero():
    follower = make_follower()
    assert follower.compute(0.0, 0.0, 0.0) == (0.0, 0.0)


def test_turn_in_place_when_facing_away():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (-3.0, 0.0)])
    speed, yaw_rate = follower.compute(0.0, 0.0, 0.0)
    assert speed == 0.0
    assert abs(yaw_rate) == pytest.approx(0.6)


def test_full_speed_on_intermediate_point():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)])
    speed, yaw_rate = follower.compute(0.0, 0.0, 0.0)
    assert speed == pytest.approx(0.5)
    assert yaw_rate == pytest.approx(0.0)


def test_slow_down_near_last_point():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (1.0, 0.0)])
    speed, _ = follower.compute(0.8, 0.0, 0.0)
    assert speed == pytest.approx(0.2)


def test_switch_to_next_point():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0)])
    follower.compute(2.8, 0.0, 0.0)
    assert follower.remaining_points() == [(3.0, 3.0)]


def test_last_point_is_not_skipped():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (1.0, 0.0)])
    follower.compute(0.9, 0.0, 0.0)
    assert follower.remaining_points() == [(1.0, 0.0)]


def test_clear():
    follower = make_follower()
    follower.set_path([(0.0, 0.0), (1.0, 0.0)])
    follower.clear()
    assert not follower.has_path()
