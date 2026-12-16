import math

import pytest

from fpv_course.frames import map_to_odom, odom_to_map, offset_from_poses


def test_identity():
    assert odom_to_map(1.0, 2.0, 0.0, 0.0, 0.0) == pytest.approx((1.0, 2.0))


def test_shift():
    assert odom_to_map(1.0, 2.0, 0.5, -0.5, 0.0) == pytest.approx((1.5, 1.5))


def test_rotation():
    assert odom_to_map(1.0, 0.0, 0.0, 0.0, math.pi / 2) == pytest.approx((0.0, 1.0))


def test_round_trip():
    mx, my = odom_to_map(-4.6, 0.1, 0.3, -0.2, 0.1)
    assert map_to_odom(mx, my, 0.3, -0.2, 0.1) == pytest.approx((-4.6, 0.1))


def test_offset_from_poses():
    tx, ty, yaw = offset_from_poses(-6.5, -0.6, 0.3, -8.2, -0.4, 0.1)
    assert odom_to_map(-8.2, -0.4, tx, ty, yaw) == pytest.approx((-6.5, -0.6))
    assert yaw == pytest.approx(0.2)
