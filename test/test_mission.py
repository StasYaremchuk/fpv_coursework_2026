import pytest

from fpv_course.mission import Mission, position_error

R11 = [4.6, -0.1, 7.0, 1.4, 8.2, 0.5, 6.4, -1.1, 4.6, -0.4]


def test_position_error():
    assert position_error((-4.30, 0.10), (-4.15, 0.21)) == pytest.approx(0.186, abs=0.001)


def test_waypoints_from_start():
    mission = Mission(R11, 0.2)
    mission.set_start(0.0, 0.0)
    assert mission.waypoints[0] == pytest.approx((-4.6, 0.1))
    assert mission.waypoints[4] == pytest.approx((-4.6, 0.4))
    assert len(mission.waypoints) == 5


def test_waypoints_with_shifted_start():
    mission = Mission(R11, 0.2)
    mission.set_start(1.0, -2.0)
    assert mission.waypoints[0] == pytest.approx((-3.6, -1.9))


def test_odd_deltas():
    with pytest.raises(ValueError):
        Mission([1.0, 2.0, 3.0], 0.2)


def test_too_few_waypoints():
    with pytest.raises(ValueError):
        Mission([1.0, 1.0, 2.0, 2.0, 3.0, 3.0], 0.2)


def test_not_started():
    mission = Mission(R11, 0.2)
    assert mission.current_target() is None
    assert not mission.is_finished()
    assert not mission.is_reached(0.0, 0.0)


def test_reached_on_tolerance_border():
    mission = Mission(R11, 0.2)
    mission.set_start(0.0, 0.0)
    assert mission.is_reached(-4.6, 0.3)
    assert not mission.is_reached(-4.6, 0.31)


def test_full_mission():
    mission = Mission(R11, 0.2)
    mission.set_start(0.0, 0.0)
    for x, y in list(mission.waypoints):
        assert mission.is_reached(x + 0.1, y)
        mission.advance(x + 0.1, y)
    assert mission.is_finished()
    assert mission.current_target() is None
    assert len(mission.results) == 5
    assert mission.results[0]['error'] == pytest.approx(0.1)
    mission.advance(0.0, 0.0)
    assert len(mission.results) == 5
