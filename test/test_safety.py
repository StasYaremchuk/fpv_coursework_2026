import math

from fpv_course.grid_map import GridMap
from fpv_course.safety import DataWatchdog, min_range_in_sector, path_is_blocked, Timer


def map_from_rows(rows):
    values = {'.': 0, '#': 100, '?': -1}
    data = []
    for line in rows:
        for symbol in line:
            data.append(values[symbol])
    return GridMap(len(rows[0]), len(rows), 1.0, 0.0, 0.0, data)


def scan_args(ranges):
    return ranges, 0.0, math.pi / 2, math.radians(30), 0.1, 10.0


def test_min_range_in_front_sector():
    assert min_range_in_sector(*scan_args([2.0, 0.5, 0.3, 0.4])) == 2.0


def test_invalid_ranges_ignored():
    assert min_range_in_sector(*scan_args([math.inf, 1.0, 1.0, 1.0])) is None
    assert min_range_in_sector(*scan_args([math.nan, 1.0, 1.0, 1.0])) is None
    assert min_range_in_sector(*scan_args([0.05, 1.0, 1.0, 1.0])) is None


def test_full_circle_sector():
    ranges = [2.0, 0.5, 0.3, 0.4]
    assert min_range_in_sector(ranges, 0.0, math.pi / 2, math.pi, 0.1, 10.0) == 0.3


def test_path_free():
    grid = map_from_rows(['.....', '.....'])
    assert not path_is_blocked(grid, (0.5, 0.5), [(4.5, 0.5)], 0.0)


def test_path_blocked():
    grid = map_from_rows(['..#..', '.....'])
    assert path_is_blocked(grid, (0.5, 0.5), [(4.5, 0.5)], 0.0)


def test_obstacle_near_drone_skipped():
    grid = map_from_rows(['#....', '.....'])
    assert not path_is_blocked(grid, (0.5, 0.5), [(4.5, 0.5)], 1.0)
    assert path_is_blocked(grid, (0.5, 0.5), [(4.5, 0.5)], 0.0)


def test_blocked_on_second_segment():
    grid = map_from_rows(['....', '....', '...#'])
    assert path_is_blocked(grid, (0.5, 0.5), [(3.5, 0.5), (3.5, 2.5)], 0.5)


def test_watchdog():
    watchdog = DataWatchdog(['odom', 'scan'], 3.0)
    assert watchdog.missing(0.0) == ['odom', 'scan']
    watchdog.update('odom', 1.0)
    watchdog.update('scan', 1.0)
    assert watchdog.missing(3.5) == []
    assert watchdog.missing(4.5) == ['odom', 'scan']


def test_timer():
    timer = Timer(10.0)
    assert not timer.expired(100.0)
    timer.start(5.0)
    assert not timer.expired(15.0)
    assert timer.expired(15.5)
    timer.stop()
    assert not timer.expired(100.0)
