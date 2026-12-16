import math

import pytest

from fpv_course.grid_map import GridMap
from fpv_course.path_tools import (count_moves, count_turns, line_is_free, path_length,
                                   remove_collinear, smooth_path)
from fpv_course.planner import make_planner


def map_from_rows(rows):
    values = {'.': 0, '#': 100, '?': -1}
    data = []
    for line in rows:
        for symbol in line:
            data.append(values[symbol])
    return GridMap(len(rows[0]), len(rows), 1.0, 0.0, 0.0, data)


STAIRS = [(0, 0), (1, 0), (1, 1), (2, 1), (2, 2), (3, 2), (3, 3)]


def test_remove_collinear_straight():
    cells = [(0, 0), (1, 0), (2, 0), (3, 0)]
    assert remove_collinear(cells) == [(0, 0), (3, 0)]


def test_remove_collinear_corner():
    cells = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]
    assert remove_collinear(cells) == [(0, 0), (2, 0), (2, 2)]


def test_short_path_unchanged():
    assert remove_collinear([(0, 0), (1, 1)]) == [(0, 0), (1, 1)]


def test_line_free_on_empty_map():
    grid = map_from_rows(['....', '....', '....', '....'])
    assert line_is_free(grid, (0, 0), (3, 3))


def test_line_blocked_by_wall():
    grid = map_from_rows(['...', '.#.', '...'])
    assert not line_is_free(grid, (0, 1), (2, 1))


def test_line_blocked_by_unknown():
    grid = map_from_rows(['.?.'])
    assert not line_is_free(grid, (0, 0), (2, 0))


def test_smoothing_modes():
    grid = map_from_rows(['....', '....', '....', '....'])
    path_off = smooth_path(grid, STAIRS, 'off')
    path_one = smooth_path(grid, STAIRS, 'one_pass')
    path_stable = smooth_path(grid, STAIRS, 'until_stable')
    assert len(path_off) == 7
    assert len(path_one) == 4
    assert path_stable == [(0, 0), (3, 3)]


def test_smoothing_keeps_away_from_walls():
    grid = map_from_rows([
        '.....',
        '.###.',
        '.....',
    ])
    raw = make_planner('D', 5.0).plan(grid, (0, 0), (4, 2)).path
    path = smooth_path(grid, raw, 'until_stable')
    assert path[0] == (0, 0)
    assert path[-1] == (4, 2)
    for i in range(1, len(path)):
        assert line_is_free(grid, path[i - 1], path[i])


def test_unknown_smoothing_mode():
    grid = map_from_rows(['...'])
    with pytest.raises(ValueError):
        smooth_path(grid, [(0, 0), (1, 0), (2, 0)], 'fast')


def test_path_length():
    assert path_length([(0.0, 0.0), (3.0, 4.0)]) == pytest.approx(5.0)
    assert path_length([(0.0, 0.0)]) == 0.0


def test_count_moves():
    assert count_moves([(0, 0), (1, 0), (2, 1), (3, 2)]) == (1, 2)


def test_count_turns():
    assert count_turns([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]) == 0
    assert count_turns([(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]) == 1
    assert count_turns([(0.0, 0.0), (1.0, 1.0), (2.0, 0.0), (3.0, 1.0)]) == 2


def test_diagonal_length():
    assert path_length([(0.0, 0.0), (1.0, 1.0)]) == pytest.approx(math.sqrt(2))
