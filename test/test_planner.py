import math

import pytest

from fpv_course.grid_map import GridMap
from fpv_course.planner import make_planner


def map_from_rows(rows):
    values = {'.': 0, '#': 100, '?': -1}
    data = []
    for line in rows:
        for symbol in line:
            data.append(values[symbol])
    return GridMap(len(rows[0]), len(rows), 1.0, 0.0, 0.0, data)


def dijkstra():
    return make_planner('D', 5.0)


def test_straight_path():
    grid = map_from_rows(['.....'])
    result = dijkstra().plan(grid, (0, 0), (4, 0))
    assert result.path == [(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)]
    assert result.cost == pytest.approx(4.0)


def test_diagonal_path():
    grid = map_from_rows(['....', '....', '....', '....'])
    result = dijkstra().plan(grid, (0, 0), (3, 3))
    assert len(result.path) == 4
    assert result.cost == pytest.approx(3 * math.sqrt(2))


def test_path_goes_around_wall():
    grid = map_from_rows([
        '.....',
        '.###.',
        '.....',
    ])
    result = dijkstra().plan(grid, (2, 0), (2, 2))
    assert result.path[0] == (2, 0)
    assert result.path[-1] == (2, 2)
    for col, row in result.path:
        assert not grid.is_occupied(col, row)


def test_no_corner_cutting():
    grid = map_from_rows([
        '.#',
        '..',
    ])
    result = dijkstra().plan(grid, (0, 0), (1, 1))
    assert result.path == [(0, 0), (0, 1), (1, 1)]
    assert result.cost == pytest.approx(2.0)


def test_no_path():
    grid = map_from_rows([
        '..#..',
        '..#..',
    ])
    result = dijkstra().plan(grid, (0, 0), (4, 0))
    assert result.path == []
    assert result.expanded > 0


def test_goal_is_occupied():
    grid = map_from_rows(['..#'])
    result = dijkstra().plan(grid, (0, 0), (2, 0))
    assert result.path == []
    assert result.expanded == 0


def test_start_outside_map():
    grid = map_from_rows(['...'])
    result = dijkstra().plan(grid, (-1, 0), (2, 0))
    assert result.path == []


def test_unknown_cell_costs_more():
    grid = map_from_rows(['.?.'])
    result = dijkstra().plan(grid, (0, 0), (2, 0))
    assert result.cost == pytest.approx(5.0 + 1.0)


def test_dijkstra_and_astar_same_cost():
    grid = map_from_rows([
        '........',
        '..####..',
        '........',
        '........',
    ])
    result_d = dijkstra().plan(grid, (0, 0), (7, 3))
    result_b = make_planner('B', 5.0).plan(grid, (0, 0), (7, 3))
    assert result_d.cost == pytest.approx(result_b.cost)
    assert result_d.expanded >= result_b.expanded


def test_unknown_planner_code():
    with pytest.raises(ValueError):
        make_planner('X', 5.0)
