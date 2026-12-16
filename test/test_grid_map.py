from types import SimpleNamespace

import pytest

from fpv_course.grid_map import GridMap, OCCUPIED


def make_map(width, height, resolution=1.0, origin=(0.0, 0.0), data=None):
    if data is None:
        data = [0] * (width * height)
    return GridMap(width, height, resolution, origin[0], origin[1], data)


def test_world_to_cell():
    grid = make_map(10, 10, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.world_to_cell(0.0, 0.0) == (2, 2)
    assert grid.world_to_cell(-1.2, 0.0) == (-1, 2)


def test_cell_to_world_returns_centre():
    grid = make_map(10, 10, resolution=0.5, origin=(-1.0, -1.0))
    assert grid.cell_to_world(2, 2) == (0.25, 0.25)


def test_round_trip():
    grid = make_map(20, 20, resolution=0.05, origin=(-0.5, -0.5))
    x, y = grid.cell_to_world(7, 13)
    assert grid.world_to_cell(x, y) == (7, 13)


def test_in_bounds():
    grid = make_map(5, 4)
    assert grid.in_bounds(0, 0)
    assert grid.in_bounds(4, 3)
    assert not grid.in_bounds(5, 0)
    assert not grid.in_bounds(0, 4)
    assert not grid.in_bounds(-1, 0)


def test_wrong_data_size():
    with pytest.raises(ValueError):
        GridMap(3, 3, 1.0, 0.0, 0.0, [0] * 8)


def test_inflation():
    data = [0] * 49
    data[3 * 7 + 3] = OCCUPIED
    grid = make_map(7, 7, data=data)
    inflated = grid.inflated(1.0)

    assert inflated.is_occupied(3, 3)
    assert inflated.is_occupied(2, 3)
    assert inflated.is_occupied(3, 4)
    assert not inflated.is_occupied(2, 2)
    assert not inflated.is_occupied(0, 0)
    assert not grid.is_occupied(2, 3)


def test_from_msg():
    info = SimpleNamespace(
        width=2, height=2, resolution=0.1,
        origin=SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.0)))
    msg = SimpleNamespace(info=info, data=[0, 0, 100, -1])
    grid = GridMap.from_msg(msg)
    assert grid.world_to_cell(1.05, 2.15) == (0, 1)
    assert grid.is_occupied(0, 1)


def test_expanded_keeps_old_cells():
    grid = make_map(2, 2, data=[0, 100, 0, 0])
    big = grid.expanded([(-1.5, 0.5)], 0.0)
    assert big.width == 4
    assert big.origin_x == -2.0
    assert big.world_to_cell(1.5, 0.5) == (3, 0)
    assert big.is_occupied(3, 0)
    assert big.is_unknown(0, 0)


def test_expanded_point_inside():
    grid = make_map(3, 3)
    big = grid.expanded([(1.5, 1.5)], 0.0)
    assert big.width == 3
    assert big.height == 3


def test_cell_states():
    grid = make_map(3, 1, data=[-1, 64, 65])
    assert grid.is_unknown(0, 0)
    assert not grid.is_occupied(1, 0)
    assert grid.is_occupied(2, 0)


def test_mark_occupied():
    grid = GridMap(4, 4, 1.0, 0.0, 0.0, [0] * 16)
    grid.mark_occupied([(1.5, 2.5), (10.0, 10.0)])
    assert grid.is_occupied(1, 2)
    assert not grid.is_occupied(0, 0)
