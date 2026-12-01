from parkolohaz_planner.astar import astar
from parkolohaz_planner.grid_utils import build_cost_grid, OCCUPIED, FREE
import math

from parkolohaz_planner import pure_pursuit as pp

def empty_cost(width, height):
    return [0.0] * (width * height)


def test_straight_line():
    path, _ = astar(empty_cost(10, 10), 10, 10, (0, 0), (9, 0))
    assert path[0] == (0, 0) and path[-1] == (9, 0)
    assert len(path) == 10


def test_goes_around_wall():
    w, h = 10, 10
    data = [FREE] * (w * h)
    for y in range(0, 8):
        data[y * w + 5] = OCCUPIED
    cost = build_cost_grid(w, h, data, 1.0, 0.5, 0.5, 0.0)
    path, _ = astar(cost, w, h, (0, 0), (9, 0))
    assert path
    assert all(cost[y * w + x] is not None for x, y in path)
    assert max(y for _, y in path) >= 8


def test_no_path():
    w, h = 10, 10
    data = [FREE] * (w * h)
    for y in range(h):
        data[y * w + 5] = OCCUPIED
    cost = build_cost_grid(w, h, data, 1.0, 0.5, 0.5, 0.0)
    path, _ = astar(cost, w, h, (0, 0), (9, 0))
    assert path == []

def test_pure_pursuit_turns_toward_point():
    assert pp.curvature_to_point(0.0, 0.0, 0.0, 2.0, 1.0) > 0
    assert pp.curvature_to_point(0.0, 0.0, 0.0, 2.0, -1.0) < 0
    assert pp.curvature_to_point(0.0, 0.0, 0.0, 3.0, 0.0) == 0.0


def test_curvature_formula():
    assert math.isclose(pp.curvature_to_point(0.0, 0.0, 0.0, 2.0, 2.0), 0.5)