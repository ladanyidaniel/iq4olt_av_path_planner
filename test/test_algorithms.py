import math

from parkolohaz_planner.astar import astar
from parkolohaz_planner.grid_utils import build_cost_grid, OCCUPIED, FREE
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
    assert path, 'kell lennie útnak'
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


def test_speed_profile_brakes_before_curve():
    from parkolohaz_planner import path_tools as pt
    straight = [(0.5 * i, 0.0) for i in range(40)]
    turn = [(19.5, 0.5 * i) for i in range(1, 20)]
    speeds = pt.speed_profile(straight + turn, 3.0, 1.0, 1.5, 1.0)
    corner = len(straight) - 1
    assert speeds[corner] < 3.0
    assert speeds[corner - 4] < 3.0
    assert speeds[-1] == 0.0


def test_controller_stops_before_wall():
    from parkolohaz_planner.controller import Controller
    w, h, res = 80, 40, 0.25
    data = [FREE] * (w * h)
    for y in range(h):
        data[y * w + 60] = OCCUPIED
    c = Controller()
    c.set_grid((w, h, res, 0.0, 0.0, data))
    c.set_path([([(0.5 * i, 5.0) for i in range(40)], 1)])
    c.last_speed = 3.0
    c.step(10.0, 5.0, 0.0)
    assert c.state == 'MANEUVER'


def test_parallel_parking_polynomial():
    from parkolohaz_planner import parking as pk
    a2, a3 = pk.polynomial(10.0, -3.0)
    end_y = a2 * 10.0 ** 2 + a3 * 10.0 ** 3
    end_slope = 2 * a2 * 10.0 + 3 * a3 * 10.0 ** 2
    assert abs(end_y + 3.0) < 1e-9
    assert abs(end_slope) < 1e-9
