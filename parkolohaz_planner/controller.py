import math

from parkolohaz_planner import path_tools as pt
from parkolohaz_planner import pure_pursuit as pp
from parkolohaz_planner.footprint import collides

DEFAULTS = {
    'wheelbase': 2.7,
    'max_steer_deg': 35.0,
    'lookahead_min': 1.5,
    'lookahead_max': 5.0,
    'lookahead_gain': 1.0,
    'reverse_lookahead': 1.5,
    'v_max': 3.0,
    'v_reverse': 1.0,
    'a_lat_max': 1.5,
    'a_brake': 1.5,
    'a_accel': 1.0,
    'goal_tolerance': 0.3,
    'switch_tolerance': 0.4,
    'safety_margin': 1.0,
    'maneuver_speed': 1.0,
    'maneuver_distance': 3.0,
    'max_maneuvers': 8,
}


class Controller:

    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        if params:
            self.p.update(params)
        self.grid = None
        self.state = 'IDLE'
        self.segments = []
        self.prediction = []
        self.errors = []
        self.maneuvers = 0

    def set_grid(self, grid):
        self.grid = grid

    def set_path(self, segments):
        p = self.p
        self.segments = []
        for points, direction in segments:
            v_max = p['v_max'] if direction > 0 else p['v_reverse']
            speeds = pt.speed_profile(points, v_max, p['a_lat_max'], p['a_brake'], p['a_accel'])
            self.segments.append((points, direction, speeds))
        self.index = 0
        self.nearest = 0
        self.last_speed = 0.0
        self.errors = []
        self.maneuvers = 0
        self.wait = 0
        self.state = 'DRIVE'

    def step(self, x, y, yaw):
        if self.state == 'DRIVE':
            return self._drive(x, y, yaw)
        if self.state == 'SWITCH':
            self.wait -= 1
            if self.wait <= 0:
                self.state = 'DRIVE'
            return 0.0, 0.0, None
        if self.state == 'MANEUVER':
            return self._maneuver(x, y, yaw)
        return 0.0, 0.0, None

    def control(self, x, y, yaw, points, direction, speeds, nearest):
        p = self.p
        L = p['wheelbase']
        max_steer = math.radians(p['max_steer_deg'])
        speed = max(speeds[nearest], 0.3)
        if direction > 0:
            ld = pp.lookahead_distance(speed, p['lookahead_min'], p['lookahead_max'],
                                       p['lookahead_gain'])
            travel_yaw = yaw
        else:
            ld = p['reverse_lookahead']
            travel_yaw = yaw + math.pi
        _, target = pp.find_lookahead_point(points, x, y, nearest, ld)
        kappa = pp.curvature_to_point(x, y, travel_yaw, target[0], target[1])
        steer = pp.steering_from_curvature(direction * kappa, L, max_steer)
        return speed, steer, kappa, target

    def _drive(self, x, y, yaw):
        p = self.p
        points, direction, speeds = self.segments[self.index]
        last = self.index == len(self.segments) - 1

        self.nearest, error = pp.nearest_index(points, x, y, self.nearest, window=40)
        self.errors.append(error)

        ex, ey = points[-1]
        dist_end = math.hypot(ex - x, ey - y)
        tolerance = p['goal_tolerance'] if last else p['switch_tolerance']
        if dist_end < tolerance or (self.nearest >= len(points) - 1 and dist_end < 1.0):
            return self._segment_done(last)

        speed, steer, kappa, target = self.control(x, y, yaw, points, direction, speeds,
                                                   self.nearest)
        if dist_end < 2.0:
            speed = min(speed, max(0.8 * dist_end, 0.2))

        if self.grid is not None:
            horizon = min(self.last_speed ** 2 / (2.0 * p['a_brake']) + p['safety_margin'],
                          dist_end)
            hit, self.prediction = self.rollout(x, y, yaw, horizon)
            if hit:
                if direction > 0:
                    return self._start_maneuver(x, y, kappa)
                self.state = 'STUCK'
                return 0.0, 0.0, None

        self.last_speed = speed
        return direction * speed, steer, target

    def _segment_done(self, last):
        self.last_speed = 0.0
        if last:
            self.state = 'DONE'
        else:
            self.index += 1
            self.nearest = 0
            self.state = 'SWITCH'
            self.wait = 10
        return 0.0, 0.0, None

    def rollout(self, x, y, yaw, distance, step=0.25):
        points, direction, speeds = self.segments[self.index]
        L = self.p['wheelbase']
        nearest = self.nearest
        trail = [(x, y)]
        s = 0.0
        while s < distance:
            nearest, _ = pp.nearest_index(points, x, y, nearest, window=40)
            _, steer, _, _ = self.control(x, y, yaw, points, direction, speeds, nearest)
            ds = direction * step
            x += math.cos(yaw) * ds
            y += math.sin(yaw) * ds
            yaw += math.tan(steer) / L * ds
            s += step
            trail.append((x, y))
            if collides(self.grid, x, y, yaw):
                return True, trail
        return False, trail

    def _start_maneuver(self, x, y, kappa):
        self.maneuvers += 1
        if self.maneuvers > self.p['max_maneuvers']:
            self.state = 'STUCK'
            return 0.0, 0.0, None
        self.state = 'MANEUVER'
        self.maneuver_start = (x, y)
        self.maneuver_steer = -math.copysign(math.radians(self.p['max_steer_deg']), kappa)
        self.last_speed = 0.0
        return 0.0, 0.0, None

    def _maneuver(self, x, y, yaw):
        p = self.p
        L = p['wheelbase']
        moved = math.hypot(x - self.maneuver_start[0], y - self.maneuver_start[1])
        nx = x - math.cos(yaw) * p['safety_margin']
        ny = y - math.sin(yaw) * p['safety_margin']
        nyaw = yaw - math.tan(self.maneuver_steer) / L * p['safety_margin']
        if moved >= p['maneuver_distance'] or collides(self.grid, nx, ny, nyaw):
            self.state = 'DRIVE'
            return 0.0, 0.0, None
        return -p['maneuver_speed'], self.maneuver_steer, None
