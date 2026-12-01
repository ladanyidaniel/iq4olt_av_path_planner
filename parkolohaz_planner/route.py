import math

from parkolohaz_planner import parking as pk
from parkolohaz_planner import path_tools as pt
from parkolohaz_planner.astar import astar
from parkolohaz_planner.grid_utils import world_to_grid, grid_to_world

PARK = {'lane_offset': 3.0, 'park_s': 10.0, 'settle': 1.0, 'approach': 6.0,
        'out_s': 10.0, 'out_back': 1.5, 'out_leave': 3.0}


class Planner:

    def __init__(self, cost, grid, spots, smoothing=True, shortcut_cost=2.5):
        self.cost = cost
        self.shortcut_cost = shortcut_cost
        self.grid = grid
        self.spots = spots
        self.smoothing = smoothing
        self.width, self.height, self.res, self.ox, self.oy, _ = grid
        self.expanded = 0

    def is_free(self, x, y):
        gx, gy = world_to_grid(x, y, self.ox, self.oy, self.res)
        return (0 <= gx < self.width and 0 <= gy < self.height
                and self.cost[gy * self.width + gx] is not None)

    def astar_path(self, start, goal):
        s = world_to_grid(start[0], start[1], self.ox, self.oy, self.res)
        g = world_to_grid(goal[0], goal[1], self.ox, self.oy, self.res)
        s = self.nearest_free_cell(s)
        if s is None:
            return None
        cells, expanded = astar(self.cost, self.width, self.height, s, g)
        self.expanded += expanded
        if not cells:
            return None
        raw = [grid_to_world(cx, cy, self.ox, self.oy, self.res) for cx, cy in cells]
        raw[0] = start
        if not self.smoothing or len(raw) < 5:
            return raw
        straight = pt.shortcut(raw, self.line_of_sight)
        return pt.smooth(pt.resample(straight, 0.5), self.is_free)

    def line_of_sight(self, a, b):
        n = max(2, int(math.dist(a, b) / (self.res * 0.8)))
        for k in range(n + 1):
            x = a[0] + (b[0] - a[0]) * k / n
            y = a[1] + (b[1] - a[1]) * k / n
            gx, gy = world_to_grid(x, y, self.ox, self.oy, self.res)
            if not (0 <= gx < self.width and 0 <= gy < self.height):
                return False
            c = self.cost[gy * self.width + gx]
            if c is None or c > self.shortcut_cost:
                return False
        return True

    def nearest_free_cell(self, cell, radius=12):
        cx, cy = cell
        best, best_d = None, math.inf
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                x, y = cx + dx, cy + dy
                if (0 <= x < self.width and 0 <= y < self.height
                        and self.cost[y * self.width + x] is not None):
                    d = dx * dx + dy * dy
                    if d < best_d:
                        best, best_d = (x, y), d
        return best

    def spot_at(self, x, y, margin=0.0):
        for spot in self.spots:
            if spot.contains(x, y, margin):
                return spot
        return None

    def plan(self, x, y, yaw, gx, gy):
        self.expanded = 0
        lead = []
        start = (x, y)
        cx = x + math.cos(yaw) * pk.AXLE_TO_CENTER
        cy = y + math.sin(yaw) * pk.AXLE_TO_CENTER
        current = self.spot_at(cx, cy, margin=0.5)
        if current is not None:
            lead = self.unpark(current, x, y, yaw)
            if lead is None:
                return None, 'Nem tudok kiparkolni'
            start = lead[-1][0][-1]

        target = self.spot_at(gx, gy, margin=0.5)
        if target is not None and target is not current:
            best = None
            for direction in (1, -1):
                approach, tail = pk.park_in(target, direction, PARK['lane_offset'],
                                            PARK['park_s'], PARK['approach'], PARK['settle'])
                if not all(pk.segment_clear(self.grid, pts, d) for pts, d in tail):
                    continue
                path = self.astar_path(start, approach)
                if path is None:
                    continue
                score = pt.path_length(path) + self.turn_penalty(path, tail[0][0])
                if best is None or score < best[0]:
                    best = (score, path, tail)
            if best is None:
                return None, 'Ide nem tudok beparkolni'
            _, path, tail = best
            segments = self.join(lead, path) + [(tail[0][0][1:], 1), tail[1]]
            segments = self.merge(segments)
            return segments, 'beparkolás'

        path = self.astar_path(start, (gx, gy))
        if path is None:
            return None, 'Nincs út a célhoz'
        return self.merge(self.join(lead, path)), 'útvonal'

    def unpark(self, spot, x, y, yaw):
        for back in (PARK['out_back'], 0.5, 0.0):
            segments = pk.park_out(spot, x, y, yaw, PARK['lane_offset'], PARK['out_s'], back,
                                   PARK['out_leave'])
            if all(pk.segment_clear(self.grid, pts, d) for pts, d in segments):
                return segments
        return None

    @staticmethod
    def turn_penalty(path, approach_points):
        if len(path) < 2:
            return 0.0
        (ax, ay), (bx, by) = path[-2], path[-1]
        (cx, cy), (dx, dy) = approach_points[0], approach_points[-1]
        dot = (bx - ax) * (dx - cx) + (by - ay) * (dy - cy)
        return 40.0 if dot < 0 else 0.0

    @staticmethod
    def join(lead, path):
        if lead:
            return lead + [(path[1:], 1)]
        return [(path, 1)]

    @staticmethod
    def merge(segments):
        out = []
        for points, direction in segments:
            if not points:
                continue
            if out and out[-1][1] == direction:
                out[-1] = (out[-1][0] + points, direction)
            else:
                out.append((list(points), direction))
        return out


def segments_to_poses(segments):
    poses = []
    for points, direction in segments:
        for i, (x, y) in enumerate(points):
            j = min(i + 1, len(points) - 1)
            k = j - 1 if j == i else i
            dx, dy = points[j][0] - points[k][0], points[j][1] - points[k][1]
            yaw = math.atan2(dy, dx) + (math.pi if direction < 0 else 0.0)
            poses.append((x, y, yaw))
    return poses


def poses_to_segments(poses):
    segments = []
    for i, (x, y, yaw) in enumerate(poses):
        j = min(i + 1, len(poses) - 1)
        k = j - 1 if j == i else i
        dx, dy = poses[j][0] - poses[k][0], poses[j][1] - poses[k][1]
        if dx * dx + dy * dy < 1e-6 and segments:
            direction = segments[-1][1]
        else:
            direction = 1 if math.cos(yaw) * dx + math.sin(yaw) * dy >= 0 else -1
        if segments and segments[-1][1] == direction:
            segments[-1][0].append((x, y))
        else:
            segments.append(([(x, y)], direction))
    return [(pts, d) for pts, d in segments if len(pts) >= 2]
