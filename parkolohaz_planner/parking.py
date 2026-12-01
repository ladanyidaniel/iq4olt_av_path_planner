import math

from parkolohaz_planner.footprint import LENGTH, REAR_OVERHANG, collides

AXLE_TO_CENTER = LENGTH / 2 - REAR_OVERHANG


class Spot:

    def __init__(self, cx, cy, axis, normal, length, width):
        self.cx, self.cy = cx, cy
        self.axis = axis
        self.normal = normal
        self.length = length
        self.width = width

    def contains(self, x, y, margin=0.0):
        dx, dy = x - self.cx, y - self.cy
        along = dx * self.axis[0] + dy * self.axis[1]
        across = dx * self.normal[0] + dy * self.normal[1]
        return abs(along) <= self.length / 2 + margin and abs(across) <= self.width / 2 + margin


def find_spots(path):
    with open(path, encoding='utf-8') as f:
        lines = [line.rstrip('\n') for line in f if line.strip()]
    lines.reverse()
    cells = {(x, y) for y, line in enumerate(lines) for x, ch in enumerate(line) if ch == '_'}

    def char(x, y):
        if 0 <= y < len(lines) and 0 <= x < len(lines[y]):
            return lines[y][x]
        return '#'

    spots = []
    while cells:
        stack = [cells.pop()]
        group = []
        while stack:
            x, y = stack.pop()
            group.append((x, y))
            for nb in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if nb in cells:
                    cells.remove(nb)
                    stack.append(nb)
        xs = [x for x, _ in group]
        ys = [y for _, y in group]
        x0, x1, y0, y1 = min(xs), max(xs) + 1, min(ys), max(ys) + 1
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if x1 - x0 >= y1 - y0:
            axis = (1.0, 0.0)
            normal = (0.0, 1.0) if char(int(cx), y0 - 1) == '#' else (0.0, -1.0)
            length, width = x1 - x0, y1 - y0
        else:
            axis = (0.0, 1.0)
            normal = (1.0, 0.0) if char(x0 - 1, int(cy)) == '#' else (-1.0, 0.0)
            length, width = y1 - y0, x1 - x0
        spots.append(Spot(cx, cy, axis, normal, length, width))
    return spots


def polynomial(s, ys, end_heading=0.0):
    dys = math.tan(end_heading)
    a3 = (ys - dys / 2 * s) / (-0.5 * s ** 3)
    a2 = (dys - 3 * a3 * s ** 2) / (2 * s)
    return a2, a3


def polynomial_points(x0, y0, heading, s, ys, step=0.5):
    a2, a3 = polynomial(s, ys)
    c, si = math.cos(heading), math.sin(heading)
    n = int(round(s / step))
    points = []
    for i in range(1, n + 1):
        lx = s * i / n
        ly = a2 * lx ** 2 + a3 * lx ** 3
        points.append((x0 + c * lx - si * ly, y0 + si * lx + c * ly))
    return points


def straight_points(x0, y0, heading, length, step=0.5):
    n = max(1, int(round(length / step)))
    return [(x0 + math.cos(heading) * length * i / n, y0 + math.sin(heading) * length * i / n)
            for i in range(1, n + 1)]


def side_sign(spot, travel_heading):
    left = (-math.sin(travel_heading), math.cos(travel_heading))
    return -1.0 if spot.normal[0] * left[0] + spot.normal[1] * left[1] > 0 else 1.0


def segment_clear(grid, points, direction):
    for i in range(len(points) - 1):
        (ax, ay), (bx, by) = points[i], points[i + 1]
        yaw = math.atan2(by - ay, bx - ax) + (math.pi if direction < 0 else 0.0)
        if collides(grid, ax, ay, yaw):
            return False
    return True


def park_in(spot, direction, lane_offset, s, approach, settle):
    hx, hy = spot.axis[0] * direction, spot.axis[1] * direction
    heading = math.atan2(hy, hx)
    gx = spot.cx - hx * AXLE_TO_CENTER
    gy = spot.cy - hy * AXLE_TO_CENTER
    p0x = gx + hx * (s + settle) + spot.normal[0] * lane_offset
    p0y = gy + hy * (s + settle) + spot.normal[1] * lane_offset
    ax, ay = p0x - hx * approach, p0y - hy * approach
    forward = [(ax, ay)] + straight_points(ax, ay, heading, approach)
    back_heading = heading + math.pi
    ys = side_sign(spot, back_heading) * lane_offset
    reverse = [(p0x, p0y)] + polynomial_points(p0x, p0y, back_heading, s, ys)
    rx, ry = reverse[-1]
    reverse += straight_points(rx, ry, back_heading, settle)
    return (ax, ay), [(forward, 1), (reverse, -1)]


def park_out(spot, x, y, yaw, lane_offset, s, back, leave):
    hx, hy = spot.axis
    if math.cos(yaw) * hx + math.sin(yaw) * hy < 0:
        hx, hy = -hx, -hy
    heading = math.atan2(hy, hx)
    bx, by = x - hx * back, y - hy * back
    reverse = [(x, y)] + straight_points(x, y, heading + math.pi, back) if back > 0 else None
    ys = -side_sign(spot, heading) * lane_offset
    forward = [(bx, by)] + polynomial_points(bx, by, heading, s, ys)
    ex, ey = forward[-1]
    forward += straight_points(ex, ey, heading, leave)
    segments = [(reverse, -1)] if reverse else []
    return segments + [(forward, 1)]
