import math


def downsample(points, step):
    out = points[::step]
    if out[-1] != points[-1]:
        out.append(points[-1])
    return out


def smooth(points, is_free, weight_data=0.15, weight_smooth=0.35, iterations=300):
    orig = [list(p) for p in points]
    new = [list(p) for p in points]
    for _ in range(iterations):
        for i in range(1, len(new) - 1):
            for d in (0, 1):
                old = new[i][d]
                new[i][d] += (weight_data * (orig[i][d] - new[i][d])
                              + weight_smooth * (new[i - 1][d] + new[i + 1][d] - 2.0 * new[i][d]))
                if not is_free(new[i][0], new[i][1]):
                    new[i][d] = old
    return [(p[0], p[1]) for p in new]


def curvatures(points):
    k = [0.0] * len(points)
    for i in range(1, len(points) - 1):
        (ax, ay), (bx, by), (cx, cy) = points[i - 1], points[i], points[i + 1]
        cross = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        a = math.hypot(bx - ax, by - ay)
        b = math.hypot(cx - bx, cy - by)
        c = math.hypot(cx - ax, cy - ay)
        if a * b * c > 1e-9:
            k[i] = 2.0 * cross / (a * b * c)
    return k


def speed_profile(points, v_max, a_lat_max, a_brake, a_accel, v_min=0.3):
    n = len(points)
    k = curvatures(points)
    v = [min(v_max, math.sqrt(a_lat_max / abs(ki))) if abs(ki) > 1e-6 else v_max for ki in k]
    v[-1] = 0.0
    for i in range(n - 2, -1, -1):
        ds = math.dist(points[i], points[i + 1])
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * a_brake * ds))
    v[0] = min(v[0], v_min)
    for i in range(1, n):
        ds = math.dist(points[i - 1], points[i])
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2.0 * a_accel * ds))
    return [max(v_min, vi) if i < n - 1 else 0.0 for i, vi in enumerate(v)]


def path_length(points):
    return sum(math.dist(points[i], points[i + 1]) for i in range(len(points) - 1))


def resample(points, step):
    out = [points[0]]
    carry = 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        seg = math.dist((ax, ay), (bx, by))
        d = step - carry
        while d <= seg:
            t = d / seg
            out.append((ax + (bx - ax) * t, ay + (by - ay) * t))
            d += step
        carry = seg - (d - step)
    if math.dist(out[-1], points[-1]) > 1e-6:
        out.append(points[-1])
    return out


def shortcut(points, segment_ok):
    out = [points[0]]
    i = 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not segment_ok(points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out
