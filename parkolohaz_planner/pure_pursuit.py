import math


def find_lookahead_point(path, x, y, start_index, ld):
    for i in range(start_index, len(path)):
        px, py = path[i]
        if math.hypot(px - x, py - y) >= ld:
            return i, path[i]
    return len(path) - 1, path[-1]


def nearest_index(path, x, y, start_index, window):
    best_i, best_d = start_index, math.inf
    for i in range(start_index, min(len(path), start_index + window)):
        d = math.hypot(path[i][0] - x, path[i][1] - y)
        if d < best_d:
            best_i, best_d = i, d
    return best_i, best_d


def curvature_to_point(x, y, yaw, tx, ty):
    dx, dy = tx - x, ty - y
    y_local = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return 0.0
    return 2.0 * y_local / l2


def steering_from_curvature(kappa, wheelbase, max_steer):
    delta = math.atan(wheelbase * kappa)
    return max(-max_steer, min(max_steer, delta))

def lookahead_distance(speed, ld_min, ld_max, ld_gain):
    return max(ld_min, min(ld_max, ld_gain * speed))


def target_speed(kappa, dist_to_goal, v_max, v_min, curve_gain, stop_gain):
    v = v_max / (1.0 + curve_gain * abs(kappa))
    v = max(v_min, v)
    return min(v, stop_gain * dist_to_goal)