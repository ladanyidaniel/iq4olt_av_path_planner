import math

LENGTH, WIDTH, REAR_OVERHANG = 4.5, 1.8, 0.9


def footprint_points(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    for lx in (-REAR_OVERHANG, 0.45, 1.8, 3.15, LENGTH - REAR_OVERHANG):
        for ly in (-WIDTH / 2, 0.0, WIDTH / 2):
            yield x + c * lx - s * ly, y + s * lx + c * ly


def collides(grid, x, y, yaw):
    width, height, res, ox, oy, data = grid
    for px, py in footprint_points(x, y, yaw):
        gx, gy = int((px - ox) / res), int((py - oy) / res)
        if not (0 <= gx < width and 0 <= gy < height) or data[gy * width + gx] >= 50:
            return True
    return False


def predict_collision(grid, x, y, yaw, kappa, distance, step=0.25):
    s = 0.0
    while s < distance:
        s += abs(step)
        x += math.cos(yaw) * step
        y += math.sin(yaw) * step
        yaw += kappa * step
        if collides(grid, x, y, yaw):
            return s
    return None
