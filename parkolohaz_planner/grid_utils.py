from collections import deque

FREE = 0
OCCUPIED = 100


def load_ascii_map(path, cells_per_char):

    with open(path, encoding='utf-8') as f:
        lines = [line.rstrip('\n') for line in f if line.strip()]
    lines.reverse() 
    chars_w = max(len(line) for line in lines)
    width = chars_w * cells_per_char
    height = len(lines) * cells_per_char
    data = [FREE] * (width * height)
    for row, line in enumerate(lines):
        for col in range(chars_w):
            ch = line[col] if col < len(line) else '#'
            if ch in '#P':
                for dy in range(cells_per_char):
                    for dx in range(cells_per_char):
                        gx = col * cells_per_char + dx
                        gy = row * cells_per_char + dy
                        data[gy * width + gx] = OCCUPIED
    return width, height, data


def world_to_grid(x, y, origin_x, origin_y, resolution):
    return int((x - origin_x) / resolution), int((y - origin_y) / resolution)


def grid_to_world(gx, gy, origin_x, origin_y, resolution):
    return (origin_x + (gx + 0.5) * resolution,
            origin_y + (gy + 0.5) * resolution)