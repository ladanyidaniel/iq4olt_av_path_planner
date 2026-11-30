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

def distance_to_obstacles(width, height, data):

    unknown = -1
    dist = [unknown] * (width * height)
    queue = deque()
    for i, value in enumerate(data):
        if value >= 50:  
            dist[i] = 0
            queue.append(i)
    while queue:
        i = queue.popleft()
        x, y = i % width, i // width
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    j = ny * width + nx
                    if dist[j] == unknown:
                        dist[j] = dist[i] + 1
                        queue.append(j)

    return [d if d != unknown else width + height for d in dist]


def build_cost_grid(width, height, data, resolution, inflation_radius, cost_radius,
                    cost_weight):
    
    dist = distance_to_obstacles(width, height, data)
    infl_cells = inflation_radius / resolution
    cost_cells = cost_radius / resolution
    cost = []
    for d in dist:
        if d <= infl_cells:
            cost.append(None)
        elif d < cost_cells:
            cost.append(cost_weight * (cost_cells - d) / (cost_cells - infl_cells))
        else:
            cost.append(0.0)
    return cost