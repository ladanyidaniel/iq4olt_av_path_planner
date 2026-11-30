import heapq
import math

SQRT2 = math.sqrt(2.0)

NEIGHBORS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2)]


def octile(ax, ay, bx, by):
    dx, dy = abs(ax - bx), abs(ay - by)
    return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)


def astar(cost, width, height, start, goal):
    def free(x, y):
        return 0 <= x < width and 0 <= y < height and cost[y * width + x] is not None

    if not free(*start) or not free(*goal):
        return [], 0

    open_heap = [(octile(*start, *goal), 0.0, start)]  
    g_score = {start: 0.0}
    came_from = {}
    closed = set()
    expanded = 0

    while open_heap:
        _, g, current = heapq.heappop(open_heap)
        if current in closed:
            continue  
        closed.add(current)
        expanded += 1
        if current == goal:
            return _reconstruct(came_from, current), expanded

        cx, cy = current
        for dx, dy, step in NEIGHBORS:
            nx, ny = cx + dx, cy + dy
            if not free(nx, ny):
                continue

            if dx != 0 and dy != 0 and (not free(cx + dx, cy) or not free(cx, cy + dy)):
                continue
            new_g = g + step + cost[ny * width + nx]
            if new_g < g_score.get((nx, ny), math.inf):
                g_score[(nx, ny)] = new_g
                came_from[(nx, ny)] = current
                f = new_g + octile(nx, ny, *goal)
                heapq.heappush(open_heap, (f, new_g, (nx, ny)))
    return [], expanded


def _reconstruct(came_from, current):
    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path