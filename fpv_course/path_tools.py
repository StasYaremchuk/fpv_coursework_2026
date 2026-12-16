import math


def remove_collinear(cells):
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    for i in range(1, len(cells) - 1):
        prev = result[-1]
        cur = cells[i]
        nxt = cells[i + 1]
        cross = (cur[0] - prev[0]) * (nxt[1] - cur[1]) - (cur[1] - prev[1]) * (nxt[0] - cur[0])
        if cross != 0:
            result.append(cur)
    result.append(cells[-1])
    return result


def line_is_free(grid, a, b):
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    steps = int(max(abs(dx), abs(dy)) * 4) + 1
    for i in range(steps + 1):
        t = i / steps
        col = round(a[0] + dx * t)
        row = round(a[1] + dy * t)
        if not grid.in_bounds(col, row):
            return False
        if grid.is_occupied(col, row) or grid.is_unknown(col, row):
            return False
    return True


def smooth_once(grid, cells):
    if len(cells) < 3:
        return list(cells)
    result = [cells[0]]
    removed_last = False
    for i in range(1, len(cells) - 1):
        if not removed_last and line_is_free(grid, result[-1], cells[i + 1]):
            removed_last = True
        else:
            result.append(cells[i])
            removed_last = False
    result.append(cells[-1])
    return result


def smooth_path(grid, cells, mode):
    path = remove_collinear(cells)
    if mode == 'off':
        return path
    if mode == 'one_pass':
        return smooth_once(grid, path)
    if mode == 'until_stable':
        while True:
            new_path = smooth_once(grid, path)
            if new_path == path:
                return path
            path = new_path
    raise ValueError('unknown smoothing mode: ' + str(mode))


def cells_to_world(grid, cells):
    points = []
    for col, row in cells:
        points.append(grid.cell_to_world(col, row))
    return points


def path_length(points):
    length = 0.0
    for i in range(1, len(points)):
        length += math.dist(points[i - 1], points[i])
    return length


def count_moves(cells):
    straight = 0
    diagonal = 0
    for i in range(1, len(cells)):
        dc = cells[i][0] - cells[i - 1][0]
        dr = cells[i][1] - cells[i - 1][1]
        if dc != 0 and dr != 0:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def count_turns(points):
    turns = 0
    for i in range(1, len(points) - 1):
        a = math.atan2(points[i][1] - points[i - 1][1], points[i][0] - points[i - 1][0])
        b = math.atan2(points[i + 1][1] - points[i][1], points[i + 1][0] - points[i][0])
        diff = abs(math.atan2(math.sin(b - a), math.cos(b - a)))
        if diff > 0.01:
            turns += 1
    return turns
