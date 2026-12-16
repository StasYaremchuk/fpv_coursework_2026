import math


def min_range_in_sector(ranges, angle_min, angle_increment, half_width, range_min, range_max):
    best = None
    for i in range(len(ranges)):
        r = ranges[i]
        if math.isnan(r) or math.isinf(r):
            continue
        if r < range_min or r > range_max:
            continue
        angle = angle_min + i * angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if abs(angle) > half_width:
            continue
        if best is None or r < best:
            best = r
    return best


def path_is_blocked(grid, start, points, skip_distance):
    step = grid.resolution / 2
    prev = start
    walked = 0.0
    for point in points:
        length = math.dist(prev, point)
        steps = int(length / step) + 1
        for i in range(steps + 1):
            t = i / steps
            if walked + length * t < skip_distance:
                continue
            x = prev[0] + (point[0] - prev[0]) * t
            y = prev[1] + (point[1] - prev[1]) * t
            col, row = grid.world_to_cell(x, y)
            if grid.in_bounds(col, row) and grid.is_occupied(col, row):
                return True
        walked += length
        prev = point
    return False


class DataWatchdog:

    def __init__(self, names, timeout):
        self.timeout = timeout
        self.last_time = {}
        for name in names:
            self.last_time[name] = None

    def update(self, name, now):
        self.last_time[name] = now

    def missing(self, now):
        result = []
        for name in self.last_time:
            last = self.last_time[name]
            if last is None or now - last > self.timeout:
                result.append(name)
        return result


class Timer:

    def __init__(self, limit):
        self.limit = limit
        self.start_time = None

    def start(self, now):
        """Start or restart the timer."""
        self.start_time = now

    def stop(self):
        """Stop the timer."""
        self.start_time = None

    def expired(self, now):
        if self.start_time is None:
            return False
        return now - self.start_time > self.limit
