import math

MIN_WAYPOINTS = 4


def position_error(target, actual):
    return math.sqrt((actual[0] - target[0]) ** 2 + (actual[1] - target[1]) ** 2)


class Mission:
    def __init__(self, route_deltas, tolerance):
        if len(route_deltas) % 2 != 0:
            raise ValueError('route_deltas must contain (dx, dy) pairs')
        if len(route_deltas) // 2 < MIN_WAYPOINTS:
            raise ValueError('route must have at least 4 waypoints')
        self.deltas = []
        for i in range(0, len(route_deltas), 2):
            self.deltas.append((route_deltas[i], route_deltas[i + 1]))
        self.tolerance = tolerance
        self.waypoints = []
        self.index = 0
        self.results = []

    def set_start(self, x0, y0):
        self.waypoints = []
        for dx, dy in self.deltas:
            self.waypoints.append((x0 - dx, y0 - dy))
        self.index = 0
        self.results = []

    def is_started(self):
        return len(self.waypoints) > 0

    def is_finished(self):
        return self.is_started() and self.index >= len(self.waypoints)

    def current_target(self):
        if not self.is_started() or self.is_finished():
            return None
        return self.waypoints[self.index]

    def is_reached(self, x, y):
        target = self.current_target()
        if target is None:
            return False
        return position_error(target, (x, y)) <= self.tolerance

    def advance(self, x, y):
        target = self.current_target()
        if target is None:
            return
        error = position_error(target, (x, y))
        self.results.append({'target': target, 'actual': (x, y), 'error': error})
        self.index += 1
