import heapq
import math

STRAIGHT_MOVES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
DIAGONAL_MOVES = [(1, 1), (1, -1), (-1, 1), (-1, -1)]


def zero_heuristic(cell, goal):
    return 0.0


def manhattan_heuristic(cell, goal):
    return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])


def diagonal_heuristic(cell, goal):
    dx = abs(cell[0] - goal[0])
    dy = abs(cell[1] - goal[1])
    return dx + dy + (math.sqrt(2) - 2) * min(dx, dy)


class PlanResult:
    def __init__(self, path, cost, expanded):
        self.path = path
        self.cost = cost
        self.expanded = expanded


class GridPlanner:
    def __init__(self, heuristic, weight, use_diagonals, unknown_cost):
        self.heuristic = heuristic
        self.weight = weight
        self.use_diagonals = use_diagonals
        self.unknown_cost = unknown_cost

    def plan(self, grid, start, goal):
        if not grid.in_bounds(start[0], start[1]):
            return PlanResult([], math.inf, 0)
        if not grid.in_bounds(goal[0], goal[1]) or grid.is_occupied(goal[0], goal[1]):
            return PlanResult([], math.inf, 0)

        cost_so_far = {start: 0.0}
        came_from = {start: None}
        queue = [(0.0, start)]
        closed = set()
        expanded = 0

        while queue:
            _, cell = heapq.heappop(queue)
            if cell in closed:
                continue
            closed.add(cell)
            expanded += 1

            if cell == goal:
                path = self.build_path(came_from, goal)
                return PlanResult(path, cost_so_far[goal], expanded)

            for next_cell, step in self.neighbors(grid, cell):
                new_cost = cost_so_far[cell] + step
                if next_cell not in cost_so_far or new_cost < cost_so_far[next_cell]:
                    cost_so_far[next_cell] = new_cost
                    came_from[next_cell] = cell
                    priority = new_cost + self.weight * self.heuristic(next_cell, goal)
                    heapq.heappush(queue, (priority, next_cell))

        return PlanResult([], math.inf, expanded)

    def neighbors(self, grid, cell):
        col, row = cell
        moves = list(STRAIGHT_MOVES)
        if self.use_diagonals:
            moves += DIAGONAL_MOVES

        result = []
        for dc, dr in moves:
            c = col + dc
            r = row + dr
            if not grid.in_bounds(c, r) or grid.is_occupied(c, r):
                continue
            if dc != 0 and dr != 0:
                if grid.is_occupied(col + dc, row) or grid.is_occupied(col, row + dr):
                    continue
                step = math.sqrt(2)
            else:
                step = 1.0
            if grid.is_unknown(c, r):
                step = step * self.unknown_cost
            result.append(((c, r), step))
        return result

    def build_path(self, came_from, goal):
        path = []
        cell = goal
        while cell is not None:
            path.append(cell)
            cell = came_from[cell]
        path.reverse()
        return path


def make_planner(code, unknown_cost):
    if code == 'A':
        return GridPlanner(manhattan_heuristic, 1.0, False, unknown_cost)
    if code == 'B':
        return GridPlanner(diagonal_heuristic, 1.0, True, unknown_cost)
    if code == 'C':
        return GridPlanner(diagonal_heuristic, 1.5, True, unknown_cost)
    if code == 'D':
        return GridPlanner(zero_heuristic, 0.0, True, unknown_cost)
    raise ValueError('unknown planner code: ' + str(code))
