import math

OCCUPIED = 100
OCCUPIED_THRESHOLD = 65


class GridMap:

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        if len(data) != width * height:
            raise ValueError('data size does not match width * height')
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin_x = origin_x
        self.origin_y = origin_y
        self.data = list(data)

    @classmethod
    def from_msg(cls, msg):
        width = msg.info.width
        height = msg.info.height
        resolution = msg.info.resolution
        origin_x = msg.info.origin.position.x
        origin_y = msg.info.origin.position.y
        return cls(width, height, resolution, origin_x, origin_y, msg.data)

    def world_to_cell(self, x, y):
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        return col, row

    def cell_to_world(self, col, row):
        x = self.origin_x + (col + 0.5) * self.resolution
        y = self.origin_y + (row + 0.5) * self.resolution
        return x, y

    def in_bounds(self, col, row):
        if col < 0 or col >= self.width:
            return False
        if row < 0 or row >= self.height:
            return False
        return True

    def value(self, col, row):
        index = row * self.width + col
        return self.data[index]

    def is_occupied(self, col, row):
        return self.value(col, row) >= OCCUPIED_THRESHOLD

    def is_unknown(self, col, row):
        return self.value(col, row) == -1

    def mark_occupied(self, points):
        for x, y in points:
            col, row = self.world_to_cell(x, y)
            if self.in_bounds(col, row):
                self.data[row * self.width + col] = OCCUPIED

    def inflated(self, margin):
        radius = math.ceil(margin / self.resolution)
        offsets = []
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if dc * dc + dr * dr <= radius * radius:
                    offsets.append((dc, dr))
        new_data = list(self.data)
        for row in range(self.height):
            for col in range(self.width):
                if not self.is_occupied(col, row):
                    continue
                for dc, dr in offsets:
                    c = col + dc
                    r = row + dr
                    if self.in_bounds(c, r):
                        new_data[r * self.width + c] = OCCUPIED
        return GridMap(self.width, self.height, self.resolution,
                       self.origin_x, self.origin_y, new_data)

    def expanded(self, points, padding):
        old_max_x = self.origin_x + self.width * self.resolution
        old_max_y = self.origin_y + self.height * self.resolution
        min_x = self.origin_x
        min_y = self.origin_y
        max_x = old_max_x
        max_y = old_max_y
        for x, y in points:
            min_x = min(min_x, x - padding)
            min_y = min(min_y, y - padding)
            max_x = max(max_x, x + padding)
            max_y = max(max_y, y + padding)

        add_left = math.ceil((self.origin_x - min_x) / self.resolution)
        add_bottom = math.ceil((self.origin_y - min_y) / self.resolution)
        add_right = math.ceil((max_x - old_max_x) / self.resolution)
        add_top = math.ceil((max_y - old_max_y) / self.resolution)
        new_width = add_left + self.width + add_right
        new_height = add_bottom + self.height + add_top

        new_data = [-1] * (new_width * new_height)
        for row in range(self.height):
            for col in range(self.width):
                new_index = (row + add_bottom) * new_width + (col + add_left)
                new_data[new_index] = self.data[row * self.width + col]
        new_origin_x = self.origin_x - add_left * self.resolution
        new_origin_y = self.origin_y - add_bottom * self.resolution
        return GridMap(new_width, new_height, self.resolution,
                       new_origin_x, new_origin_y, new_data)
