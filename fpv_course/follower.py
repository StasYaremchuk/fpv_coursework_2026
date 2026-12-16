import math


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class PathFollower:
    def __init__(self, max_speed, max_yaw_rate, yaw_tolerance, point_radius):
        self.max_speed = max_speed
        self.max_yaw_rate = max_yaw_rate
        self.yaw_tolerance = yaw_tolerance
        self.point_radius = point_radius
        self.path = []
        self.index = 0

    def set_path(self, points):
        self.path = list(points)
        self.index = 0
        if len(self.path) > 1:
            self.index = 1

    def clear(self):
        self.path = []
        self.index = 0

    def has_path(self):
        return len(self.path) > 0

    def remaining_points(self):
        return self.path[self.index:]

    def compute(self, x, y, yaw):
        if not self.has_path():
            return 0.0, 0.0

        target = self.path[self.index]
        distance = math.dist((x, y), target)
        is_last = self.index == len(self.path) - 1
        if not is_last and distance <= self.point_radius:
            self.index += 1
            target = self.path[self.index]
            distance = math.dist((x, y), target)
            is_last = self.index == len(self.path) - 1

        target_yaw = math.atan2(target[1] - y, target[0] - x)
        yaw_error = normalize_angle(target_yaw - yaw)
        yaw_rate = yaw_error
        if yaw_rate > self.max_yaw_rate:
            yaw_rate = self.max_yaw_rate
        if yaw_rate < -self.max_yaw_rate:
            yaw_rate = -self.max_yaw_rate

        if abs(yaw_error) > self.yaw_tolerance:
            speed = 0.0
        elif is_last:
            speed = min(self.max_speed, distance)
        else:
            speed = self.max_speed
        return speed, yaw_rate
