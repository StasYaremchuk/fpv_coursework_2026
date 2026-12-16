import math


def odom_to_map(x, y, tx, ty, yaw):
    mx = tx + x * math.cos(yaw) - y * math.sin(yaw)
    my = ty + x * math.sin(yaw) + y * math.cos(yaw)
    return mx, my


def map_to_odom(x, y, tx, ty, yaw):
    dx = x - tx
    dy = y - ty
    ox = dx * math.cos(yaw) + dy * math.sin(yaw)
    oy = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return ox, oy


def offset_from_poses(map_x, map_y, map_yaw, odom_x, odom_y, odom_yaw):
    yaw = map_yaw - odom_yaw
    tx = map_x - (odom_x * math.cos(yaw) - odom_y * math.sin(yaw))
    ty = map_y - (odom_x * math.sin(yaw) + odom_y * math.cos(yaw))
    return tx, ty, yaw
