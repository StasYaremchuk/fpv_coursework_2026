import math
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


from .flight_test.flight_state import FlightState
from .flight_test.flight_test_node import FlightTestNode
from .follower import PathFollower, yaw_from_quaternion
from .grid_map import GridMap
from .metrics import MissionMetrics
from .mission import Mission
from .mission_handlers import MISSION_HANDLERS
from .path_tools import cells_to_world, count_moves, count_turns, path_length, smooth_path
from .planner import make_planner
from .safety import DataWatchdog, min_range_in_sector, path_is_blocked, Timer
from .frames import map_to_odom, odom_to_map, offset_from_poses

SCAN_OBSTACLE_RANGE = 2.0

AIRBORNE_STATES = [
    FlightState.CLIMBING,
    FlightState.PLANNING,
    FlightState.FOLLOWING,
    FlightState.REPLANNING,
]


class MissionNode(FlightTestNode):

    def __init__(self):
        super().__init__('mission_node')
        self.route_deltas = self.param('route_deltas', [0.0])
        self.safety_margin = self.param('safety_margin', 0.6)
        self.max_speed = self.param('max_speed', 0.5)
        self.waypoint_tolerance = self.param('waypoint_tolerance', 0.2)
        self.smoothing = self.param('smoothing', 'until_stable')
        self.planner_code = self.param('planner', 'D')
        self.TAKEOFF_ALTITUDE = self.param('takeoff_altitude', 2.0)
        max_yaw_rate = self.param('max_yaw_rate', 0.6)
        yaw_tolerance = self.param('yaw_tolerance', 0.25)
        path_point_radius = self.param('path_point_radius', 0.3)
        unknown_cell_cost = self.param('unknown_cell_cost', 5.0)
        self.obstacle_stop_distance = self.param('obstacle_stop_distance', 0.4)
        self.obstacle_sector_deg = self.param('obstacle_sector_deg', 30.0)
        self.map_update_period = self.param('map_update_period', 1.0)
        self.planning_padding = self.param('planning_padding', 3.0)
        data_timeout = self.param('data_timeout', 3.0)
        self.results_dir = self.param('results_dir', '~/fpv_results')
        self.run_name = self.param('run_name', 'run')

        self.mission = Mission(self.route_deltas, self.waypoint_tolerance)
        self.planner = make_planner(self.planner_code, unknown_cell_cost)
        self.follower = PathFollower(self.max_speed, max_yaw_rate, yaw_tolerance,
                                     path_point_radius)
        self.metrics = MissionMetrics()
        self.watchdog = DataWatchdog(['odometry', 'scan', 'map'], data_timeout)
        self.takeoff_timer = Timer(self.param('takeoff_timeout', 60.0))
        self.segment_timer = Timer(self.param('segment_timeout', 120.0))
        self.replan_timer = Timer(self.param('replan_timeout', 10.0))
        self.mission_timer = Timer(self.param('mission_timeout', 900.0))

        self.scan = None
        self.map_msg = None
        self.grid = None
        self.grid_source = None
        self.grid_time = 0.0
        self.emergency_active = False
        self.last_offset = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.scan_subscription = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, 10)
        self.path_publisher = self.create_publisher(Path, '/mission/path', 10)
        self._handlers = MISSION_HANDLERS
        self.get_logger().info(
            f'Mission: {len(self.mission.deltas)} waypoints, planner {self.planner_code}, '
            f'margin {self.safety_margin} m, speed {self.max_speed} m/s')

    def param(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def odometry_callback(self, message):
        self.odometry = message
        self.watchdog.update('odometry', self.now())
        if self.state in AIRBORNE_STATES:
            position = message.pose.pose.position
            self.metrics.add_position(position.x, position.y)

    def scan_callback(self, message):
        self.scan = message
        self.watchdog.update('scan', self.now())
        if self.state in AIRBORNE_STATES:
            distance = min_range_in_sector(message.ranges, message.angle_min,
                                           message.angle_increment, math.pi,
                                           message.range_min, message.range_max)
            self.metrics.add_lidar_distance(distance)

    def map_callback(self, message):
        self.map_msg = message
        self.watchdog.update('map', self.now())

    def services_ready(self):
        if not super().services_ready():
            return False
        if self.odometry is None or self.scan is None or self.map_msg is None:
            return False
        return self.map_offset() is not None

    def pose(self):
        position = self.odometry.pose.pose.position
        q = self.odometry.pose.pose.orientation
        return position.x, position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def map_offset(self):
        if self.odometry is None:
            return None
        stamp = Time.from_msg(self.odometry.header.stamp)
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', stamp)
        except TransformException:
            return self.last_offset
        t = transform.transform.translation
        q = transform.transform.rotation
        map_yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        x, y, yaw = self.pose()
        self.last_offset = offset_from_poses(t.x, t.y, map_yaw, x, y, yaw)
        return self.last_offset

    def scan_points_map(self):
        offset = self.map_offset()
        if self.scan is None or offset is None:
            return []
        tx, ty, tyaw = offset
        x, y, yaw = self.pose()
        mx, my = odom_to_map(x, y, tx, ty, tyaw)
        s = self.scan
        points = []
        for i in range(len(s.ranges)):
            r = s.ranges[i]
            if math.isnan(r) or r < s.range_min or r > SCAN_OBSTACLE_RANGE:
                continue
            angle = yaw + tyaw + s.angle_min + i * s.angle_increment
            points.append((mx + r * math.cos(angle), my + r * math.sin(angle)))
        return points

    def get_grid(self):
        if self.map_msg is None:
            return None
        now = self.now()
        is_new = self.grid_source is not self.map_msg
        if self.grid is None or (is_new and now - self.grid_time >= self.map_update_period):
            start = time.perf_counter()
            grid = GridMap.from_msg(self.map_msg)
            grid.mark_occupied(self.scan_points_map())
            self.grid = grid.inflated(self.safety_margin)
            self.grid_source = self.map_msg
            self.grid_time = now
            spent = (time.perf_counter() - start) * 1000
            self.get_logger().info(f'Map inflated in {spent:.0f} ms')
        return self.grid

    def plan_to_current_target(self, is_replan):
        grid = self.get_grid()
        offset = self.map_offset()
        if grid is None or offset is None or self.odometry is None:
            return False
        tx, ty, tyaw = offset
        x, y, _ = self.pose()
        goal = self.mission.current_target()
        start_map = odom_to_map(x, y, tx, ty, tyaw)
        goal_map = odom_to_map(goal[0], goal[1], tx, ty, tyaw)
        grid = grid.expanded([start_map, goal_map], self.planning_padding)
        start_cell = grid.world_to_cell(start_map[0], start_map[1])
        goal_cell = grid.world_to_cell(goal_map[0], goal_map[1])
        if grid.in_bounds(goal_cell[0], goal_cell[1]):
            if grid.is_occupied(goal_cell[0], goal_cell[1]):
                self.get_logger().warn('Waypoint is inside the safety margin of an obstacle')
        start = time.perf_counter()
        result = self.planner.plan(grid, start_cell, goal_cell)
        time_ms = (time.perf_counter() - start) * 1000
        if len(result.path) == 0:
            self.get_logger().warn(
                f'No path to waypoint {self.mission.index + 1}, expanded {result.expanded}')
            return False

        cells = smooth_path(grid, result.path, self.smoothing)
        map_points = cells_to_world(grid, cells)
        map_points[-1] = goal_map
        odom_points = []
        for mx, my in map_points:
            odom_points.append(map_to_odom(mx, my, tx, ty, tyaw))
        self.follower.set_path(odom_points)
        self.publish_path(map_points)

        straight, diagonal = count_moves(result.path)
        length = path_length(map_points)
        self.metrics.add_plan(self.mission.index, is_replan, length, time_ms, result.expanded,
                              straight, diagonal, count_turns(map_points))
        self.get_logger().info(
            f'Path to waypoint {self.mission.index + 1}: {length:.2f} m, '
            f'{len(map_points)} points, {time_ms:.0f} ms, {result.expanded} cells')
        return True

    def publish_path(self, points):
        message = Path()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = float(self.TAKEOFF_ALTITUDE)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_publisher.publish(message)

    def publish_velocity(self, speed, yaw_rate):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_link'
        command.twist.linear.x = float(speed)
        command.twist.angular.z = float(yaw_rate)
        self.cmd_vel_publisher.publish(command)

    def stop(self):
        self.publish_velocity(0.0, 0.0)

    def front_distance(self):
        if self.scan is None:
            return None
        s = self.scan
        return min_range_in_sector(s.ranges, s.angle_min, s.angle_increment,
                                   math.radians(self.obstacle_sector_deg),
                                   s.range_min, s.range_max)

    def path_blocked(self):
        grid = self.get_grid()
        offset = self.map_offset()
        if grid is None or offset is None or not self.follower.has_path():
            return False
        tx, ty, tyaw = offset
        x, y, _ = self.pose()
        start = odom_to_map(x, y, tx, ty, tyaw)
        points = []
        for px, py in self.follower.remaining_points():
            points.append(odom_to_map(px, py, tx, ty, tyaw))
        return path_is_blocked(grid, start, points, self.safety_margin)

    def safety_problem(self):
        now = self.now()
        if self.status is None or not self.status.armed:
            return 'drone disarmed unexpectedly'
        missing = self.watchdog.missing(now)
        if len(missing) > 0:
            return 'no data: ' + ', '.join(missing)
        if self.mission_timer.expired(now):
            return 'mission timeout'
        if self.takeoff_timer.expired(now):
            return 'takeoff timeout'
        if self.segment_timer.expired(now):
            return 'waypoint timeout'
        if self.replan_timer.expired(now):
            return 'no path found in time'
        return None

    def control_loop(self):
        if self.state in AIRBORNE_STATES:
            problem = self.safety_problem()
            if problem is not None:
                self.emergency(problem)
                return
        super().control_loop()

    def emergency(self, reason):
        self.get_logger().error(f'Emergency landing: {reason}')
        self.metrics.end_reason = reason
        self.emergency_active = True
        self.stop()
        self.takeoff_timer.stop()
        self.segment_timer.stop()
        self.replan_timer.stop()
        self.mission_timer.stop()
        self.request_in_progress = False
        self.state = FlightState.LANDING

    def fail(self, message):
        if self.state in AIRBORNE_STATES and not self.emergency_active:
            self.emergency(message)
            return
        self.metrics.end_reason = message
        super().fail(message)

    def finish(self):
        try:
            self.stop()
        except Exception:
            pass
        self.metrics.end_time = self.now()
        self.metrics.waypoint_results = self.mission.results
        self.metrics.success = (self.state == FlightState.FINISHED
                                and self.mission.is_finished()
                                and not self.emergency_active)
        if self.metrics.end_reason == '':
            if self.metrics.success:
                self.metrics.end_reason = 'mission completed'
            else:
                self.metrics.end_reason = 'stopped'
        params = {
            'planner': self.planner_code,
            'safety_margin': self.safety_margin,
            'max_speed': self.max_speed,
            'waypoint_tolerance': self.waypoint_tolerance,
            'smoothing': self.smoothing,
        }
        self.metrics.save(self.results_dir, self.run_name, params)
        self.get_logger().info(f'Results saved: {self.metrics.summary()}')
