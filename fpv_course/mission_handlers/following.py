from typing import TYPE_CHECKING

from ..flight_test.flight_state import FlightState
from ..flight_test.handlers.handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class FollowingHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        x, y, yaw = node.pose()
        if node.mission.is_reached(x, y):
            node.stop()
            node.mission.advance(x, y)
            result = node.mission.results[-1]
            target = result['target']
            node.get_logger().info(
                f'Waypoint {node.mission.index} reached: target ({target[0]:.2f}, '
                f'{target[1]:.2f}), actual ({x:.2f}, {y:.2f}), error {result["error"]:.3f} m')
            node.follower.clear()
            node.segment_timer.stop()
            node.state = FlightState.PLANNING
            return

        speed, yaw_rate = node.follower.compute(x, y, yaw)
        front = node.front_distance()
        if speed > 0 and front is not None and front < node.obstacle_stop_distance:
            node.stop()
            node.grid = None
            node.get_logger().warn(f'Obstacle {front:.2f} m ahead, replanning')
            node.state = FlightState.REPLANNING
            return
        if node.path_blocked():
            node.stop()
            node.get_logger().warn('Path is blocked on the map, replanning')
            node.state = FlightState.REPLANNING
            return

        node.publish_velocity(speed, yaw_rate)
