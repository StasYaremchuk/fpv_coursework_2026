from typing import TYPE_CHECKING

from ..flight_test.flight_state import FlightState
from ..flight_test.handlers.handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class ClimbingHandler(FlightStateHandler):

    def handle(self, node: 'MissionNode') -> None:
        now = node.now()
        if node.state == FlightState.HOVERING:
            node.metrics.start_time = now
            node.takeoff_timer.start(now)
            node.mission_timer.start(now)
            node.state = FlightState.CLIMBING
            return
        if node.odometry is None:
            return
        altitude = node.odometry.pose.pose.position.z
        if altitude < node.TAKEOFF_ALTITUDE * 0.9:
            return
        node.takeoff_timer.stop()
        x, y, _ = node.pose()
        node.mission.set_start(x, y)
        node.get_logger().info(f'Altitude {altitude:.2f} m reached, start ({x:.2f}, {y:.2f})')
        for i in range(len(node.mission.waypoints)):
            wx, wy = node.mission.waypoints[i]
            node.get_logger().info(f'Waypoint {i + 1}: ({wx:.2f}, {wy:.2f})')
        node.state = FlightState.PLANNING
