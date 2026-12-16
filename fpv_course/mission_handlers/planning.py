from typing import TYPE_CHECKING

from ..flight_test.flight_state import FlightState
from ..flight_test.handlers.handler import FlightStateHandler

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class PlanningHandler(FlightStateHandler):

    def __init__(self, is_replan):
        self.is_replan = is_replan

    def handle(self, node: 'MissionNode') -> None:
        now = node.now()
        node.stop()
        if node.mission.is_finished():
            node.get_logger().info('All waypoints reached, landing')
            node.state = FlightState.LANDING
            return
        if node.replan_timer.start_time is None:
            node.replan_timer.start(now)
        if not node.plan_to_current_target(self.is_replan):
            front = node.front_distance()
            if front is not None and front < node.obstacle_stop_distance:
                node.publish_velocity(-0.2, 0.0)
            return
        node.replan_timer.stop()
        if not self.is_replan:
            node.segment_timer.start(now)
        node.state = FlightState.FOLLOWING
