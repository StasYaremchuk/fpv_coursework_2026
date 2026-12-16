from ..flight_test.flight_state import FlightState
from ..flight_test.handlers import HANDLERS
from .climbing import ClimbingHandler
from .following import FollowingHandler
from .planning import PlanningHandler

climbing = ClimbingHandler()

MISSION_HANDLERS = dict(HANDLERS)
MISSION_HANDLERS[FlightState.HOVERING] = climbing
MISSION_HANDLERS[FlightState.CLIMBING] = climbing
MISSION_HANDLERS[FlightState.PLANNING] = PlanningHandler(is_replan=False)
MISSION_HANDLERS[FlightState.REPLANNING] = PlanningHandler(is_replan=True)
MISSION_HANDLERS[FlightState.FOLLOWING] = FollowingHandler()
