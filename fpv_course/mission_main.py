import rclpy
from rclpy.executors import ExternalShutdownException

from .flight_test.flight_state import FlightState
from .mission_node import MissionNode


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and node.state not in (FlightState.FINISHED, FlightState.ERROR):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
