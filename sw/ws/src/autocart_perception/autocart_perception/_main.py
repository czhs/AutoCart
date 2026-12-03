import rclpy
from rclpy.executors import ExternalShutdownException


def run(node_cls, args=None):
    rclpy.init(args=args)
    n = node_cls()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
