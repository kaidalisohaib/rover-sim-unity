"""Small shared helpers for the sim tool nodes."""
import rclpy
from rclpy.executors import ExternalShutdownException


def spin_node(node_factory, args=None):
    """rclpy.init, build the node, spin until Ctrl+C, clean up. Returns the node's exit code."""
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = node_factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
        # SIGTERM/SIGINT shut the context down while spinning: a normal stop, not an error
    finally:
        if node is not None:
            code = getattr(node, "exit_code", 0)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9
