"""노드 공통 main. 종료할 때 Ctrl-C 가 두 번 들어와도 traceback 이 나지 않게 한다"""
import rclpy
from rclpy.executors import ExternalShutdownException


def run(node_class):
    rclpy.init()
    node = None
    try:
        node = node_class()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()
