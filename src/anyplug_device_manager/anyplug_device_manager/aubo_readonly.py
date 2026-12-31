"""Compatibility imports. AUBO transport now lives in arms/aubo/aubo_driver."""
from aubo_driver.telemetry import MODEL, TOPIC, JOINT_NAMES, sample, validate_sample


def main():
    import argparse
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from aubo_driver.node import AuboDriver
    parser = argparse.ArgumentParser()
    parser.add_argument("--address", required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = AuboDriver(address=args.address, controls=False)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
