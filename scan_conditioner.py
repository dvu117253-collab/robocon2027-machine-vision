#!/usr/bin/env python3
"""Simulation-only SLAM scan adapter: retain no-return rays without false hits.

Gazebo gpu_lidar returns +Inf for a ray with no detected surface. Karto skips
such rays completely. Use the mapper's exact range threshold for known
no-return rays: Karto ray-traces them but does not mark an occupied endpoint.
Invalid (NaN/-Inf/below-minimum) readings are not interpreted as free space.
Raw /robot1/scan continues to feed AMCL, Nav2 and collision monitoring.
"""
import math


def condition_ranges(ranges, range_min, range_max, cap):
    if not (math.isfinite(cap) and range_min < cap < range_max):
        raise ValueError(f'SLAM scan cap {cap} must be inside ({range_min}, {range_max})')
    return [
        cap if (v == math.inf or (math.isfinite(v) and cap <= v <= range_max))
        else v
        for v in ranges
    ]


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node('slam_scan_conditioner', namespace='robot1')
    cap = node.declare_parameter('range_cap', 8.0).value
    publisher = node.create_publisher(LaserScan, '/robot1/slam_scan', 10)
    warned = False

    def callback(msg):
        nonlocal warned
        try:
            msg.ranges = condition_ranges(msg.ranges, msg.range_min, msg.range_max, cap)
        except ValueError as exc:
            if not warned:
                node.get_logger().error(str(exc))
                warned = True
            return
        publisher.publish(msg)

    subscription = node.create_subscription(LaserScan, '/robot1/scan', callback, qos_profile_sensor_data)
    node.get_logger().info(f'SLAM scan adapter: no-return rays capped at {cap:.2f} m; raw scan unchanged')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
