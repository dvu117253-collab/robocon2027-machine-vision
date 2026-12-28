#!/usr/bin/env python3
"""One-shot setup for the local Gazebo navigation overlay, not real hardware."""
import argparse
import math
import time

TRAVEL_POSITION = .12  # Relative to the original lift joint zero; metres.
TRAVEL_MIN = .09
LIFT_MAX = .97
SLIDE_COMPACT = 0.0
SLIDE_EXTENDED = .225  # Navigation travel, not maximum reach.
SLIDE_PICK_MAX = .73


def joint_position(msg, robot, joint):
    try:
        value=msg.position[msg.name.index(f'{robot}/{joint}')]
    except (ValueError, IndexError, AttributeError):
        return None
    return float(value) if math.isfinite(value) else None


def lift_position(msg, robot):
    return joint_position(msg, robot, 'lift_joint')


def slide_position(msg, robot):
    return joint_position(msg, robot, 'gripper_slide_joint')


def is_travel_position(position):
    return position is not None and TRAVEL_MIN <= position <= LIFT_MAX+.005


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot',choices=['robot1','robot2'],required=True)
    parser.add_argument('--slide-position',type=float,choices=[SLIDE_COMPACT,SLIDE_EXTENDED],default=SLIDE_COMPACT)
    args=parser.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64MultiArray

    rclpy.init(args=[])
    node=rclpy.create_node('park_lift_'+args.robot,namespace=args.robot)
    measured=None
    slide=None
    good_since=None
    last_feedback=None
    def receive(msg):
        nonlocal measured,slide,last_feedback
        measured=lift_position(msg,args.robot)
        slide=slide_position(msg,args.robot)
        last_feedback=time.monotonic()
    subscription=node.create_subscription(JointState,f'/{args.robot}/joint_states',receive,qos_profile_sensor_data)
    publisher=node.create_publisher(Float64MultiArray,f'/{args.robot}/lift_position_controller/commands',10)
    slide_pub=node.create_publisher(Float64MultiArray,f'/{args.robot}/gripper_slide_controller/commands',10)
    deadline=time.monotonic()+40.
    last_publish=0.
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.10)
            now=time.monotonic()
            if (measured is not None and last_feedback is not None and now-last_feedback<.5
                    and slide is not None and publisher.get_subscription_count()>0 and slide_pub.get_subscription_count()>0):
                if now-last_publish>=.2:
                    publisher.publish(Float64MultiArray(data=[TRAVEL_POSITION]))
                    # Never retract/extend a gripper through the chassis at a low lift height.
                    if is_travel_position(measured):
                        slide_pub.publish(Float64MultiArray(data=[args.slide_position]))
                    last_publish=now
                if abs(measured-TRAVEL_POSITION)<=.015 and abs(slide-args.slide_position)<=.005:
                    if good_since is None:good_since=now
                    if now-good_since>=.5:
                        node.get_logger().info(f'Lift parked: {measured:.3f} m; gripper slide: {slide:.3f} m')
                        return 0
                else:
                    good_since=None
            else:
                good_since=None
        node.get_logger().error(f'Lift/slide setup not verified; lift={measured!r}, slide={slide!r}. Startup blocked.')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
