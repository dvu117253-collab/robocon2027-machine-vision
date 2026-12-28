#!/usr/bin/env python3
"""Add the skid-steer turning-centre correction to wheel odometry.

The base does not turn about base_footprint: the real instantaneous centre of
rotation (ICR) lies ICR_X ahead of it, so turning at rate w also moves the base
sideways at -ICR_X*w. Plain differential odometry reports zero lateral speed.
ICR_X is calibrated offline (see FINAL_PROJECT.md); nothing here reads ground truth.
"""
ICR_X=.14  # metres; fits of four simulation runs gave 0.129-0.149


def lateral_velocity(yaw_rate,icr_x=ICR_X):return -icr_x*yaw_rate


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    rclpy.init(args=None);node=Node('odom_icr',namespace='robot1');rate=[None]
    pub=node.create_publisher(Odometry,'/robot1/wheel_odom_icr',20)
    def imu(m):rate[0]=m.angular_velocity.z
    def odom(m):
        if rate[0] is None:return
        m.twist.twist.linear.y=lateral_velocity(rate[0])
        c=list(m.twist.covariance);c[0]=max(c[0],1e-4);c[7]=4e-4;m.twist.covariance=c;pub.publish(m)
    subs=[node.create_subscription(Imu,'/robot1/imu',imu,qos_profile_sensor_data),node.create_subscription(Odometry,'/robot1/diff_drive_controller/odom',odom,qos_profile_sensor_data)]
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
