#!/usr/bin/env python3
"""Spawns the 2 robots of one team in the instructor's arena and runs the autonomous controllers.
  ros2 launch robocon2027_robots team.launch.py team:=red  gz_ip:=<IP of this machine>
The robots wait for the match start command (/competition/start, shown on /competition/scoreboard); start:=now starts immediately."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# same start positions as the instructor's launch file
START = {'robot_TR_red': (-5.15, -5.15, 0.0), 'robot_BR_red': (-4.35, -5.15, 0.0),
         'robot_TR_blue': (5.15, -5.15, 3.141592653589793), 'robot_BR_blue': (4.35, -5.15, 3.141592653589793)}


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context).strip()
    team, sensing = arg('team'), arg('percept') != 'gazebo'
    sensors = sensing or arg('sensors') == 'true'
    share = get_package_share_directory('robocon2027_robots')
    out = [SetEnvironmentVariable('GZ_PARTITION', arg('gz_partition'))]
    if arg('gz_ip'):
        out.append(SetEnvironmentVariable('GZ_IP', arg('gz_ip')))
    for ns in (f'robot_TR_{team}', f'robot_BR_{team}'):
        x, y, yaw = START[ns]
        desc = ParameterValue(Command(['xacro ', os.path.join(share, 'urdf', f'{ns}.urdf.xacro'), f' prefix:={ns}/ robot_ns:={ns} robot_color:={team}',
                                       f' sensors:={"true" if sensors else "false"}']), value_type=str)
        out.append(Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=ns, output='screen',
                        parameters=[{'robot_description': desc, 'use_sim_time': True}], remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
        spawn = Node(package='ros_gz_sim', executable='create', name=f'{ns}_spawn', output='screen',
                     arguments=['-name', ns, '-topic', f'/{ns}/robot_description', '-x', str(x), '-y', str(y), '-z', '0.003', '-Y', str(yaw)])
        topics = [f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                  f'/{ns}/actuators@actuator_msgs/msg/Actuators]gz.msgs.Actuators']
        if sensors:
            topics += [f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', f'/{ns}/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                       f'/{ns}/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked', f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU']
        out.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'{ns}_bridge', arguments=topics, output='screen'))
        ctl = Node(package='robocon2027_robots', executable='robot_node', name=f'ctl_{ns}', output='screen', emulate_tty=True,
                   additional_env={'ROBOT': ns, 'START': arg('start'), 'PERCEPT': arg('percept')})
        if sensing:                                         # nhan biet: lidar 3D + camera
            out.append(Node(package='robocon2027_robots', executable='perceive_node', name=f'eye_{ns}', output='screen', emulate_tty=True, additional_env={'ROBOT': ns}))
        out.append(TimerAction(period=3.0, actions=[spawn]))
        out.append(RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[ctl])))
    # percept:=gazebo (chi de so sanh): chien thuat doc toa do that
    if not sensing:
        out.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'pose_bridge_{team}', output='log',
                    arguments=['/world/robocon2027/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('team', default_value='red', choices=['red', 'blue']),
        DeclareLaunchArgument('gz_partition', default_value='robocon2027'),
        DeclareLaunchArgument('gz_ip', default_value=''),
        DeclareLaunchArgument('percept', default_value='sensor', choices=['sensor', 'gazebo'], description='sensor: the robots see with lidar + camera + IMU; gazebo: read true positions (for comparison only)'),
        DeclareLaunchArgument('sensors', default_value='true', description='mount the sensors when percept:=gazebo'),
        DeclareLaunchArgument('start', default_value='topic', description="topic: wait for /competition/start; now: start immediately"),
        OpaqueFunction(function=setup)])
