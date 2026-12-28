"""Replaces the instructor's blue_team.launch.py: ros2 launch robocon2027_robots blue_team.launch.py gz_ip:=<IP of this machine>"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    f = os.path.join(get_package_share_directory('robocon2027_robots'), 'launch', 'team.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(f), launch_arguments={'team': 'blue'}.items())])
