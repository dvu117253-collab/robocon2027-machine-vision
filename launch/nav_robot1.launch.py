"""Minimal Jazzy Nav2 stack, separated from mapping and from robot2 TF."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml

ROOT = Path(__file__).resolve().parents[1]
NS = 'robot1'
TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def generate_launch_description():
    source = LaunchConfiguration('params_file')
    localize = IfCondition(LaunchConfiguration('localize'))
    params = ParameterFile(RewrittenYaml(source_file=source, root_key=NS,
                                         param_rewrites={'use_sim_time': 'true'},
                                         convert_types=True), allow_substs=True)

    def server(package, executable, name, remaps=(), additional=(), condition=None):
        return Node(package=package, executable=executable, name=name,
                    namespace=NS, output='screen', parameters=[params, *additional],
                    remappings=TF_REMAPS + list(remaps), condition=condition)

    def manager(name, managed, condition=None, autostart=True):
        return Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                    namespace=NS, name=name, output='screen', parameters=[{
                        'use_sim_time': True, 'autostart': autostart,
                        'node_names': managed, 'bond_timeout': 4.0}], condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('localize', default_value='true', description='False: use a separately running SLAM Toolbox for online navigation'),
        DeclareLaunchArgument('navigation_autostart', default_value='true',
                              description='False: activate navigation with ManageLifecycleNodes after localization publishes TF'),
        DeclareLaunchArgument('localization_autostart', default_value='true', description='False: caller starts map_server/AMCL once DDS discovery has settled'),
        DeclareLaunchArgument('map', default_value=str(ROOT/'maps/robot1_map.yaml')),
        DeclareLaunchArgument('params_file', default_value=str(ROOT/'config/nav2_robot1.yaml')),
        server('nav2_map_server', 'map_server', 'map_server', additional=({'yaml_filename': LaunchConfiguration('map')},), condition=localize),
        server('nav2_amcl', 'amcl', 'amcl', condition=localize),
        manager('lifecycle_manager_localization', ['map_server','amcl'], condition=localize,
                autostart=ParameterValue(LaunchConfiguration('localization_autostart'), value_type=bool)),
        server('nav2_controller', 'controller_server', 'controller_server', [('cmd_vel','cmd_vel_nav')]),
        server('nav2_planner', 'planner_server', 'planner_server'),
        server('nav2_smoother', 'smoother_server', 'smoother_server'),
        server('nav2_behaviors', 'behavior_server', 'behavior_server', [('cmd_vel','cmd_vel_nav')]),
        server('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', [('cmd_vel','cmd_vel_nav')]),
        server('nav2_collision_monitor', 'collision_monitor', 'collision_monitor'),
        server('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        manager('lifecycle_manager_navigation', ['controller_server','planner_server',
            'smoother_server','behavior_server','velocity_smoother','collision_monitor','bt_navigator'],
            autostart=ParameterValue(LaunchConfiguration('navigation_autostart'), value_type=bool)),
    ])
