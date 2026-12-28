"""Passive SLAM evaluation on an isolated TF stream; never competes with AMCL map->odom."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

ROOT = Path(__file__).resolve().parents[1]


def generate_launch_description():
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_eval', namespace='robot1', output='screen',
        parameters=[LaunchConfiguration('params_file')],
        remappings=[('/tf', 'slam_eval_tf'), ('/tf_static', 'tf_static'),
                    ('map', 'slam_eval_grid'), ('/map', '/robot1/slam_eval_grid'), ('map_metadata', 'slam_eval_metadata'), ('/map_metadata', '/robot1/slam_eval_metadata')],
    )
    activation = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(ROOT/'config/slam_eval.yaml')),
        activation, slam, configure,
    ])
