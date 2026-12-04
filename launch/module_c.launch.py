"""Module C: mock Nav2 action server (reads config/nav2_params_snippet.yaml) + RViz2.

Run from the repository root:
    ros2 launch launch/module_c.launch.py
Then, in a second terminal, start the mission:
    python3 scripts/nav2_commander_task.py
And, during the mission, in a third terminal:
    ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(REPO, 'config', 'nav2_params_snippet.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),

        ExecuteProcess(
            cmd=['python3', os.path.join(REPO, 'scripts', 'mock_nav2_server.py'),
                 '--ros-args', '-p', ['params_file:=', LaunchConfiguration('params_file')]],
            output='screen',
        ),

        # TF helper: the mock publishes everything in 'map' but no node publishes TF, so RViz
        # would report "Fixed Frame [map] does not exist". Identity map->odom makes the frame known.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_static',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(REPO, 'rviz', 'module_c.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
