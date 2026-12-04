"""Module B: vision-to-control node on sample_path.mp4 (+ optional debug image viewer).

Run from the repository root:
    ros2 launch launch/module_b.launch.py
Then, in other terminals:
    ros2 topic echo /cmd_vel
    ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"
    ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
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
        DeclareLaunchArgument('video_path', default_value=os.path.join(REPO, 'media', 'sample_path.mp4')),
        DeclareLaunchArgument('viewer', default_value='true',
                              description='open rqt_image_view on /vision/debug_image'),

        ExecuteProcess(
            cmd=['python3', os.path.join(REPO, 'scripts', 'vision_control_starter.py'),
                 '--ros-args', '-p', ['video_path:=', LaunchConfiguration('video_path')]],
            output='screen',
        ),
        Node(
            package='rqt_image_view',
            executable='rqt_image_view',
            arguments=['/vision/debug_image'],
            condition=IfCondition(LaunchConfiguration('viewer')),
        ),
    ])
