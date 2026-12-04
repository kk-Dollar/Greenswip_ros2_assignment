"""Module A: mock sensors + IMU static TF + robot_localization EKF + RViz2.

Run from the repository root:
    ros2 launch launch/module_a.launch.py
Reproduce the original (buggy) behaviour for comparison:
    ros2 launch launch/module_a.launch.py ekf_config:=config/ekf_buggy.yaml publish_imu_tf:=false
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def generate_launch_description():
    ekf_config = LaunchConfiguration('ekf_config')
    publish_imu_tf = LaunchConfiguration('publish_imu_tf')
    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('ekf_config', default_value=os.path.join(REPO, 'config', 'ekf.yaml')),
        DeclareLaunchArgument('publish_imu_tf', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # Fake wheel odometry (/wheel/odom) + IMU (/imu/data) + base_footprint->base_link TF.
        ExecuteProcess(
            cmd=['python3', os.path.join(REPO, 'scripts', 'mock_sensors.py')],
            output='screen',
        ),

        # FIX (TF helper): the IMU publishes in frame 'imu_link' but nothing told TF
        # where that frame is on the robot, so the EKF dropped every IMU message
        # ("Could not transform measurement into base_footprint. Ignoring...").
        # Assumed mounting: 0.10 m forward, 0.05 m above base_link, axes aligned
        # with the body (identity rotation, so IMU z-rate == robot yaw rate).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf',
            arguments=['--x', '0.10', '--y', '0.0', '--z', '0.05',
                       '--roll', '0', '--pitch', '0', '--yaw', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
            condition=IfCondition(publish_imu_tf),
        ),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_config],
            output='screen',
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(REPO, 'rviz', 'module_a.rviz')],
            condition=IfCondition(use_rviz),
        ),
    ])
