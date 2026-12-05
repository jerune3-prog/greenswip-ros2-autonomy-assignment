#!/usr/bin/env python3
"""Launch file for Module A: Mock sensors, complete TF tree, and EKF localization."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mock_sensors_script = os.path.join(pkg_dir, 'mock_sensors.py')
    ekf_config = os.path.join(pkg_dir, 'ekf_buggy.yaml')

    return LaunchDescription([
        # Start the provided mock sensor publisher (odom -> base_footprint -> base_link, /wheel/odom, /imu/data)
        ExecuteProcess(
            cmd=['python3', mock_sensors_script],
            output='screen',
        ),
        # Complete the TF tree: base_link -> imu_link so robot_localization can transform /imu/data
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf_publisher',
            arguments=[
                '--x', '0.0', '--y', '0.0', '--z', '0.05',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'imu_link',
            ],
            output='screen',
        ),
        # Start robot_localization EKF node with corrected configuration
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
        ),
    ])
