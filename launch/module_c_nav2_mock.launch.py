#!/usr/bin/env python3
"""Launch file for Module C: Mock Nav2 server with completed Ackermann parameters."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    mock_server_script = os.path.join(pkg_dir, 'mock_nav2_server.py')
    params_file = os.path.join(pkg_dir, 'nav2_params_snippet.yaml')

    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'python3',
                mock_server_script,
                '--ros-args',
                '-p',
                f'params_file:={params_file}',
            ],
            output='screen',
        ),
    ])
