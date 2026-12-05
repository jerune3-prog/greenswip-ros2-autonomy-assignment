#!/usr/bin/env python3
"""Launch file for Module B: Vision-based target tracking and velocity control."""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description():
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    vision_script = os.path.join(pkg_dir, 'Vision_control_starter.py')
    video_path = os.path.join(pkg_dir, 'sample_path.mp4')

    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                'python3',
                vision_script,
                '--ros-args',
                '-p',
                f'video_path:={video_path}',
            ],
            output='screen',
        ),
    ])
