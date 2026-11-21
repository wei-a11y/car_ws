# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Communication adapter only; the existing SO101 workspace owns its hardware."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('arm_control'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'bridge_params_file',
            default_value=str(share / 'config/so101_open_door_server.yaml')),
        Node(package='arm_control', executable='so101_open_door_server', output='screen',
             parameters=[LaunchConfiguration('bridge_params_file')]),
    ])
