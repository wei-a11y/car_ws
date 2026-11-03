# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Start the grasp service and single-goal task adapter against existing navigation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    task = Path(get_package_share_directory('task'))
    arm = Path(get_package_share_directory('arm_control'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(task / 'config/nav_grasp.yaml')),
        DeclareLaunchArgument('grasp_config', default_value=str(arm / 'config/fixed_grasp.yaml')),
        Node(package='arm_control', executable='fixed_grasp_server', output='screen',
             parameters=[str(arm / 'config/fixed_grasp_server.yaml'), {
                 'config_file': LaunchConfiguration('grasp_config')}]),
        Node(package='task', executable='nav_grasp_task', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
