# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Reuse two-stage alignment and optionally trigger the existing OPEN_DOOR service."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    task = Path(get_package_share_directory('task'))
    arm = Path(get_package_share_directory('arm_control'))
    trigger = LaunchConfiguration('open_door_after_align')
    return LaunchDescription([
        DeclareLaunchArgument('align_params_file', default_value=str(task / 'config/nav_align.yaml')),
        DeclareLaunchArgument('open_door_after_align', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('door_config', default_value=str(arm / 'config/open_door.yaml')),
        Node(package='arm_control', executable='open_door_server', output='screen',
             condition=IfCondition(trigger),
             parameters=[str(arm / 'config/open_door_server.yaml'), {
                 'config_file': LaunchConfiguration('door_config')}]),
        Node(package='task', executable='nav_grasp_task', output='screen', parameters=[
            str(task / 'config/nav_grasp.yaml'), str(task / 'config/nav_open_door.yaml'),
            LaunchConfiguration('align_params_file'), {
                'open_door_after_align': ParameterValue(trigger, value_type=bool),
                'operation_name': PythonExpression([
                    "'OPEN_DOOR' if '", trigger, "' == 'true' else 'ALIGN'"]),
            }]),
    ])
