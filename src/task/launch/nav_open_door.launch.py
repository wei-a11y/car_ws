# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Run final yaw alignment and OPEN_DOOR against the remapped DWA navigation entry."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    task = Path(get_package_share_directory('task'))
    arm = Path(get_package_share_directory('arm_control'))
    so101 = PythonExpression(["'", LaunchConfiguration('arm_backend'), "' == 'so101'"])
    task_parameters = [LaunchConfiguration('params_file'),
                       LaunchConfiguration('yaw_params_file')]
    return LaunchDescription([
        DeclareLaunchArgument('arm_backend', default_value='so101', choices=['mock', 'so101']),
        DeclareLaunchArgument('params_file', default_value=str(task / 'config/nav_grasp.yaml')),
        DeclareLaunchArgument('yaw_params_file',
                              default_value=str(task / 'config/nav_open_door.yaml')),
        DeclareLaunchArgument('door_config', default_value=str(arm / 'config/open_door.yaml')),
        DeclareLaunchArgument(
            'bridge_params_file',
            default_value=str(arm / 'config/so101_open_door_server.yaml')),
        Node(package='arm_control', executable='open_door_server', output='screen',
             condition=UnlessCondition(so101),
             parameters=[str(arm / 'config/open_door_server.yaml'), {
                 'config_file': LaunchConfiguration('door_config')}]),
        Node(package='arm_control', executable='so101_open_door_server', output='screen',
             condition=IfCondition(so101),
             parameters=[LaunchConfiguration('bridge_params_file')]),
        Node(package='task', executable='nav_grasp_task', output='screen',
             condition=UnlessCondition(so101), parameters=task_parameters),
        Node(package='task', executable='nav_grasp_task', output='screen',
             condition=IfCondition(so101), parameters=task_parameters + [
                 str(task / 'config/nav_open_door_so101.yaml')]),
    ])
