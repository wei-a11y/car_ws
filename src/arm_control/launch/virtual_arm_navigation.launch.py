# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Compose existing navigation/task with the selected Mock or external SO101 arm."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import SetParametersFromFile, SetRemap


def validate_backend(context):
    if LaunchConfiguration('arm_backend').perform(context) == 'so101':
        if LaunchConfiguration('arm_task').perform(context) != 'open_door':
            raise ValueError('SO101 requires arm_task:=open_door; '
                             'align/fixed_grasp use the existing Mock arm')
        if LaunchConfiguration('start_sim').perform(context).lower() != 'false':
            raise ValueError('SO101 requires start_sim:=false; '
                             'do not mix the real arm with Gazebo')
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('arm_control'))
    bringup = Path(get_package_share_directory('bringup'))
    task = Path(get_package_share_directory('task'))
    door = PythonExpression(["'", LaunchConfiguration('arm_task'), "' != 'fixed_grasp'"])
    so101 = PythonExpression(["'", LaunchConfiguration('arm_backend'), "' == 'so101'"])
    return LaunchDescription([
        DeclareLaunchArgument('arm_backend', default_value='so101', choices=['mock', 'so101']),
        DeclareLaunchArgument('arm_task', default_value='open_door',
                              choices=['align', 'open_door', 'fixed_grasp']),
        # Keep the navigation entry's existing real-base default explicit.
        DeclareLaunchArgument('start_sim', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'bridge_params_file',
            default_value=str(share / 'config/so101_open_door_server.yaml')),
        OpaqueFunction(function=validate_backend),
        GroupAction([
            SetParametersFromFile(str(share / 'config/joint_state_sources.yaml'),
                                  condition=UnlessCondition(so101)),
            # Node-qualified: Safety Gate must continue to subscribe to /cmd_vel_raw.
            SetRemap(src='dwa_controller:/cmd_vel_raw', dst='/task/arrival/navigation_cmd',
                     condition=IfCondition(door)),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(bringup / 'launch/navigation.launch.py'))),
        ]),
        DeclareLaunchArgument('open_door_after_align', default_value='true',
                              choices=['true', 'false'],
                              description='Trigger existing OPEN_DOOR after two-stage alignment'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch/virtual_arm.launch.py')),
            condition=UnlessCondition(so101),
            launch_arguments={'virtual_home_config': PythonExpression([
                "'", str(share / 'config/open_door.yaml'), "' if '",
                LaunchConfiguration('arm_task'), "' == 'align' else ''"])}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            [str(task / 'launch') + '/', PythonExpression([
                "'nav_align.launch.py' if '", LaunchConfiguration('arm_task'),
                "' == 'align' else ('nav_open_door.launch.py' if '",
                LaunchConfiguration('arm_task'),
                "' == 'open_door' else 'nav_grasp.launch.py')"])]),
            launch_arguments={
                'arm_backend': LaunchConfiguration('arm_backend'),
                'bridge_params_file': LaunchConfiguration('bridge_params_file'),
            }.items()),
    ])
