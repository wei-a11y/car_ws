# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Compose navigation, virtual arm hardware, and the automatic grasp task."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import SetParametersFromFile, SetRemap


def generate_launch_description():
    share = Path(get_package_share_directory('arm_control'))
    bringup = Path(get_package_share_directory('bringup'))
    # This combined entry requires task; arm-only launch remains independent.
    task = Path(get_package_share_directory('task'))
    door = PythonExpression(["'", LaunchConfiguration('arm_task'), "' != 'fixed_grasp'"])
    return LaunchDescription([
        DeclareLaunchArgument('arm_task', default_value='align',
                              choices=['align', 'open_door', 'fixed_grasp']),
        GroupAction([
            SetParametersFromFile(str(share / 'config/joint_state_sources.yaml')),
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
            launch_arguments={'virtual_home_config': PythonExpression([
                "'", str(share / 'config/open_door.yaml'), "' if '",
                LaunchConfiguration('arm_task'), "' == 'align' else ''"])}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            [str(task / 'launch') + '/', PythonExpression([
                "'nav_align.launch.py' if '", LaunchConfiguration('arm_task'),
                "' == 'align' else ('nav_open_door.launch.py' if '",
                LaunchConfiguration('arm_task'),
                "' == 'open_door' else 'nav_grasp.launch.py')"])])),
    ])
