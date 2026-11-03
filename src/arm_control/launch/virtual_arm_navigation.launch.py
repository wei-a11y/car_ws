# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Compose navigation, virtual arm hardware, and the automatic grasp task."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetParametersFromFile


def generate_launch_description():
    share = Path(get_package_share_directory('arm_control'))
    bringup = Path(get_package_share_directory('bringup'))
    # This combined entry requires task; arm-only launch remains independent.
    task = Path(get_package_share_directory('task'))
    return LaunchDescription([
        GroupAction([
            SetParametersFromFile(str(share / 'config/joint_state_sources.yaml')),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(bringup / 'launch/navigation.launch.py'))),
        ]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch/virtual_arm.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(task / 'launch/nav_grasp.launch.py'))),
    ])
