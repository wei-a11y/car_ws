# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Display a stationary robot with the existing virtual arm, without navigation/task."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('arm_control'))
    model = Path(get_package_share_directory('car_description')) / 'urdf/car_urdf.urdf'
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true',
                              description='Display the standalone Mock arm in RViz'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[{'robot_description': model.read_text(), 'use_sim_time': False}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', output='screen', arguments=[str(model)],
             parameters=[str(share / 'config/joint_state_sources.yaml')]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share / 'launch/virtual_arm.launch.py'))),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share / 'config/open_door.rviz')],
             parameters=[{'use_sim_time': False}]),
    ])
