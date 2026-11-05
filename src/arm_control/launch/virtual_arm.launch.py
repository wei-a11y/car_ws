# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Virtual arm hardware only: reuse the active robot-state publisher."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from arm_control.description import virtual_arm_description


def launch_arm(context):
    share = Path(get_package_share_directory('arm_control'))
    description = Path(get_package_share_directory('car_description')) / 'urdf/car_urdf.urdf'
    manager = Node(
        package='controller_manager', executable='ros2_control_node',
        # Keep the executable's default name. An unscoped __node remap would
        # also rename the controller nodes loaded inside this process.
        namespace='virtual_arm', output='screen',
        parameters=[str(share / 'config/virtual_controllers.yaml'), {
            'robot_description': virtual_arm_description(
                description, share / 'config/initial_positions.yaml',
                LaunchConfiguration('virtual_home_config').perform(context)),
            'use_sim_time': False,
        }],
        # use_local_topics publishes under the broadcaster's private namespace.
        remappings=[('/virtual_arm/joint_state_broadcaster/joint_states',
                     '/virtual_arm/joint_states')])
    spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                   '--controller-manager', '/virtual_arm/controller_manager',
                   '--controller-manager-timeout', '30'])

    def spawned(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Virtual arm controller activation failed'))]
        return []

    return [
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=spawned)),
        manager, spawner,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('virtual_home_config', default_value='',
                              description='Optional existing HOME YAML for Mock initial state'),
        OpaqueFunction(function=launch_arm),
    ])
