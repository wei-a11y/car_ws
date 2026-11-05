# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Reuse source geometry, registering only virtual manipulator hardware."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


ARM_JOINTS = tuple(f'arm_{i}_joint' for i in range(1, 6))
GRIPPER_JOINTS = ('clamp_left_joint', 'clamp_right_joint')
VIRTUAL_JOINTS = ('arm_base_joint',) + ARM_JOINTS + GRIPPER_JOINTS


def joint_bounds(urdf_file):
    robot = ET.parse(urdf_file).getroot()
    bounds = {}
    for name in VIRTUAL_JOINTS:
        joint = robot.find(f"joint[@name='{name}']")
        expected = 'revolute' if name in ARM_JOINTS else 'prismatic'
        if joint is None or joint.get('type') != expected:
            raise ValueError(f'Expected {expected} joint {name}')
        limit = joint.find('limit')
        if limit is None:
            raise ValueError(f'Missing position bounds for {name}')
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
            raise ValueError(f'Invalid position bounds for {name}')
        bounds[name] = (lower, upper)
    return bounds


def virtual_arm_description(urdf_file, initial_positions_file, home_config=None):
    """
    Register virtual manipulator hardware without Gazebo or wheel interfaces.

    The slide has state interfaces only and remains at its initial position.
    Original geometry, joint axes and limits are preserved. Mock hardware does
    not model actuator effort/velocity; this is not a real-hardware description.
    """
    bounds = joint_bounds(urdf_file)
    initial = yaml.safe_load(Path(initial_positions_file).read_text())['initial_positions']
    if set(initial) != set(VIRTUAL_JOINTS):
        raise ValueError('Initial positions must contain exactly the eight virtual joints')
    if home_config:
        home = yaml.safe_load(Path(home_config).read_text())['poses']['HOME']['positions']
        if not isinstance(home, list) or len(home) != len(ARM_JOINTS):
            raise ValueError('HOME must contain five arm positions')
        initial.update(zip(ARM_JOINTS, home))
    robot = ET.parse(urdf_file).getroot()
    for tag in ('ros2_control', 'gazebo'):
        for element in robot.findall(tag):
            robot.remove(element)
    system = ET.SubElement(robot, 'ros2_control', name='VirtualArm', type='system')
    hardware = ET.SubElement(system, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'mock_components/GenericSystem'
    for name in VIRTUAL_JOINTS:
        value = initial[name]
        lower, upper = bounds[name]
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or
                not math.isfinite(value) or not lower <= value <= upper):
            raise ValueError(f'Invalid initial position for {name}')
        joint = ET.SubElement(system, 'joint', name=name)
        if name != 'arm_base_joint':
            ET.SubElement(joint, 'command_interface', name='position')
        position = ET.SubElement(joint, 'state_interface', name='position')
        ET.SubElement(position, 'param', name='initial_value').text = str(float(value))
        velocity = ET.SubElement(joint, 'state_interface', name='velocity')
        ET.SubElement(velocity, 'param', name='initial_value').text = '0.0'
    return ET.tostring(robot, encoding='unicode')
