# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from arm_control.description import ARM_JOINTS, VIRTUAL_JOINTS, virtual_arm_description


SOURCE = Path(__file__).resolve().parents[1]
URDF = SOURCE.parent / 'urdf/urdf/car_urdf.urdf'
INITIAL = SOURCE / 'config/initial_positions.yaml'


def test_reuses_geometry_and_registers_only_virtual_manipulator():
    original = URDF.read_bytes()
    source = ET.fromstring(original)
    robot = ET.fromstring(virtual_arm_description(URDF, INITIAL))
    assert URDF.read_bytes() == original
    assert not robot.findall('gazebo')
    systems = robot.findall('ros2_control')
    assert len(systems) == 1
    assert systems[0].findtext('hardware/plugin') == 'mock_components/GenericSystem'
    joints = systems[0].findall('joint')
    assert {j.get('name') for j in joints} == set(VIRTUAL_JOINTS)
    for joint in joints:
        name = joint.get('name')
        assert ET.tostring(robot.find(f"joint[@name='{name}']")) == ET.tostring(
            source.find(f"joint[@name='{name}']"))
        assert [i.get('name') for i in joint.findall('state_interface')] == [
            'position', 'velocity']
        commands = [i.get('name') for i in joint.findall('command_interface')]
        assert commands == ([] if name == 'arm_base_joint' else ['position'])
    children = [j.find('child').get('link') for j in robot.findall('joint')]
    assert len(children) == len(set(children))
    for link in robot.findall('link'):
        assert ET.tostring(link) == ET.tostring(source.find(f"link[@name='{link.get('name')}']"))


@pytest.mark.parametrize('change', ['missing', 'wheel', 'nan', 'bool', 'outside'])
def test_initial_values_reject_missing_extra_and_invalid_joints(tmp_path, change):
    data = yaml.safe_load(INITIAL.read_text())
    initial = data['initial_positions']
    if change == 'missing':
        initial.pop('arm_1_joint')
    elif change == 'wheel':
        initial['L_wheel_joint'] = 0.0
    else:
        initial['arm_1_joint'] = {'nan': float('nan'), 'bool': True, 'outside': 99.0}[change]
    path = tmp_path / 'initial.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        virtual_arm_description(URDF, path)


def test_private_broadcaster_and_source_configuration():
    params = yaml.safe_load((SOURCE / 'config/virtual_controllers.yaml').read_text())
    assert params['/virtual_arm/joint_state_broadcaster']['ros__parameters']['use_local_topics']
    assert params['/virtual_arm/arm_controller']['ros__parameters']['joints'] == list(ARM_JOINTS)
    sources = yaml.safe_load((SOURCE / 'config/joint_state_sources.yaml').read_text())
    assert set(sources) == {'/joint_state_publisher'}
    assert sources['/joint_state_publisher']['ros__parameters']['source_list'] == [
        '/virtual_arm/joint_states']


def test_alignment_mock_initializes_from_existing_home():
    config = SOURCE / 'config/open_door.yaml'
    expected = yaml.safe_load(config.read_text())['poses']['HOME']['positions']
    robot = ET.fromstring(virtual_arm_description(URDF, INITIAL, config))
    actual = {j.get('name'): float(j.findtext("state_interface[@name='position']/param"))
              for j in robot.find('ros2_control').findall('joint')}
    assert [actual[j] for j in ARM_JOINTS] == expected
    original = yaml.safe_load(INITIAL.read_text())['initial_positions']
    assert all(actual[j] == original[j] for j in VIRTUAL_JOINTS if j not in ARM_JOINTS)


@pytest.mark.parametrize('positions', [[0.], [0., 0., 99., 0., 0.]])
def test_alignment_mock_rejects_invalid_home(tmp_path, positions):
    config = tmp_path / 'home.yaml'
    config.write_text(yaml.safe_dump({'poses': {'HOME': {'positions': positions}}}))
    with pytest.raises(ValueError):
        virtual_arm_description(URDF, INITIAL, config)
