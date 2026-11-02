# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Validate fixed poses and exercise sequential success/failure over ROS actions."""
from collections import deque
import itertools
import os
from pathlib import Path
import runpy
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import yaml

from arm_control.description import ARM_JOINTS, GRIPPER_JOINTS, joint_bounds
from test_virtual_arm import running_stack


SOURCE = Path(__file__).resolve().parents[1]
SCRIPT = SOURCE / 'scripts/fixed_grasp_test'
URDF = SOURCE.parent / 'urdf/urdf/car_urdf.urdf'
MODULE = runpy.run_path(str(SCRIPT))
SEQUENCE = MODULE['SEQUENCE']
DOMAINS = itertools.count(150 + os.getpid() % 20)


def config():
    data = yaml.safe_load((SOURCE / 'config/fixed_grasp.yaml').read_text())
    data['execution_timeout_margin_sec'] = 0.3
    for section in ('poses', 'gripper'):
        for step in data[section].values():
            step['duration_sec'] = 0.25
    return data


def write_config(tmp_path, data):
    path = tmp_path / 'fixed_grasp.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def command(path):
    executable = Path(get_package_prefix('arm_control')) / 'lib/arm_control/fixed_grasp_test'
    return [str(executable), '--config', str(path)]


def test_default_config_uses_full_groups_and_valid_limits():
    steps, margin = MODULE['load_steps'](SOURCE / 'config/fixed_grasp.yaml', joint_bounds(URDF))
    assert tuple(step[0] for step in steps) == SEQUENCE
    assert margin > 0
    assert steps[0][3] == steps[-1][3]
    for name, controller, joints, positions, duration in steps:
        expected = GRIPPER_JOINTS if name in ('OPEN', 'CLOSE') else ARM_JOINTS
        assert joints == expected
        assert len(positions) == len(expected)
        assert duration > 0


@pytest.mark.parametrize('change', ['missing', 'short', 'nan', 'outside', 'bool', 'duration'])
def test_invalid_late_step_is_rejected_before_start(tmp_path, change):
    data = config()
    entry = data['poses']['RETRACT']
    if change == 'missing':
        data['poses'].pop('RETRACT')
    elif change == 'short':
        entry['positions'] = [0.0]
    elif change == 'duration':
        entry['duration_sec'] = 0.0
    else:
        entry['positions'][0] = {'nan': float('nan'), 'outside': 99.0, 'bool': True}[change]
    with pytest.raises(ValueError):
        MODULE['load_steps'](write_config(tmp_path, data), joint_bounds(URDF))


class Peers(Node):
    def __init__(self, mode):
        super().__init__('fixed_grasp_peers')
        self.mode = mode
        self.requests = []
        self.cancelled = False
        self.create_service(ListControllers, '/virtual_arm/controller_manager/list_controllers',
                            self.list_controllers)
        self.servers = []
        self.group = ReentrantCallbackGroup()
        for controller in ('arm_controller', 'gripper_controller'):
            self.servers.append(ActionServer(
                self, FollowJointTrajectory,
                f'/virtual_arm/{controller}/follow_joint_trajectory',
                execute_callback=self.execute, goal_callback=self.accept,
                cancel_callback=lambda handle: CancelResponse.ACCEPT,
                callback_group=self.group))

    def list_controllers(self, request, response):
        response.controller = [ControllerState(name=name, state='active') for name in (
            'arm_controller', 'gripper_controller')]
        return response

    def accept(self, request):
        name = SEQUENCE[len(self.requests)]
        self.requests.append((name, request.trajectory))
        if self.mode == 'reject' and name == 'FORWARD':
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        name = self.requests[-1][0]
        result = FollowJointTrajectory.Result()
        if name == 'FORWARD' and self.mode in ('abort', 'error_code'):
            result.error_code = result.GOAL_TOLERANCE_VIOLATED
            result.error_string = 'Injected controller failure'
            if self.mode == 'abort':
                handle.abort()
            else:
                handle.succeed()
        elif name == 'FORWARD' and self.mode == 'timeout':
            deadline = time.monotonic() + 5
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if handle.is_cancel_requested:
                self.cancelled = True
                handle.canceled()
            else:
                handle.abort()
        else:
            handle.succeed()
        return result


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = str(next(DOMAINS))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('mode', ['success', 'reject', 'abort', 'error_code', 'timeout'])
def test_sequence_waits_and_stops_at_first_failure(ros, tmp_path, mode):
    peers = Peers(mode)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(peers)
    path = write_config(tmp_path, config())
    try:
        with (tmp_path / 'sequence.log').open('w') as log:
            process = subprocess.Popen(command(path), stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 15
                while process.poll() is None and time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=0.02)
                assert process.poll() is not None, (tmp_path / 'sequence.log').read_text()
                output = (tmp_path / 'sequence.log').read_text()
                assert process.returncode == (0 if mode == 'success' else 1), output
                expected = SEQUENCE if mode == 'success' else SEQUENCE[:4]
                assert tuple(name for name, _ in peers.requests) == expected, output
                for name, trajectory in peers.requests:
                    section = 'gripper' if name in ('OPEN', 'CLOSE') else 'poses'
                    group = GRIPPER_JOINTS if section == 'gripper' else ARM_JOINTS
                    assert trajectory.joint_names == list(group)
                    assert list(trajectory.points[0].positions) == config()[section][name][
                        'positions']
                assert peers.cancelled == (mode == 'timeout')
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
    finally:
        executor.shutdown()
        for server in peers.servers:
            server.destroy()
        peers.destroy_node()


def test_fixed_sequence_on_real_mock_controllers(ros, tmp_path):
    node = rclpy.create_node('fixed_grasp_mock_test')
    states = deque(maxlen=1)
    node.create_subscription(JointState, '/virtual_arm/joint_states', states.append,
                             qos_profile_sensor_data)
    data = config()
    data['execution_timeout_margin_sec'] = 3.0
    path = write_config(tmp_path, data)
    try:
        with running_stack(tmp_path):
            with (tmp_path / 'fixed_mock.log').open('w') as log:
                process = subprocess.Popen(command(path), stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 20
                    while process.poll() is None and time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=0.02)
                    assert process.poll() is not None
                    output = (tmp_path / 'fixed_mock.log').read_text()
                    assert process.returncode == 0, output
                    assert states
                    actual = dict(zip(states[-1].name, states[-1].position))
                    for name, value in zip(ARM_JOINTS, data['poses']['RETRACT']['positions']):
                        assert actual[name] == pytest.approx(value, abs=1e-4)
                    for name in GRIPPER_JOINTS:
                        assert actual[name] == pytest.approx(0.0, abs=1e-4)
                    assert actual['arm_base_joint'] == pytest.approx(0.0)
                    messages = [line.split('] ')[-1] for line in output.splitlines()]
                    assert [message for message in messages if message.startswith('DONE ')] == [
                        f'DONE {name}' for name in SEQUENCE]
                    assert len(node.get_publishers_info_by_topic('/joint_states')) == 1
                    assert not node.get_publishers_info_by_topic('/cmd_vel')
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait()
    finally:
        node.destroy_node()
