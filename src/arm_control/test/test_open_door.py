# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Exercise the independent OPEN_DOOR sequence, failures, and standalone Mock TF."""
from collections import deque
from contextlib import contextmanager
import itertools
import os
from pathlib import Path
import re
import runpy
import signal
import subprocess
import threading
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
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
import yaml

from arm_control.description import ARM_JOINTS, GRIPPER_JOINTS, joint_bounds


SOURCE = Path(__file__).resolve().parents[1]
URDF = SOURCE.parent / 'urdf/urdf/car_urdf.urdf'
MODULE = runpy.run_path(str(SOURCE / 'scripts/open_door_test'))
SEQUENCE = MODULE['SEQUENCE']
DOMAINS = itertools.count(180 + os.getpid() % 10)


def config():
    data = yaml.safe_load((SOURCE / 'config/open_door.yaml').read_text())
    data['execution']['execution_timeout_margin_sec'] = 0.25
    data['execution']['controller_wait_sec'] = 3.0
    for section in ('poses', 'gripper'):
        for step in data[section].values():
            step['duration_sec'] = 0.25
    return data


def write_config(tmp_path, data):
    path = tmp_path / 'open_door.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def command(path):
    executable = Path(get_package_prefix('arm_control')) / 'lib/arm_control/open_door_test'
    return [str(executable), '--config', str(path)]


def pump(executor, condition, timeout=15):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)
    assert condition(), 'Timed out waiting for OPEN_DOOR'


def test_default_config_full_groups_limits_and_open_gripper_at_end():
    steps, timing = MODULE['load_steps'](SOURCE / 'config/open_door.yaml', joint_bounds(URDF))
    assert tuple(step[0] for step in steps) == SEQUENCE
    assert len(steps) == 8
    assert steps[0][3] == steps[-1][3]
    assert steps[1][3] == steps[6][3] == [-0.025, -0.025]
    assert steps[3][3] != steps[5][3]
    for name, controller, joints, positions, duration in steps:
        expected = GRIPPER_JOINTS if name in ('OPEN', 'CLOSE') else ARM_JOINTS
        assert joints == expected
        assert len(positions) == len(expected)
        assert duration > 0
    assert all(value > 0 for value in timing.values())


@pytest.mark.parametrize('change', [
    'missing', 'short', 'nan', 'outside', 'bool', 'duration', 'sequence', 'timing'])
def test_invalid_config_rejected_before_any_action(tmp_path, change):
    data = config()
    entry = data['poses']['RETRACT']
    if change == 'missing':
        data['poses'].pop('RETRACT')
    elif change == 'short':
        entry['positions'] = [0.0]
    elif change == 'duration':
        entry['duration_sec'] = 0.0
    elif change == 'sequence':
        data['sequence'].remove('PULL_DOOR')
    elif change == 'timing':
        data['execution']['response_timeout_sec'] = float('inf')
    else:
        entry['positions'][0] = {'nan': float('nan'), 'outside': 99.0, 'bool': True}[change]
    path = write_config(tmp_path, data)
    with pytest.raises(ValueError):
        MODULE['load_steps'](path, joint_bounds(URDF))
    result = subprocess.run(command(path), capture_output=True, text=True, timeout=5)
    assert result.returncode == 2, result.stdout + result.stderr
    assert 'START HOME' not in result.stdout + result.stderr


class Peers(Node):
    def __init__(self, mode):
        super().__init__('open_door_peers')
        self.mode, self.requests = mode, []
        self.release = threading.Event()
        self.cancelled = False
        self.create_service(ListControllers, '/virtual_arm/controller_manager/list_controllers',
                            self.list_controllers)
        self.group = ReentrantCallbackGroup()
        self.servers = [ActionServer(
            self, FollowJointTrajectory, f'/virtual_arm/{name}/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.accept,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=self.group) for name in ('arm_controller', 'gripper_controller')]

    def list_controllers(self, request, response):
        response.controller = [ControllerState(name=name, state='active') for name in (
            'arm_controller', 'gripper_controller')]
        return response

    def accept(self, request):
        name = SEQUENCE[len(self.requests)]
        self.requests.append((name, request.trajectory))
        return GoalResponse.REJECT if self.mode == 'reject' and name == 'PULL_DOOR' else (
            GoalResponse.ACCEPT)

    def execute(self, handle):
        name = self.requests[-1][0]
        result = FollowJointTrajectory.Result()
        if ((self.mode == 'success' and name == 'REACH_RING') or
                (self.mode in ('timeout', 'interrupt') and name == 'PULL_DOOR')):
            deadline = time.monotonic() + 5
            while (not self.release.is_set() and not handle.is_cancel_requested and
                   time.monotonic() < deadline):
                self.release.wait(0.01)
            if handle.is_cancel_requested:
                self.cancelled = True
                handle.canceled()
            elif self.release.is_set():
                handle.succeed()
            else:
                handle.abort()
        elif name == 'PULL_DOOR' and self.mode in ('abort', 'error_code'):
            result.error_code = result.GOAL_TOLERANCE_VIOLATED
            if self.mode == 'abort':
                handle.abort()
            else:
                handle.succeed()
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


@pytest.mark.parametrize('mode', [
    'success', 'reject', 'abort', 'error_code', 'timeout', 'interrupt'])
def test_sequence_waits_for_results_and_stops_on_failure(ros, tmp_path, mode):
    peers = Peers(mode)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(peers)
    data = config()
    try:
        with (tmp_path / 'actions.log').open('w') as log:
            process = subprocess.Popen(command(write_config(tmp_path, data)),
                                       stdout=log, stderr=subprocess.STDOUT)
            try:
                if mode == 'success':
                    pump(executor, lambda: len(peers.requests) == 4)
                    until = time.monotonic() + 0.15
                    while time.monotonic() < until:
                        executor.spin_once(timeout_sec=0.01)
                    assert len(peers.requests) == 4  # CLOSE must wait for REACH_RING's result.
                    peers.release.set()
                elif mode == 'interrupt':
                    pump(executor, lambda: len(peers.requests) == 6)
                    process.send_signal(signal.SIGINT)
                pump(executor, lambda: process.poll() is not None)
                output = (tmp_path / 'actions.log').read_text()
                assert process.returncode == (0 if mode == 'success' else 1), output
                expected = SEQUENCE if mode == 'success' else SEQUENCE[:6]
                assert tuple(name for name, _ in peers.requests) == expected, output
                for name, trajectory in peers.requests:
                    section = 'gripper' if name in ('OPEN', 'CLOSE') else 'poses'
                    group = GRIPPER_JOINTS if section == 'gripper' else ARM_JOINTS
                    assert trajectory.joint_names == list(group)
                    assert list(trajectory.points[0].positions) == data[section][name]['positions']
                assert peers.cancelled == (mode in ('timeout', 'interrupt'))
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
    finally:
        peers.release.set()
        executor.shutdown()
        for server in peers.servers:
            server.destroy()
        peers.destroy_node()


@contextmanager
def standalone_mock(tmp_path):
    with (tmp_path / 'standalone.log').open('w') as log:
        process = subprocess.Popen([
            'ros2', 'launch', 'arm_control', 'open_door_mock.launch.py', 'rviz:=false'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
            assert process.returncode == 0, (tmp_path / 'standalone.log').read_text()


def test_sequence_on_existing_mock_controllers_without_navigation_or_task(ros, tmp_path):
    node = rclpy.create_node('open_door_mock_test')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    states = deque(maxlen=1)
    node.create_subscription(JointState, '/virtual_arm/joint_states', states.append,
                             qos_profile_sensor_data)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    data = config()
    data['execution']['execution_timeout_margin_sec'] = 3.0
    try:
        with standalone_mock(tmp_path):
            pump(executor, lambda: bool(states) and buffer.can_transform(
                'base_footprint', 'arm_5_link', Time()))
            with (tmp_path / 'mock.log').open('w') as log:
                process = subprocess.Popen(command(write_config(tmp_path, data)),
                                           stdout=log, stderr=subprocess.STDOUT)
                try:
                    pump(executor, lambda: process.poll() is not None, timeout=20)
                    output = (tmp_path / 'mock.log').read_text()
                    assert process.returncode == 0, output
                    assert re.findall(r'\] DONE (\w+)', output) == list(SEQUENCE)
                    actual = dict(zip(states[-1].name, states[-1].position))
                    for joint, value in zip(ARM_JOINTS, data['poses']['RETRACT']['positions']):
                        assert actual[joint] == pytest.approx(value, abs=1e-4)
                    for joint, value in zip(GRIPPER_JOINTS, data['gripper']['OPEN']['positions']):
                        assert actual[joint] == pytest.approx(value, abs=1e-4)
                    assert actual['arm_base_joint'] == pytest.approx(0.0)
                    for topic in ('/joint_states', '/virtual_arm/joint_states',
                                  '/tf', '/tf_static'):
                        assert len(node.get_publishers_info_by_topic(topic)) == 1, topic
                    for topic in ('/cmd_vel', '/cmd_vel_raw', '/goal_pose', '/plan', '/odom'):
                        assert not node.get_publishers_info_by_topic(topic), topic
                    forbidden = {'planner', 'amcl', 'dwa_controller', 'safety_gate',
                                 'nav_grasp_task', 'fixed_grasp_server', 'move_group'}
                    names = {name for name, _ in node.get_node_names_and_namespaces()}
                    assert not forbidden.intersection(names)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait()
    finally:
        listener.unregister()
        executor.shutdown()
        node.destroy_node()
