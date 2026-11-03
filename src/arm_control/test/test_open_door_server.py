# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Service wrapper tests using the unchanged one-shot executable and ROS actions."""
from contextlib import contextmanager
import itertools
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger

from test_open_door import Peers, SEQUENCE, config, write_config


DOMAINS = itertools.count(100 + os.getpid() % 20)


def pump(executor, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert predicate(), 'Timed out waiting for grasp service'


class HeldPeers(Peers):
    def __init__(self):
        super().__init__('success')
        self.release.clear()

    def execute(self, handle):
        if self.requests[-1][0] == 'HOME':
            deadline = time.monotonic() + 6
            while (not self.release.is_set() and not handle.is_cancel_requested and
                   time.monotonic() < deadline):
                time.sleep(0.01)
            if handle.is_cancel_requested:
                self.cancelled = True
                handle.canceled()
                return FollowJointTrajectory.Result()
        return super().execute(handle)


@contextmanager
def server(tmp_path, config_file, *overrides):
    executable = Path(get_package_prefix('arm_control')) / 'lib/arm_control/open_door_server'
    with (tmp_path / 'server.log').open('w') as log:
        process = subprocess.Popen([
            str(executable), '--ros-args', '-p', f'config_file:={config_file}',
            '-p', 'execution_timeout_sec:=20.0', '-p', 'stop_timeout_sec:=3.0', *overrides],
            stdout=log, stderr=subprocess.STDOUT)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            assert process.returncode == 0, (tmp_path / 'server.log').read_text()


@pytest.fixture
def ros():
    os.environ['ROS_DOMAIN_ID'] = str(next(DOMAINS))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    try:
        yield
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize('mode', ['success_busy', 'failure', 'cancel', 'bad_config'])
def test_service_is_passive_serialized_and_returns_terminal_result(ros, tmp_path, mode):
    peers = HeldPeers() if mode in ('success_busy', 'cancel') else Peers('abort')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(peers)
    data = config()
    data['execution']['execution_timeout_margin_sec'] = 5.0
    path = write_config(tmp_path, data)
    if mode == 'bad_config':
        path = tmp_path / 'missing.yaml'
    grasp = peers.create_client(Trigger, '/arm/open_door')
    cancel = peers.create_client(Trigger, '/arm/cancel_open_door')
    try:
        with server(tmp_path, path):
            pump(executor, lambda: grasp.service_is_ready() and cancel.service_is_ready())
            end = time.monotonic() + 0.1
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.01)
            assert peers.requests == []  # Starting the service must never move the arm.
            pending = grasp.call_async(Trigger.Request())
            if mode in ('success_busy', 'cancel'):
                pump(executor, lambda: len(peers.requests) == 1)
                assert not pending.done()
                if mode == 'success_busy':
                    duplicate = grasp.call_async(Trigger.Request())
                    pump(executor, duplicate.done)
                    assert not duplicate.result().success
                    assert 'BUSY' in duplicate.result().message
                    assert len(peers.requests) == 1
                    peers.release.set()
                else:
                    cancellation = cancel.call_async(Trigger.Request())
                    pump(executor, cancellation.done)
                    assert cancellation.result().success
            pump(executor, pending.done)
            assert pending.result().success == (mode == 'success_busy')
            expected = (SEQUENCE if mode == 'success_busy' else
                        SEQUENCE[:6] if mode == 'failure' else
                        SEQUENCE[:1] if mode == 'cancel' else ())
            assert tuple(name for name, _ in peers.requests) == expected
            if mode == 'cancel':
                assert peers.cancelled
    finally:
        if isinstance(peers, HeldPeers):
            peers.release.set()
        executor.shutdown()
        for action_server in peers.servers:
            action_server.destroy()
        peers.destroy_node()
