# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""ROS-only integration: fake SO101 services/state, never hardware or controllers."""
from contextlib import contextmanager
import itertools
import json
import os
from pathlib import Path
import sys
import time

import pytest
import rclpy
import yaml
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import Trigger

from arm_control.so101_door import DEFAULT_CONFIG, ExecutionTrace, So101OpenDoorServer


STAGES = ('OPEN', 'REACH', 'GRASP', 'PULL', 'RELEASE', 'RETURN', 'CLOSE')
EXPECTED = '/tmp/test/target_real_5A68011875.yaml'
DOMAINS = itertools.count(185 + os.getpid() % 10)


def pump(executor, predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.005)
    assert predicate(), 'Timed out in isolated SO101 communication test'


def spin_for(executor, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.005)


class FakeSo101(Node):
    """Publishes protocol events only; no trajectories, serial ports, or motors."""

    def __init__(self, *, config=EXPECTED, enabled=True, check_ok=True, start_ok=True):
        super().__init__('so101_moveit_door')
        self.declare_parameter('config_file', config)
        self.declare_parameter('enable_execution', enabled)
        self.declare_parameter('follower_namespace', 'follower')
        self.declare_parameter('target_file', '/tmp/test/real_target.yaml')
        self.declare_parameter('return_to_start', True)
        self.declare_parameter('pull_mode', 'hold')
        self.auto_plan = True
        self.planning = self.plan_ready = False
        self.check_ok, self.start_ok = check_ok, start_ok
        self.checks = self.starts = self.stops = 0
        self.start_hold = None
        self.defer_start_event = False
        self.stop_terminal = True
        self.publisher = self.create_publisher(
            String, '~/status', QoSProfile(
                depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        callbacks = ReentrantCallbackGroup()
        self.create_service(Trigger, '~/check', self.check, callback_group=callbacks)
        self.create_service(Trigger, '~/start', self.start, callback_group=callbacks)
        self.create_service(Trigger, '~/start_coordinated', self.start, callback_group=callbacks)
        self.create_service(Trigger, '~/stop', self.stop, callback_group=callbacks)
        self.events = []

    def emit(self, phase, stage=None):
        self.events.append((phase, stage))
        self.publisher.publish(String(data=json.dumps(dict(
            phase=phase, stage=stage, message='SYNTHETIC TEST: no physical action'))))

    def check(self, request, response):
        self.checks += 1
        response.success = self.check_ok
        response.message = 'Planning accepted (fake only)' if self.check_ok else 'Injected check failure'
        if self.check_ok:
            self.planning = True
            self.plan_ready = False
            self.emit('PLANNING')
            if self.auto_plan:
                self.plan_timer = self.create_timer(.03, self.planned)
        return response

    def planned(self):
        if hasattr(self, 'plan_timer'):
            self.plan_timer.cancel()
        if self.planning:
            self.planning = False
            self.plan_ready = True
            self.emit('PLANNED', 'OPEN')

    async def start(self, request, response):
        self.starts += 1
        assert self.plan_ready, 'Adapter started before MoveIt PLANNED'
        if self.start_ok and not self.defer_start_event:
            self.emit('PLANNING', 'OPEN')
            self.emit('WAIT_ACCEPT', 'OPEN')
        if self.start_hold is not None:
            await self.start_hold
        response.success = self.start_ok
        response.message = 'Accepted; not completion' if self.start_ok else 'Injected rejection'
        return response

    def stop(self, request, response):
        self.stops += 1
        self.planning = False
        self.emit('STOPPING', 'OPEN')
        self.emit('STOP_VERIFY', 'OPEN')
        if self.stop_terminal:
            self.emit('STOPPED', 'OPEN')
        response.success = True
        response.message = 'Stop requested; this response is not stop confirmation'
        return response

    def complete(self, executor):
        for index, stage in enumerate(STAGES):
            if index:
                self.emit('PLANNING', stage)
                self.emit('VALIDATING', stage)
                if stage in ('GRASP', 'CLOSE'):
                    self.emit('WAIT_SETTLE', stage)
                    self.emit('PLANNING', stage)
                    self.emit('VALIDATING', stage)
                self.emit('WAIT_ACCEPT', stage)
                spin_for(executor, 0.015)
            self.emit('EXECUTING', stage)
            spin_for(executor, 0.015)
            self.emit('VERIFY', stage)
            spin_for(executor, 0.015)
        self.emit('SUCCEEDED', 'CLOSE')


@contextmanager
def system(*, fake_options=None, bridge_options=None, with_task=False):
    """Each test has a separate DDS domain, localhost transport and only fake peers."""
    os.environ['ROS_DOMAIN_ID'] = str(next(DOMAINS))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    values = dict(use_sim_time=False, stop_hold_sec=0.08, goal_settle_sec=0.05,
                  tf_max_age_sec=0.3, odom_max_age_sec=0.2, input_timeout_sec=0.6,
                  planning_timeout_sec=1.0, navigation_timeout_sec=5.0,
                  grasp_timeout_sec=4.0, tick_period_sec=0.01,
                  grasp_service='/arm/open_door', cancel_service='/arm/cancel_open_door',
                  operation_name='OPEN_DOOR', final_yaw_enabled=with_task)
    args = ['--ros-args']
    for name, value in values.items():
        value = str(value).lower() if isinstance(value, bool) else str(value)
        args += ['-p', f'{name}:={value}']
    rclpy.init(args=args)
    fake = FakeSo101(**(fake_options or {}))
    settings = dict(expected_config_file=EXPECTED, rpc_timeout_sec=0.4,
                    execution_timeout_sec=2.0, stop_timeout_sec=0.4,
                    graph_timeout_sec=0.8, planning_timeout_sec=0.8)
    settings.update(bridge_options or {})
    bridge = So101OpenDoorServer(parameter_overrides=[
        Parameter(k, value=v) for k, v in settings.items()])
    client = Node('synthetic_so101_client')
    calls = {name: client.create_client(Trigger, service) for name, service in (
        ('open', '/arm/open_door'), ('coordinated', '/arm/open_door_coordinated'),
        ('cancel', '/arm/cancel_open_door'),
        ('check', '/so101_open_door_server/check'))}
    executor = SingleThreadedExecutor()
    nodes = [fake, bridge, client]
    task = peers = driver = None
    if with_task:
        task_source = Path(__file__).resolve().parents[2] / 'task'
        sys.path.insert(0, str(task_source))
        sys.path.insert(0, str(task_source / 'test'))
        from task_runtime.nav_grasp import NavGraspTask
        from test_nav_grasp import Peers
        from test_final_yaw import Driver
        calls['task_cancel'] = client.create_client(Trigger, '/task/nav_grasp/cancel')
        task, peers = NavGraspTask(), Peers(fake_grasp=False)
        driver = Driver(peers)
        nodes += [task, peers, driver]
    for node in nodes:
        executor.add_node(node)
    try:
        pump(executor, lambda: all(c.service_is_ready() for c in calls.values()) and
             fake.publisher.get_subscription_count() > 0)
        spin_for(executor, 0.08)
        yield fake, bridge, calls, executor, task, peers, driver
    finally:
        if fake.start_hold is not None and not fake.start_hold.done():
            fake.start_hold.set_result(None)
        # Release any intentionally unresolved operation only through fake STOPPED.
        if fake.starts:
            fake.emit('STOPPED', 'OPEN')
            spin_for(executor, 0.05)
        executor.shutdown(timeout_sec=1.0)
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def request(calls, name):
    return calls[name].call_async(Trigger.Request())


@pytest.mark.parametrize('stages', [STAGES, STAGES[:5]])
def test_grip_settling_and_replanning_preserve_stage_order(stages):
    trace = ExecutionTrace(stages)
    for stage in stages:
        if stage in ('GRASP', 'CLOSE'):
            before = trace.index
            for phase in ('WAIT_SETTLE', 'WAIT_SETTLE', 'PLANNING', 'VALIDATING',
                          'WAIT_SETTLE', 'PLANNING', 'VALIDATING'):
                trace.feed(phase, stage)
                assert trace.index == before and trace.terminal is None
        for phase in ('WAIT_ACCEPT', 'EXECUTING', 'VERIFY'):
            trace.feed(phase, stage)
    trace.feed('SUCCEEDED', stages[-1])
    assert trace.terminal == 'SUCCEEDED'


@pytest.mark.parametrize('completed_steps, stage', [
    (0, 'GRASP'), (3, 'REACH'), (6, 'CLOSE'), (7, 'GRASP'), (8, 'GRASP'),
])
def test_unexpected_settling_cannot_skip_or_interrupt_execution(completed_steps, stage):
    trace = ExecutionTrace()
    for phase, current_stage in trace.steps[:completed_steps]:
        trace.feed(phase, current_stage)
    with pytest.raises(ValueError, match='Unexpected MoveIt preparation'):
        trace.feed('WAIT_SETTLE', stage)


def test_startup_and_preflight_never_send_start_or_stop():
    with system() as (fake, bridge, calls, executor, *_):
        assert fake.starts == fake.stops == 0
        future = request(calls, 'check')
        pump(executor, future.done)
        assert future.result().success, future.result().message
        assert fake.checks == 1
        assert fake.starts == fake.stops == 0


def test_coordinated_open_keeps_current_request_past_budget_while_held():
    with system(bridge_options={'execution_timeout_sec': 0.65}) as (
            fake, bridge, calls, executor, *_):
        future = request(calls, 'coordinated')
        pump(executor, lambda: bridge.start_accepted)
        fake.emit('PAUSING', 'OPEN')
        fake.emit('PAUSED', 'OPEN')
        pump(executor, lambda: bridge.paused_since is not None)
        spin_for(executor, .70)
        assert not future.done() and not fake.stops
        fake.emit('RESUMING', 'OPEN')
        fake.emit('PLANNING', 'OPEN')
        fake.emit('WAIT_ACCEPT', 'OPEN')
        fake.complete(executor)
        pump(executor, future.done)
        assert future.result().success, future.result().message
        assert fake.starts == 1


def test_deployment_config_matches_current_default_and_plans_without_motion():
    config = Path(__file__).resolve().parents[1] / 'config/so101_open_door_server.yaml'
    expected = yaml.safe_load(config.read_text())['so101_open_door_server'][
        'ros__parameters']['expected_config_file']
    assert expected == DEFAULT_CONFIG
    with system(fake_options={'config': expected},
                bridge_options={'expected_config_file': expected}) as (
            fake, bridge, calls, executor, *_):
        pending = request(calls, 'check')
        pump(executor, pending.done)
        assert pending.result().success, pending.result().message
        assert fake.checks == 1 and fake.starts == fake.stops == 0


def test_acceptance_is_not_completion_busy_is_rejected_and_full_sequence_succeeds():
    with system() as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        spin_for(executor, 0.05)
        assert not pending.done()
        duplicate = request(calls, 'open')
        pump(executor, duplicate.done)
        assert not duplicate.result().success
        assert fake.starts == 1
        fake.complete(executor)
        pump(executor, pending.done)
        assert pending.result().success, pending.result().message
        assert fake.starts == 1


def test_old_success_cannot_finish_a_new_request():
    with system() as (fake, bridge, calls, executor, *_):
        fake.emit('SUCCEEDED', 'CLOSE')
        spin_for(executor, 0.05)
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        spin_for(executor, 0.08)
        assert not pending.done()
        fake.complete(executor)
        pump(executor, pending.done)
        assert pending.result().success


def test_queued_old_failure_and_stop_cannot_complete_the_new_execution():
    with system() as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        info = {'source_timestamp': bridge.start_wall_ns - 1}
        for phase in ('FAILED', 'STOPPED'):
            bridge.on_status(String(data=json.dumps(dict(phase=phase, stage='OPEN'))), info)
            assert not pending.done()
        fake.complete(executor)
        pump(executor, pending.done)
        assert pending.result().success


@pytest.mark.parametrize('fake_options', [
    {'config': '/tmp/test/door_demo.yaml'}, {'enabled': False}, {'check_ok': False},
    {'config': '/tmp/other/target_real_5A68011875.yaml'},
])
def test_preflight_rejects_without_start(fake_options):
    with system(fake_options=fake_options) as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, pending.done)
        assert not pending.result().success
        assert fake.starts == 0


def test_start_rejection_is_not_retried():
    with system(fake_options={'start_ok': False}) as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, pending.done)
        assert not pending.result().success
        assert fake.starts == 1
        spin_for(executor, 0.1)
        assert fake.starts == 1


def test_unearned_success_without_the_stage_history_is_never_accepted():
    with system() as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        fake.emit('SUCCEEDED', 'CLOSE')
        spin_for(executor, 0.15)
        assert not pending.done() or not pending.result().success
        assert fake.starts == 1


def test_failed_execution_returns_failure_and_never_reports_success():
    with system() as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        fake.emit('EXECUTING', 'OPEN')
        spin_for(executor, 0.02)
        fake.emit('FAILED', 'OPEN')
        pump(executor, pending.done)
        assert not pending.result().success


def test_cancel_waits_for_terminal_status_not_stop_service_ack():
    with system() as (fake, bridge, calls, executor, *_):
        fake.stop_terminal = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        cancel = request(calls, 'cancel')
        pump(executor, cancel.done)
        pump(executor, lambda: fake.stops == 1)
        spin_for(executor, 0.05)
        assert not pending.done()
        fake.emit('STOPPED', 'OPEN')
        pump(executor, pending.done)
        assert not pending.result().success


def test_confirmed_normal_cancel_allows_the_next_complete_request():
    with system() as (fake, bridge, calls, executor, *_):
        first = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        cancel = request(calls, 'cancel')
        pump(executor, cancel.done)
        pump(executor, first.done)
        assert not first.result().success
        second = request(calls, 'open')
        pump(executor, lambda: fake.starts == 2 or second.done())
        assert fake.starts == 2, second.result().message
        assert not second.done()
        fake.complete(executor)
        pump(executor, second.done)
        assert second.result().success
        assert fake.starts == 2


def test_unknown_without_confirmed_stop_keeps_task_call_locked():
    with system() as (fake, bridge, calls, executor, *_):
        fake.stop_terminal = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        fake.emit('UNKNOWN', 'OPEN')
        pump(executor, lambda: fake.stops == 1)
        spin_for(executor, 0.55)
        assert not pending.done()
        duplicate = request(calls, 'open')
        pump(executor, duplicate.done)
        assert not duplicate.result().success
        assert fake.starts == 1


def test_start_response_timeout_does_not_retry_or_release_without_stop_confirmation():
    with system() as (fake, bridge, calls, executor, *_):
        fake.start_hold = Future()
        fake.stop_terminal = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        pump(executor, lambda: fake.stops == 1)
        spin_for(executor, 0.5)
        assert fake.starts == 1
        assert not pending.done()


def test_stop_overtaking_unobserved_start_cannot_release_pending_task():
    with system() as (fake, bridge, calls, executor, *_):
        fake.start_hold = Future()
        fake.defer_start_event = True
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        pump(executor, lambda: fake.stops == 1)
        # The first fake stop has produced STOPPED while the timed-out start
        # has not yet produced any execution event. It cannot prove quiescence.
        spin_for(executor, 0.1)
        assert not pending.done()
        fake.emit('WAIT_ACCEPT', 'OPEN')  # The queued start finally begins.
        pump(executor, lambda: fake.stops == 2)
        pump(executor, pending.done)
        assert not pending.result().success
        assert fake.starts == 1


def test_cancel_before_acceptance_does_not_reuse_the_idle_stop_terminal():
    with system(bridge_options={'rpc_timeout_sec': 1.0}) as (
            fake, bridge, calls, executor, *_):
        fake.start_hold = Future()
        fake.defer_start_event = True
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        cancel = request(calls, 'cancel')
        pump(executor, cancel.done)
        pump(executor, lambda: fake.stops == 1)
        spin_for(executor, 0.05)
        fake.start_hold.set_result(None)
        pump(executor, lambda: bridge.start_accepted)
        assert not pending.done()
        fake.emit('WAIT_ACCEPT', 'OPEN')
        pump(executor, lambda: fake.stops == 2)
        pump(executor, pending.done)
        assert not pending.result().success
        assert fake.starts == 1


def test_execution_deadline_requests_stop_without_restarting():
    with system(bridge_options={'execution_timeout_sec': 0.25}) as (
            fake, bridge, calls, executor, *_):
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        pump(executor, lambda: fake.stops == 1)
        pump(executor, pending.done)
        assert not pending.result().success
        assert fake.starts == 1


@pytest.mark.parametrize('kind', ['status', 'service'])
def test_duplicate_peer_interface_blocks_start(kind):
    with system() as (fake, bridge, calls, executor, *_):
        duplicate = Node('duplicate_fake_so101')
        executor.add_node(duplicate)
        if kind == 'status':
            duplicate.create_publisher(String, '/so101_moveit_door/status', 10)
        else:
            duplicate.create_service(Trigger, '/so101_moveit_door/start',
                                     lambda req, res: res)
        try:
            spin_for(executor, 0.15)
            pending = request(calls, 'open')
            pump(executor, pending.done)
            assert not pending.result().success
            assert fake.starts == 0
        finally:
            executor.remove_node(duplicate)
            duplicate.destroy_node()


@pytest.mark.parametrize('base_lost', [False, True])
def test_existing_task_waits_for_real_terminal_and_cancels_on_base_condition_loss(base_lost):
    with system(with_task=True) as (fake, bridge, calls, executor, task, peers, driver):
        peers.start_task(task, executor)
        pump(executor, lambda: task.motion.navigation is not None and task.motion.issue() is None)
        assert task.task_result is None
        peers.send_goal()
        pump(executor, lambda: fake.starts == 1)
        assert task.state == 'GRASPING'
        assert task.task_result != 'SUCCESS'
        assert task.trigger_count == 1
        assert len(peers.navigation_goals) == 1
        for _ in range(3):
            peers.send_goal()
            spin_for(executor, 0.015)
        assert fake.starts == 1
        assert len(peers.navigation_goals) == 1
        if base_lost:
            peers.velocity[0] = 0.2
            pump(executor, lambda: fake.stops == 1)
            pump(executor, lambda: task.grasp_future is None)
            assert task.task_result == 'FAILED'
            assert task.grasp_result == 'FAILED'
        else:
            fake.complete(executor)
            pump(executor, lambda: task.state == 'WAIT_GOAL' and task.task_result == 'SUCCESS')
            assert task.grasp_result == 'SUCCESS'
        assert fake.starts == 1
        assert all(command.linear.x == command.linear.y == command.linear.z == 0.0
                   for command in driver.received)


def test_waits_for_fresh_planned_not_check_acceptance_or_old_planned():
    with system() as (fake, bridge, calls, executor, *_):
        fake.auto_plan = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.checks == 1)
        spin_for(executor, .1)
        assert fake.starts == 0 and not pending.done()
        bridge.on_status(String(data=json.dumps(dict(phase='PLANNED', stage='OPEN'))),
                         {'source_timestamp': bridge.plan_wall_ns - 1})
        spin_for(executor, .05)
        assert fake.starts == 0
        fake.planned()
        pump(executor, lambda: fake.starts == 1)
        fake.complete(executor)
        pump(executor, pending.done)
        assert pending.result().success


def test_planning_failure_never_starts_or_reports_success():
    with system() as (fake, bridge, calls, executor, *_):
        fake.auto_plan = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.checks == 1)
        fake.emit('FAILED', 'OPEN')
        pump(executor, pending.done)
        assert not pending.result().success and fake.starts == 0


def test_planning_timeout_cancels_and_waits_for_remote_terminal():
    with system(bridge_options={'planning_timeout_sec': .2}) as (
            fake, bridge, calls, executor, *_):
        fake.auto_plan = False
        fake.stop_terminal = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.stops == 1)
        assert fake.starts == 0 and not pending.done()
        fake.emit('STOP_VERIFY', 'OPEN')
        spin_for(executor, .05)
        assert not pending.done()
        fake.emit('STOPPED', 'OPEN')
        pump(executor, pending.done)
        assert not pending.result().success and fake.starts == 0


def test_cancel_during_planning_prevents_start():
    with system() as (fake, bridge, calls, executor, *_):
        fake.auto_plan = False
        pending = request(calls, 'open')
        pump(executor, lambda: fake.checks == 1)
        stopped = request(calls, 'cancel')
        pump(executor, stopped.done)
        pump(executor, pending.done)
        assert not pending.result().success and fake.starts == 0 and fake.stops == 1


def test_read_only_check_can_plan_with_execution_disabled():
    with system(fake_options={'enabled': False}) as (fake, bridge, calls, executor, *_):
        pending = request(calls, 'check')
        pump(executor, pending.done)
        assert pending.result().success and fake.starts == fake.stops == 0
        run = request(calls, 'open')
        pump(executor, run.done)
        assert not run.result().success and fake.starts == 0


def test_remote_without_return_uses_its_actual_five_stage_contract():
    with system() as (fake, bridge, calls, executor, *_):
        fake.set_parameters([Parameter('return_to_start', value=False)])
        pending = request(calls, 'open')
        pump(executor, lambda: fake.starts == 1)
        for index, stage in enumerate(STAGES[:5]):
            if index:
                fake.emit('WAIT_ACCEPT', stage)
                spin_for(executor, .015)
            fake.emit('EXECUTING', stage)
            spin_for(executor, .015)
            fake.emit('VERIFY', stage)
            spin_for(executor, .015)
        fake.emit('SUCCEEDED', 'RELEASE')
        pump(executor, pending.done)
        assert pending.result().success



def test_whole_task_cancel_during_navigation_stops_without_arm_start():
    with system(with_task=True) as (fake, bridge, calls, executor, task, peers, driver):
        peers.start_task(task, executor)
        pump(executor, lambda: task.motion.navigation is not None and task.motion.issue() is None)
        peers.pose[0] = 2.0
        peers.velocity[0] = .2
        peers.send_goal()
        pump(executor, lambda: task.state == 'WAIT_ARRIVAL')
        cancelled = request(calls, 'task_cancel')
        pump(executor, cancelled.done)
        assert cancelled.result().success
        spin_for(executor, .08)
        assert task.state == 'FAILED' and task.task_cancel_requested
        assert fake.starts == 0
        peers.velocity[0] = 0.
        pump(executor, lambda: task.state == 'WAIT_GOAL')
        assert task.task_result == 'FAILED' and fake.starts == 0
        assert driver.command.linear.x == 0. and driver.command.angular.z == 0.


def test_whole_task_cancel_waits_for_arm_terminal_and_fresh_base_stop():
    with system(with_task=True) as (fake, bridge, calls, executor, task, peers, driver):
        peers.start_task(task, executor)
        pump(executor, lambda: task.motion.navigation is not None and task.motion.issue() is None)
        peers.send_goal()
        pump(executor, lambda: fake.starts == 1)
        fake.stop_terminal = False
        cancelled = request(calls, 'task_cancel')
        pump(executor, cancelled.done)
        pump(executor, lambda: fake.stops == 1)
        assert task.grasp_future is not None and task.state == 'FAILED'
        fake.emit('STOPPED', 'OPEN')
        pump(executor, lambda: task.state == 'WAIT_GOAL')
        assert task.task_result == 'FAILED' and fake.starts == 1



@pytest.mark.parametrize('filename', ['target_real_5A68011875.yaml', 'door_demo_prepared.yaml'])
def test_source_and_install_symlink_are_the_same_approved_file(tmp_path, filename):
    source = tmp_path / 'source' / filename
    source.parent.mkdir()
    source.write_text('test configuration identity only')
    installed = tmp_path / 'install' / filename
    installed.parent.mkdir()
    installed.symlink_to(source)
    with system(fake_options={'config': str(installed)},
                bridge_options={'expected_config_file': str(source)}) as (
            fake, bridge, calls, executor, *_):
        pending = request(calls, 'check')
        pump(executor, pending.done)
        assert pending.result().success and fake.starts == 0
