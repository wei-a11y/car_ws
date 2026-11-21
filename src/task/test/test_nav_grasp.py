# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Navigation-to-grasp gating and result handling over real ROS interfaces."""
from collections import deque
from contextlib import contextmanager
from copy import deepcopy
import itertools
import math
import os
from pathlib import Path as FilePath
import runpy
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch_ros.actions import Node as LaunchNode
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
import yaml

from task_runtime.nav_grasp import NavGraspTask
from task_runtime.node import stamp_ns


DOMAINS = itertools.count(145 + os.getpid() % 25)
ARM_SOURCE = FilePath(__file__).resolve().parents[2] / 'arm_control'
TASK_SOURCE = FilePath(__file__).resolve().parents[1]


def pump(executor, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.01)
    assert predicate(), 'Timed out waiting for nav/grasp task'


def spin_for(executor, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.005)


class Peers(Node):
    def __init__(self, fake_grasp=True):
        super().__init__('planner')
        self.pose = [1.0, 1.0, 0.0]
        self.velocity = [0.0] * 6
        self.emit_odom = self.emit_tf = self.emit_controller = True
        self.odom_frame = 'odom'
        self.odom_offset = 0
        self.code = 'GOAL_REACHED'
        self.calls = self.cancels = 0
        self.release_on_cancel = True
        self.release = None
        self.trigger_velocities = []
        self.broadcaster = TransformBroadcaster(self)
        self.goals = self.create_publisher(PoseStamped, '/task/nav_grasp/goal', 10)
        self.navigation_goals = []
        self.plan_options = {}
        self.create_subscription(PoseStamped, '/goal_pose', self.navigate, 10)
        self.paths = self.create_publisher(Path, '/plan', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/plan/diagnostics', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.controller = self.create_publisher(String, '/controller/dwa/status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.start_client = self.create_client(Trigger, '/task/nav_grasp/start')
        if fake_grasp:
            self.create_service(Trigger, '/arm/fixed_grasp', self.grasp,
                                callback_group=ReentrantCallbackGroup())
            self.create_service(Trigger, '/arm/cancel_fixed_grasp', self.cancel)
        self.create_timer(0.02, self.sensors)

    async def grasp(self, request, response):
        self.calls += 1
        self.trigger_velocities.append(tuple(self.velocity))
        self.release = Future()
        response.success = await self.release
        response.message = 'SUCCESS' if response.success else 'Injected grasp failure'
        return response

    def cancel(self, request, response):
        self.cancels += 1
        if self.release_on_cancel and self.release is not None and not self.release.done():
            self.release.set_result(False)
        response.success = True
        response.message = 'Cancel requested'
        return response

    def sensors(self):
        stamp = self.get_clock().now().to_msg()
        if self.emit_tf:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id, tf.header.stamp = 'map', 'base_footprint', stamp
            tf.transform.translation.x, tf.transform.translation.y = self.pose[:2]
            tf.transform.rotation.z = math.sin(self.pose[2] / 2)
            tf.transform.rotation.w = math.cos(self.pose[2] / 2)
            self.broadcaster.sendTransform(tf)
        if self.emit_odom:
            odom = Odometry()
            odom.header.frame_id, odom.child_frame_id = self.odom_frame, 'base_footprint'
            odom.pose.pose.position.x, odom.pose.pose.position.y = self.pose[:2]
            odom.pose.pose.orientation.z = math.sin(self.pose[2] / 2)
            odom.pose.pose.orientation.w = math.cos(self.pose[2] / 2)
            value = stamp_ns(stamp) + self.odom_offset
            odom.header.stamp.sec, odom.header.stamp.nanosec = divmod(value, 10**9)
            v = odom.twist.twist
            v.linear.x, v.linear.y, v.linear.z = self.velocity[:3]
            v.angular.x, v.angular.y, v.angular.z = self.velocity[3:]
            self.odom_pub.publish(odom)
        if self.emit_controller:
            self.controller.publish(String(data=self.code))

    def start_task(self, task, executor):
        # Wait for DDS readiness only. No start service call is made.
        pump(executor, lambda: task.grasp_client.service_is_ready() and
             self.goals.get_subscription_count() > 0 and
             task.goal_pub.get_subscription_count() > 0)
        assert task.state == 'WAIT_GOAL'

    def send_goal(self, *, plan=True, diagnostic=True, frame='map', path_stamp_offset=0,
                  x=1.0):
        goal = PoseStamped()
        goal.header.frame_id, goal.header.stamp = frame, self.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, 1.0
        goal.pose.orientation.w = 1.0
        self.plan_options[stamp_ns(goal.header.stamp)] = (plan, diagnostic, path_stamp_offset)
        self.goals.publish(goal)
        return goal

    def navigate(self, goal):
        self.navigation_goals.append(goal)
        plan, diagnostic, path_stamp_offset = self.plan_options.get(
            stamp_ns(goal.header.stamp), (True, True, 0))
        if plan:
            path = Path()
            path.header = deepcopy(goal.header)
            value = stamp_ns(path.header.stamp) + path_stamp_offset
            path.header.stamp.sec, path.header.stamp.nanosec = divmod(value, 10**9)
            end = deepcopy(goal)
            end.pose.position.x += 0.025
            end.pose.position.y += 0.025
            path.poses = [end]
            self.paths.publish(path)
        if diagnostic:
            self.diagnostics.publish(DiagnosticArray(status=[DiagnosticStatus(
                name='planner', message='SUCCESS', values=[
                    KeyValue(key='goal_stamp_ns', value=str(stamp_ns(goal.header.stamp))),
                    KeyValue(key='path_stamp_ns', value=str(stamp_ns(goal.header.stamp)))])]))


@contextmanager
def system(fake_grasp=True, overrides=()):
    os.environ['ROS_DOMAIN_ID'] = str(next(DOMAINS))
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    arguments = ['--ros-args']
    values = dict(use_sim_time=False, stop_hold_sec=0.12, goal_settle_sec=0.05,
                  tf_max_age_sec=0.15, odom_max_age_sec=0.10, input_timeout_sec=0.3,
                  planning_timeout_sec=0.5, navigation_timeout_sec=3.0,
                  grasp_timeout_sec=1.0, tick_period_sec=0.01)
    values.update(dict(overrides))
    for key, value in values.items():
        text = str(value).lower() if isinstance(value, bool) else str(value)
        arguments += ['-p', f'{key}:={text}']
    rclpy.init(args=arguments)
    task, peers = NavGraspTask(), Peers(fake_grasp)
    executor = SingleThreadedExecutor()
    executor.add_node(task)
    executor.add_node(peers)
    try:
        yield task, peers, executor
    finally:
        if peers.release is not None and not peers.release.done():
            peers.release.set_result(False)
            spin_for(executor, 0.05)
        executor.shutdown(timeout_sec=2)
        task.destroy_node()
        peers.destroy_node()
        rclpy.shutdown()


def test_stopped_hold_once_per_task_and_success_only_after_result():
    with system() as (task, peers, executor):
        peers.velocity[0] = 0.1
        peers.start_task(task, executor)
        peers.send_goal()
        spin_for(executor, 0.25)
        assert peers.calls == 0
        peers.velocity[0] = 0.0
        spin_for(executor, 0.06)
        assert peers.calls == 0
        peers.velocity[5] = 0.1
        spin_for(executor, 0.06)
        peers.velocity[5] = 0.0
        pump(executor, lambda: peers.calls == 1)
        assert task.state == 'GRASPING'
        assert task.trigger_count == 1
        assert peers.trigger_velocities == [(0.0,) * 6]
        for _ in range(3):
            peers.send_goal()
            spin_for(executor, 0.02)
        assert peers.calls == 1
        assert task.state == 'GRASPING'
        assert len(peers.navigation_goals) == 1
        duplicate = peers.start_client.call_async(Trigger.Request())
        pump(executor, duplicate.done)
        assert not duplicate.result().success
        peers.release.set_result(True)
        pump(executor, lambda: task.state == 'WAIT_GOAL' and task.task_result == 'SUCCESS')
        assert task.grasp_result == 'SUCCESS'
        # A delayed retry of the original request is consumed, even after completion.
        peers.goals.publish(peers.navigation_goals[0])
        spin_for(executor, 0.15)
        assert peers.calls == 1
        peers.start_task(task, executor)
        peers.send_goal()
        pump(executor, lambda: peers.calls == 2)
        assert task.trigger_count == 1
        assert len(peers.navigation_goals) == 2


def test_grasp_failure_cannot_advance_or_retry():
    with system() as (task, peers, executor):
        peers.start_task(task, executor)
        original = peers.send_goal()
        pump(executor, lambda: peers.calls == 1)
        peers.release.set_result(False)
        pump(executor, lambda: task.state == 'WAIT_GOAL' and task.task_result == 'FAILED')
        peers.goals.publish(original)
        spin_for(executor, 0.2)
        assert task.grasp_result == 'FAILED'
        assert peers.calls == task.trigger_count == 1
        assert len(peers.navigation_goals) == 1


def test_startup_waits_without_motion_and_invalid_requests_do_not_navigate():
    with system() as (task, peers, executor):
        peers.start_task(task, executor)
        spin_for(executor, 0.1)
        assert task.task_id is None
        assert task.state == 'WAIT_GOAL'
        peers.send_goal(frame='odom')
        spin_for(executor, 0.1)
        assert task.state == 'WAIT_GOAL'
        assert peers.navigation_goals == []
        assert peers.calls == 0


def test_busy_requests_are_not_forwarded_or_queued_and_next_round_needs_new_request():
    with system() as (task, peers, executor):
        peers.start_task(task, executor)
        peers.velocity[0] = 0.1
        original = peers.send_goal()
        pump(executor, lambda: len(peers.navigation_goals) == 1)
        task_id = task.task_id
        for _ in range(3):
            peers.goals.publish(original)
        peers.send_goal()  # A second invocation of the same target while navigating.
        rejected = peers.send_goal(x=2.0)  # No switching to another target while busy.
        spin_for(executor, 0.1)
        assert len(peers.navigation_goals) == 1
        assert task.goal_stamp == stamp_ns(original.header.stamp)
        peers.velocity[0] = 0.0
        pump(executor, lambda: peers.calls == 1)
        peers.release.set_result(True)
        pump(executor, lambda: task.state == 'WAIT_GOAL' and task.task_result == 'SUCCESS')
        peers.goals.publish(rejected)
        spin_for(executor, 0.1)
        assert task.task_id == task_id
        assert len(peers.navigation_goals) == peers.calls == 1
        peers.send_goal()
        pump(executor, lambda: peers.calls == 2)
        assert task.task_id != task_id
        assert len(peers.navigation_goals) == 2


def test_goal_selector_retries_route_once_and_new_invocation_starts_next_round(tmp_path):
    config = tmp_path / 'waypoints.yaml'
    config.write_text('goals:\n  A: {x: 1.0, y: 1.0, yaw: 0.0}\n')
    executable = FilePath(get_package_prefix('task')) / 'lib/task/goal_selector'
    with system(overrides=(('grasp_timeout_sec', 8.0),)) as (task, peers, executor):
        peers.start_task(task, executor)
        requests = []
        peers.create_subscription(PoseStamped, '/task/nav_grasp/goal', requests.append, 10)

        def invoke():
            process = subprocess.Popen([
                str(executable), '--ros-args', '-p', 'target:=A',
                '-p', f'config_file:={config}', '-p', 'publish_interval:=0.05'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                pump(executor, lambda: process.poll() is not None, timeout=12)
                assert process.returncode == 0, process.communicate()[0].decode()
                spin_for(executor, 0.05)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()

        invoke()
        pump(executor, lambda: peers.calls == 1)
        assert len(requests) == 3
        assert len({stamp_ns(g.header.stamp) for g in requests}) == 1
        assert len(peers.navigation_goals) == 1
        invoke()  # Another run targeta during grasp is ignored, with all its retries.
        assert peers.calls == len(peers.navigation_goals) == 1
        peers.release.set_result(True)
        pump(executor, lambda: task.state == 'WAIT_GOAL')
        assert task.task_result == 'SUCCESS'
        invoke()
        pump(executor, lambda: peers.calls == 2)
        assert len(peers.navigation_goals) == 2


@pytest.mark.parametrize(('backend', 'operation'), [
    ('mock', None), ('mock', 'open_door'), ('mock', 'fixed_grasp'),
    ('so101', 'open_door'),
])
def test_virtual_launch_includes_one_task_and_one_grasp_server(backend, operation):
    virtual = runpy.run_path(str(ARM_SOURCE / 'launch/virtual_arm_navigation.launch.py'))
    actions = virtual['generate_launch_description']().entities
    declarations = {action.name: action for action in actions
                    if isinstance(action, DeclareLaunchArgument)}
    assert declarations['arm_backend'].default_value[0].text == 'so101'
    assert declarations['arm_task'].default_value[0].text == 'open_door'
    context = LaunchContext()
    context.launch_configurations['arm_backend'] = backend
    if backend == 'mock' and operation is None:
        context.launch_configurations['arm_task'] = 'align'
    if operation is not None:
        context.launch_configurations['arm_task'] = operation
    for declaration in declarations.values():
        declaration.execute(context)
    operation = context.launch_configurations['arm_task']
    virtual['validate_backend'](context)

    # Navigation remains scoped to one group; task stays outside it.
    groups = [action for action in actions if isinstance(action, GroupAction)]
    assert len(groups) == 1
    includes = [action for action in actions if isinstance(action, IncludeLaunchDescription)]
    assert len(includes) == 2
    for include in includes:
        include.launch_description_source.get_launch_description(context)
    virtual_include = next(include for include in includes
                           if 'virtual_arm.launch.py' in
                           str(include.launch_description_source.location))
    assert virtual_include.condition.evaluate(context) == (backend == 'mock')
    filename = {'align': 'nav_align.launch.py', 'open_door': 'nav_open_door.launch.py',
                'fixed_grasp': 'nav_grasp.launch.py'}[operation]
    assert sum(filename in str(include.launch_description_source.location)
               for include in includes) == 1

    task = runpy.run_path(str(TASK_SOURCE / 'launch' / filename))
    parameters = {}

    def capture_node(**kwargs):
        node = LaunchNode(**kwargs)
        parameters[node] = kwargs.get('parameters', [])
        return node

    # Inspect constructor inputs without executing any node or launch process.
    task['generate_launch_description'].__globals__['Node'] = capture_node
    task_actions = task['generate_launch_description']().entities
    for action in task_actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    nodes = [action for action in task_actions if isinstance(action, LaunchNode)
             and (action.condition is None or action.condition.evaluate(context))]
    assert len(nodes) == 2
    server = ('so101_open_door_server' if backend == 'so101' else
              'fixed_grasp_server' if operation == 'fixed_grasp' else 'open_door_server')
    assert {node.node_executable for node in nodes} == {server, 'nav_grasp_task'}
    task_node = next(node for node in nodes if node.node_executable == 'nav_grasp_task')
    overlays = [FilePath(value) for value in parameters[task_node]
                if isinstance(value, str) and value.endswith('nav_open_door_so101.yaml')]
    assert len(overlays) == (1 if backend == 'so101' else 0)
    if overlays:
        params = yaml.safe_load(overlays[0].read_text())['nav_grasp_task']['ros__parameters']
        assert params['grasp_service'] == '/arm/open_door_coordinated'
        assert params['motion_pause_enabled'] is True
        assert params['resume_base_samples'] == 3
        assert params['grasp_timeout_sec'] == 280.0

    for invalid_task, invalid_sim in [('align', 'false'), ('fixed_grasp', 'false'),
                                      ('open_door', 'true')]:
        invalid = LaunchContext()
        invalid.launch_configurations.update(
            arm_backend='so101', arm_task=invalid_task, start_sim=invalid_sim)
        with pytest.raises(ValueError, match='SO101 requires'):
            virtual['validate_backend'](invalid)


@pytest.mark.parametrize('fault', [
    'moving', 'angular', 'nan', 'odom_frame', 'odom_old', 'odom_missing',
    'tf_missing', 'heading', 'position', 'controller'])
def test_invalid_or_not_stopped_inputs_never_trigger(fault):
    with system() as (task, peers, executor):
        if fault == 'moving':
            peers.velocity[0] = 0.1
        elif fault == 'angular':
            peers.velocity[4] = 0.1
        elif fault == 'nan':
            peers.velocity[0] = float('nan')
        elif fault == 'odom_frame':
            peers.odom_frame = 'wrong_odom'
        elif fault == 'odom_old':
            peers.odom_offset = -10**9
        elif fault == 'odom_missing':
            peers.emit_odom = False
        elif fault == 'tf_missing':
            peers.emit_tf = False
        elif fault == 'heading':
            peers.pose[2] = 0.2
        elif fault == 'position':
            peers.pose[0] = 2.0
        else:
            peers.code = 'WAIT_PATH'
        peers.start_task(task, executor)
        peers.send_goal()
        spin_for(executor, 0.35)
        assert peers.calls == task.trigger_count == 0
        assert task.task_result != 'SUCCESS'


def test_old_or_uncorrelated_path_cannot_trigger():
    with system() as (task, peers, executor):
        peers.start_task(task, executor)
        peers.send_goal(path_stamp_offset=-1)
        pump(executor, lambda: task.state == 'WAIT_GOAL' and task.task_result == 'FAILED')
        assert 'PLANNING_TIMEOUT' in task.detail
        assert peers.calls == 0


def test_motion_during_grasp_cancels_and_late_success_does_not_advance():
    with system() as (task, peers, executor):
        peers.release_on_cancel = False
        peers.start_task(task, executor)
        peers.send_goal()
        pump(executor, lambda: peers.calls == 1)
        peers.velocity[0] = 0.1
        pump(executor, lambda: task.state == 'FAILED' and peers.cancels == 1)
        duplicate = peers.start_client.call_async(Trigger.Request())
        pump(executor, duplicate.done)
        assert not duplicate.result().success
        peers.release.set_result(True)
        pump(executor, lambda: task.grasp_future is None)
        assert task.state == 'WAIT_GOAL'
        assert task.task_result == 'FAILED'
        assert task.grasp_result == 'IGNORED_SUCCESS'
        assert peers.calls == 1


def test_timeout_cancels_and_retains_failure():
    with system(overrides=(('grasp_timeout_sec', 0.15),)) as (task, peers, executor):
        peers.start_task(task, executor)
        peers.send_goal()
        pump(executor, lambda: task.task_result == 'FAILED' and peers.cancels == 1)
        assert 'GRASP_TIMEOUT' in task.detail
        assert peers.calls == 1


@contextmanager
def processes(tmp_path, config_file):
    commands = [
        ['ros2', 'launch', 'arm_control', 'virtual_arm.launch.py'],
        [str(FilePath(get_package_prefix('arm_control')) / 'lib/arm_control/fixed_grasp_server'),
         '--ros-args', '-p', f'config_file:={config_file}']]
    running, logs = [], []
    try:
        for index, command in enumerate(commands):
            log = (tmp_path / f'pipeline_{index}.log').open('w')
            logs.append(log)
            running.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                            start_new_session=True))
        yield running
    finally:
        for process in reversed(running):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        for log in logs:
            log.close()
        assert all(p.returncode == 0 for p in running), [
            (tmp_path / f'pipeline_{i}.log').read_text() for i in range(len(running))]


def test_real_mock_grasp_service_to_task_pipeline(tmp_path):
    data = yaml.safe_load((ARM_SOURCE / 'config/fixed_grasp.yaml').read_text())
    for section in ('poses', 'gripper'):
        for entry in data[section].values():
            entry['duration_sec'] = 0.25
    config_file = tmp_path / 'fixed.yaml'
    config_file.write_text(yaml.safe_dump(data))
    with system(fake_grasp=False, overrides=(('grasp_timeout_sec', 15.0),)) as (
            task, peers, executor):
        states = deque(maxlen=1)
        peers.create_subscription(JointState, '/virtual_arm/joint_states', states.append,
                                  qos_profile_sensor_data)
        with processes(tmp_path, config_file):
            peers.start_task(task, executor)
            peers.send_goal()
            pump(executor, lambda: task.task_result is not None, timeout=15)
            assert task.state == 'WAIT_GOAL', task.detail
            assert task.task_result == 'SUCCESS', task.detail
            assert task.trigger_count == 1
            assert task.grasp_result == 'SUCCESS'
            assert states
            actual = dict(zip(states[-1].name, states[-1].position))
            for i, value in enumerate(data['poses']['RETRACT']['positions'], 1):
                assert actual[f'arm_{i}_joint'] == pytest.approx(value, abs=1e-4)
            assert actual['clamp_left_joint'] == actual['clamp_right_joint'] == 0.0
