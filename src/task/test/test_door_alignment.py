# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Two-stage task, real Safety Gate, bounded motion and injected feedback failures."""
from collections import deque
from contextlib import contextmanager
import json
import math
from pathlib import Path
import runpy
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
from launch.actions import GroupAction, IncludeLaunchDescription
from launch import LaunchContext
from launch_ros.actions import Node as LaunchNode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import pytest
import yaml

from task_runtime.door_alignment import DEFAULTS, fit_door
from test_final_yaw import processes, yaw_system
from test_nav_grasp import ARM_SOURCE, TASK_SOURCE, pump, spin_for


SETTINGS = yaml.safe_load((TASK_SOURCE / 'config/nav_align.yaml').read_text())[
    'nav_grasp_task']['ros__parameters']


@pytest.mark.parametrize('yaw', [-0.1, 0.0, 0.1])
def test_line_fit_distance_angle_and_sparse_outliers(yaw):
    nx, ny = math.cos(yaw), math.sin(yaw)
    points = [((0.74 - ny*y)/nx, y) for y in [i * 0.01 for i in range(-30, 31)]]
    distance, angle = fit_door(points + [(1.1, -0.2), (0.4, 0.2)], DEFAULTS)
    assert distance == pytest.approx(0.74, abs=0.001)
    assert angle == pytest.approx(yaw, abs=0.001)


@pytest.mark.parametrize('points', [[], [(0.7, i * .001) for i in range(20)],
    [(0.7, i * .01) for i in range(30)] + [(0.9, i * .01) for i in range(30)]])
def test_weak_or_ambiguous_lines_are_rejected(points):
    with pytest.raises(ValueError):
        fit_door(points, DEFAULTS)


def test_sparse_points_report_count_and_measurement_region():
    with pytest.raises(ValueError) as caught:
        fit_door([(1.0, i * .01) for i in range(14)], DEFAULTS)
    assert 'DOOR_TOO_FEW_POINTS: points=14; minimum=15' in str(caught.value)
    assert 'roi_x=[0.350, 1.200] m; roi_y=[-0.350, 0.350] m' in str(caught.value)


class Scene(Node):
    def __init__(self, task, peers, driver, gated=False):
        super().__init__('alignment_scene')
        self.task, self.peers, self.driver = task, peers, driver
        self.door_distance = SETTINGS['fine_target_distance'] + 0.04
        self.door_yaw = 0.035
        self.emit_scan = self.emit_arm = True
        self.scan_fault, self.arm_fault = '', ''
        self.scan_interval = self.scan_stamp_age = self.last_scan = 0.0
        self.auto = True
        self.output = Twist()
        self.v = self.w = 0.0
        self.last = time.monotonic()
        self.states, self.commands = [], []
        self.stopped_at = None
        self.create_subscription(Twist, '/cmd_vel' if gated else '/cmd_vel_raw', self.command, 10)
        self.create_subscription(String, '/task/align/status', self.status, QoSProfile(
            depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scans = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.arms = self.create_publisher(JointState, '/virtual_arm/joint_states', qos_profile_sensor_data)
        self.tf = StaticTransformBroadcaster(self)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = 'base_footprint', 'laser'
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.transform.translation.x = .155
        tf.transform.rotation.w = 1.0
        self.tf.sendTransform(tf)
        self.create_timer(.02, self.tick)

    def command(self, msg):
        self.output = msg
        self.commands.append((self.task.state, msg.linear.x, msg.angular.z))

    def status(self, msg):
        self.states.append(json.loads(msg.data))

    def tick(self):
        now = time.monotonic()
        dt, self.last = min(.05, now - self.last), now
        if self.auto:
            self.v += max(-.10 * dt, min(.10 * dt, self.output.linear.x - self.v))
            self.w += max(-.60 * dt, min(.60 * dt, self.output.angular.z - self.w))
            self.peers.pose[0] += self.v * math.cos(self.peers.pose[2]) * dt
            self.peers.pose[1] += self.v * math.sin(self.peers.pose[2]) * dt
            self.peers.pose[2] += self.w * dt
            self.peers.velocity[0], self.peers.velocity[5] = self.v, self.w
        stamp = self.get_clock().now().to_msg()
        if self.emit_arm:
            arm = JointState()
            arm.header.stamp = stamp
            arm.name = list(self.task.fine.home)
            arm.position = list(self.task.fine.home.values())
            arm.velocity = [0.] * len(arm.name)
            if self.arm_fault == 'extended':
                arm.position[1] += 0.3
            elif self.arm_fault == 'velocity':
                arm.velocity[1] = 0.3
            elif self.arm_fault == 'missing_velocity':
                arm.velocity = []
            self.arms.publish(arm)
        if self.emit_scan and now - self.last_scan >= self.scan_interval:
            self.last_scan = now
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'laser'
            value = stamp.sec * 10**9 + stamp.nanosec - int(self.scan_stamp_age * 1e9)
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(value, 10**9)
            scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi / 180
            scan.range_min, scan.range_max = .05, 10.
            heading = self.door_yaw - self.peers.pose[2]
            nx, ny = math.cos(heading), math.sin(heading)
            distance = (self.door_distance - math.cos(self.door_yaw) * (self.peers.pose[0] - 1.) -
                        math.sin(self.door_yaw) * (self.peers.pose[1] - 1.))
            ranges = []
            for i in range(361):
                a = scan.angle_min + i * scan.angle_increment
                denominator = nx * math.cos(a) + ny * math.sin(a)
                ray = (distance - nx * .155) / denominator if denominator > 0.01 else math.inf
                ranges.append(ray if 0.05 < ray < 10. else math.inf)
            if self.scan_fault == 'nan':
                ranges[180] = math.nan
            elif self.scan_fault == 'rear_obstacle':
                ranges[0] = .2
            elif self.scan_fault == 'side_obstacle':
                ranges[270] = .3
            elif self.scan_fault == 'partial':
                ranges = ranges[90:271]
                scan.angle_min, scan.angle_max = -math.pi/2, math.pi/2
            elif self.scan_fault == 'no_door':
                ranges = [math.inf] * 361
            elif self.scan_fault == 'frame':
                scan.header.frame_id = 'unknown_laser'
            scan.ranges = ranges
            self.scans.publish(scan)


@contextmanager
def alignment_system(overrides=(), gated=False, fake_grasp=True):
    values = dict(SETTINGS)
    values.update(dict(overrides))
    with yaw_system(fake_grasp=fake_grasp, overrides=tuple(values.items())) as (
            task, peers, driver, executor):
        scene = Scene(task, peers, driver, gated)
        executor.add_node(scene)
        try:
            pump(executor, lambda: task.fine.arm_issue() is None and task.fine.scan is not None)
            spin_for(executor, .1)
            yield task, peers, driver, scene, executor
        finally:
            executor.remove_node(scene)
            scene.destroy_node()


def test_coarse_then_fine_then_half_second_stop_without_arm_call():
    with alignment_system() as (task, peers, driver, scene, executor):
        peers.pose[2] = .20
        goal = peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_YAW')
        pump(executor, lambda: task.state == 'ALIGN_FINE', timeout=12)
        # Nonzero DWA commands after takeover must never be routed.
        driver.raw.linear.x, driver.raw.angular.z = .4, .5
        for _ in range(3):
            peers.goals.publish(goal)
        pump(executor, lambda: task.state == 'WAIT_STOPPED', timeout=15)
        first_stop = time.monotonic()
        spin_for(executor, .25)
        assert task.task_result is None
        pump(executor, lambda: task.task_result == 'ALIGN_SUCCESS', timeout=4)
        assert time.monotonic() - first_stop >= .48
        assert task.state == 'WAIT_GOAL'
        assert peers.calls == task.trigger_count == 0
        assert len(peers.navigation_goals) == 1
        assert task.fine.travel <= SETTINGS['fine_max_travel']
        assert task.fine.rotation <= SETTINGS['fine_max_rotation']
        assert all(v == 0. for state, v, w in scene.commands if state == 'ALIGN_YAW')
        assert all(abs(v) <= .025 and abs(w) <= .06 for state, v, w in scene.commands
                   if state == 'ALIGN_FINE')
        driver.raw.linear.x = .4
        spin_for(executor, .1)
        assert scene.output.linear.x == scene.output.angular.z == 0.
        peers.goals.publish(goal)
        spin_for(executor, .1)
        assert len(peers.navigation_goals) == 1


@pytest.mark.parametrize('fault', [
    'scan_missing', 'nan', 'rear_obstacle', 'side_obstacle', 'partial', 'no_door', 'frame',
    'distance', 'too_close', 'angle', 'odom_missing', 'odom_old', 'tf_missing', 'position',
    'travel', 'rotation', 'arm_missing', 'extended', 'velocity', 'missing_velocity',
    'publisher_conflict', 'dwa_missing', 'controller', 'timeout'])
def test_fine_faults_stop_without_success_or_arm_calls(fault):
    overrides = (('fine_timeout_sec', .4),) if fault == 'timeout' else ()
    with alignment_system(overrides) as (task, peers, driver, scene, executor):
        peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_FINE')
        scene.auto = False
        if fault == 'scan_missing':
            scene.emit_scan = False
        elif fault in ('nan', 'rear_obstacle', 'side_obstacle', 'partial', 'no_door', 'frame'):
            scene.scan_fault = fault
        elif fault == 'distance':
            scene.door_distance = SETTINGS['fine_target_distance'] + .11
        elif fault == 'too_close':
            scene.door_distance = SETTINGS['fine_target_distance'] - .03
        elif fault == 'angle':
            scene.door_yaw = .25
        elif fault == 'odom_missing':
            peers.emit_odom = False
        elif fault == 'odom_old':
            peers.odom_offset = -10**9
        elif fault == 'tf_missing':
            peers.emit_tf = False
        elif fault == 'position':
            peers.pose[0] = 2.
        elif fault == 'travel':
            peers.pose[0] += .11
        elif fault == 'rotation':
            peers.pose[2] += .16
        elif fault == 'arm_missing':
            scene.emit_arm = False
        elif fault in ('extended', 'velocity', 'missing_velocity'):
            scene.arm_fault = fault
        elif fault == 'publisher_conflict':
            peers.create_publisher(Twist, '/cmd_vel_raw', 1)
        elif fault == 'dwa_missing':
            driver.emit = False
        elif fault == 'controller':
            peers.code = 'WAIT_PATH'
        pump(executor, lambda: task.task_result == 'FAILED', timeout=4)
        spin_for(executor, .1)
        assert scene.output.linear.x == scene.output.angular.z == 0.
        assert peers.calls == task.trigger_count == 0
        assert all(s['task_result'] != 'ALIGN_SUCCESS' for s in scene.states)


def test_arm_must_be_retracted_before_goal_forwarding():
    with alignment_system() as (task, peers, driver, scene, executor):
        scene.arm_fault = 'extended'
        spin_for(executor, .05)
        peers.send_goal()
        pump(executor, lambda: task.task_result == 'FAILED')
        assert peers.navigation_goals == []
        assert peers.calls == 0


def test_stop_hold_restarts_when_motion_is_measured():
    with alignment_system() as (task, peers, driver, scene, executor):
        scene.door_distance, scene.door_yaw = SETTINGS['fine_target_distance'], 0.
        peers.send_goal()
        pump(executor, lambda: task.state == 'WAIT_STOPPED')
        scene.auto = False
        spin_for(executor, .25)
        peers.velocity[0] = .015
        spin_for(executor, .08)
        assert task.stop_since is None
        peers.velocity[0] = 0.
        pump(executor, lambda: task.state == 'WAIT_STOPPED')
        spin_for(executor, .3)
        assert task.task_result is None
        pump(executor, lambda: task.task_result == 'ALIGN_SUCCESS')
        assert peers.calls == 0


@pytest.mark.parametrize('trigger', ['true', 'false'])
def test_alignment_launch_can_trigger_existing_server_or_align_only(trigger):
    module = runpy.run_path(str(ARM_SOURCE / 'launch/virtual_arm_navigation.launch.py'))
    actions = module['generate_launch_description']().entities
    assert actions[0].default_value[0].text == 'align'
    context = LaunchContext()
    context.launch_configurations['arm_task'] = 'align'
    context.launch_configurations['open_door_after_align'] = trigger
    includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
    task = includes[-1].launch_description_source.get_launch_description(context)
    nodes = [a for a in task.entities if isinstance(a, LaunchNode) and
             (a.condition is None or a.condition.evaluate(context))]
    expected = {'nav_grasp_task', 'open_door_server'} if trigger == 'true' else {'nav_grasp_task'}
    assert {n.node_executable for n in nodes} == expected


def test_real_gate_fine_motion_stop_and_watchdog(tmp_path):
    share = Path(get_package_share_directory('controller'))
    command = ['ros2', 'run', 'controller', 'safety_gate_node', '--ros-args',
               '--params-file', str(share / 'config/safety_gate.yaml'), '-p', 'use_sim_time:=false']
    with alignment_system(gated=True) as (task, peers, driver, scene, executor):
        status = deque(maxlen=10)
        peers.create_subscription(String, '/controller/safety/status', status.append, 10)
        with processes(tmp_path, [command]):
            pump(executor, lambda: bool(status) and status[-1].data == 'RAW_ZERO')
            peers.send_goal()
            pump(executor, lambda: scene.output.linear.x > 0., timeout=12)
            assert [p.node_name for p in peers.get_publishers_info_by_topic('/cmd_vel')] == ['safety_gate']
            # Gate inhibits full output for an obstacle; task also aborts for lost clearance.
            scene.scan_fault = 'rear_obstacle'
            pump(executor, lambda: task.task_result == 'FAILED')
            pump(executor, lambda: scene.output.linear.x == scene.output.angular.z == 0.)
            task.timer.cancel()
            pump(executor, lambda: status[-1].data == 'RAW_TIMEOUT')
            assert scene.output.linear.x == scene.output.angular.z == 0.
            assert peers.calls == 0


def test_real_gate_completes_both_stages_before_success(tmp_path):
    share = Path(get_package_share_directory('controller'))
    command = ['ros2', 'run', 'controller', 'safety_gate_node', '--ros-args',
               '--params-file', str(share / 'config/safety_gate.yaml'), '-p', 'use_sim_time:=false']
    with alignment_system(gated=True) as (task, peers, driver, scene, executor):
        with processes(tmp_path, [command]):
            pump(executor, lambda: bool(peers.get_publishers_info_by_topic('/cmd_vel')))
            peers.pose[2] = .20
            peers.send_goal()
            pump(executor, lambda: task.task_result is not None, timeout=22)
            assert task.task_result == 'ALIGN_SUCCESS', task.detail
            states = [s['state'] for s in scene.states]
            assert states.index('ALIGN_YAW') < states.index('ALIGN_FINE') < states.index('WAIT_STOPPED')
            assert abs(scene.door_distance - math.cos(scene.door_yaw) *
                       (peers.pose[0] - 1.) - math.sin(scene.door_yaw) *
                       (peers.pose[1] - 1.) - SETTINGS['fine_target_distance']) <= .011
            assert abs(scene.door_yaw - peers.pose[2]) <= .021
            assert peers.calls == task.trigger_count == 0


@pytest.mark.parametrize('fault', ['rear_obstacle', 'partial'])
def test_coarse_refuses_rotation_without_observed_clearance(fault):
    with alignment_system() as (task, peers, driver, scene, executor):
        peers.pose[2] = .7
        scene.scan_fault = fault
        spin_for(executor, .06)
        peers.send_goal()
        pump(executor, lambda: task.task_result == 'FAILED')
        assert not task.motion.active
        assert all(v == w == 0. for state, v, w in scene.commands)
        assert peers.calls == 0


def test_cumulative_motion_budget_includes_return_to_start():
    with alignment_system() as (task, peers, driver, scene, executor):
        scene.auto = False
        peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_FINE')
        peers.pose[1] += .06
        pump(executor, lambda: task.fine.travel > .05)
        assert task.task_result is None
        peers.pose[1] -= .06
        pump(executor, lambda: task.task_result == 'FAILED')
        assert 'FINE_MOTION_BUDGET_EXCEEDED' in task.detail
        assert peers.calls == 0


def test_real_mock_home_allows_selector_to_forward_a(tmp_path):
    # Start the actual Mock hardware at the same existing HOME used by the
    # combined align launch, then exercise the real selector -> task -> goal path.
    config = tmp_path / 'waypoints.yaml'
    config.write_text('goals:\n  A: {x: 1.0, y: 1.0, yaw: 0.0}\n')
    selector_log = tmp_path / 'selector'
    selector_log.mkdir()
    with alignment_system() as (task, peers, driver, scene, executor):
        scene.emit_arm = False
        spin_for(executor, .3)  # Drain synthetic feedback before observing actual hardware.
        task.fine.arm = None
        with processes(tmp_path, [[
                'ros2', 'launch', 'arm_control', 'virtual_arm.launch.py',
                f'virtual_home_config:={ARM_SOURCE / "config/open_door.yaml"}']]):
            pump(executor, lambda: task.fine.arm_issue() is None, timeout=12)
            with processes(selector_log, [[
                    'ros2', 'run', 'task', 'goal_selector', '--ros-args', '-p', 'target:=A',
                    '-p', f'config_file:={config}', '-p', 'publish_interval:=0.05']]):
                pump(executor, lambda: len(peers.navigation_goals) == 1, timeout=12)
                assert peers.navigation_goals[0].pose.position.x == 1.0
                assert task.task_result != 'FAILED', task.detail
                pump(executor, lambda: task.task_result is not None, timeout=15)
                assert task.task_result == 'ALIGN_SUCCESS', task.detail
                assert peers.calls == task.trigger_count == 0


def test_scan_start_stamp_allows_acquisition_delay_but_still_expires():
    with alignment_system() as (task, peers, driver, scene, executor):
        # Hardware-like scan-start stamps: age is acquisition time plus the
        # wait for the next scan, not just time since receipt.
        scene.scan_interval, scene.scan_stamp_age = .12, .14
        peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_FINE')
        spin_for(executor, 1.0)
        assert task.task_result is None, task.detail
        scene.emit_scan = False
        pump(executor, lambda: task.task_result == 'FAILED', timeout=1.)
        assert 'SCAN_' in task.detail
        assert peers.calls == 0
        spin_for(executor, .05)
        assert scene.output.linear.x == scene.output.angular.z == 0.


@pytest.mark.parametrize('base_fault', ['none', 'linear', 'heading'])
def test_alignment_triggers_once_then_allows_arm_motion_and_monitors_base(base_fault):
    with alignment_system(overrides=(('open_door_after_align', True),
                                      ('operation_name', 'OPEN_DOOR'))) as (
            task, peers, driver, scene, executor):
        # The door normal is deliberately outside the coarse map yaw tolerance.
        scene.door_yaw = .08
        peers.release_on_cancel = False
        goal = peers.send_goal()
        pump(executor, lambda: task.state == 'WAIT_STOPPED', timeout=15)
        spin_for(executor, .25)
        assert peers.calls == 0
        pump(executor, lambda: peers.calls == 1)
        assert task.state == 'GRASPING'
        assert task.task_result == 'ALIGN_SUCCESS'
        assert abs(peers.pose[2]) > task.p['heading_tolerance']
        scene.arm_fault = 'extended'
        driver.raw.linear.x, driver.raw.angular.z = .3, .4
        peers.goals.publish(goal)
        peers.send_goal()
        spin_for(executor, .2)
        assert task.state == 'GRASPING', task.detail
        assert peers.calls == task.trigger_count == 1
        assert peers.trigger_velocities == [(0.0,) * 6]
        assert scene.output.linear.x == scene.output.angular.z == 0.
        assert any(s['task_result'] == 'ALIGN_SUCCESS' for s in scene.states)
        if base_fault != 'none':
            scene.auto = False
            if base_fault == 'linear':
                peers.velocity[0] = .02
            else:
                peers.pose[2] += .10
            pump(executor, lambda: task.task_result == 'FAILED' and peers.cancels == 1)
            peers.release.set_result(True)
            pump(executor, lambda: task.grasp_future is None)
            assert task.task_result == 'FAILED'
            assert task.grasp_result == 'IGNORED_SUCCESS'
        else:
            peers.release.set_result(True)
            pump(executor, lambda: task.task_result == 'SUCCESS')
            assert task.grasp_result == 'SUCCESS'
        spin_for(executor, .1)
        assert peers.calls == task.trigger_count == 1
        assert scene.output.linear.x == scene.output.angular.z == 0.


@pytest.mark.parametrize('fault', ['no_door', 'rear_obstacle', 'distance'])
def test_failed_alignment_never_triggers_even_when_operation_enabled(fault):
    with alignment_system(overrides=(('open_door_after_align', True),)) as (
            task, peers, driver, scene, executor):
        if fault == 'distance':
            scene.door_distance = SETTINGS['fine_target_distance'] + .11
        else:
            scene.scan_fault = fault
        spin_for(executor, .05)
        peers.send_goal()
        pump(executor, lambda: task.task_result == 'FAILED')
        assert peers.calls == task.trigger_count == 0


def test_two_stage_alignment_to_real_open_door_mock_and_next_round(tmp_path):
    config = yaml.safe_load((ARM_SOURCE / 'config/open_door.yaml').read_text())
    for section in ('poses', 'gripper'):
        for entry in config[section].values():
            entry['duration_sec'] = .25
    filename = tmp_path / 'door.yaml'
    filename.write_text(yaml.safe_dump(config))
    values = (('open_door_after_align', True), ('operation_name', 'OPEN_DOOR'),
              ('grasp_service', '/arm/open_door'), ('cancel_service', '/arm/cancel_open_door'))
    with alignment_system(overrides=values, fake_grasp=False) as (
            task, peers, driver, scene, executor):
        scene.emit_arm = False
        spin_for(executor, .3)
        task.fine.arm = None
        states = deque(maxlen=2000)
        peers.create_subscription(JointState, '/virtual_arm/joint_states', states.append,
                                  qos_profile_sensor_data)
        commands = [
            ['ros2', 'launch', 'arm_control', 'virtual_arm.launch.py',
             f'virtual_home_config:={filename}'],
            ['ros2', 'run', 'arm_control', 'open_door_server', '--ros-args',
             '-p', f'config_file:={filename}']]
        with processes(tmp_path, commands):
            pump(executor, lambda: task.fine.arm_issue() is None and
                 task.grasp_client.service_is_ready(), timeout=12)
            first = peers.send_goal()
            pump(executor, lambda: task.task_result == 'SUCCESS', timeout=22)
            first_id = task.task_id
            assert task.trigger_count == 1
            assert task.grasp_result == 'SUCCESS'
            assert any(dict(zip(m.name, m.position)).get('arm_2_joint', 0.) > 1.0 for m in states)
            actual = dict(zip(states[-1].name, states[-1].position))
            for i, value in enumerate(config['poses']['RETRACT']['positions'], 1):
                assert actual[f'arm_{i}_joint'] == pytest.approx(value, abs=1e-4)
            assert actual['clamp_left_joint'] == pytest.approx(-.025)
            assert task.fine.arm_issue() is None  # Existing open-gripper terminal pose is safe.
            peers.goals.publish(first)
            spin_for(executor, .1)
            assert task.task_id == first_id
            peers.send_goal()
            pump(executor, lambda: task.task_id != first_id and
                 task.task_result == 'SUCCESS', timeout=15)
            assert task.trigger_count == 1
            assert len(peers.navigation_goals) == 2
            assert all(v == w == 0. for state, v, w in scene.commands if state == 'GRASPING')
