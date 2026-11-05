# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Final yaw control, command ownership, stop gates and preserved Mock execution."""
from collections import deque
from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist
import pytest
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
import yaml

from task_runtime.final_yaw import YawController
from test_nav_grasp import ARM_SOURCE, TASK_SOURCE, pump, spin_for, system


SETTINGS = yaml.safe_load((TASK_SOURCE / 'config/nav_open_door.yaml').read_text())[
    'nav_grasp_task']['ros__parameters']


@pytest.mark.parametrize('initial', [-3.1, -0.7, -0.051, 0.0, 0.04, 0.7, 3.1])
def test_closed_loop_limits_convergence_and_hysteresis(initial):
    controller = YawController(0.05, 0.03, 0.8, 0.4, 0.15, 0.3)
    error, rate, previous = initial, 0.0, 0.0
    for _ in range(2000):
        command = controller.step(error, rate, 0.05)
        assert abs(command) <= 0.15 + 1e-12
        if command != 0:
            assert abs(command - previous) <= 0.3 * 0.05 + 1e-12
        rate += max(-0.03, min(0.03, command - rate))
        error = math.atan2(math.sin(error - rate * 0.05), math.cos(error - rate * 0.05))
        previous = command
        if controller.aligned and abs(rate) < 0.001:
            break
    assert controller.aligned
    assert abs(error) <= 0.05
    for noise in (0.031, -0.032, 0.049, -0.049, 0.02):
        assert controller.step(noise, 0.0, 0.05) == 0.0
    assert controller.step(0.051, 0.0, 0.05) > 0.0


def test_wraparound_and_rate_feedback_brake_without_reversing():
    controller = YawController(0.05, 0.03, 0.8, 0.4, 0.15, 0.3)
    assert controller.step(2 * math.pi - 0.2, 0.0, 0.05) < 0
    assert controller.step(-0.1, -0.5, 0.05) <= 0
    with pytest.raises(ValueError):
        controller.step(float('nan'), 0.0, 0.05)


class Driver(Node):
    def __init__(self, peers):
        super().__init__('dwa_controller')
        self.peers = peers
        self.emit, self.auto = True, False
        self.raw = Twist()
        self.received = deque(maxlen=2000)
        self.command = Twist()
        self.rate, self.last = 0.0, time.monotonic()
        self.publisher = self.create_publisher(Twist, '/task/arrival/navigation_cmd', 1)
        self.create_subscription(Twist, '/cmd_vel_raw', self.on_command, 1)
        self.create_timer(0.02, self.tick)

    def on_command(self, msg):
        self.command = msg
        self.received.append(msg)

    def tick(self):
        wall = time.monotonic()
        dt, self.last = min(0.05, wall - self.last), wall
        if self.auto:
            change = 0.6 * dt
            self.rate += max(-change, min(change, self.command.angular.z - self.rate))
            self.peers.pose[2] += self.rate * dt
            self.peers.velocity[5] = self.rate
        if self.emit:
            self.publisher.publish(self.raw)


@contextmanager
def yaw_system(fake_grasp=True, overrides=()):
    values = dict(SETTINGS)
    values.update(grasp_service='/arm/fixed_grasp', cancel_service='/arm/cancel_fixed_grasp',
                  navigation_timeout_sec=30.0, grasp_timeout_sec=15.0)
    values.update(dict(overrides))
    with system(fake_grasp=fake_grasp, overrides=tuple(values.items())) as (
            task, peers, executor):
        driver = Driver(peers)
        executor.add_node(driver)
        try:
            if fake_grasp:
                peers.start_task(task, executor)
            pump(executor, lambda: task.motion.navigation is not None and
                 task.motion.issue() is None)
            yield task, peers, driver, executor
        finally:
            executor.remove_node(driver)
            driver.destroy_node()


def test_closed_loop_then_continuous_stop_and_once_only():
    with yaw_system(overrides=(('stop_hold_sec', 0.5),)) as (task, peers, driver, executor):
        # The default task needs arrival/stop feedback, without any door scan.
        assert task.fine is None
        subscriptions = task.get_subscriber_names_and_types_by_node(
            task.get_name(), task.get_namespace())
        assert '/scan' not in dict(subscriptions)
        peers.pose[2] = 0.25
        driver.auto = True
        goal = peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_YAW')
        assert peers.calls == 0
        for _ in range(3):
            peers.goals.publish(goal)
        pump(executor, lambda: task.state == 'WAIT_STOPPED', timeout=12)
        assert peers.calls == 0
        spin_for(executor, 0.2)
        assert peers.calls == 0
        # A measured angular velocity spike must reset the entire stopped interval.
        driver.auto = False
        peers.velocity[5] = 0.1
        spin_for(executor, 0.07)
        peers.velocity[5] = 0.0
        spin_for(executor, 0.3)
        assert peers.calls == 0
        pump(executor, lambda: peers.calls == 1)
        assert peers.trigger_velocities == [(0.0,) * 6]
        assert all(abs(c.angular.z) <= SETTINGS['yaw_max_speed'] + 1e-9 for c in driver.received)
        assert all(c.linear.x == c.linear.y == c.linear.z == 0 for c in driver.received)
        assert len(peers.navigation_goals) == 1
        peers.release.set_result(True)
        pump(executor, lambda: task.task_result == 'SUCCESS')
        peers.goals.publish(goal)
        spin_for(executor, 0.2)
        assert peers.calls == task.trigger_count == 1


@pytest.mark.parametrize('arrival_distance', [None, 0.147])
def test_arrival_margin_handles_small_pose_update_without_widening_task_guard(arrival_distance):
    deployment = yaml.safe_load((TASK_SOURCE.parent / 'urdf/config/navigation_baseline.yaml').read_text())
    deployed_distance = deployment['dwa_controller']['ros__parameters']['goal_tolerance']
    with yaw_system() as (task, peers, driver, executor):
        peers.pose[:] = [1.0 - (deployed_distance if arrival_distance is None else
                               arrival_distance), 1.0, 0.25]
        driver.auto = True
        peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_YAW')
        assert peers.calls == 0
        # Reproduce the small pose change observed after DWA latched arrival.
        peers.pose[0] -= 0.006
        if arrival_distance is None:
            pump(executor, lambda: peers.calls == 1, timeout=12)
            assert task.trigger_count == 1
            peers.release.set_result(True)
            pump(executor, lambda: task.task_result == 'SUCCESS')
        else:
            pump(executor, lambda: task.task_result == 'FAILED')
            assert peers.calls == task.trigger_count == 0
            assert 'POSITION_NOT_REACHED: distance=0.1530 m; limit=0.1500 m' in task.detail


def test_no_yaw_before_position_arrival_and_normal_navigation_forwarding():
    with yaw_system() as (task, peers, driver, executor):
        peers.pose[:] = [2.0, 1.0, 0.5]
        driver.raw.linear.x = 0.1
        peers.send_goal()
        pump(executor, lambda: any(c.linear.x == 0.1 for c in driver.received))
        assert not task.motion.active
        assert all(c.angular.z == 0.0 for c in driver.received)
        peers.pose[0] = 1.0
        driver.raw = Twist()
        pump(executor, lambda: task.state == 'ALIGN_YAW')
        spin_for(executor, 0.05)
        assert driver.received[-1].linear.x == 0
        assert driver.received[-1].angular.z < 0
        assert peers.calls == 0


@pytest.mark.parametrize('fault', [
    'odom_missing', 'odom_old', 'tf_missing', 'position', 'translation', 'nonfinite',
    'raw_timeout', 'raw_nan', 'controller', 'publisher_conflict', 'timeout'])
def test_faults_during_alignment_stop_and_never_trigger_arm(fault):
    overrides = (('yaw_timeout_sec', 0.35),) if fault == 'timeout' else ()
    with yaw_system(overrides=overrides) as (task, peers, driver, executor):
        peers.pose[2] = 0.7
        peers.send_goal()
        pump(executor, lambda: task.state == 'ALIGN_YAW' and
             any(c.angular.z != 0 for c in driver.received))
        if fault == 'odom_missing':
            peers.emit_odom = False
        elif fault == 'odom_old':
            peers.odom_offset = -10**9
        elif fault == 'tf_missing':
            peers.emit_tf = False
        elif fault == 'position':
            peers.pose[0] = 2.0
        elif fault == 'translation':
            peers.velocity[0] = 0.1
        elif fault == 'nonfinite':
            peers.velocity[5] = float('nan')
        elif fault == 'raw_timeout':
            driver.emit = False
        elif fault == 'raw_nan':
            driver.raw.angular.z = float('nan')
        elif fault == 'controller':
            peers.code = 'WAIT_PATH'
        elif fault == 'publisher_conflict':
            peers.create_publisher(Twist, '/cmd_vel_raw', 1)
        pump(executor, lambda: task.task_result == 'FAILED')
        spin_for(executor, 0.1)
        assert driver.received[-1].linear.x == driver.received[-1].angular.z == 0.0
        assert peers.calls == 0


def test_zero_command_during_arm_and_motion_cancels_without_success():
    with yaw_system() as (task, peers, driver, executor):
        peers.release_on_cancel = False
        peers.send_goal()
        pump(executor, lambda: peers.calls == 1)
        driver.raw.linear.x, driver.raw.angular.z = 0.1, 0.2
        spin_for(executor, 0.1)
        assert driver.received[-1].linear.x == driver.received[-1].angular.z == 0.0
        peers.velocity[5] = 0.1
        pump(executor, lambda: task.task_result == 'FAILED' and peers.cancels == 1)
        peers.release.set_result(True)
        pump(executor, lambda: task.grasp_future is None)
        assert task.task_result == 'FAILED'
        assert task.grasp_result == 'IGNORED_SUCCESS'


@contextmanager
def processes(tmp_path, commands):
    running, logs = [], []
    try:
        for i, command in enumerate(commands):
            log = (tmp_path / f'process_{i}.log').open('w')
            logs.append(log)
            running.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                            start_new_session=True))
        yield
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
            (tmp_path / f'process_{i}.log').read_text() for i in range(len(running))]


@pytest.mark.parametrize('valid', [True, False])
def test_yaw_to_real_open_door_service_and_existing_mock(tmp_path, valid):
    data = yaml.safe_load((ARM_SOURCE / 'config/open_door.yaml').read_text())
    for section in ('poses', 'gripper'):
        for entry in data[section].values():
            entry['duration_sec'] = 0.25
    if not valid:
        del data['poses']['RETRACT']
    config_file = tmp_path / 'door.yaml'
    config_file.write_text(yaml.safe_dump(data))
    server = Path(get_package_prefix('arm_control')) / 'lib/arm_control/open_door_server'
    with yaw_system(fake_grasp=False, overrides=(
            ('grasp_service', '/arm/open_door'), ('cancel_service', '/arm/cancel_open_door'))
            ) as (task, peers, driver, executor):
        states = deque(maxlen=1)
        peers.create_subscription(JointState, '/virtual_arm/joint_states', states.append,
                                  qos_profile_sensor_data)
        with processes(tmp_path, [
                ['ros2', 'launch', 'arm_control', 'virtual_arm.launch.py'],
                [str(server), '--ros-args', '-p', f'config_file:={config_file}']]):
            peers.start_task(task, executor)
            peers.pose[2], driver.auto = 0.2, True
            goal = peers.send_goal()
            pump(executor, lambda: task.task_result is not None, timeout=20)
            assert task.task_result == ('SUCCESS' if valid else 'FAILED'), task.detail
            assert task.trigger_count == 1
            assert states
            actual = dict(zip(states[-1].name, states[-1].position))
            expected = data['poses']['RETRACT']['positions'] if valid else [0.0] * 5
            for i, value in enumerate(expected, 1):
                assert actual[f'arm_{i}_joint'] == pytest.approx(value, abs=1e-4)
            assert actual['clamp_left_joint'] == pytest.approx(-0.025 if valid else 0.0)
            peers.goals.publish(goal)
            spin_for(executor, 0.1)
            assert task.trigger_count == len(peers.navigation_goals) == 1


def test_actual_node_qualified_remap_keeps_safety_gate_as_final_publisher(tmp_path):
    # Execute the outer launch's actual SetRemap action against real DWA/Safety Gate
    # processes, without navigation, robot drivers or a shared ROS domain.
    program = '''
from pathlib import Path
import runpy, sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, GroupAction
from launch_ros.actions import Node, SetRemap
module = runpy.run_path(sys.argv[1])
outer = module['generate_launch_description']().entities
group = next(a for a in outer if isinstance(a, GroupAction))
remap = next(a for a in group.get_sub_entities() if isinstance(a, SetRemap))
share = Path(get_package_share_directory('controller'))
service = LaunchService()
service.include_launch_description(LaunchDescription([
    DeclareLaunchArgument('arm_task', default_value='open_door'),
    GroupAction([remap,
        Node(package='controller', executable='dwa_tracker_node', name='dwa_controller',
             parameters=[str(share / 'config/dwa_tracker.yaml')]),
        Node(package='controller', executable='safety_gate_node', name='safety_gate',
             parameters=[str(share / 'config/safety_gate.yaml'), {'use_sim_time': False}]),
    ])]))
raise SystemExit(service.run())
'''
    with system(overrides=tuple(SETTINGS.items())) as (task, peers, executor):
        with processes(tmp_path, [[sys.executable, '-c', program,
                                  str(ARM_SOURCE / 'launch/virtual_arm_navigation.launch.py')]]):
            pump(executor, lambda: len(peers.get_publishers_info_by_topic('/cmd_vel')) == 1)
            pump(executor, lambda: len(peers.get_publishers_info_by_topic(
                '/task/arrival/navigation_cmd')) == 1)
            assert [p.node_name for p in peers.get_publishers_info_by_topic('/cmd_vel_raw')] == [
                'nav_grasp_task']
            assert [p.node_name for p in peers.get_publishers_info_by_topic('/cmd_vel')] == [
                'safety_gate']
            assert [p.node_name for p in peers.get_publishers_info_by_topic(
                '/task/arrival/navigation_cmd')] == ['dwa_controller']
            pump(executor, lambda: any(s.node_name == 'safety_gate' for s in
                 peers.get_subscriptions_info_by_topic('/cmd_vel_raw')))
            assert not any(s.node_name == 'safety_gate' for s in
                           peers.get_subscriptions_info_by_topic('/task/arrival/navigation_cmd'))
            assert task.state == 'WAIT_GOAL'


def test_real_safety_gate_blocks_turn_and_raw_watchdog_stops_on_task_loss(tmp_path):
    share = Path(get_package_share_directory('controller'))
    command = ['ros2', 'run', 'controller', 'safety_gate_node', '--ros-args',
               '--params-file', str(share / 'config/safety_gate.yaml'),
               '-p', 'use_sim_time:=false', '-p', 'scan_frame:=laser_link']
    with yaw_system() as (task, peers, driver, executor):
        scans = peers.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'base_footprint', 'laser_link'
        transform.header.stamp = peers.get_clock().now().to_msg()
        transform.transform.rotation.w = 1.0
        broadcaster = StaticTransformBroadcaster(peers)
        broadcaster.sendTransform(transform)
        distance, output, status = [8.0], deque(maxlen=10), deque(maxlen=10)

        def scan():
            msg = LaserScan()
            msg.header.frame_id, msg.header.stamp = 'laser_link', peers.get_clock().now().to_msg()
            msg.angle_min, msg.angle_max, msg.angle_increment = -math.pi, math.pi, math.pi / 180
            msg.range_min, msg.range_max = 0.05, 10.0
            msg.ranges = distance * 361
            scans.publish(msg)

        peers.create_timer(0.04, scan)
        peers.create_subscription(Twist, '/cmd_vel', output.append, 1)
        peers.create_subscription(String, '/controller/safety/status', status.append, 10)
        with processes(tmp_path, [command]):
            peers.pose[2] = 0.7
            peers.send_goal()
            pump(executor, lambda: bool(output) and output[-1].angular.z != 0.0)
            distance[0] = 0.1
            pump(executor, lambda: bool(status) and status[-1].data == 'OBSTACLE_STOP')
            assert output[-1].angular.z == 0.0
            assert peers.calls == 0
            distance[0] = 8.0
            pump(executor, lambda: output[-1].angular.z != 0.0)
            task.timer.cancel()  # Simulate loss of the task's raw-command heartbeat.
            pump(executor, lambda: status[-1].data == 'RAW_TIMEOUT')
            assert output[-1].angular.z == output[-1].linear.x == 0.0
            assert peers.calls == 0
