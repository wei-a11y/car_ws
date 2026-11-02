# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Real Mock controllers, the existing JSP/RSP pair, and isolated ROS traffic."""
from collections import defaultdict, deque
from contextlib import contextmanager
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_control.description import ARM_JOINTS, GRIPPER_JOINTS, VIRTUAL_JOINTS


SOURCE = Path(__file__).resolve().parents[1]
URDF = SOURCE.parent / 'urdf/urdf/car_urdf.urdf'


def pump(node, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    assert predicate(), 'Timed out waiting for virtual arm/TF'


@contextmanager
def running_stack(tmp_path):
    # Same scoped JSP override as virtual_arm_navigation.launch, without starting
    # real navigation, sensor drivers or any base command publisher.
    program = '''
from pathlib import Path
from launch import LaunchDescription, LaunchService
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParametersFromFile
import sys
source, urdf = map(Path, sys.argv[1:])
launch = LaunchService()
launch.include_launch_description(LaunchDescription([
    GroupAction([
        SetParametersFromFile(str(source / 'config/joint_state_sources.yaml')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', parameters=[{
                 'robot_description': urdf.read_text(), 'use_sim_time': False}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher'),
    ]),
    IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(source / 'launch/virtual_arm.launch.py'))),
]))
raise SystemExit(launch.run())
'''
    with (tmp_path / 'stack.log').open('w') as log:
        process = subprocess.Popen([sys.executable, '-c', program, str(SOURCE), str(URDF)],
                                   stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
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
            assert process.returncode == 0, (tmp_path / 'stack.log').read_text()


def test_joint_feedback_tf_and_virtual_single_joint_commands(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = str(65 + os.getpid() % 70)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=[])
    node = rclpy.create_node('virtual_arm_integration_test')
    raw, combined = deque(maxlen=100), deque(maxlen=100)
    authorities = defaultdict(set)

    def record_tf(message):
        for transform in message.transforms:
            authorities[transform.child_frame_id].add(transform.header.frame_id)

    node.create_subscription(JointState, '/virtual_arm/joint_states', raw.append,
                             qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', combined.append, 10)
    node.create_subscription(TFMessage, '/tf', record_tf, 100)
    node.create_subscription(TFMessage, '/tf_static', record_tf, QoSProfile(
        depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        with running_stack(tmp_path) as process:
            pump(node, lambda: bool(raw) and bool(combined) and
                 buffer.can_transform('base_link', 'arm_5_link', Time()))
            assert process.poll() is None
            assert set(raw[-1].name) == set(VIRTUAL_JOINTS)
            for topic in ('/joint_states', '/virtual_arm/joint_states', '/tf', '/tf_static'):
                assert len(node.get_publishers_info_by_topic(topic)) == 1, topic
            assert node.get_publishers_info_by_topic('/joint_states')[0].node_name == (
                'joint_state_publisher')
            assert not node.get_publishers_info_by_topic('/cmd_vel')
            assert not node.get_publishers_info_by_topic('/cmd_vel_raw')
            assert not node.get_publishers_info_by_topic('/odom')
            assert ('move_group', '/') not in node.get_node_names_and_namespaces()
            listing = node.create_client(
                ListControllers, '/virtual_arm/controller_manager/list_controllers')
            pump(node, listing.service_is_ready)
            active = set()
            deadline = time.monotonic() + 5
            while len(active) != 3 and time.monotonic() < deadline:
                future = listing.call_async(ListControllers.Request())
                pump(node, future.done)
                active = {c.name for c in future.result().controller if c.state == 'active'}
                rclpy.spin_once(node, timeout_sec=0.05)
            assert active == {'joint_state_broadcaster', 'arm_controller', 'gripper_controller'}
            node.destroy_client(listing)
            model = ET.parse(URDF).getroot()
            for name in ARM_JOINTS + GRIPPER_JOINTS:
                group = ARM_JOINTS if name in ARM_JOINTS else GRIPPER_JOINTS
                controller = 'arm_controller' if name in ARM_JOINTS else 'gripper_controller'
                client = ActionClient(node, FollowJointTrajectory,
                                      f'/virtual_arm/{controller}/follow_joint_trajectory')
                pump(node, client.server_is_ready)
                before = dict(zip(raw[-1].name, raw[-1].position))
                position = -0.1 if name == 'arm_3_joint' else (
                    -0.01 if name in GRIPPER_JOINTS else 0.1)
                target = [position if n == name else before[n] for n in group]
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = list(group)
                point = JointTrajectoryPoint(positions=target)
                point.time_from_start.sec = 1
                goal.trajectory.points = [point]
                pending = client.send_goal_async(goal)
                pump(node, pending.done)
                handle = pending.result()
                assert handle.accepted
                done = handle.get_result_async()
                pump(node, done.done)
                assert done.result().status == GoalStatus.STATUS_SUCCEEDED
                assert done.result().result.error_code == 0

                def feedback_matches():
                    actual = dict(zip(combined[-1].name, combined[-1].position))
                    return all(abs(actual.get(n, math.inf) - v) < 1e-4
                               for n, v in zip(group, target))

                pump(node, feedback_matches)
                assert len(combined[-1].name) == len(set(combined[-1].name))
                actual = dict(zip(raw[-1].name, raw[-1].position))
                assert actual['arm_base_joint'] == pytest.approx(0.0)
                for other in VIRTUAL_JOINTS:
                    if other != name:
                        assert actual[other] == pytest.approx(before[other])
                joint = model.find(f"joint[@name='{name}']")
                parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
                axis = [float(v) for v in joint.find('axis').get('xyz').split()]

                def tf_matches():
                    transform = buffer.lookup_transform(parent, child, Time()).transform
                    if name in ARM_JOINTS:
                        q = transform.rotation
                        return all(abs(v - a * math.sin(position / 2)) < 1e-4
                                   for v, a in zip((q.x, q.y, q.z), axis))
                    origin = [float(v) for v in joint.find('origin').get('xyz').split()]
                    t = transform.translation
                    return all(abs(v - (o + a * position)) < 1e-4
                               for v, o, a in zip((t.x, t.y, t.z), origin, axis))

                pump(node, tf_matches)
                client.destroy()

            # Simulate only the external odometry TF edge to check attachment:
            # virtual controllers must never own or publish this edge themselves.
            base = TransformBroadcaster(node)
            pose = TransformStamped()
            pose.header.frame_id, pose.child_frame_id = 'odom', 'base_footprint'
            pose.transform.rotation.w = 1.0
            pose.header.stamp = node.get_clock().now().to_msg()
            base.sendTransform(pose)
            pump(node, lambda: buffer.can_transform('odom', 'arm_5_link', Time()))
            first = buffer.lookup_transform('odom', 'arm_5_link', Time()).transform.translation.x
            pose.header.stamp = node.get_clock().now().to_msg()
            pose.transform.translation.x = 0.4
            base.sendTransform(pose)
            pump(node, lambda: abs(buffer.lookup_transform(
                'odom', 'arm_5_link', Time()).transform.translation.x - first - 0.4) < 1e-4)
            assert all(len(gids) == 1 for gids in authorities.values()), dict(authorities)
            for name in VIRTUAL_JOINTS:
                child = model.find(f"joint[@name='{name}']/child").get('link')
                assert child in authorities

            # Exercise the installed/user-facing command path too.
            executable = (Path(get_package_prefix('arm_control')) /
                          'lib/arm_control/test_virtual_joint')
            helper = subprocess.Popen([
                str(executable),
                '--joint', 'arm_1_joint', '--position', '0.0', '--duration', '1.0'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                pump(node, lambda: helper.poll() is not None, timeout=12)
                assert helper.returncode == 0, helper.communicate()[0].decode()
            finally:
                if helper.poll() is None:
                    helper.kill()
                    helper.wait()
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('args', [
    ['--joint', 'L_wheel_joint', '--position', '0.1'],
    ['--joint', 'arm_1_joint', '--position', '99'],
    ['--joint', 'arm_1_joint', '--position', 'nan'],
    ['--joint', 'arm_1_joint', '--position', '0.1', '--duration', '0.1'],
])
def test_single_joint_tool_rejects_nonarm_or_invalid_commands(args):
    result = subprocess.run([sys.executable, str(SOURCE / 'scripts/test_virtual_joint'), *args],
                            capture_output=True, timeout=5)
    assert result.returncode == 2, result.stderr.decode()
