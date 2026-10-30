# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
from contextlib import contextmanager
import os
import signal
import subprocess
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster


def spin_until(node, predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.01)
    assert predicate(), 'Timed out waiting for DWA'


@pytest.fixture
def node():
    os.environ['ROS_DOMAIN_ID'] = str(200 + os.getpid() % 25)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init(args=['--ros-args', '-r', '/tf:=/dwa_test/tf',
                     '-r', '/tf_static:=/dwa_test/tf_static'])
    value = rclpy.create_node('dwa_tracker_test')
    try:
        yield value
    finally:
        value.destroy_node()
        rclpy.shutdown()


@contextmanager
def running():
    # Remap every input/output, including TF; never command a real robot.
    args = [os.environ['DWA_EXECUTABLE'], '--ros-args', '--params-file',
            os.environ['DWA_CONFIG'], '-p', 'use_sim_time:=false',
            '-p', 'planning_frame:=dwa_test_map']
    for topic in ['/plan', '/plan/inflated_grid', '/goal_pose', '/odom',
                  '/cmd_vel_raw', '/tf', '/tf_static']:
        args += ['-r', topic + ':=/dwa_test' + topic]
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            output, _ = process.communicate(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
        assert process.returncode == 0, output.decode()


class Harness:
    def __init__(self, node):
        self.node = node
        self.outputs = []
        self.emit_odom = True
        self.emit_tf = True
        self.stamp_offset_ns = 0
        self.child = 'base_footprint'
        self.velocity = 0.0
        sensors = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = node.create_publisher(Odometry, '/dwa_test/odom', sensors)
        self.grid_pub = node.create_publisher(OccupancyGrid, '/dwa_test/plan/inflated_grid',
                                              latched)
        self.path_pub = node.create_publisher(Path, '/dwa_test/plan', 1)
        self.goal_pub = node.create_publisher(PoseStamped, '/dwa_test/goal_pose', 1)
        self.tf = TransformBroadcaster(node)
        node.create_subscription(Twist, '/dwa_test/cmd_vel_raw', self.outputs.append, 10)
        self.timer = node.create_timer(0.03, self.tick)
        spin_until(node, lambda: self.odom_pub.get_subscription_count() > 0 and
                   self.path_pub.get_subscription_count() > 0)
        grid = OccupancyGrid()
        grid.header.frame_id = 'dwa_test_map'
        grid.info.resolution = 0.05
        grid.info.width = grid.info.height = 200
        grid.info.origin.position.x = grid.info.origin.position.y = -2.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 40000
        self.grid_pub.publish(grid)
        path = Path()
        path.header.frame_id = 'dwa_test_map'
        for x in [0.0, 1.0, 2.0]:
            pose = PoseStamped()
            pose.header.frame_id = path.header.frame_id
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)
        self.goal_pub.publish(path.poses[-1])

    def tick(self):
        stamp = self.node.get_clock().now().to_msg()
        if self.emit_tf:
            transform = TransformStamped()
            transform.header.frame_id = 'dwa_test_map'
            transform.header.stamp = stamp
            transform.child_frame_id = 'base_footprint'
            transform.transform.rotation.w = 1.0
            self.tf.sendTransform(transform)
        if self.emit_odom:
            odom = Odometry()
            odom.header.frame_id = 'odom'
            stamp_ns = stamp.sec * 1000000000 + stamp.nanosec + self.stamp_offset_ns
            odom.header.stamp = Time(sec=stamp_ns // 1000000000,
                                     nanosec=stamp_ns % 1000000000)
            odom.child_frame_id = self.child
            odom.twist.twist.linear.x = self.velocity
            self.odom_pub.publish(odom)

    def moving(self):
        spin_until(self.node, lambda: bool(self.outputs) and self.outputs[-1].linear.x > 0.0)

    def stopped(self):
        spin_until(self.node, lambda: bool(self.outputs) and
                   self.outputs[-1].linear.x == 0.0 and self.outputs[-1].angular.z == 0.0)


def test_odom_timeout_stops_and_recovers(node):
    with running():
        h = Harness(node)
        h.moving()
        h.emit_odom = False
        h.stopped()
        h.emit_odom = True
        h.moving()


@pytest.mark.parametrize('fault', ['future', 'old', 'child', 'nan', 'tf'])
def test_invalid_feedback_or_stale_tf_stops(node, fault):
    with running():
        h = Harness(node)
        h.moving()
        if fault == 'future':
            h.stamp_offset_ns = 1000000000
        elif fault == 'old':
            h.stamp_offset_ns = -1000000000
        elif fault == 'child':
            h.child = 'wrong_base'
        elif fault == 'nan':
            h.velocity = float('nan')
        else:
            h.emit_tf = False
        h.stopped()
