# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
from contextlib import contextmanager
import math
import os
import signal
import subprocess
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped, Twist
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def spin_until(node, predicate, timeout=8.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not predicate():
        rclpy.spin_once(node, timeout_sec=0.01)
    assert predicate(), 'Timed out waiting for DWA'


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.005)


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
def running(*overrides):
    # Remap every input/output, including TF; never command a real robot.
    args = [os.environ['DWA_EXECUTABLE'], '--ros-args', '--params-file',
            os.environ['DWA_CONFIG'], '-p', 'use_sim_time:=false',
            '-p', 'planning_frame:=dwa_test_map']
    for topic in ['/plan', '/plan/inflated_grid', '/goal_pose', '/odom',
                  '/cmd_vel_raw', '/tf', '/tf_static', '/scan',
                  '/controller/dwa/obstacles', '/controller/dwa/status']:
        args += ['-r', topic + ':=/dwa_test' + topic]
    args += list(overrides)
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
        self.statuses = []
        self.robot_x = 0.0
        self.emit_odom = True
        self.emit_tf = True
        self.emit_scan = True
        self.scan_ranges = [float('inf')] * 3
        self.scan_frame = 'base_footprint'
        self.stamp_offset_ns = 0
        self.child = 'base_footprint'
        self.velocity = 0.0
        sensors = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odom_pub = node.create_publisher(Odometry, '/dwa_test/odom', sensors)
        self.scan_pub = node.create_publisher(LaserScan, '/dwa_test/scan', sensors)
        self.grid_pub = node.create_publisher(OccupancyGrid, '/dwa_test/plan/inflated_grid',
                                              latched)
        self.path_pub = node.create_publisher(Path, '/dwa_test/plan', 1)
        self.goal_pub = node.create_publisher(PoseStamped, '/dwa_test/goal_pose', 1)
        self.tf = TransformBroadcaster(node)
        node.create_subscription(Twist, '/dwa_test/cmd_vel_raw', self.outputs.append, 10)
        node.create_subscription(String, '/dwa_test/controller/dwa/status',
                                 lambda m: self.statuses.append(m.data), 10)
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
        path.header.stamp = node.get_clock().now().to_msg()
        for x in [0.0, 1.0, 2.0]:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path = path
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
            transform.transform.translation.x = self.robot_x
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
        if self.emit_scan:
            scan = LaserScan()
            scan.header.frame_id = self.scan_frame
            # Scan time lies between two already published transforms.
            stamp_ns = stamp.sec * 1000000000 + stamp.nanosec - 40000000
            scan.header.stamp = Time(sec=stamp_ns // 1000000000,
                                     nanosec=stamp_ns % 1000000000)
            scan.angle_min = -1.0
            scan.angle_max = 1.0
            scan.angle_increment = 1.0
            scan.range_min = 0.1
            scan.range_max = 8.0
            scan.ranges = list(self.scan_ranges)
            self.scan_pub.publish(scan)

    def moving(self):
        spin_until(self.node, lambda: bool(self.outputs) and self.outputs[-1].linear.x > 0.0)

    def stopped(self):
        spin_until(self.node, lambda: bool(self.outputs) and
                   self.outputs[-1].linear.x == 0.0 and self.outputs[-1].angular.z == 0.0)


@pytest.mark.parametrize('ignore_radius, expected_points', [(None, 1), (0.0, 2)])
def test_sensor_centered_ignore_radius_and_disable_override(node, ignore_radius, expected_points):
    overrides = () if ignore_radius is None else ('-p', f'scan_ignore_radius:={ignore_radius}')
    with running(*overrides):
        h = Harness(node)
        clouds = []
        node.create_subscription(PoseArray, '/dwa_test/controller/dwa/obstacles',
                                 clouds.append, 1)
        h.scan_ranges = [0.19, float('inf'), 0.6]
        spin_until(node, lambda: bool(clouds) and len(clouds[-1].poses) == expected_points)
        distances = sorted(math.hypot(p.position.x, p.position.y) for p in clouds[-1].poses)
        assert distances[-1] == pytest.approx(0.6)
        if ignore_radius == 0.0:
            assert distances[0] == pytest.approx(0.19)
        assert h.scan_ranges[0] == 0.19


def test_odom_timeout_stops_and_recovers(node):
    with running():
        h = Harness(node)
        h.moving()
        h.emit_odom = False
        h.stopped()
        h.emit_odom = True
        h.moving()


def test_scan_timeout_stops_and_recovers(node):
    with running():
        h = Harness(node)
        h.moving()
        h.emit_scan = False
        h.stopped()
        h.emit_scan = True
        h.moving()


def test_transient_missing_scan_tf_preserves_fresh_obstacles(node):
    with running():
        h = Harness(node)
        h.moving()
        start = len(h.outputs)
        h.scan_frame = 'temporarily_missing'
        spin_for(node, 0.10)
        h.scan_frame = 'base_footprint'
        spin_for(node, 0.10)
        assert len(h.outputs) > start
        assert all(m.linear.x > 0.0 for m in h.outputs[start:])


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


def new_request(h, end_x):
    path = Path()
    path.header.frame_id = 'dwa_test_map'
    path.header.stamp = h.node.get_clock().now().to_msg()
    for x in [0.0, 1.0, end_x]:
        pose = PoseStamped()
        pose.header = path.header
        pose.pose.position.x = x
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


def assert_zero_since(h, start):
    assert len(h.outputs) > start
    assert all(m.linear.x == 0.0 and m.angular.z == 0.0 for m in h.outputs[start:])


@pytest.mark.parametrize('end_x', [2.0, 3.0])
def test_new_goal_waits_for_matching_path_and_rejects_old_path(node, end_x):
    with running():
        h = Harness(node)
        h.moving()
        path = new_request(h, end_x)
        h.goal_pub.publish(path.poses[-1])
        spin_until(node, lambda: bool(h.statuses) and h.statuses[-1] == 'WAIT_PATH')
        start = len(h.outputs)
        h.path_pub.publish(h.path)
        spin_for(node, 0.15)
        assert_zero_since(h, start)
        h.path_pub.publish(path)
        h.moving()


def test_path_before_goal_is_correlated_without_losing_goal(node):
    with running():
        h = Harness(node)
        h.moving()
        path = new_request(h, 3.0)
        h.path_pub.publish(path)
        spin_for(node, 0.10)
        h.goal_pub.publish(path.poses[-1])
        spin_for(node, 0.15)
        h.moving()
        assert h.statuses[-1] == 'READY'


def test_goal_reached_latches_zero_until_new_goal(node):
    with running():
        h = Harness(node)
        h.moving()
        h.robot_x = 1.95
        spin_until(node, lambda: bool(h.statuses) and h.statuses[-1] == 'GOAL_REACHED')
        start = len(h.outputs)
        h.robot_x = 1.80  # Pose jitter outside tolerance must not restart the old Goal.
        spin_for(node, 0.15)
        assert_zero_since(h, start)
        path = new_request(h, 3.0)
        h.goal_pub.publish(path.poses[-1])
        h.path_pub.publish(path)
        h.moving()


def test_empty_path_cancels_motion(node):
    with running():
        h = Harness(node)
        h.moving()
        h.path_pub.publish(Path())
        spin_until(node, lambda: bool(h.statuses) and h.statuses[-1] == 'WAIT_PATH')
        start = len(h.outputs)
        spin_for(node, 0.15)
        assert_zero_since(h, start)


@contextmanager
def running_gate():
    args = [os.environ['GATE_EXECUTABLE'], '--ros-args', '--params-file',
            os.environ['GATE_CONFIG'], '-p', 'use_sim_time:=false',
            '-p', 'scan_frame:=dwa_test_laser']
    for topic in ['/scan', '/tf', '/tf_static', '/cmd_vel_raw', '/cmd_vel',
                  '/controller/safety/status', '/controller/safety/min_range']:
        args += ['-r', topic + ':=/dwa_test' + topic]
    process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    try:
        yield process
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        output, _ = process.communicate(timeout=5.0)
        assert process.returncode == 0, output.decode()


class NavigationLoop(Harness):
    """Ideal differential drive and ray/circle LiDAR, isolated from hardware."""

    def __init__(self, node):
        self.y = self.yaw = 0.0
        self.applied = Twist()
        self.max_deviation = 0.0
        self.minimum_clearance = float('inf')
        self.last_step = time.monotonic()
        self.gate_codes = []
        super().__init__(node)
        self.static_tf = StaticTransformBroadcaster(node)
        laser = TransformStamped()
        laser.header.frame_id = 'base_footprint'
        laser.child_frame_id = 'dwa_test_laser'
        laser.transform.rotation.w = 1.0
        self.static_tf.sendTransform(laser)
        node.create_subscription(Twist, '/dwa_test/cmd_vel', self.apply, 10)
        node.create_subscription(String, '/dwa_test/controller/safety/status',
                                 lambda m: self.gate_codes.append(m.data), 10)
        self.path = new_request(self, 3.0)
        self.goal_pub.publish(self.path.poses[-1])
        self.path_pub.publish(self.path)

    def apply(self, msg):
        self.applied = msg

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last_step, 0.1)
        self.last_step = now
        v, w = self.applied.linear.x, self.applied.angular.z
        self.robot_x += v * math.cos(self.yaw + w * dt / 2) * dt
        self.y += v * math.sin(self.yaw + w * dt / 2) * dt
        self.yaw += w * dt
        self.max_deviation = max(self.max_deviation, abs(self.y))
        self.minimum_clearance = min(self.minimum_clearance,
                                     math.hypot(1.2 - self.robot_x, self.y) - 0.18)
        stamp = self.node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.frame_id = 'dwa_test_map'
        transform.header.stamp = stamp
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = self.robot_x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = math.sin(self.yaw / 2)
        transform.transform.rotation.w = math.cos(self.yaw / 2)
        self.tf.sendTransform(transform)
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.header.stamp = stamp
        odom.child_frame_id = 'base_footprint'
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)
        scan = LaserScan()
        scan.header.frame_id = 'dwa_test_laser'
        scan.header.stamp = stamp
        scan.angle_min = -math.pi
        scan.angle_increment = 2 * math.pi / 360
        scan.angle_max = scan.angle_min + 360 * scan.angle_increment
        scan.range_min, scan.range_max = 0.05, 8.0
        cx, cy = 1.2 - self.robot_x, -self.y
        ranges = []
        for i in range(361):
            angle = self.yaw + scan.angle_min + i * scan.angle_increment
            along = cx * math.cos(angle) + cy * math.sin(angle)
            perpendicular_sq = cx * cx + cy * cy - along * along
            if along > 0.0 and perpendicular_sq <= 0.18 ** 2:
                ranges.append(along - math.sqrt(max(0.0, 0.18 ** 2 - perpendicular_sq)))
            else:
                ranges.append(float('inf'))
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def test_live_scan_dwa_gate_loop_detours_returns_and_stops_at_original_goal(node):
    with running(), running_gate():
        h = NavigationLoop(node)
        spin_until(node, lambda: bool(h.statuses) and h.statuses[-1] == 'GOAL_REACHED',
                   timeout=32.0)
        spin_for(node, 0.1)
        assert math.hypot(3.0 - h.robot_x, h.y) <= 0.16
        assert h.max_deviation > 0.5
        assert abs(h.y) < 0.10
        assert h.minimum_clearance > 0.355 + 0.02
        assert h.applied.linear.x == 0.0 and h.applied.angular.z == 0.0
        assert 'CLEAR' in h.gate_codes
        assert 'OBSTACLE_STOP' not in h.gate_codes
