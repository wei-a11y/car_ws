# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Small, bounded LiDAR corrections; command ownership stays with FinalYaw."""
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
import yaml

from task_runtime.final_yaw import YawController
from task_runtime.node import angle_error, yaw_of


DEFAULTS = dict(
    fine_align_enabled=False, scan_topic='/scan', scan_frame='laser',
    arm_state_topic='/virtual_arm/joint_states',
    fine_scan_timeout_sec=0.30, fine_arm_timeout_sec=0.25,
    fine_arm_tolerance=0.05, fine_slide_tolerance=0.01, fine_gripper_tolerance=0.005,
    fine_arm_velocity_tolerance=0.02,
    fine_roi_x_min=0.35, fine_roi_x_max=1.2, fine_roi_half_width=0.35,
    fine_min_points=15, fine_min_span=0.4, fine_inlier_distance=0.015,
    fine_inlier_ratio=0.85, fine_max_rmse=0.008,
    fine_target_distance=0.85, fine_distance_tolerance=0.01,
    fine_yaw_tolerance=0.02, fine_yaw_stop_tolerance=0.01,
    fine_max_distance_error=0.08, fine_max_yaw_error=0.12,
    fine_max_travel=0.10, fine_max_rotation=0.15,
    fine_max_linear_speed=0.025, fine_max_angular_speed=0.06,
    fine_linear_kp=0.35, fine_linear_accel=0.05,
    fine_timeout_sec=25.0, fine_robot_radius=0.355, fine_clearance_margin=0.10,
    fine_max_beam_gap=0.04)


def fit_door(points, p):
    """Deterministic RANSAC followed by total least squares; reject weak/ambiguous fits."""
    if len(points) < p['fine_min_points']:
        raise ValueError(
            f'DOOR_TOO_FEW_POINTS: points={len(points)}; minimum={p["fine_min_points"]}; '
            f'roi_x=[{p["fine_roi_x_min"]:.3f}, {p["fine_roi_x_max"]:.3f}] m; '
            f'roi_y=[{-p["fine_roi_half_width"]:.3f}, {p["fine_roi_half_width"]:.3f}] m')
    sample = points[::max(1, len(points) // 20)]
    best = []
    for i, (ax, ay) in enumerate(sample):
        for bx, by in sample[i + 1:]:
            length = math.hypot(bx - ax, by - ay)
            if length < p['fine_min_span'] / 2:
                continue
            nx, ny = (by - ay) / length, (ax - bx) / length
            d = nx * ax + ny * ay
            hits = [(x, y) for x, y in points
                    if abs(nx * x + ny * y - d) <= p['fine_inlier_distance']]
            if len(hits) > len(best):
                best = hits
    if len(best) < max(p['fine_min_points'], p['fine_inlier_ratio'] * len(points)):
        raise ValueError('DOOR_AMBIGUOUS_OR_OUTLIERS')
    cx = sum(x for x, _ in best) / len(best)
    cy = sum(y for _, y in best) / len(best)
    xx = sum((x - cx)**2 for x, _ in best)
    yy = sum((y - cy)**2 for _, y in best)
    xy = sum((x - cx) * (y - cy) for x, y in best)
    tangent = 0.5 * math.atan2(2 * xy, xx - yy)
    nx, ny = -math.sin(tangent), math.cos(tangent)
    if nx < 0:
        nx, ny = -nx, -ny
    distance, yaw = nx * cx + ny * cy, math.atan2(ny, nx)
    along = [-ny * x + nx * y for x, y in best]
    rmse = math.sqrt(sum((nx*x + ny*y - distance)**2 for x, y in best) / len(best))
    if max(along) - min(along) < p['fine_min_span'] or rmse > p['fine_max_rmse']:
        raise ValueError('DOOR_FIT_UNRELIABLE')
    return distance, yaw


class DoorAlignment:
    def __init__(self, node):
        self.node, self.p = node, node.p
        p = self.p
        if not p['final_yaw_enabled'] or p['stop_hold_sec'] < 0.5:
            raise ValueError('Fine alignment requires FinalYaw and stop_hold_sec >= 0.5')
        if not (p['fine_roi_x_min'] < p['fine_target_distance'] < p['fine_roi_x_max'] and
                p['fine_distance_tolerance'] < p['fine_max_distance_error'] <=
                p['fine_max_travel'] and p['fine_yaw_stop_tolerance'] <
                p['fine_yaw_tolerance'] < p['fine_max_yaw_error'] <= p['fine_max_rotation'] and
                p['fine_inlier_ratio'] <= 1 and p['fine_min_points'] >= 3 and
                p['fine_max_beam_gap'] < math.pi):
            raise ValueError('Inconsistent fine alignment bounds')
        # Reuse the existing HOME and slide/gripper initialization; never execute a HOME here.
        share = Path(get_package_share_directory('arm_control'))
        config = node.declare_parameter(
            'alignment_arm_config', str(share / 'config/open_door.yaml')).value
        initial = node.declare_parameter(
            'alignment_arm_initial', str(share / 'config/initial_positions.yaml')).value
        self.home = yaml.safe_load(Path(initial).read_text())['initial_positions']
        arm_config = yaml.safe_load(Path(config).read_text())
        home = arm_config['poses']['HOME']['positions']
        opened = arm_config['gripper']['OPEN']['positions']
        if len(home) != 5:
            raise ValueError('Existing HOME must contain five arm joints')
        if len(opened) != 2 or not all(math.isfinite(v) for v in opened):
            raise ValueError('Existing OPEN must contain two finite gripper positions')
        self.gripper_open = dict(zip(('clamp_left_joint', 'clamp_right_joint'), opened))
        self.home.update({f'arm_{i}_joint': value for i, value in enumerate(home, 1)})
        if len(self.home) != 8 or not all(math.isfinite(v) for v in self.home.values()):
            raise ValueError('Invalid existing arm safe pose')
        self.scan = self.arm = None
        self.scan_received = self.arm_received = 0.0
        node.create_subscription(LaserScan, p['scan_topic'], self.on_scan, qos_profile_sensor_data)
        node.create_subscription(JointState, p['arm_state_topic'], self.on_arm, qos_profile_sensor_data)
        self.reset()

    def reset(self):
        self.active = False
        self.started = self.last_step = 0.0
        self.command = Twist()
        self.last_pose = None
        self.travel = self.rotation = 0.0
        self.linear = 0.0
        self.hold_yaw_error = None
        self.yaw = YawController(
            self.p['fine_yaw_tolerance'], self.p['fine_yaw_stop_tolerance'],
            self.p['yaw_kp'], self.p['yaw_kd'], self.p['fine_max_angular_speed'],
            self.p['yaw_max_accel'])

    def on_scan(self, msg):
        self.scan, self.scan_received = msg, time.monotonic()

    def on_arm(self, msg):
        self.arm, self.arm_received = msg, time.monotonic()

    def arm_issue(self):
        msg, node, p = self.arm, self.node, self.p
        if (msg is None or time.monotonic() - self.arm_received > p['fine_arm_timeout_sec'] or
                not node.fresh(msg.header.stamp, p['fine_arm_timeout_sec'])):
            return 'ARM_STATE_STALE'
        if (len(set(msg.name)) != len(msg.name) or len(msg.position) != len(msg.name) or
                len(msg.velocity) != len(msg.name)):
            return 'ARM_STATE_INVALID'
        actual = dict(zip(msg.name, zip(msg.position, msg.velocity)))
        for name, expected in self.home.items():
            tolerance = (p['fine_slide_tolerance'] if name == 'arm_base_joint' else
                         p['fine_gripper_tolerance'] if name.startswith('clamp_') else
                         p['fine_arm_tolerance'])
            if name not in actual:
                return 'ARM_JOINT_MISSING'
            position, speed = actual[name]
            position_error = abs(position - expected)
            if name in self.gripper_open:
                # OPEN_DOOR ends retracted with open fingers; both existing
                # stationary finger end positions permit a subsequent round.
                position_error = min(position_error, abs(position - self.gripper_open[name]))
            if (not all(math.isfinite(v) for v in (position, speed)) or
                    position_error > tolerance or
                    abs(speed) > p['fine_arm_velocity_tolerance']):
                return 'ARM_NOT_RETRACTED_OR_MOVING'
        return None

    def scan_points(self):
        msg, node, p = self.scan, self.node, self.p
        if msg is None:
            raise ValueError('SCAN_MISSING')
        if time.monotonic() - self.scan_received > p['fine_scan_timeout_sec']:
            raise ValueError('SCAN_RECEIVE_TIMEOUT')
        if msg.header.frame_id != p['scan_frame']:
            raise ValueError(f'SCAN_FRAME_MISMATCH: expected={p["scan_frame"]}; '
                             f'received={msg.header.frame_id}')
        if not node.fresh(msg.header.stamp, p['fine_scan_timeout_sec']):
            raise ValueError('SCAN_STAMP_STALE_OR_FUTURE')
        if (not all(math.isfinite(v) for v in (msg.angle_min, msg.angle_max,
                msg.angle_increment, msg.range_min, msg.range_max)) or
                not 0 < msg.angle_increment <= p['fine_max_beam_gap'] or
                not 0 < msg.range_min < msg.range_max or len(msg.ranges) < 3):
            raise ValueError('SCAN_INVALID')
        coverage = (len(msg.ranges) - 1) * msg.angle_increment
        if (abs(msg.angle_max - msg.angle_min - coverage) > msg.angle_increment or
                not 2 * math.pi - p['fine_max_beam_gap'] <= coverage <=
                2 * math.pi + msg.angle_increment):
            raise ValueError('SCAN_FULL_CLEARANCE_COVERAGE_REQUIRED')
        tf = node.buffer.lookup_transform(p['base_frame'], msg.header.frame_id,
                                          Time.from_msg(msg.header.stamp))
        rotation = tf.transform.rotation
        yaw = yaw_of(rotation)
        if abs(rotation.x) + abs(rotation.y) > 0.001:
            raise ValueError('SCAN_TF_NOT_PLANAR')
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        if not all(math.isfinite(v) for v in (tx, ty)):
            raise ValueError('SCAN_TF_INVALID')
        reserve = p['fine_robot_radius'] + p['fine_clearance_margin'] + p['fine_max_travel']
        if msg.range_max - math.hypot(tx, ty) <= reserve:
            raise ValueError('SCAN_RANGE_TOO_SHORT')
        points = []
        for i, distance in enumerate(msg.ranges):
            if distance == math.inf:
                continue  # Explicit no-return convention, same as existing Safety Gate.
            if not math.isfinite(distance) or not msg.range_min <= distance <= msg.range_max:
                raise ValueError('SCAN_INVALID_BEAM')
            a = msg.angle_min + i * msg.angle_increment + yaw
            x, y = tx + distance * math.cos(a), ty + distance * math.sin(a)
            if math.hypot(x, y) <= reserve:
                raise ValueError('ALIGNMENT_SPACE_INSUFFICIENT')
            if p['fine_roi_x_min'] <= x <= p['fine_roi_x_max'] and abs(y) <= p['fine_roi_half_width']:
                points.append((x, y))
        return points

    def step(self, wall):
        """After coarse yaw has stopped, retain ownership until success/failure."""
        node, p = self.node, self.p
        self.command = Twist()
        issue = node.base_issue(require_heading=False, require_stopped=False,
                                require_translation=False)
        if issue:
            raise ValueError(f'FINE_FEEDBACK_LOST: {issue}')
        odom = node.odom.pose.pose
        pose = (odom.position.x, odom.position.y, yaw_of(odom.orientation))
        if not all(math.isfinite(v) for v in pose):
            raise ValueError('FINE_ODOM_POSE_INVALID')
        if not self.active:
            self.active, self.started = True, wall
        if self.last_pose is not None:
            self.travel += math.hypot(pose[0] - self.last_pose[0], pose[1] - self.last_pose[1])
            self.rotation += abs(angle_error(pose[2], self.last_pose[2]))
        self.last_pose = pose
        if self.travel > p['fine_max_travel'] or self.rotation > p['fine_max_rotation']:
            raise ValueError('FINE_MOTION_BUDGET_EXCEEDED')
        if wall - self.started > p['fine_timeout_sec']:
            raise ValueError('FINE_ALIGNMENT_TIMEOUT')
        dt = wall - self.last_step if self.last_step else p['tick_period_sec']
        self.last_step = wall
        if dt <= 0 or dt > p['yaw_tick_timeout_sec']:
            raise ValueError('FINE_CONTROL_TICK_STALE')
        distance, yaw = fit_door(self.scan_points(), p)
        error = distance - p['fine_target_distance']
        if abs(error) > p['fine_max_distance_error'] or abs(yaw) > p['fine_max_yaw_error']:
            raise ValueError(
                f'FINE_ERROR_TOO_LARGE: distance={distance:.4f} m; '
                f'target={p["fine_target_distance"]:.4f} m; '
                f'distance_error={error:.4f} m; limit={p["fine_max_distance_error"]:.4f} m; '
                f'yaw_error={yaw:.4f} rad; limit={p["fine_max_yaw_error"]:.4f} rad')
        # The existing Safety Gate rejects negative linear.x. Do not send a
        # reverse request or silently try to work around that contract.
        if error < -p['fine_distance_tolerance']:
            raise ValueError('FINE_TOO_CLOSE_REVERSE_UNSUPPORTED')
        v = node.odom.twist.twist
        if (abs(v.linear.x) > p['fine_max_linear_speed'] * 1.5 or
                abs(v.angular.z) > p['fine_max_angular_speed'] * 1.5):
            raise ValueError('FINE_MEASURED_SPEED_EXCEEDED')
        angular = self.yaw.step(yaw, v.angular.z, dt)
        # Rotate first; translation starts only inside the small heading tolerance.
        previous = getattr(self, 'linear', 0.0)
        self.linear = 0.0
        if self.yaw.aligned and abs(error) > p['fine_distance_tolerance']:
            desired = max(-p['fine_max_linear_speed'], min(p['fine_max_linear_speed'],
                                                         p['fine_linear_kp'] * error))
            delta = p['fine_linear_accel'] * dt
            self.linear = max(previous - delta, min(previous + delta, desired))
        self.command.linear.x, self.command.angular.z = self.linear, angular
        aligned = self.yaw.aligned and abs(error) <= p['fine_distance_tolerance']
        if aligned and node.base_issue(require_heading=False) is None:
            if node.stop_since is None:
                node.stop_since = wall
            node.set_state('WAIT_STOPPED', f'Fine aligned; distance={distance:.4f}; yaw={yaw:.4f}')
            if wall - node.stop_since >= p['stop_hold_sec']:
                node.complete_alignment(wall)
        else:
            node.stop_since = None
            node.set_state('ALIGN_FINE', f'distance={distance:.4f}; yaw={yaw:.4f}; '
                           f'travel={self.travel:.4f}; rotation={self.rotation:.4f}')
