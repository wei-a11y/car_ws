# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Bounded final yaw control and exclusive raw-command selection before Safety Gate."""
from copy import deepcopy
import math
import time

from geometry_msgs.msg import Twist


class YawController:
    """Use hysteresis, proportional control and measured-rate damping without integral windup."""

    def __init__(self, tolerance, stop_tolerance, kp, kd, max_speed, max_accel):
        self.tolerance, self.stop_tolerance = tolerance, stop_tolerance
        self.kp, self.kd = kp, kd
        self.max_speed, self.max_accel = max_speed, max_accel
        self.aligned = None
        self.previous = 0.0

    def step(self, error, measured_rate, dt):
        if not all(math.isfinite(v) for v in (error, measured_rate, dt)) or dt <= 0:
            raise ValueError('Yaw feedback and dt must be finite; dt must be positive')
        error = math.atan2(math.sin(error), math.cos(error))
        threshold = self.stop_tolerance if self.aligned is False else self.tolerance
        self.aligned = abs(error) <= threshold
        if self.aligned:
            self.previous = 0.0
            return 0.0
        # Brake by reducing speed to zero, rather than reversing against the yaw error.
        direction = math.copysign(1.0, error)
        magnitude = max(0.0, min(
            self.max_speed, self.kp * abs(error) - self.kd * direction * measured_rate))
        desired = direction * magnitude
        # Stop before changing direction. Small noise inside the hysteresis never restarts motion.
        if self.previous * desired < 0:
            self.previous = 0.0
            return 0.0
        change = self.max_accel * dt
        self.previous = max(self.previous - change, min(self.previous + change, desired))
        return self.previous


class FinalYaw:
    """Own /cmd_vel_raw, route DWA while navigating, and hold translation at zero on arrival."""

    def __init__(self, node):
        self.node, self.p = node, node.p
        if self.p['yaw_stop_tolerance'] >= self.p['heading_tolerance']:
            raise ValueError('yaw_stop_tolerance must be below heading_tolerance')
        names = [node.resolve_topic_name(self.p[key]) for key in (
            'navigation_cmd_topic', 'raw_cmd_topic')]
        if names[0] == names[1]:
            raise ValueError('DWA input and Safety Gate raw output must differ')
        self.publisher = node.create_publisher(Twist, self.p['raw_cmd_topic'], 1)
        node.create_subscription(Twist, self.p['navigation_cmd_topic'], self.on_navigation, 1)
        self.last_clock = node.get_clock().now().nanoseconds
        self.clock_progress = time.monotonic()
        self.reset()

    def reset(self):
        self.active = False
        self.started = self.last_step = 0.0
        self.navigation = None
        self.received = 0.0
        self.command = 0.0
        self.controller = YawController(
            self.p['heading_tolerance'], self.p['yaw_stop_tolerance'], self.p['yaw_kp'],
            self.p['yaw_kd'], self.p['yaw_max_speed'], self.p['yaw_max_accel'])

    def on_navigation(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        self.navigation = deepcopy(msg) if all(math.isfinite(v) for v in values) else None
        self.received = time.monotonic()

    def issue(self):
        node, wall = self.node, time.monotonic()
        ros = node.get_clock().now().nanoseconds
        if ros > self.last_clock:
            self.clock_progress = wall
        self.last_clock = ros
        if ros <= 0 or wall - self.clock_progress > self.p['yaw_clock_timeout_sec']:
            return 'CLOCK_NO_PROGRESS'
        output = node.get_publishers_info_by_topic(self.p['raw_cmd_topic'])
        own_name = node.get_fully_qualified_name()

        def full_name(entry):
            return f'{entry.node_namespace.rstrip("/")}/{entry.node_name}'

        if len(output) != 1 or full_name(output[0]) != own_name:
            return 'RAW_COMMAND_PUBLISHER_CONFLICT'
        sources = node.get_publishers_info_by_topic(self.p['navigation_cmd_topic'])
        if len(sources) != 1 or full_name(sources[0]) != self.p['navigation_cmd_node']:
            return 'DWA_COMMAND_SOURCE_INVALID'
        if (self.navigation is None or self.received < node.goal_received or
                wall - self.received > self.p['navigation_cmd_timeout_sec']):
            return 'DWA_COMMAND_MISSING_OR_INVALID'
        return None

    def align(self, wall):
        node = self.node
        issue = self.issue()
        if issue or not node.controller_ready():
            self.command = 0.0
            node.stop_since = None
            if self.active:
                node.fail(issue or 'DWA_ARRIVAL_STATUS_LOST')
            else:
                node.set_state('WAIT_ARRIVAL', issue or 'Waiting for fresh GOAL_REACHED')
            return False
        issue = node.base_issue(require_heading=False, require_stopped=False)
        if issue:
            self.command = 0.0
            node.stop_since = None
            if self.active:
                node.fail(f'YAW_FEEDBACK_LOST: {issue}')
            else:
                node.set_state('WAIT_ARRIVAL', issue)
            return False
        if wall - node.goal_received < self.p['goal_settle_sec']:
            return False
        if not self.active:
            self.active, self.started = True, wall
        if wall - self.started > self.p['yaw_timeout_sec']:
            node.fail('YAW_ALIGNMENT_TIMEOUT')
            return False
        dt = wall - self.last_step if self.last_step else self.p['tick_period_sec']
        self.last_step = wall
        if dt > self.p['yaw_tick_timeout_sec']:
            node.fail('YAW_CONTROL_TICK_STALE')
            return False
        self.command = self.controller.step(
            node.current_yaw_error, node.odom.twist.twist.angular.z, dt)
        if not self.controller.aligned:
            node.stop_since = None
            node.set_state('ALIGN_YAW', f'Yaw error={node.current_yaw_error:.4f} rad; '
                           f'command={self.command:.4f} rad/s; linear=0')
            return False
        return True

    def stop(self):
        self.command = 0.0
        self.publisher.publish(Twist())

    def publish(self):
        node = self.node
        issue = self.issue()
        msg = Twist()
        if not issue:
            if self.active and node.state == 'ALIGN_YAW':
                msg.angular.z = self.command
            elif self.active and node.state == 'ALIGN_FINE':
                msg = node.fine.command
            elif not self.active and node.state in ('WAIT_PLAN', 'WAIT_ARRIVAL'):
                msg = self.navigation
        self.publisher.publish(msg)
