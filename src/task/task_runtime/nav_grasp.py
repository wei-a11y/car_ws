# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Accept goal requests automatically and forward each task to navigation once."""
from copy import deepcopy
import json
import math
import signal
import time
import uuid

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from task_runtime.node import angle_error, stamp_ns, yaw_of
from task_runtime.final_yaw import FinalYaw
from task_runtime.door_alignment import DEFAULTS as ALIGN_DEFAULTS, DoorAlignment


class NavGraspTask(Node):
    """Wait for requests, gate grasp on arrival/stop, and retain each terminal result."""

    def __init__(self):
        super().__init__('nav_grasp_task')
        defaults = dict(
            planning_frame='map', base_frame='base_footprint', odom_frame='odom',
            goal_topic='/task/nav_grasp/goal', navigation_goal_topic='/goal_pose',
            path_topic='/plan',
            planner_diagnostics_topic='/plan/diagnostics',
            controller_status_topic='/controller/dwa/status', odom_topic='/odom',
            start_service='/task/nav_grasp/start', status_topic='/task/nav_grasp/status',
            cancel_task_service='/task/nav_grasp/cancel',
            grasp_service='/arm/fixed_grasp', cancel_service='/arm/cancel_fixed_grasp',
            operation_name='FIXED_GRASP', final_yaw_enabled=False, open_door_after_align=False,
            navigation_cmd_topic='/task/arrival/navigation_cmd', raw_cmd_topic='/cmd_vel_raw',
            navigation_cmd_node='/dwa_controller', navigation_cmd_timeout_sec=0.15,
            yaw_stop_tolerance=0.03, yaw_kp=0.8, yaw_kd=0.4, yaw_max_speed=0.15,
            yaw_max_accel=0.3, yaw_timeout_sec=30.0, yaw_tick_timeout_sec=0.2,
            yaw_clock_timeout_sec=0.2,
            position_tolerance=0.15, heading_tolerance=0.05, path_endpoint_tolerance=0.04,
            stopped_linear_tolerance=0.01, stopped_angular_tolerance=0.02,
            stop_hold_sec=0.5, goal_settle_sec=1.1, tf_max_age_sec=0.5,
            odom_max_age_sec=0.25, input_timeout_sec=1.0, future_tolerance_sec=0.05,
            planning_timeout_sec=10.0, navigation_timeout_sec=300.0,
            motion_pause_enabled=False, arm_base_permission_topic='/arm/open_door/base_permission',
            arm_status_topic='/so101_open_door_server/status', resume_base_samples=3,
            resume_base_position_tolerance=0.02, resume_base_heading_tolerance=0.03,
            grasp_timeout_sec=70.0, tick_period_sec=0.05)
        defaults.update(ALIGN_DEFAULTS)
        self.p = {}
        for name, default in defaults.items():
            value = self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)).value
            if isinstance(default, bool):
                if not isinstance(value, bool):
                    raise ValueError(f'{name} must be boolean')
            elif isinstance(default, (int, float)):
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f'{name} must be finite and positive')
            elif not value.strip():
                raise ValueError(f'{name} must not be empty')
            self.p[name] = value
        if self.resolve_topic_name(self.p['goal_topic']) == self.resolve_topic_name(
                self.p['navigation_goal_topic']):
            raise ValueError('Goal request and navigation output topics must differ')
        if self.p['motion_pause_enabled'] and (
                not self.p['final_yaw_enabled'] or self.p['fine_align_enabled']):
            raise ValueError('SO101 pause requires the coordinated final yaw controller')
        self.state, self.detail = 'WAIT_GOAL', 'Waiting for a fresh navigation goal request'
        self.accept_after_ros = self.get_clock().now().nanoseconds
        self.latest_request_stamp = 0
        self.task_id = None
        self.goal = self.path = self.path_cache = self.diagnostic_cache = None
        self.goal_stamp = None
        self.planner_success = False
        self.goal_received = self.navigation_started = 0.0
        self.stop_since = None
        self.odom = None
        self.odom_received = 0.0
        self.controller_code, self.controller_received = '', 0.0
        self.trigger_count = 0
        self.task_cancel_requested = False
        self.task_cancel_wall = self.task_cancel_stamp = 0
        self.grasp_future = self.cancel_future = None
        self.arm_phase = None
        self.arm_paused_since = None
        self.base_hold_pose = self.current_base_pose = None
        self.base_resume_count = self.base_resume_stamp = 0
        self.base_pause_reason = None
        self.grasp_result = None
        self.task_result = None
        self.last_ros = None
        self.last_status = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, self.p['status_topic'], latched)
        self.goal_pub = self.create_publisher(PoseStamped, self.p['navigation_goal_topic'], 10)
        self.grasp_client = self.create_client(Trigger, self.p['grasp_service'])
        self.cancel_client = self.create_client(Trigger, self.p['cancel_service'])
        self.create_service(Trigger, self.p['start_service'], self.start)
        self.create_service(Trigger, self.p['cancel_task_service'], self.cancel_task)
        self.create_subscription(PoseStamped, self.p['goal_topic'], self.on_goal, 10)
        self.create_subscription(Path, self.p['path_topic'], self.on_path, 10)
        self.create_subscription(DiagnosticArray, self.p['planner_diagnostics_topic'],
                                 self.on_diagnostics, 10)
        self.create_subscription(String, self.p['controller_status_topic'],
                                 self.on_controller, latched)
        self.create_subscription(Odometry, self.p['odom_topic'], self.on_odom,
                                 qos_profile_sensor_data)
        self.base_permission_pub = None
        if self.p['motion_pause_enabled']:
            self.base_permission_pub = self.create_publisher(
                String, self.p['arm_base_permission_topic'], 1)
            self.create_subscription(String, self.p['arm_status_topic'], self.on_arm_status, 10)
        self.timer = self.create_timer(self.p['tick_period_sec'], self.tick,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.motion = FinalYaw(self) if self.p['final_yaw_enabled'] else None
        self.fine = DoorAlignment(self) if self.p['fine_align_enabled'] else None
        self.publish_status()

    def publish_status(self):
        status = dict(
            detail=self.detail, state=self.state, task_id=self.task_id,
            operation=self.p['operation_name'],
            goal_stamp_ns=self.goal_stamp, trigger_count=self.trigger_count,
            grasp_result=self.grasp_result,
            task_result=self.task_result,
            grasp_in_flight=self.grasp_future is not None)
        if self.base_permission_pub is not None:
            status.update(arm_phase=self.arm_phase, base_pause_reason=self.base_pause_reason)
        data = json.dumps(status, ensure_ascii=False)
        if data != self.last_status:
            self.status_pub.publish(String(data=data))
            self.get_logger().info(data)
            self.last_status = data

    def set_state(self, state, detail):
        self.state, self.detail = state, detail
        self.publish_status()

    def start(self, request, response):
        del request
        if self.state != 'WAIT_GOAL' or self.grasp_future is not None:
            response.message = f'REJECTED: state={self.state}; previous grasp must finish first'
            return response
        response.success = True
        response.message = 'Already waiting for a goal; manual start is no longer required'
        return response

    def cancel_task(self, request, response):
        del request
        if self.motion is None:
            response.message = 'Whole-task cancel requires the coordinated velocity owner'
            return response
        if self.state == 'WAIT_GOAL' and self.grasp_future is None:
            response.message = 'No active task'
            return response
        if not self.task_cancel_requested:
            self.task_cancel_requested = True
            self.task_cancel_wall = time.monotonic()
            self.task_cancel_stamp = self.get_clock().now().nanoseconds
            self.fail('TASK_CANCELLED: waiting for fresh base stop and arm terminal')
        response.success = True
        response.message = 'Cancellation requested; WAIT_GOAL requires confirmed base/arm stop'
        return response

    def cancelled_base_stopped(self):
        # Reuse the original measured-velocity tolerances, without requiring
        # arrival at the goal (a task may be cancelled midway through navigation).
        msg = self.odom
        if (msg is None or self.odom_received <= self.task_cancel_wall
                or msg.header.frame_id != self.p['odom_frame']
                or msg.child_frame_id != self.p['base_frame']
                or stamp_ns(msg.header.stamp) <= self.task_cancel_stamp
                or not self.fresh(msg.header.stamp, self.p['odom_max_age_sec'])
                or time.monotonic() - self.odom_received > self.p['input_timeout_sec']):
            return False
        v = msg.twist.twist
        values = (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)
        return (all(math.isfinite(value) for value in values)
                and math.hypot(*values[:3]) <= self.p['stopped_linear_tolerance']
                and math.hypot(*values[3:]) <= self.p['stopped_angular_tolerance'])

    def begin_task(self):
        """Reset round-local state without forgetting duplicate request stamps."""
        self.task_id = str(uuid.uuid4())
        self.goal = self.path = None
        self.goal_stamp = None
        self.planner_success = False
        self.stop_since = None
        self.trigger_count = 0
        self.grasp_result = None
        self.task_result = None
        self.arm_phase = self.arm_paused_since = None
        self.base_hold_pose = self.current_base_pose = None
        self.base_resume_count = self.base_resume_stamp = 0
        self.base_pause_reason = None
        if self.motion is not None:
            self.motion.reset()
        if self.fine is not None:
            self.fine.reset()

    def on_goal(self, msg):
        try:
            value = stamp_ns(msg.header.stamp)
            if value <= max(self.accept_after_ros, self.latest_request_stamp):
                return
            if (msg.header.stamp.sec < 0 or msg.header.stamp.nanosec >= 10**9 or
                    value > self.get_clock().now().nanoseconds +
                    int(self.p['future_tolerance_sec'] * 1e9)):
                raise ValueError('Invalid or future goal timestamp')
            if (msg.header.frame_id != self.p['planning_frame'] or
                    not all(math.isfinite(v) for v in (
                        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z))):
                raise ValueError('Goal requires a finite position in the planning frame')
            yaw_of(msg.pose.orientation)
            # Each selector invocation repeats one timestamp. Also consume newer
            # requests seen while busy: never queue them for a later round.
            self.latest_request_stamp = value
            if self.state != 'WAIT_GOAL' or self.grasp_future is not None:
                self.get_logger().info('Ignoring goal request: current task is still active')
                return
            self.begin_task()
            self.navigation_started = time.monotonic()
            self.goal = deepcopy(msg)
            self.goal_stamp = value
            self.goal_received = time.monotonic()
            self.path, self.planner_success, self.stop_since = None, False, None
            self.controller_code, self.controller_received = '', 0.0
            if self.fine is not None:
                issue = self.fine.arm_issue()
                if issue:
                    self.fail(issue)
                    return
            self.set_state('WAIT_PLAN', 'Waiting for this goal stamp to receive a successful path')
            self.goal_pub.publish(msg)
            if self.path_cache is not None:
                self.accept_path(self.path_cache)
            if self.diagnostic_cache is not None:
                self.accept_diagnostic(self.diagnostic_cache)
        except (ValueError, OverflowError) as error:
            self.get_logger().warning(f'Rejected goal request: {error}')

    def on_path(self, msg):
        self.path_cache = msg
        if self.goal is not None and self.state in (
                'WAIT_PLAN', 'WAIT_ARRIVAL', 'ALIGN_YAW', 'ALIGN_FINE', 'WAIT_STOPPED', 'GRASPING'):
            self.accept_path(msg)

    def accept_path(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if not msg.poses:
            if stamp >= self.goal_stamp:
                self.fail('PATH_CLEARED: current navigation path was invalidated')
            return
        if stamp != self.goal_stamp:
            return
        try:
            end = msg.poses[-1]
            if msg.header.frame_id != self.p['planning_frame'] or end.header.frame_id != (
                    self.p['planning_frame']):
                raise ValueError('Wrong path frame')
            if not all(math.isfinite(v) for v in (
                    end.pose.position.x, end.pose.position.y, end.pose.position.z)):
                raise ValueError('Nonfinite path endpoint')
            target = self.goal.pose
            if (math.hypot(end.pose.position.x - target.position.x,
                           end.pose.position.y - target.position.y) >
                    self.p['path_endpoint_tolerance'] or
                    abs(angle_error(yaw_of(end.pose.orientation),
                                    yaw_of(target.orientation))) > 1e-6):
                raise ValueError('Path endpoint does not match the current goal')
            self.path = msg
        except (ValueError, OverflowError) as error:
            self.fail(f'PATH_MISMATCH: {error}')

    def on_diagnostics(self, msg):
        for entry in msg.status:
            if entry.name == 'planner':
                self.diagnostic_cache = entry
                if self.goal is not None and self.state in (
                        'WAIT_PLAN', 'WAIT_ARRIVAL', 'ALIGN_YAW', 'ALIGN_FINE', 'WAIT_STOPPED', 'GRASPING'):
                    self.accept_diagnostic(entry)

    def accept_diagnostic(self, entry):
        values = {item.key: item.value for item in entry.values}
        if values.get('goal_stamp_ns') != str(self.goal_stamp):
            return
        if entry.message != 'SUCCESS':
            self.fail(f'PLANNER_{entry.message}: {values.get("detail", "")}')
        else:
            self.planner_success = values.get('path_stamp_ns') == str(self.goal_stamp)

    def on_controller(self, msg):
        self.controller_code, self.controller_received = msg.data, time.monotonic()
        if (self.base_permission_pub is not None and self.state == 'GRASPING'
                and self.controller_code == 'SCAN_UNAVAILABLE_OR_TIMEOUT'):
            self.base_resume_count = 0
            self.base_pause_reason = 'DWA scan unavailable'
            self.publish_base_permission(False)

    def on_odom(self, msg):
        self.odom, self.odom_received = msg, time.monotonic()
        if self.base_permission_pub is not None and self.state == 'GRASPING':
            issue = self.odom_issue()
            if issue:
                self.base_resume_count = 0
                self.base_pause_reason = issue
                self.publish_base_permission(False)

    def fresh(self, stamp, limit):
        age = (self.get_clock().now().nanoseconds - stamp_ns(stamp)) / 1e9
        return (stamp.sec >= 0 and stamp.nanosec < 10**9 and stamp_ns(stamp) > 0 and
                -self.p['future_tolerance_sec'] <= age <= limit)

    def odom_issue(self, require_stopped=True, require_translation=True):
        msg = self.odom
        if msg is None or time.monotonic() - self.odom_received > self.p['input_timeout_sec']:
            return 'ODOM_MISSING_OR_STALE'
        if (msg.header.frame_id != self.p['odom_frame'] or
                msg.child_frame_id != self.p['base_frame'] or
                not self.fresh(msg.header.stamp, self.p['odom_max_age_sec'])):
            return 'ODOM_FRAME_OR_STAMP_INVALID'
        v = msg.twist.twist
        values = (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)
        if not all(math.isfinite(value) for value in values):
            return 'ODOM_NONFINITE'
        if (math.hypot(*(values[:3] if require_translation else values[1:3])) >
                self.p['stopped_linear_tolerance'] or
                math.hypot(*(values[3:] if require_stopped else values[3:5])) >
                self.p['stopped_angular_tolerance']):
            return 'BASE_MOVING'
        return None

    def base_issue(self, require_heading=True, require_stopped=True, require_translation=True):
        issue = self.odom_issue(require_stopped, require_translation)
        if issue:
            return issue
        try:
            transform = self.buffer.lookup_transform(
                self.p['planning_frame'], self.p['base_frame'], Time())
            if not self.fresh(transform.header.stamp, self.p['tf_max_age_sec']):
                return 'TF_STALE_OR_FUTURE'
            position = transform.transform.translation
            if not all(math.isfinite(value) for value in (position.x, position.y, position.z)):
                return 'TF_NONFINITE'
            target = self.goal.pose
            distance = math.hypot(position.x - target.position.x,
                                  position.y - target.position.y)
            if distance > self.p['position_tolerance']:
                return (f'POSITION_NOT_REACHED: distance={distance:.4f} m; '
                        f'limit={self.p["position_tolerance"]:.4f} m; '
                        f'current=({position.x:.4f}, {position.y:.4f}); '
                        f'target=({target.position.x:.4f}, {target.position.y:.4f})')
            yaw = yaw_of(transform.transform.rotation)
            self.current_base_pose = (position.x, position.y, yaw)
            self.current_yaw_error = angle_error(yaw_of(target.orientation), yaw)
            if require_heading and abs(self.current_yaw_error) > self.p['heading_tolerance']:
                return 'HEADING_NOT_REACHED'
        except (TransformException, ValueError) as error:
            return f'TF_INVALID: {error}'
        return None

    def publish_base_permission(self, allowed):
        self.base_permission_pub.publish(String(data=json.dumps(dict(
            task_id=self.task_id, stamp_ns=self.get_clock().now().nanoseconds,
            allowed=allowed))))

    def on_arm_status(self, msg):
        if self.state != 'GRASPING' or self.grasp_future is None:
            return
        try:
            payload = json.loads(msg.data)
            if (not isinstance(payload, dict) or not payload.get('busy')
                    or not isinstance(payload.get('phase'), str)):
                return
            phase = payload['phase']
        except (TypeError, ValueError):
            return
        wall = time.monotonic()
        if phase == 'PAUSED':
            if self.arm_paused_since is None:
                self.arm_paused_since = wall
        elif self.arm_paused_since is not None:
            self.grasp_started += wall - self.arm_paused_since
            self.arm_paused_since = None
        self.arm_phase = phase

    def update_arm_base_permission(self, controller_ready):
        issue = self.base_issue()
        if issue in ('ODOM_NONFINITE', 'TF_NONFINITE', 'HEADING_NOT_REACHED') or (
                issue and issue.startswith('POSITION_NOT_REACHED')):
            self.fail(f'BASE_CONDITION_LOST: {issue}')
            return
        if issue is None:
            x, y, yaw = self.current_base_pose
            hold_x, hold_y, hold_yaw = self.base_hold_pose
            if (math.hypot(x - hold_x, y - hold_y) > self.p['resume_base_position_tolerance']
                    or abs(angle_error(yaw, hold_yaw)) > self.p['resume_base_heading_tolerance']):
                self.fail('BASE_POSE_CHANGED: the saved arm target must be checked again')
                return
        if not controller_ready and issue is None:
            issue = 'Waiting for the DWA arrival status to recover'
        if issue:
            self.base_resume_count = 0
        else:
            stamp = stamp_ns(self.odom.header.stamp)
            if stamp > self.base_resume_stamp:
                self.base_resume_stamp = stamp
                self.base_resume_count = min(self.base_resume_count + 1,
                                             self.p['resume_base_samples'])
            elif stamp < self.base_resume_stamp:
                self.base_resume_count = 0
        allowed = self.base_resume_count >= self.p['resume_base_samples']
        self.base_pause_reason = (None if allowed else issue or 'Waiting for new stable odometry')
        self.publish_base_permission(allowed)

    def fail(self, reason):
        if self.state == 'FAILED':
            return
        self.stop_since = None
        if self.motion is not None:
            self.motion.stop()
        if self.base_permission_pub is not None and self.grasp_future is not None:
            self.publish_base_permission(False)
        self.task_result = 'FAILED'
        self.set_state('FAILED', reason)
        if self.grasp_future is not None and not self.grasp_future.done():
            if self.cancel_client.service_is_ready():
                try:
                    self.cancel_future = self.cancel_client.call_async(Trigger.Request())
                except Exception as error:
                    self.get_logger().error(f'Grasp cancellation request failed: {error}')
            else:
                self.get_logger().error('Grasp cancellation service unavailable; stop unconfirmed')

    def collect_result(self):
        if self.grasp_future is None or not self.grasp_future.done():
            return
        try:
            response = self.grasp_future.result()
            success = response is not None and response.success
            detail = response.message if response is not None else 'Empty service response'
        except Exception as error:
            success, detail = False, str(error)
        self.grasp_future = None
        if self.base_permission_pub is not None:
            self.arm_phase = 'SUCCEEDED' if success and self.state == 'GRASPING' else 'FAILED'
            self.arm_paused_since = None
            self.base_pause_reason = None
        if self.state != 'GRASPING':
            self.grasp_result = 'IGNORED_SUCCESS' if success else 'FAILED'
        elif success:
            self.grasp_result = 'SUCCESS'
            self.task_result = 'SUCCESS'
            self.wait_for_goal(f'{self.p["operation_name"]} SUCCESS; waiting for the next goal')
        else:
            self.grasp_result = 'FAILED'
            self.fail(f'GRASP_FAILED: {detail}')
        self.publish_status()

    def wait_for_goal(self, detail):
        """Rearm only after a terminal result; stale queued goals cannot start a round."""
        self.accept_after_ros = self.get_clock().now().nanoseconds
        self.set_state('WAIT_GOAL', detail)

    def complete_alignment(self, wall):
        self.motion.stop()
        self.fine.hold_yaw_error = self.current_yaw_error
        self.task_result = 'ALIGN_SUCCESS'
        self.publish_status()
        if self.p['open_door_after_align']:
            self.trigger_operation(wall)
        else:
            self.wait_for_goal('ALIGN_SUCCESS: fine alignment and continuous stop confirmed')

    def trigger_operation(self, wall):
        """Reuse the existing once-only service request for either arrival mode."""
        if not self.grasp_client.service_is_ready():
            self.detail = f'Stopped; waiting for the {self.p["operation_name"]} service'
            return
        if self.trigger_count:
            return
        # Commit before sending: errors must never cause an automatic retry.
        if self.base_permission_pub is not None:
            self.base_hold_pose = self.current_base_pose
            self.base_resume_stamp = stamp_ns(self.odom.header.stamp)
            self.publish_base_permission(False)
        self.trigger_count = 1
        self.grasp_started = wall
        self.set_state('GRASPING', f'Waiting for {self.p["operation_name"]} SUCCESS/FAILED')
        self.grasp_future = self.grasp_client.call_async(Trigger.Request())

    def tick(self):
        try:
            self.tick_checked()
        except Exception as error:
            if self.state not in ('WAIT_GOAL', 'FAILED'):
                self.fail(f'INPUT_OR_SERVICE_ERROR: {error}')
        if self.motion is not None:
            self.motion.publish()
        self.publish_status()

    def controller_ready(self):
        return (self.controller_code == 'GOAL_REACHED' and
                self.controller_received >= self.goal_received and
                time.monotonic() - self.controller_received <= self.p['input_timeout_sec'])

    def tick_checked(self):
        wall = time.monotonic()
        ros = self.get_clock().now().nanoseconds
        if self.state not in ('WAIT_GOAL', 'FAILED'):
            if ros <= 0 or (self.last_ros is not None and ros < self.last_ros):
                self.fail('CLOCK_INVALID: time is absent or moved backwards')
        self.last_ros = ros
        if self.fine is not None and self.state not in ('WAIT_GOAL', 'FAILED', 'GRASPING'):
            issue = self.fine.arm_issue()
            if issue:
                self.fail(issue)
        if (self.motion is not None and self.motion.active and
                self.state not in ('WAIT_GOAL', 'FAILED')):
            issue = self.motion.issue()
            scan_interruption = (
                self.base_permission_pub is not None and self.state == 'GRASPING'
                and self.controller_code == 'SCAN_UNAVAILABLE_OR_TIMEOUT'
                and self.controller_received >= self.goal_received
                and wall - self.controller_received <= self.p['input_timeout_sec'])
            if issue or (not self.controller_ready() and not scan_interruption):
                self.fail(issue or 'DWA_ARRIVAL_STATUS_LOST')
        if self.state == 'GRASPING':
            if self.base_permission_pub is not None:
                self.update_arm_base_permission(self.controller_ready())
            else:
                issue = self.base_issue(require_heading=self.fine is None)
                if (not issue and self.fine is not None and
                        abs(angle_error(self.current_yaw_error, self.fine.hold_yaw_error)) >
                        self.p['heading_tolerance']):
                    issue = 'ALIGNED_HEADING_LOST'
                if issue:
                    self.fail(f'BASE_CONDITION_LOST: {issue}')
            elapsed = (self.arm_paused_since or wall) - self.grasp_started
            if self.state == 'GRASPING' and elapsed > self.p['grasp_timeout_sec']:
                self.fail('GRASP_TIMEOUT: awaiting terminal result; no automatic retry')
        self.collect_result()
        if self.state == 'FAILED' and self.grasp_future is None:
            if self.task_cancel_requested:
                if not self.cancelled_base_stopped():
                    return
                self.task_cancel_requested = False
            self.wait_for_goal(f'Previous task FAILED: {self.detail}; waiting for a new goal')
        if self.state not in ('WAIT_PLAN', 'WAIT_ARRIVAL', 'ALIGN_YAW', 'ALIGN_FINE', 'WAIT_STOPPED'):
            return
        if wall - self.navigation_started > self.p['navigation_timeout_sec']:
            self.fail('NAVIGATION_TIMEOUT')
            return
        if self.path is None or not self.planner_success:
            self.stop_since = None
            if wall - self.goal_received > self.p['planning_timeout_sec']:
                self.fail('PLANNING_TIMEOUT: no correlated successful path')
            return
        if self.state == 'WAIT_PLAN':
            self.set_state('WAIT_ARRIVAL', 'Waiting for arrival, heading and stopped feedback')
        if self.fine is not None:
            if self.fine.active:
                self.fine.step(wall)
                return
            # Before any coarse rotation, reserve a full circular envelope plus
            # the fine translation budget. Missing rear/side observations fail closed.
            if self.controller_ready():
                self.fine.scan_points()
        if self.motion is not None and not self.motion.align(wall):
            return
        if self.fine is not None:
            # Coarse yaw must be stationary before changing control stages.
            if self.base_issue() is None:
                self.stop_since = None
                self.fine.step(wall)
            return
        issue = self.base_issue()
        if (issue or self.controller_code != 'GOAL_REACHED' or
                self.controller_received < self.goal_received or
                wall - self.controller_received > self.p['input_timeout_sec'] or
                wall - self.goal_received < self.p['goal_settle_sec']):
            self.stop_since = None
            self.set_state('WAIT_ARRIVAL', issue or 'Waiting for fresh settled GOAL_REACHED')
            return
        if self.stop_since is None:
            self.stop_since = wall
            self.set_state('WAIT_STOPPED', 'Confirming continuous stopped interval')
        if wall - self.stop_since < self.p['stop_hold_sec']:
            return
        self.trigger_operation(wall)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = NavGraspTask()
    shutdown_requested = False

    def shutdown(signum, frame):
        nonlocal shutdown_requested
        shutdown_requested = True

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    try:
        while rclpy.ok() and not shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if node.motion is not None:
            node.motion.stop()
        if node.grasp_future is not None:
            node.fail('TASK_SHUTDOWN: cancellation requested')
            if node.cancel_future is not None:
                rclpy.spin_until_future_complete(node, node.cancel_future, timeout_sec=2.0)
            if node.grasp_future is not None:
                rclpy.spin_until_future_complete(node, node.grasp_future, timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
