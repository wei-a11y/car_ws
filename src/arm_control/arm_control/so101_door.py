# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Translate the existing car Trigger contract to current SO101 MoveIt services.

No SO101 Python package, joint commands, TF, hardware or controller is loaded here.
SO101's status protocol has no run ID: this adapter requires a single triggering
client and a complete, ordered new sequence from one unchanged status publisher.
"""
import json
import math
from pathlib import Path, PurePosixPath
import signal
import time

import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.callback_groups import CallbackGroup, ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import Trigger


STAGES = ('OPEN', 'REACH', 'GRASP', 'PULL', 'RELEASE', 'RETURN', 'CLOSE')
DEFAULT_CONFIG = ('/home/xinxinzi/armstudy/so101_workespace/src/'
                  'so101-ros-ai-humble/so101_door_demo/config/target_real_5A68011875.yaml')


class _PolledStatusGroup(CallbackGroup):
    """Humble's executor drops DDS timestamps; the timer takes these messages.

    The take_message API is also used by rclpy.wait_for_message. No ROS library
    is patched, and every other subscription/client keeps its normal executor.
    """

    def can_execute(self, entity):
        return False

    def beginning_execution(self, entity):
        return False

    def ending_execution(self, entity):
        pass


class ExecutionTrace:
    """Ignore pre-start terminals; accept success only after this full sequence."""

    def __init__(self, stages=STAGES, pausable=False):
        self.stages = tuple(stages)
        self.steps = tuple((phase, stage) for stage in self.stages
                           for phase in ('WAIT_ACCEPT', 'EXECUTING', 'VERIFY'))
        self.began = False
        self.index = 0
        self.terminal = None
        self.pausable = pausable
        self.pausing_at = None
        self.pause_confirmed = False
        self.preparing = None

    def feed_pause(self, phase, stage):
        if not self.pausable or stage not in self.stages:
            raise ValueError(f'Unexpected SO101 pause: {(phase, stage)}')
        start = self.stages.index(stage) * 3
        if phase == 'PAUSING':
            # VERIFY has been reported but the measured arrival may still be pending.
            if (self.pausing_at not in (None, start) or not start <= self.index <= start + 3
                    or (self.preparing is not None and self.preparing != stage)):
                raise ValueError(f'Unexpected SO101 pause stage: {stage}')
            self.pausing_at = start
            self.began = True
            return
        if self.pausing_at != start:
            raise ValueError(f'Unexpected SO101 pause transition: {(phase, stage)}')
        if phase == 'PAUSED':
            self.pause_confirmed = True
        elif self.pause_confirmed:
            self.index = start
            self.pausing_at = None
            self.pause_confirmed = False
        else:
            raise ValueError('SO101 resumed without confirmed hold')

    def feed(self, phase, stage):
        if self.terminal is not None:
            if phase == self.terminal:
                return
            raise ValueError('SO101 activity after a terminal status')
        if phase in ('FAILED', 'STOPPED'):
            self.terminal = phase
            return
        if phase in ('PAUSING', 'PAUSED', 'RESUMING'):
            self.feed_pause(phase, stage)
            return
        if self.pausing_at is not None and phase not in ('STOPPING', 'STOP_VERIFY'):
            raise ValueError('SO101 advanced without resuming its paused stage')
        if phase == 'SUCCEEDED':
            if self.index == len(self.steps) and stage == self.stages[-1]:
                self.terminal = phase
            elif self.index:
                raise ValueError('SUCCEEDED without the complete current MoveIt stage trace')
            return  # Cached/foreign success can never complete a new request.
        if phase in ('UNKNOWN', 'IDLE', 'BLOCKED'):
            raise ValueError('SO101 execution interrupted: ' + phase)
        if phase in ('STOPPING', 'STOP_VERIFY'):
            return  # A stop request/verification is not a terminal result.
        if phase in ('PLANNING', 'VALIDATING', 'WAIT_SETTLE'):
            if (self.index >= len(self.steps) or self.index % 3
                    or stage != self.stages[self.index // 3]
                    or (phase == 'WAIT_SETTLE' and stage not in ('GRASP', 'CLOSE'))):
                raise ValueError(f'Unexpected MoveIt preparation: {(phase, stage)}')
            self.began = True
            self.preparing = stage
            return
        event = (phase, stage)
        if self.index < len(self.steps) and event == self.steps[self.index]:
            self.began = True
            self.index += 1
            self.preparing = None
        elif self.index and event == self.steps[self.index-1]:
            return  # A duplicate delivery does not advance a stage twice.
        else:
            raise ValueError(f'Unexpected SO101 phase/stage: {event}')


class So101OpenDoorServer(Node):
    """Single-threaded asynchronous adapter; service responses mean completion."""

    def __init__(self, **kwargs):
        super().__init__('so101_open_door_server', **kwargs)
        self.remote = self.declare_parameter('so101_node', '/so101_moveit_door').value.rstrip('/')
        self.expected_config = self.declare_parameter('expected_config_file', DEFAULT_CONFIG).value
        self.follower = self.declare_parameter('follower_namespace', 'follower').value
        self.rpc_timeout = self.declare_parameter('rpc_timeout_sec', 5.0).value
        self.execution_timeout = self.declare_parameter('execution_timeout_sec', 260.0).value
        self.stop_timeout = self.declare_parameter('stop_timeout_sec', 8.0).value
        self.graph_timeout = self.declare_parameter('graph_timeout_sec', 3.0).value
        self.planning_timeout = self.declare_parameter('planning_timeout_sec', 120.0).value
        if (not self.remote.startswith('/') or not self.remote[1:]
                or any(not (c.isalnum() or c in '_/') for c in self.remote[1:])):
            raise ValueError('so101_node must be an absolute ROS node name')
        path = PurePosixPath(self.expected_config)
        if not path.is_absolute() or path.suffix not in ('.yaml', '.yml'):
            raise ValueError('expected_config_file must be an absolute YAML file path')
        if (self.get_parameter('use_sim_time').value
                or any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
                       for v in (self.rpc_timeout, self.execution_timeout,
                                 self.stop_timeout, self.graph_timeout, self.planning_timeout))):
            raise ValueError('Use wall time and finite positive communication deadlines')
        self.group = ReentrantCallbackGroup()
        self.check_client = self.create_client(Trigger, self.remote + '/check')
        self.start_client = self.create_client(Trigger, self.remote + '/start')
        self.coordinated_start_client = self.create_client(
            Trigger, self.remote + '/start_coordinated')
        self.stop_client = self.create_client(Trigger, self.remote + '/stop')
        self.parameters_client = self.create_client(GetParameters, self.remote + '/get_parameters')
        # Volatile excludes a retained SUCCEEDED from before this subscriber.
        self.status_subscription = self.create_subscription(
            String, self.remote + '/status', lambda message: None,
            QoSProfile(depth=100), callback_group=_PolledStatusGroup())
        self.status = self.create_publisher(String, '~/status', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, '/arm/open_door', self.open_door,
                            callback_group=self.group)
        self.create_service(Trigger, '/arm/open_door_coordinated', self.open_door_coordinated,
                            callback_group=self.group)
        self.create_service(Trigger, '/arm/cancel_open_door', self.cancel,
                            callback_group=self.group)
        self.create_service(Trigger, '~/check', self.check, callback_group=self.group)
        self.busy = self.checking = self.locked = False
        self.start_sent = self.start_accepted = self.stop_requested = self.stop_sent = False
        self.trace = None
        self.early_terminal = None
        self.outcome = None
        self.publisher_gid = None
        self.start_wall_ns = 0
        self.generation = 0
        self.execution_deadline = self.stop_deadline = 0.0
        self.pending = []
        self.graph_waiters = []
        self.last_graph_check = 0.0
        self.last_report = None
        self.plan_future = None
        self.planning_in_flight = False
        self.plan_wall_ns = self.plan_deadline = self.operation_deadline = 0
        self.planning_sent = False
        self.coordinated = False
        self.paused_since = None
        self.create_timer(0.05, self.tick)
        self.report('IDLE', 'Waiting for /arm/open_door; no startup motion')

    def report(self, phase, detail, stage=None):
        payload = json.dumps(dict(phase=phase, stage=stage, message=detail,
                                  busy=self.busy, locked=self.locked), ensure_ascii=False)
        if payload != self.last_report:
            self.status.publish(String(data=payload))
            self.get_logger().info(payload)
            self.last_report = payload

    def graph_problem(self):
        try:
            return self._graph_problem()
        except Exception as error:
            return 'SO101 discovery changed: ' + str(error)

    def _graph_problem(self):
        nodes = self.get_node_names_and_namespaces()
        remote_name = self.remote.rsplit('/', 1)[-1]
        remote_ns = self.remote.rsplit('/', 1)[0] or '/'
        if nodes.count((remote_name, remote_ns)) != 1:
            return 'Expected exactly one SO101 demo node: ' + self.remote
        required = {self.remote + suffix
                    for suffix in ('/check', '/start', '/stop', '/get_parameters')}
        required.update(('/arm/open_door', '/arm/cancel_open_door'))
        if self.coordinated:
            required.update((self.remote + '/start_coordinated', '/arm/open_door_coordinated'))
        owners = {name: [] for name in required}
        for name, namespace in nodes:
            for service, _ in self.get_service_names_and_types_by_node(name, namespace):
                if service in owners:
                    owners[service].append((name, namespace))
        for service, providers in owners.items():
            expected = ((remote_name, remote_ns) if service.startswith(self.remote + '/')
                        else (self.get_name(), self.get_namespace()))
            if providers != [expected]:
                return 'Missing/duplicate/unexpected service owner: ' + service
        publishers = self.get_publishers_info_by_topic(self.remote + '/status')
        if len(publishers) != 1:
            return 'Expected exactly one SO101 status publisher'
        publisher = publishers[0]
        if (publisher.node_name, publisher.node_namespace) != (remote_name, remote_ns):
            return 'SO101 status is published by an unexpected node'
        if self.publisher_gid is not None and bytes(publisher.endpoint_gid) != self.publisher_gid:
            return 'SO101 status publisher restarted during execution'
        if not all(client.service_is_ready() for client in (
                self.check_client, self.start_client, self.stop_client, self.parameters_client)):
            return 'SO101 communication services not ready'
        if self.coordinated and not self.coordinated_start_client.service_is_ready():
            return 'SO101 coordinated start service not ready'
        return ''

    async def wait_graph(self):
        problem = self.graph_problem()
        if not problem:
            return
        future = Future()
        self.graph_waiters.append((future, time.monotonic() + self.graph_timeout))
        await future

    async def rpc(self, client, request):
        if not client.service_is_ready():
            raise RuntimeError('SO101 service unavailable: ' + client.srv_name)
        result = Future()
        source = client.call_async(request)
        self.pending.append((result, source, client, time.monotonic() + self.rpc_timeout))
        return await result

    def begin_request(self, coordinated=False):
        self.generation += 1
        self.start_sent = self.start_accepted = self.stop_requested = self.stop_sent = False
        self.publisher_gid = None
        self.trace = ExecutionTrace()
        self.early_terminal = None
        self.outcome = Future()
        self.execution_deadline = self.stop_deadline = 0.0
        self.plan_future = None
        self.planning_sent = self.planning_in_flight = False
        self.coordinated = coordinated
        self.paused_since = None
        # The existing 260 s bridge / 280 s task budgets include planning now.
        self.operation_deadline = time.monotonic() + self.execution_timeout

    async def preflight(self, require_execution=True):
        await self.wait_graph()
        names = ['config_file', 'enable_execution', 'follower_namespace', 'use_sim_time',
                 'target_file', 'return_to_start', 'pull_mode']
        response = await self.rpc(self.parameters_client, GetParameters.Request(names=names))
        if len(response.values) != len(names):
            raise ValueError('Incomplete MoveIt target execution parameters')
        config, enabled, namespace, sim_time, target, returns, pull = response.values
        if (config.type != ParameterType.PARAMETER_STRING
                or not Path(config.string_value).is_absolute()
                or Path(config.string_value).resolve() != Path(self.expected_config).resolve()):
            raise ValueError(f'SO101 config_file does not match expected_config_file: '
                             f'actual={config.string_value!r}, expected={self.expected_config!r}')
        if (enabled.type != ParameterType.PARAMETER_BOOL
                or (require_execution and not enabled.bool_value)):
            raise ValueError('SO101 enable_execution is not true')
        if (namespace.type != ParameterType.PARAMETER_STRING
                or namespace.string_value.strip('/') != self.follower.strip('/')):
            raise ValueError('SO101 follower_namespace mismatch')
        if sim_time.type != ParameterType.PARAMETER_BOOL or sim_time.bool_value:
            raise ValueError('SO101 must use wall time, not simulation time')
        if (target.type != ParameterType.PARAMETER_STRING
                or not PurePosixPath(target.string_value).is_absolute()
                or returns.type != ParameterType.PARAMETER_BOOL
                or pull.type != ParameterType.PARAMETER_STRING
                or pull.string_value not in ('hold', 'cartesian')):
            raise ValueError('Requires the existing MoveIt custom-target node and valid parameters')
        if self.coordinated and pull.string_value != 'hold':
            raise ValueError('Automatic pause and resume require pull_mode:=hold')
        self.trace = ExecutionTrace(STAGES if returns.bool_value else STAGES[:5],
                                    pausable=self.coordinated)
        if self.stop_requested:
            raise RuntimeError('Cancelled before planning; no start sent')
        self.publisher_gid = bytes(self.get_publishers_info_by_topic(
            self.remote + '/status')[0].endpoint_gid)
        self.plan_future = Future()
        self.plan_wall_ns = time.time_ns()
        self.plan_deadline = min(time.monotonic() + self.planning_timeout,
                                 self.operation_deadline)
        self.planning_sent = self.planning_in_flight = True
        self.report('PLANNING', 'Requesting current MoveIt check; awaiting fresh PLANNED')
        try:
            response = await self.rpc(self.check_client, Trigger.Request())
            if not response.success:
                # Rejection does not authorize cancelling another client's busy run.
                self.planning_in_flight = False
                raise ValueError('SO101 check rejected: ' + response.message)
            await self.plan_future
            if self.stop_requested:
                raise RuntimeError('Cancelled during planning; no start sent')
            problem = self.graph_problem()
            if problem:
                raise ValueError(problem)
        finally:
            self.plan_future = None

    async def failed_preflight(self, error):
        if self.stop_requested and not self.planning_sent:
            return False, 'CANCELLED before planning/start: ' + str(error)
        if self.planning_in_flight or self.stop_requested:
            self.request_stop('MoveIt planning/cancellation: ' + str(error))
            # Even pure planning cancellation must not release a task until the
            # remote confirms termination. No STOPPED -> remain locked/pending.
            return await self.outcome
        return False, 'PRECHECK_FAILED: ' + str(error)

    async def check(self, request, response):
        del request
        if self.busy or self.checking or self.locked:
            response.message = 'BUSY or STOP_UNCONFIRMED; no checks during execution'
            return response
        self.checking = True
        self.begin_request()
        try:
            await self.preflight(require_execution=False)
            response.success = True
            response.message = 'PLANNED: current MoveIt target validated; no start or motion requested'
        except Exception as error:
            response.success, response.message = await self.failed_preflight(error)
        finally:
            self.checking = False
        return response

    async def open_door_coordinated(self, request, response):
        return await self.open_door(request, response, coordinated=True)

    async def open_door(self, request, response, coordinated=False):
        del request
        if self.busy or self.checking or self.locked:
            response.message = ('STOP_UNCONFIRMED: inspect hardware before restart'
                                if self.locked else 'BUSY')
            return response
        self.busy = True
        self.begin_request(coordinated)
        self.report('CHECKING', 'Verifying SO101 before one start request')
        try:
            await self.preflight()
            if self.stop_requested:
                response.message = 'CANCELLED before SO101 start'
                return response
            self.publisher_gid = bytes(self.get_publishers_info_by_topic(
                self.remote + '/status')[0].endpoint_gid)
            self.start_wall_ns = time.time_ns()
            self.start_sent = True
            self.report('STARTING', 'Sending one SO101 start; acceptance is not completion')
            client = self.coordinated_start_client if self.coordinated else self.start_client
            accepted = await self.rpc(client, Trigger.Request())
            if not accepted.success:
                self.start_sent = False
                response.message = 'SO101 start rejected: ' + accepted.message
                return response
            self.start_accepted = True
            self.execution_deadline = self.operation_deadline
            if (self.early_terminal is not None and not self.trace.began
                    and not self.stop_requested):
                self.trace.terminal = self.early_terminal
            self.complete_if_terminal()
            response.success, response.message = await self.outcome
        except Exception as error:
            if self.start_sent:
                self.request_stop('Start/result status uncertain: ' + str(error), uncertain=True)
                # Never release task's outstanding service while motion is unconfirmed.
                response.success, response.message = await self.outcome
            else:
                response.success, response.message = await self.failed_preflight(error)
        finally:
            self.busy = False
            self.start_sent = False
            self.report('SUCCEEDED' if response.success else 'FAILED', response.message)
        return response

    def planning_status(self, value, source_timestamp):
        if source_timestamp < self.plan_wall_ns:
            return
        phase = value['phase']
        if phase in ('PLANNED', 'FAILED', 'STOPPED', 'BLOCKED'):
            self.planning_in_flight = False
            if self.plan_future is not None and not self.plan_future.done():
                if phase == 'PLANNED' and not self.stop_requested:
                    self.plan_future.set_result(True)
                else:
                    self.plan_future.set_exception(RuntimeError('MoveIt planning ended: ' + phase))
            if self.stop_requested and phase in ('FAILED', 'STOPPED'):
                if not self.outcome.done():
                    self.outcome.set_result((False, 'Planning cancelled; confirmed ' + phase))
            return
        if phase in ('PLANNING', 'STOPPING', 'STOP_VERIFY'):
            return
        self.request_stop('Unexpected status during MoveIt planning: ' + phase, uncertain=True)
        if self.plan_future is not None and not self.plan_future.done():
            self.plan_future.set_exception(RuntimeError('Unexpected planning status: ' + phase))

    def on_status(self, message, info):
        if not (self.busy or self.checking) or self.outcome is None or self.outcome.done():
            return
        planning = not self.start_sent and (self.plan_future is not None
                    or self.planning_in_flight or self.stop_requested)
        if not self.start_sent and not planning:
            return
        publishers = self.get_publishers_info_by_topic(self.remote + '/status')
        if len(publishers) != 1 or bytes(publishers[0].endpoint_gid) != self.publisher_gid:
            self.request_stop('SO101 publisher identity changed', uncertain=True)
            return
        source_timestamp = info['source_timestamp']
        if source_timestamp <= 0:
            self.request_stop('SO101 status has no DDS source timestamp', uncertain=True)
            return
        if planning:
            try:
                value = json.loads(message.data)
                if not isinstance(value['phase'], str):
                    raise ValueError('Invalid planning phase')
                self.planning_status(value, source_timestamp)
            except (ValueError, KeyError, TypeError) as error:
                self.request_stop('Invalid MoveIt planning status: ' + str(error), uncertain=True)
            return
        if source_timestamp < self.start_wall_ns:
            return
        try:
            value = json.loads(message.data)
            phase, stage = value['phase'], value.get('stage')
            if not isinstance(phase, str) or (stage is not None and stage not in self.trace.stages):
                raise ValueError('Invalid phase/stage in SO101 status')
            if phase in ('STOPPING', 'STOP_VERIFY') and self.stop_requested:
                self.report('STOPPING', 'SO101 is processing cancellation', stage)
                return
            if phase == 'BLOCKED' and not self.start_accepted:
                return  # SO101 may publish its normal rejection before replying.
            if (phase in ('FAILED', 'STOPPED') and not self.trace.began
                    and (not self.start_accepted or self.stop_requested)):
                # This may be an immediate failed start, or an idle stop that
                # overtook a still queued start. A later acceptance can prove
                # the first case; a later OPEN must never reuse this terminal.
                self.early_terminal = phase
                return
            began = self.trace.began
            self.trace.feed(phase, stage)
            if not began and self.trace.began:
                self.early_terminal = None
            if not began and self.trace.began and self.stop_requested:
                # A timed-out start can reach SO101 after an earlier stop did.
                # Stop the observed new execution as well; do not retry start.
                self.stop_sent = False
                self.request_stop('Late SO101 start observed after cancellation')
            if phase == 'PAUSED' and self.paused_since is None:
                self.paused_since = time.monotonic()
            elif phase == 'RESUMING' and self.paused_since is not None:
                self.operation_deadline += time.monotonic() - self.paused_since
                self.execution_deadline = self.operation_deadline
                self.paused_since = None
            bridge_phase = phase if phase in ('PAUSING', 'PAUSED', 'RESUMING') else 'RUNNING'
            self.report(bridge_phase, str(value.get('message', phase)), stage)
            self.complete_if_terminal()
        except (ValueError, KeyError, TypeError) as error:
            self.request_stop('SO101 status cannot confirm this execution: ' + str(error),
                              uncertain=True)

    def complete_if_terminal(self):
        if self.outcome is None or self.outcome.done() or self.trace.terminal is None:
            return
        terminal = self.trace.terminal
        if self.stop_requested and not self.trace.began:
            return  # Cancellation must not reuse an earlier idle-stop terminal.
        if terminal == 'SUCCEEDED' and not self.start_accepted and not self.stop_requested:
            return  # Result/status can arrive before the service response.
        if not self.start_accepted and not (self.stop_requested and self.trace.began):
            # An idle stop can overtake a start whose delivery is unknown.
            # Without evidence that the start ran, it is unsafe to release task.
            return
        success = terminal == 'SUCCEEDED' and not self.stop_requested and not self.locked
        reason = 'cancellation/fault requested' if self.stop_requested else 'execution failed'
        detail = ('SUCCESS: current MoveIt stages completed' if success
                  else 'SO101 terminal: ' + terminal + '; ' + reason)
        self.outcome.set_result((success, detail))

    def request_stop(self, reason, uncertain=False):
        self.stop_requested = True
        self.locked = self.locked or uncertain
        if not self.start_sent and not self.planning_sent:
            return
        if not self.stop_deadline:
            self.stop_deadline = time.monotonic() + self.stop_timeout
        self.report('STOPPING', reason + '; awaiting confirmed terminal state')
        if not self.stop_sent and self.stop_client.service_is_ready():
            try:
                self.stop_sent = True
                future = self.stop_client.call_async(Trigger.Request())
                # The response only acknowledges a request; it never completes task.
                generation = self.generation
                future.add_done_callback(lambda result: self.on_stop_ack(result, generation))
            except Exception as error:
                self.locked = True
                self.report('STOP_UNCONFIRMED', str(error))
        self.complete_if_terminal()

    def on_stop_ack(self, future, generation):
        if generation != self.generation or not (self.busy or self.checking):
            return
        try:
            result = future.result()
            if result is None or not result.success:
                self.locked = True
                self.report('STOP_UNCONFIRMED', 'SO101 stop request was not accepted')
        except Exception as error:
            self.locked = True
            self.report('STOP_UNCONFIRMED', str(error))

    def cancel(self, request, response):
        del request
        response.success = self.busy or self.checking
        response.message = ('Cancellation requested; await /arm/open_door result for confirmation'
                            if self.busy or self.checking else 'No active SO101 request')
        if self.busy or self.checking:
            self.request_stop('Task/manual cancellation')
        return response

    def tick(self):
        # Poll at most the reader's queue depth, preserving source timestamp
        # and order without starving cancellation, RPCs or deadline checks.
        for _ in range(100):
            with self.status_subscription.handle:
                pair = self.status_subscription.handle.take_message(String, False)
            if pair is None:
                break
            self.on_status(*pair)
        wall = time.monotonic()
        for result, source, client, deadline in self.pending[:]:
            if source.done() or wall > deadline:
                self.pending.remove((result, source, client, deadline))
                if source.done():
                    try:
                        result.set_result(source.result())
                    except Exception as error:
                        result.set_exception(error)
                else:
                    client.remove_pending_request(source)
                    result.set_exception(TimeoutError('RPC_TIMEOUT: ' + client.srv_name))
        for future, deadline in self.graph_waiters[:]:
            problem = self.graph_problem()
            if not problem or wall > deadline:
                self.graph_waiters.remove((future, deadline))
                if problem:
                    future.set_exception(ValueError(problem))
                else:
                    future.set_result(None)
        if not (self.busy or self.checking) or self.outcome is None or self.outcome.done():
            return
        if wall - self.last_graph_check >= 0.2:
            self.last_graph_check = wall
            problem = self.graph_problem()
            if problem:
                self.request_stop(problem, uncertain=True)
        if (self.planning_in_flight and not self.stop_requested
                and wall > self.plan_deadline):
            self.request_stop('MoveIt planning timeout')
            if self.plan_future is not None and not self.plan_future.done():
                self.plan_future.set_exception(TimeoutError('MoveIt PLANNED timeout'))
        active_wall = self.paused_since if self.paused_since is not None else wall
        if self.start_accepted and not self.stop_requested and active_wall > self.execution_deadline:
            self.request_stop('SO101 operation timeout')
        if self.stop_requested and (self.start_sent or self.planning_sent):
            if not self.stop_sent:
                self.request_stop('Waiting for SO101 stop service')
            if wall > self.stop_deadline:
                self.locked = True
                self.report('STOP_UNCONFIRMED', 'No confirmed stop; task request remains pending')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = So101OpenDoorServer()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    shutdown_requested = False

    def shutdown(signum, frame):
        nonlocal shutdown_requested
        shutdown_requested = True

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    try:
        while rclpy.ok() and not shutdown_requested:
            executor.spin_once(timeout_sec=0.1)
    finally:
        if node.busy or node.checking:
            node.request_stop('Adapter shutdown')
            deadline = time.monotonic() + node.stop_timeout
            while (node.busy or node.checking) and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            if node.busy:
                node.get_logger().error('STOP_UNCONFIRMED: verify SO101 before restarting task')
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.shutdown()
