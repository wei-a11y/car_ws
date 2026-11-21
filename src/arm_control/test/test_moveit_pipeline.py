# Copyright 2026 car_ws contributors
# SPDX-License-Identifier: Apache-2.0
"""Opt-in real MoveIt planner/task/coordinator with FAKE action hardware only."""
import os
from pathlib import Path
import runpy
import signal
import subprocess
import sys
import threading
import time

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get('SO101_MOVEIT_INTEGRATION') != '1',
    reason='requires the separately built SO101 workspace and explicit fake-only opt-in')


@pytest.mark.parametrize('scenario', ['success', 'planning_failure', 'execution_failure',
                                    'base_motion', 'task_cancel', 'pause_resume', 'pause_shift'])
def test_current_moveit_task_pipeline(tmp_path, scenario):
    assert os.environ.get('ROS_DOMAIN_ID') == '231'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from so101_moveit_door_demo.srv import GetDoorPose, SetDoorTarget
    from ament_index_python.packages import get_package_share_directory
    from arm_control.so101_door import So101OpenDoorServer

    car = Path(__file__).resolve().parents[3]
    arm = Path(os.environ.get('SO101_WORKSPACE', '/home/xinxinzi/armstudy/so101_workespace'))
    original = arm / 'src/so101-ros-ai-humble/so101_moveit_door_demo'
    sys.path.insert(0, str(original / 'python'))
    sys.path.insert(0, str(car / 'src/task'))
    sys.path.insert(0, str(car / 'src/task/test'))
    # Reuse the SO101 project's existing fake controller and its fixed-namespace
    # identity assertion. No driver or serial port is ever constructed.
    transport = runpy.run_path(str(original / 'test/target_real_transport_probe.py'))
    namespace = transport['NAMESPACE']
    assert namespace == 'so101_real_target_test'
    from task_runtime.nav_grasp import NavGraspTask
    from test_nav_grasp import Peers
    from test_final_yaw import Driver

    reach_requests = []

    class ProbeCoordinator(transport['IsolatedCoordinator']):
        def pose_request(self, name, start):
            request = super().pose_request(name, start)
            if name == 'REACH':
                reach_requests.append(request)
            return request

    coordinated = scenario in ('pause_resume', 'pause_shift')
    options = dict(use_sim_time=False, final_yaw_enabled=True, motion_pause_enabled=coordinated,
                   grasp_service='/arm/open_door_coordinated' if coordinated else '/arm/open_door',
                   cancel_service='/arm/cancel_open_door',
                   operation_name='OPEN_DOOR', stop_hold_sec=.1, goal_settle_sec=.1,
                   navigation_timeout_sec=30., grasp_timeout_sec=60.)
    ros_args = ['--ros-args']
    for k, v in options.items():
        ros_args += ['-p', k + ':=' + (str(v).lower() if isinstance(v, bool) else str(v))]
    rclpy.init(args=ros_args)
    env = dict(os.environ, ROS_DOMAIN_ID='231', ROS_LOCALHOST_ONLY='1',
               ROS_LOG_DIR=str(tmp_path / 'planner_ros_logs'))
    log = (tmp_path / 'planner.log').open('w')
    process = subprocess.Popen([
        'bash', str(arm / 'tools/moveit_door_real_env.sh'), 'ros2', 'launch',
        'so101_moveit_door_demo', 'target_real_35s.launch.py', 'planner_only:=true'],
        cwd=str(arm), env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    executor = MultiThreadedExecutor(num_threads=4)
    nodes = []
    thread = None
    fake = remote = bridge = task = peers = driver = None

    def wait(predicate, timeout=20.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            assert process.poll() is None, (tmp_path / 'planner.log').read_text()
            time.sleep(.01)
        raise AssertionError('timeout in current MoveIt pipeline: ' + scenario)

    try:
        cfg = get_package_share_directory('so101_door_demo') + '/config/target_real_5A68011875.yaml'
        fake = transport['FakeController']()
        nodes.append(fake)
        args = ['--ros-args', '-r', '__node:=so101_moveit_door',
                '-p', 'config_file:=' + cfg, '-p', 'target_file:=' + str(tmp_path / 'target.yaml'),
                '-p', 'follower_namespace:=' + namespace, '-p', 'enable_execution:=true',
                '-p', 'real_speed_limit:=0.35', '-p', 'real_acceleration_limit:=0.4',
                '-p', 'continuous_timing:=true', '-p', 'cycle_duration:=0.0']
        remote = ProbeCoordinator(cli_args=args)
        nodes.append(remote)
        bridge = So101OpenDoorServer(parameter_overrides=[
            Parameter('expected_config_file', value=str(arm / 'src/so101-ros-ai-humble/so101_door_demo/config/target_real_5A68011875.yaml')),
            Parameter('follower_namespace', value=namespace),
            Parameter('execution_timeout_sec', value=45.),
            Parameter('planning_timeout_sec', value=20.)])
        nodes.append(bridge)
        task = NavGraspTask()
        nodes.append(task)
        peers = Peers(fake_grasp=False)
        nodes.append(peers)
        driver = Driver(peers)
        nodes.append(driver)
        client = Node('moveit_pipeline_probe')
        nodes.append(client)
        for node in nodes:
            executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        wait(lambda: remote.positions is not None and not remote.state_problem(stationary=True)
             and remote.pose_planner.service_is_ready() and remote.return_planner.service_is_ready())

        def call(kind, suffix, request=None):
            c = client.create_client(kind, '/so101_moveit_door/' + suffix)
            assert c.wait_for_service(timeout_sec=10.)
            f = c.call_async(request or kind.Request())
            wait(f.done)
            result = f.result()
            client.destroy_client(c)
            assert result.success, result.message
            return result

        pose = call(GetDoorPose, 'current_pose').pose
        request = SetDoorTarget.Request()
        request.pose = pose
        request.pose.pose.position.x += 10. if scenario == 'planning_failure' else -.003
        request.pull_direction.x = -1.
        request.pull_frame = 'base_link'
        request.pull_distance = .005
        call(SetDoorTarget, 'set_target', request)
        wait(lambda: task.motion.navigation is not None and task.motion.issue() is None
             and task.grasp_client.service_is_ready()
             and peers.goals.get_subscription_count() > 0)
        # The navigation peer publishes correlated path/diagnostics, TF/odom and
        # GOAL_REACHED. This tests task gating, not A*/DWA geometry or real driving.
        if scenario == 'execution_failure':
            fake.offset_goal = 2
        if scenario in ('base_motion', 'task_cancel') or coordinated:
            fake.hold_goal = 2
        origin = list(fake.positions)
        peers.send_goal()
        if coordinated:
            wait(lambda: len(fake.goals) == 2 and remote.phase == 'EXECUTING')
            reach = fake.goals[1].trajectory.points[-1].positions
            mid_reach = [(a + b) / 2 for a, b in zip(fake.positions, reach)]
            fake.positions = mid_reach
            peers.velocity[0] = .08
            wait(lambda: remote.phase == 'PAUSED' and task.arm_phase == 'PAUSED')
            assert bridge.busy and task.task_result is None
            assert remote.sequence[remote.index].name == 'REACH'
            if scenario == 'pause_shift':
                peers.pose[0] += .03
                peers.velocity[0] = 0.
            else:
                # No resume with stable joints and missing fresh base samples.
                peers.emit_odom = False
                peers.velocity[0] = 0.
                time.sleep(.30)
                assert remote.phase == 'PAUSED' and len(fake.goals) == 2
                # Fresh base data alone must still wait for stationary joints.
                fake.spike_until = time.monotonic() + 5.
                peers.emit_odom = True
                wait(lambda: task.base_resume_count == task.p['resume_base_samples'])
                assert remote.phase == 'PAUSED' and len(fake.goals) == 2
                fake.spike_until = 0.
        elif scenario in ('base_motion', 'task_cancel'):
            wait(lambda: len(fake.goals) == 2)
            if scenario == 'base_motion':
                peers.velocity[0] = .2
            else:
                from std_srvs.srv import Trigger
                cancel = client.create_client(Trigger, '/task/nav_grasp/cancel')
                assert cancel.wait_for_service(timeout_sec=5.)
                f = cancel.call_async(Trigger.Request())
                wait(f.done)
                assert f.result().success
                client.destroy_client(cancel)
        wait(lambda: task.task_result in ('SUCCESS', 'FAILED') and task.grasp_future is None, 35.)
        if scenario == 'task_cancel':
            wait(lambda: task.state == 'WAIT_GOAL' and not task.task_cancel_requested)
        assert task.trigger_count == 1 and len(peers.navigation_goals) == 1
        if scenario in ('success', 'pause_resume'):
            assert task.task_result == 'SUCCESS'
            assert len(fake.goals) == (8 if coordinated else 7)
            if coordinated:
                initial, resumed = reach_requests[-2:]
                assert list(resumed.start_state.joint_state.position) == mid_reach
                assert initial.target == resumed.target
            returned = fake.goals[-2].trajectory.points[-1].positions
            closed = fake.goals[-1].trajectory.points[-1].positions
            assert max(abs(a-b) for a, b in zip(returned[:5], origin[:5])) < 1e-9
            assert returned[-1] > closed[-1]
        else:
            assert task.task_result == 'FAILED'
            assert len(fake.goals) == (0 if scenario == 'planning_failure' else 2)
            if scenario == 'pause_shift':
                assert 'BASE_POSE_CHANGED' in task.detail
        assert all(msg.linear.x == msg.linear.y == msg.linear.z == 0.
                   for msg in driver.received)
        print('PASS current MoveIt + car task + adapter + fake actions:', scenario, flush=True)
    finally:
        if fake is not None:
            fake.hold_goal = None
            fake.hold = False
        executor.shutdown(timeout_sec=3.)
        if thread is not None:
            thread.join(timeout=3.)
        for node in reversed(nodes):
            if node is remote:
                node.client.destroy()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3.)
        log.close()
