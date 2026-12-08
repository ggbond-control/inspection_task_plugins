#!/usr/bin/env python3
"""Exercise real TaskHub on an isolated ROS domain, with no hardware servers."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '177'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.task import Future
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Trigger
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints
import yaml


class GimbalHorizonChainTest(unittest.TestCase):
    def test_live_horizon_pose_focus_retries_and_failures(self):
        with tempfile.TemporaryDirectory(prefix='gimbal_horizon_') as directory:
            self.directory = Path(directory)
            relations = self.directory / 'map_relations.csv'
            relations.write_text('from_map,to_map,dx,dy\nROOT,map_000,10,20\n')
            self.goals = []
            self.position_x = 10.0
            self.publish_horizon = False
            self.stamp_offset = 0.0
            self.frame = 'world'
            self.quaternion_w = 1.0
            self.retry_once = False
            self.move_after_success = False
            self.hold_next_goal = False
            self.held_goal = None
            self.cancelled_goals = 0
            rclpy.init()
            self.node = rclpy.create_node('gimbal_horizon_mock')
            self.node.create_service(SetParameters, '/next_goal_policy', self.policy)
            self.node.create_service(SetParameters, '/alarm_aggregator_node/set_parameters', self.policy)
            self.node.create_service(SetParameters, '/light_manager/set_parameters', self.policy)
            for source in ('smoke', 'thermal_camera', 'gas', 'ultrahigh', 'atmospheric', 'acoustic'):
                self.node.create_service(Trigger, f'/monitor/{source}/stop', self.stop_monitor)
            self.node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', self.validate)
            nav = ActionServer(self.node, NavigateToPose, 'multi_map_navigate_to_pose', self.navigate)
            gimbal = ActionServer(self.node, FollowJointTrajectory, 'follow_joint_trajectory',
                                  self.gimbal, cancel_callback=lambda _: CancelResponse.ACCEPT)
            self.horizon = self.node.create_publisher(Odometry, '/odometry_horizon', qos_profile_sensor_data)
            self.local = self.node.create_publisher(Odometry, '/odometry_multi_maps', 10)
            self.node.create_timer(.03, self.publish_odometry)
            log_path = self.directory / 'hub.log'
            with log_path.open('w') as log:
                process = subprocess.Popen([
                    sys.argv[1], '--ros-args',
                    '-p', f'runtime_log_directory:={directory}',
                    '-p', f'gimbal_map_relations_file:={relations}',
                    '-p', 'inspection_report_enabled:=false',
                    '-p', 'energy_usage_recording_enabled:=false',
                ], stdout=log, stderr=subprocess.STDOUT)
                try:
                    self.start = self.node.create_client(StartRoute, '/start_route')
                    self.status = self.node.create_client(GetStatus, '/get_status')
                    self.assertTrue(self.start.wait_for_service(timeout_sec=20))
                    self.assertTrue(self.status.wait_for_service(timeout_sec=5))
                    self.spin_for(.5)
                    # Neither local odometry nor nav feedback is an allowed fallback.
                    self.execute_route(expected_goals=0)
                    self.assertIn('valid_frames=0/10', log_path.read_text())
                    self.assertIn('no gimbal odometry received', log_path.read_text())

                    self.check_stability_and_route_control()

                    self.publish_horizon = True
                    self.spin_for(.2)
                    self.retry_once = True
                    self.execute_route(expected_goals=2, max_retry=1, target_frame='map_000')
                    first, second = self.goals[-2:]
                    self.check_goal(first, 10.0, 45049)
                    self.check_goal(second, 8.0, 44812)
                    self.assertIn('[FOCUS_RESOLVE]', log_path.read_text())
                    self.assertIn('source=/odometry_horizon', log_path.read_text())

                    # Default world targets and explicit focus positions remain supported.
                    self.execute_route(expected_goals=1, focus=45561)
                    self.check_goal(self.goals[-1], 8.0, 45561)
                    # Every repeat uses a new snapshot; automatic intent was not overwritten.
                    self.position_x = 10.0
                    self.spin_for(.2)
                    self.move_after_success = True
                    self.execute_route(expected_goals=2, repeat=True)
                    self.check_goal(self.goals[-2], 10.0, 45049)
                    self.check_goal(self.goals[-1], 8.0, 44812)

                    # Continually arriving old messages must fail the source timestamp check.
                    self.stamp_offset = -5.0
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0)
                    self.stamp_offset = 5.0
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0)
                    self.stamp_offset = 0.0
                    self.quaternion_w = 0.0
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0)
                    self.quaternion_w = 1.0
                    self.position_x = float('nan')
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0)
                    self.position_x = 10.0
                    self.frame = 'map_000'
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0)
                    self.frame = 'world'
                    self.spin_for(.2)
                    self.execute_route(expected_goals=0, target_frame='unknown_map')
                    self.publish_horizon = False
                    self.spin_for(1.2)
                    self.execute_route(expected_goals=0)
                    # Angle commands do not require horizon odometry.
                    self.execute_route(expected_goals=1, command='angle', focus=45561)
                    self.assertEqual(self.goals[-1].trajectory.joint_names, ['pan_joint', 'tilt_joint'])
                    print('PASS: horizon source, shared snapshot, XY focus, retry/repeat recomputation, '
                          'world/submap targets, explicit focus, missing/stale/future/invalid pose, '
                          'no local/nav fallback, angle without odometry', flush=True)
                except BaseException:
                    print(log_path.read_text(), file=sys.stderr)
                    raise
                finally:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    nav.destroy()
                    gimbal.destroy()
                    self.node.destroy_node()
                    rclpy.shutdown()

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10)
        self.assertTrue(future.done(), 'service timeout')
        return future.result()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        remaining = deadline - time.monotonic()
        while remaining > 0:
            rclpy.spin_once(self.node, timeout_sec=min(.03, remaining))
            remaining = deadline - time.monotonic()

    def publish_odometry(self):
        if self.held_goal is not None:
            handle, cancelled = self.held_goal
            if handle.is_cancel_requested and not cancelled.done():
                cancelled.set_result(True)
        local = Odometry()
        local.header.frame_id = 'map_000'
        local.header.stamp = self.node.get_clock().now().to_msg()
        local.pose.pose.position.x = 1000.0
        local.pose.pose.position.y = 2000.0
        local.pose.pose.orientation.w = 1.0
        self.local.publish(local)
        if self.publish_horizon:
            self.send_horizon(self.position_x, scale=self.quaternion_w)

    def send_horizon(self, x, yaw=0.0, pitch=0.0, scale=1.0, stamp=None):
        message = Odometry()
        message.header.frame_id = self.frame
        message.child_frame_id = 'horizon'
        message.header.stamp = stamp if stamp is not None else (
            self.node.get_clock().now() + Duration(seconds=self.stamp_offset)).to_msg()
        message.pose.pose.position.x = x
        message.pose.pose.position.y = 20.0
        message.pose.pose.position.z = 999.0  # Focus distance must remain XY-only.
        yaw, pitch = math.radians(yaw) / 2, math.radians(pitch) / 2
        q = message.pose.pose.orientation
        q.x = -scale * math.sin(yaw) * math.sin(pitch)
        q.y = scale * math.cos(yaw) * math.sin(pitch)
        q.z = scale * math.sin(yaw) * math.cos(pitch)
        q.w = scale * math.cos(yaw) * math.cos(pitch)
        self.horizon.publish(message)

    def check_stability_and_route_control(self):
        clients = {name: self.node.create_client(Trigger, f'/{name}_route')
                   for name in ('pause', 'resume', 'cancel')}
        for client in clients.values():
            self.assertTrue(client.wait_for_service(timeout_sec=5))

        def frames(values):
            for x, yaw, pitch in values:
                self.send_horizon(x, yaw, pitch)
                self.spin_for(.035)

        before = len(self.goals)
        self.begin_route(focus=45561)
        self.spin_for(.4)
        repeated_stamp = self.node.get_clock().now().to_msg()
        for _ in range(10):
            self.send_horizon(10.0, stamp=repeated_stamp)
            self.spin_for(.035)
        self.assertEqual(len(self.goals), before)
        # The 10-frame range is 3.6 cm, between the new and previous limits.
        frames((10.0 + .004 * i, 0.0, 0.0) for i in range(10))
        self.assertEqual(len(self.goals), before)
        frames((10.12, 0.0, 4.0 if i % 2 else 0.0) for i in range(10))
        self.assertEqual(len(self.goals), before)
        frames((10.12, 4.0 if i % 2 else 0.0, 0.0) for i in range(10))
        self.assertEqual(len(self.goals), before)
        for i in range(9):
            self.send_horizon(10.12, yaw=180.0 if i % 2 else -179.0,
                              pitch=2.0, scale=-1.0 if i % 2 else 1.0)
            self.spin_for(.035)
        self.assertEqual(len(self.goals), before)
        self.send_horizon(10.15, yaw=180.0, pitch=2.0)
        self.wait_for_route(3)
        self.assertEqual(len(self.goals), before + 1)
        selected = self.goals[-1].trajectory.points[0].positions
        self.assertAlmostEqual(selected[3], 10.15)
        self.assertGreater(abs(selected[8]), .99)

        before = len(self.goals)
        self.begin_route(focus=45561)
        self.spin_for(.35)
        # At 10 Hz and 250 ms of source latency, the first stamp is over 1 s
        # old when frame 10 arrives. The latest pose is still fresh.
        self.stamp_offset = -.25
        for _ in range(9):
            self.send_horizon(10.0)
            self.spin_for(.1)
        self.assertEqual(len(self.goals), before)
        self.send_horizon(10.01)
        self.wait_for_route(3)
        self.assertEqual(len(self.goals), before + 1)
        self.check_goal(self.goals[-1], 10.01, 45561)
        self.stamp_offset = 0.0

        before = len(self.goals)
        self.begin_route()
        self.spin_for(.35)
        frames([(10.0, 0.0, 0.0)] * 3)
        response = self.call(clients['pause'], Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.wait_for_route(2)
        frames([(10.0, 0.0, 0.0)] * 10)
        self.assertEqual(len(self.goals), before)
        response = self.call(clients['resume'], Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.spin_for(.3)
        frames([(10.0, 0.0, 0.0)] * 9)
        self.spin_for(.2)
        self.assertEqual(len(self.goals), before)
        self.send_horizon(10.0)
        self.wait_for_route(3)
        self.assertEqual(len(self.goals), before + 1)

        self.begin_route()
        self.spin_for(.35)
        frames([(10.0, 0.0, 0.0)] * 3)
        response = self.call(clients['cancel'], Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.wait_for_route(5)
        frames([(10.0, 0.0, 0.0)] * 10)
        self.spin_for(.2)
        self.assertEqual(len(self.goals), before + 1)

        before = len(self.goals)
        self.hold_next_goal = True
        self.begin_route(focus=45561, command='angle')
        deadline = time.monotonic() + 5
        while self.held_goal is None and time.monotonic() < deadline:
            self.spin_for(.05)
        self.assertIsNotNone(self.held_goal, 'gimbal goal did not start')
        self.spin_for(.15)
        response = self.call(clients['pause'], Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.wait_for_route(2)
        self.assertEqual(self.cancelled_goals, 1)
        response = self.call(clients['resume'], Trigger.Request())
        self.assertTrue(response.success, response.message)
        self.wait_for_route(3)
        self.assertEqual(len(self.goals), before + 2)

    def stop_monitor(self, request, response):
        response.success = True
        return response

    def policy(self, request, response):
        response.results = [SetParametersResult(successful=True) for _ in request.parameters]
        return response

    def validate(self, request, response):
        response.success = True
        return response

    def navigate(self, handle):
        feedback = NavigateToPose.Feedback()
        feedback.current_pose.header.frame_id = 'map_000'
        feedback.current_pose.pose.position.x = 3000.0
        feedback.current_pose.pose.position.y = 4000.0
        feedback.current_pose.pose.orientation.w = 1.0
        handle.publish_feedback(feedback)
        handle.succeed()
        return NavigateToPose.Result()

    async def gimbal(self, handle):
        self.goals.append(handle.request)
        if self.hold_next_goal:
            self.hold_next_goal = False
            cancelled = Future()
            self.held_goal = (handle, cancelled)
            await cancelled
            self.held_goal = None
            self.cancelled_goals += 1
            handle.canceled()
            return FollowJointTrajectory.Result()
        if self.retry_once:
            self.retry_once = False
            self.position_x = 8.0
            self.publish_odometry()
            handle.abort()
            return FollowJointTrajectory.Result(error_code=-1)
        if self.move_after_success:
            self.move_after_success = False
            self.position_x = 8.0
            self.publish_odometry()
        handle.succeed()
        return FollowJointTrajectory.Result(error_code=0)

    def execute_route(self, expected_goals, focus=0, max_retry=0, target_frame=None,
                      repeat=False, command='dual_coordinate'):
        before = len(self.goals)
        self.begin_route(focus, max_retry, target_frame, repeat, command)
        self.wait_for_route(3)
        self.assertEqual(len(self.goals) - before, expected_goals)

    def begin_route(self, focus=0, max_retry=0, target_frame=None, repeat=False,
                    command='dual_coordinate'):
        data = {'command_type': command, 'target_position': [13, 20, -999],
                'focus_mode': 'manual', 'manual_focus_position': focus, 'zoom_level': 5}
        if target_frame:
            data['target_frame_id'] = target_frame
            data['target_position'] = [3, 0, -999]
        route = {'name': 'horizon_chain', 'waypoints': [{
            'id': 1, 'frame_id': 'map_000', 'position': [500, 600, 0],
            'tasks': [{'id': 101, 'type': 'gimbal', 'timeout': 10,
                       'max_retry': max_retry, 'data': data}]}]}
        if repeat:
            route['repeat'] = {'count': 2, 'from_waypoint_id': 1, 'to_waypoint_id': 1}
        path = self.directory / 'route.yaml'
        path.write_text(yaml.safe_dump({'route': route}))
        response = self.call(self.start, StartRoute.Request(route_config_path=str(path)))
        self.assertTrue(response.success, response.message)

    def wait_for_route(self, expected):
        deadline = time.monotonic() + 15
        state = None
        while time.monotonic() < deadline:
            self.spin_for(.05)
            state = self.call(self.status, GetStatus.Request()).route_status.state
            if state == expected or state in (3, 4, 5):
                break
        self.assertEqual(state, expected, 'route did not reach the expected state')

    def check_goal(self, goal, robot_x, focus):
        positions = goal.trajectory.points[0].positions
        self.assertEqual(list(positions[:10]), [13, 20, -999, robot_x, 20, 999, 0, 0, 0, 1])
        metadata = dict(field.split('=', 1) for field in goal.trajectory.header.frame_id.split(';'))
        self.assertEqual(metadata['robot_pose_source'], '/odometry_horizon')
        self.assertEqual(metadata['robot_pose_frame'], 'world')
        self.assertEqual(metadata['target_frame_id'], 'world')
        self.assertEqual(int(metadata['manual_focus_position']), focus)


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
