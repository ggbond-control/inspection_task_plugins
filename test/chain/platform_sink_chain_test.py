"""Check installed output sinks independently through the real TaskHub node."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ.update(ROS_DOMAIN_ID='216',
                  ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  RMW_IMPLEMENTATION='rmw_fastrtps_cpp')

import rclpy
from inspection_interfaces.msg import PlatformEvent
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionServer


class PlatformSinkChain(unittest.TestCase):
    def until(self, predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self.node, timeout_sec=.05)
        self.fail('Timed out waiting for ' + predicate.__name__)

    def call(self, client, request):
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def setUp(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('sink_chain_mock')
        self.addCleanup(self.node.destroy_node)
        self.events = []
        self.navigation_detail = None
        self.validation_failure = None

        def navigate(handle):
            if self.navigation_detail is not None and handle.request.pose.pose.position.x == 1.:
                handle.abort()
                return NavigateToPose.Result(
                    error_code=ComputePathToPose.Result.NO_VALID_PATH, error_msg=self.navigation_detail)
            handle.succeed()
            return NavigateToPose.Result()

        def accept_route(_request, response):
            response.success = self.validation_failure is None
            response.message = self.validation_failure or ""
            return response

        def accept_policy(request, response):
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response

        navigation = ActionServer(self.node, NavigateToPose, '/multi_map_navigate_to_pose', navigate)
        self.addCleanup(navigation.destroy)
        self.node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', accept_route)
        self.node.create_service(SetParameters, '/next_goal_policy', accept_policy)
        self.node.create_subscription(PlatformEvent, '/platform/action_events', self.events.append, 100)
        odometry = self.node.create_publisher(Odometry, '/odometry_multi_maps', 10)

        def publish_odometry():
            msg = Odometry()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'map_000'
            msg.pose.pose.orientation.w = 1.
            odometry.publish(msg)

        self.node.create_timer(.05, publish_odometry)

    def run_route(self, sinks, *, expect_topic, expect_report, expect_energy):
        with tempfile.TemporaryDirectory(prefix='platform_sinks_') as temporary:
            directory = Path(temporary)
            route_path = directory / 'route.yaml'
            waypoints = [{'id': 1, 'frame_id': 'map_000', 'position': [1, 0, 0], 'tasks': []}]
            if self.navigation_detail is not None:
                waypoints[0]['id'] = 4
                waypoints.append({'id': 5, 'frame_id': 'map_000', 'position': [2, 0, 0], 'tasks': []})
            route_path.write_text(json.dumps({'route': {'name': 'sink_route', 'waypoints': waypoints}}))
            parameters = {'runtime_log_directory': temporary, 'energy_usage_segment_recording_enabled': True}
            if self.validation_failure is not None:
                parameters['require_waypoint_validation_success'] = True
            if sinks is not None:
                parameters['platform_sinks'] = sinks
            params_path = directory / 'params.yaml'
            params_path.write_text(json.dumps({'task_hub_node': {'ros__parameters': parameters}}))
            log_path = directory / 'hub.log'
            command = [sys.argv[1], '--ros-args', '--params-file', str(params_path)]
            with log_path.open('w') as log, subprocess.Popen(
                    command, stdout=log, stderr=subprocess.STDOUT) as process:
                start = self.node.create_client(StartRoute, '/start_route')
                status = self.node.create_client(GetStatus, '/get_status')
                try:
                    self.assertTrue(start.wait_for_service(timeout_sec=10), log_path.read_text())
                    if expect_topic:
                        self.until(lambda: self.node.count_publishers('/platform/action_events') == 1)
                    response = self.call(start, StartRoute.Request(route_config_path=str(route_path)))
                    if self.validation_failure is not None:
                        self.assertFalse(response.success, response.message)
                        self.until(lambda: any(e.identifier == 'task.error' for e in self.events))
                        event = next(e for e in self.events if e.identifier == 'task.error')
                        fields = {f.identifier: f.value for f in event.output_data}
                        self.assertEqual(fields['message'], '航点可达性校验失败，巡检启动失败')
                        self.assertEqual(fields['reason'], self.validation_failure)
                        self.assertNotIn('error', fields)
                        return
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: self.call(status, GetStatus.Request()).route_status.state == 3)

                    if expect_topic:
                        self.until(lambda: any(e.identifier == 'task.complete' for e in self.events))
                        event = next(e for e in self.events if e.identifier == 'task.complete')
                        self.assertEqual({f.identifier: f.value for f in event.output_data}['route_name'],
                                         'sink_route')
                    else:
                        self.assertEqual(self.node.count_publishers('/platform/action_events'), 0)

                    reports = list(directory.glob('inspection_*'))
                    if expect_report:
                        self.assertEqual(len(reports), 1)
                        report = reports[0]
                        self.until(lambda: (report / 'summary.json').exists())
                        summary = json.loads((report / 'summary.json').read_text())
                        self.assertEqual(summary['state'].lower(), 'completed')
                        identifiers = [json.loads(line)['identifier'] for line in
                                       (report / 'events.jsonl').read_text().splitlines()]
                        self.assertEqual(identifiers[0], 'task.start')
                        self.assertIn('task.complete', identifiers)
                        self.assertTrue(list(report.glob('*.md')))
                    else:
                        self.assertFalse(reports)

                    energy = directory / 'energy_records'
                    if expect_energy:
                        checkpoint = json.loads((energy / 'energy_route_active.json').read_text())
                        self.assertFalse(checkpoint['active'])
                        self.assertEqual(checkpoint['route_state'], 'COMPLETED')
                        self.assertTrue((energy / 'energy_route_records.jsonl').stat().st_size)
                        self.assertTrue((energy / 'energy_segment_records.jsonl').stat().st_size)
                    else:
                        self.assertFalse(energy.exists())
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait()
                    self.node.destroy_client(start)
                    self.node.destroy_client(status)

    def test_all_installed_sinks_are_enabled_by_default(self):
        self.run_route(None, expect_topic=True, expect_report=True, expect_energy=True)

    def test_skipped_waypoint_reports_chinese_planner_failure(self):
        cases = (
            ('', '全局路径规划失败，未找到有效路径'),
            ('nav2: planner_server: footprint overlaps blocked cell (1,2) cost=254',
             '规划时检测到机器人轮廓与障碍物重叠，无法生成有效路径'),
        )
        for detail, expected in cases:
            with self.subTest(detail=detail):
                self.navigation_detail = detail
                self.events.clear()
                self.run_route(None, expect_topic=True, expect_report=True, expect_energy=True)
                errors = [event for event in self.events if event.identifier == 'move.error']
                self.assertEqual(len(errors), 1)
                fields = {field.identifier: field.value for field in errors[0].output_data}
                self.assertEqual(fields['waypoint_id'], '4')
                self.assertEqual(fields['frame_id'], 'map_000')
                self.assertTrue(fields['message'].startswith('航点 4 导航失败并跳过：' + expected))
                self.assertEqual(fields['reason'], detail or 'nav2 error_code=208')
                self.assertNotIn('nav2', fields['message'])
                self.assertNotIn('error', fields)
                self.assertNotIn('error_message', fields)

    def test_route_validation_reports_raw_failure(self):
        self.validation_failure = 'waypoint 1 is outside map_000'
        self.run_route(None, expect_topic=True, expect_report=True, expect_energy=True)

    def test_report_can_run_without_other_sinks(self):
        self.run_route(['inspection_task_plugins/InspectionReport'],
                       expect_topic=False, expect_report=True, expect_energy=False)

    def test_route_can_run_without_sinks(self):
        self.run_route(['none'], expect_topic=False, expect_report=False, expect_energy=False)


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
