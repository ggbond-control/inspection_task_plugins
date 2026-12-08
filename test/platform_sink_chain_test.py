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
from nav2_msgs.action import NavigateToPose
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

        def navigate(handle):
            handle.succeed()
            return NavigateToPose.Result()

        def accept_route(_request, response):
            response.success = True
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
            route_path.write_text(json.dumps({'route': {'name': 'sink_route', 'waypoints': [
                {'id': 1, 'frame_id': 'map_000', 'position': [1, 0, 0], 'tasks': []},
            ]}}))
            parameters = {'runtime_log_directory': temporary, 'energy_usage_segment_recording_enabled': True}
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

    def test_report_can_run_without_other_sinks(self):
        self.run_route(['inspection_task_plugins/InspectionReport'],
                       expect_topic=False, expect_report=True, expect_energy=False)

    def test_route_can_run_without_sinks(self):
        self.run_route(['none'], expect_topic=False, expect_report=False, expect_energy=False)


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
