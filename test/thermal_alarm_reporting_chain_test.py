"""Verify real TaskHub temperature reports with local mocks and no hardware."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '187'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from rclpy.action import ActionServer
from rclpy.qos import qos_profile_sensor_data
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger
from inspection_interfaces.action import CaptureMedia
from inspection_interfaces.msg import PlatformEvent
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints


class ThermalReportingChain(unittest.TestCase):
    def spin(self, seconds=.2):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def until(self, predicate, timeout=10):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.assertTrue(predicate(), 'Timed out waiting for temperature test condition')

    def call(self, client, request):
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def alarm(self, **overrides):
        values = dict(alarm_active='true', alarm_type='thermal_alarm', temperature_c='80',
                      alarm_level='1', alarm_rule_code='0', rule_temperature_c='60',
                      alarm_rule_temperature_c='70')
        values.update(overrides)
        return DiagnosticStatus(name='thermal_mock', level=DiagnosticStatus.ERROR,
                                message='热成像测温报警', values=[
                                    KeyValue(key=k, value=v) for k, v in values.items()])

    def test_reported_temperature_threshold_and_direction(self):
        rclpy.init()
        self.node = rclpy.create_node('thermal_reporting_chain_mock')
        self.node.create_service(SetParameters, '/next_goal_policy',
            lambda request, response: _accept_navigation_policy(request, response))
        events, snapshots, plays, configurations = [], [], [], []
        properties = []
        self.config = {}
        self.stale_samples = 0
        self.reject_config = self.suppress_fresh = False
        self.running, self.sample, self.starts = False, None, 0

        def ok(request, response):
            response.success = True
            return response

        def start(request, response):
            self.running = True
            self.starts += 1
            return ok(request, response)

        def stop(request, response):
            self.running = False
            return ok(request, response)

        def parameters(request, response):
            values = {p.name: p.value for p in request.parameters}
            if 'thermal_alarm_mode' in values or 'restore_defaults' in values:
                configurations.append(values)
                if 'restore_defaults' in values:
                    self.config = {}
                else:
                    self.config = values
                    self.stale_samples = 8
            if 'play' in values and values['play'].bool_value:
                plays.append(values['alarm_category'].string_value)
                self.audio_done.publish(Empty())
            accepted = not (self.reject_config and 'thermal_alarm_mode' in values)
            response.results = [SetParametersResult(successful=accepted, reason='' if accepted else 'mock rejected')] * len(request.parameters)
            return response

        def navigate(handle):
            handle.succeed()
            return NavigateToPose.Result()

        def follow(handle):
            handle.succeed()
            return FollowJointTrajectory.Result(error_code=0)

        def capture(handle):
            snapshots.append(handle.request)
            handle.succeed()
            return CaptureMedia.Result(success=True, media_uris=['/tmp/thermal_reporting_mock.jpg'])

        servers = [ActionServer(self.node, NavigateToPose, '/multi_map_navigate_to_pose', navigate),
                   ActionServer(self.node, FollowJointTrajectory, '/follow_joint_trajectory', follow),
                   ActionServer(self.node, CaptureMedia, '/capture_media', capture)]
        self.node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', ok)
        for name in ('/alarm_aggregator_node/set_parameters', '/light_manager/set_parameters',
                     '/monitor/thermal_camera/set_parameters'):
            self.node.create_service(SetParameters, name, parameters)
        self.node.create_service(Trigger, '/monitor/thermal_camera/start', start)
        self.node.create_service(Trigger, '/monitor/thermal_camera/stop', stop)
        for source in ('gas', 'smoke', 'atmospheric', 'ultrahigh', 'acoustic'):
            self.node.create_service(Trigger, f'/monitor/{source}/stop', ok)
        self.audio_done = self.node.create_publisher(Empty, '/alarm_aggregator/playback_completed', 10)
        thermal = self.node.create_publisher(DiagnosticStatus, '/monitor/thermal_camera/status', 10)
        odometry = self.node.create_publisher(Odometry, '/odometry_multi_maps', 10)
        self.node.create_subscription(PlatformEvent, '/platform/action_events', events.append, 100)
        self.node.create_subscription(String, '/task_hub/properties',
            lambda msg: properties.append(json.loads(msg.data)), qos_profile_sensor_data)

        def publish():
            odom = Odometry()
            odom.header.frame_id = 'map_000'
            odom.pose.pose.orientation.w = 1.
            odometry.publish(odom)
            if self.running:
                if 'selected_region_id' in self.config:
                    sample = self.sample or DiagnosticStatus(level=DiagnosticStatus.OK, values=[
                        KeyValue(key='alarm_active', value='false'),
                        KeyValue(key='selected_region_max_temperature_c', value='25')])
                    sample = DiagnosticStatus(level=sample.level, name=sample.name,
                        message=sample.message, values=list(sample.values))
                    additions = dict(thermal_alarm_mode='selected_region_threshold',
                        selected_region_valid='true',
                        selected_region_id=str(self.config['selected_region_id'].integer_value),
                        selected_region_threshold_c=str(self.config['selected_region_threshold_c'].double_value),
                        region_temperature_rows='2', region_temperature_cols='3',
                        region_max_temperature_c='nan,25,30,35,40,45',
                        thermal_config_token=self.config['thermal_config_token'].string_value)
                    if self.stale_samples or self.suppress_fresh:
                        additions['thermal_config_token'] = 'previous_task'
                        # An old *alarm*, not just an old normal frame, must be filtered.
                        sample = self.alarm(alarm_type='thermal_selected_region_alarm',
                            selected_region_max_temperature_c='90')
                        self.stale_samples = max(0, self.stale_samples - 1)
                    sample.values.extend(KeyValue(key=k, value=v) for k, v in additions.items())
                    thermal.publish(sample)
                elif self.sample is not None:
                    thermal.publish(self.sample)

        self.node.create_timer(.05, publish)
        with tempfile.TemporaryDirectory(prefix='thermal_reporting_chain_') as temp:
            directory = Path(temp)
            with (directory / 'node.log').open('w') as log:
                process = subprocess.Popen([sys.argv[1], '--ros-args',
                    '-p', f'runtime_log_directory:={temp}',
                    '-p', 'inspection_report_enabled:=false',
                    '-p', 'energy_usage_recording_enabled:=false'], stdout=log, stderr=subprocess.STDOUT)
                try:
                    start_route = self.node.create_client(StartRoute, '/start_route')
                    get_status = self.node.create_client(GetStatus, '/get_status')
                    self.assertTrue(start_route.wait_for_service(timeout_sec=20))
                    self.spin(.5)
                    legacy = self.alarm()
                    legacy.values.insert(0, KeyValue(key='temperature_c', value='25'))
                    empty_realtime = self.alarm()
                    empty_realtime.values.insert(0, KeyValue(key='temperature_c', value=''))
                    cases = [
                        ('legacy_duplicates', legacy, 80, 70, 'high', '温度过高'),
                        ('empty_realtime', empty_realtime, 80, 70, 'high', '温度过高'),
                        ('explicit_alarm', self.alarm(temperature_c='25', alarm_temperature_c='80'),
                         80, 70, 'high', '温度过高'),
                        ('zero_threshold', self.alarm(temperature_c='-5', alarm_rule_temperature_c='0',
                                                     alarm_rule_code='1'), -5, 0, 'low', '温度过低'),
                        ('rule_direction', self.alarm(temperature_c='25'), 25, 70, 'high', '温度过高'),
                        ('regional', self.alarm(alarm_type='thermal_regional_alarm',
                                               regional_delta_c='15', regional_threshold_c='8'),
                         15, 8, 'high', '温差过大'),
                        ('difference', self.alarm(alarm_type='thermal_diff_alarm',
                                                 temperature_diff_c='12', rule_temperature_diff_c='8'),
                         12, 8, 'high', '温差过大'),
                        ('selected_region', self.alarm(alarm_type='thermal_selected_region_alarm',
                             temperature_c='100', selected_region_max_temperature_c='65'),
                         65, 60, 'high', '区域 2 温度过高'),
                        ('selected_region_switch', self.alarm(alarm_type='thermal_selected_region_alarm',
                             temperature_c='100', selected_region_max_temperature_c='72'),
                         72, 60.125, 'high', '区域 5 温度过高'),
                        ('manual_test', self.alarm(alarm_type='thermal_camera_test_alarm'),
                         None, None, None, '热成像测温报警'),
                    ]
                    for index, (label, sample, value, threshold, direction, message) in enumerate(cases):
                        with self.subTest(label=label):
                            self.sample = None
                            baseline, base_starts = len(events), self.starts
                            route = {'route': {'name': f'thermal_{index}', 'waypoints': [
                                {'id': 1, 'frame_id': 'map_000', 'position': [0, 0, 0], 'tasks': [
                                    {'id': 101, 'type': 'thermal_alarm', 'multi_waypoint': 'false',
                                     'trigger_timeout_seconds': 15, 'timeout': 25,
                                     'failure_handling': 'skip'}]}]}}
                            selected = label.startswith('selected_region')
                            region_id = 5 if label.endswith('switch') else 2
                            if selected:
                                route['route']['waypoints'][0]['tasks'][0]['data'] = dict(
                                    thermal_alarm_mode='selected_region_threshold',
                                    selected_region_id=region_id, selected_region_threshold_c=float(threshold))
                            path = directory / 'route.yaml'
                            path.write_text(json.dumps(route))
                            response = self.call(start_route, StartRoute.Request(route_config_path=str(path)))
                            self.assertTrue(response.success, response.message)
                            self.until(lambda: self.starts > base_starts)
                            if index == 0:
                                # Bad samples must neither report 0 C nor consume the single detection.
                                for invalid in (self.alarm(temperature_c=''), self.alarm(temperature_c='nan'),
                                                self.alarm(alarm_rule_temperature_c='bad'),
                                                self.alarm(alarm_rule_code='2')):
                                    self.sample = invalid
                                    self.spin(.25)
                                self.assertFalse([e for e in events[baseline:] if e.identifier == 'alert.temperature'])
                                self.assertEqual(len(snapshots), 0)
                                self.assertEqual(len(plays), 0)
                            if selected:
                                self.until(lambda: bool(configurations) and
                                    'selected_region_id' in configurations[-1] and
                                    configurations[-1]['selected_region_id'].integer_value == region_id)
                                self.until(lambda: self.stale_samples == 0)
                                self.spin(.2)
                                self.assertFalse([e for e in events[baseline:] if e.identifier == 'alert.temperature'])
                                self.assertEqual(configurations[-1]['selected_region_id'].integer_value, region_id)
                                self.until(lambda: bool(properties) and
                                    properties[-1].get('gimbal', {}).get('ir', {}).get('thermal_camera', {}).get('selected_region_id') == region_id)
                                matrix = properties[-1]['gimbal']['ir']['thermal_camera']['region_max_temperature_c']
                                self.assertEqual(matrix, [[None, 25, 30], [35, 40, 45]])
                            else:
                                self.until(lambda: bool(configurations) and 'restore_defaults' in configurations[-1])
                            self.sample = sample
                            if value is not None:
                                sample.values.extend([
                                    KeyValue(key='artifact_path_0', value='/tmp/visible.jpg'),
                                    KeyValue(key='artifact_path_1', value='/tmp/thermal.jpg')])
                            self.until(lambda: any(e.identifier == 'alert.temperature' for e in events[baseline:]))
                            report = [e for e in events[baseline:] if e.identifier == 'alert.temperature'][-1]
                            fields = {f.identifier: f.value for f in report.output_data}
                            self.assertEqual(report.type, 'alert')
                            self.assertEqual(json.loads(fields['algorithm_result']),
                                             {'detail': [], 'imageUrl': '', 'existException': 1})
                            self.assertEqual(json.loads(fields['media_urls']),
                                             [] if value is None else ['/tmp/thermal.jpg'])
                            if value is None:
                                self.assertNotIn('temperature', fields)
                                self.assertNotIn('alert_threshold', fields)
                                self.assertNotIn('alarm_direction', fields)
                            else:
                                self.assertEqual(float(fields['temperature']), value)
                                self.assertEqual(float(fields['alert_threshold']), threshold)
                                self.assertEqual(fields['alarm_direction'], direction)
                                expected_metric = 'temperature_diff' if label in ('regional', 'difference') else 'temperature'
                                self.assertEqual(fields['temperature_metric'], expected_metric)
                            if selected:
                                self.assertEqual(int(fields['region_id']), region_id)
                            self.assertEqual(fields['message'], message)
                            self.until(lambda: self.call(get_status, GetStatus.Request()).route_status.state == 3)
                            self.sample = None
                    for failure in ('reject_configuration', 'no_matching_sample'):
                        with self.subTest(failure=failure):
                            self.reject_config = failure == 'reject_configuration'
                            self.suppress_fresh = failure == 'no_matching_sample'
                            self.sample = self.alarm(alarm_type='thermal_selected_region_alarm',
                                selected_region_max_temperature_c='90')
                            baseline, photo_count = len(events), len(snapshots)
                            route['route']['waypoints'][0]['tasks'][0]['data'] = dict(
                                thermal_alarm_mode='selected_region_threshold',
                                selected_region_id=3, selected_region_threshold_c=60.0)
                            path.write_text(json.dumps(route))
                            response = self.call(start_route, StartRoute.Request(route_config_path=str(path)))
                            self.assertTrue(response.success, response.message)
                            self.until(lambda: any(e.identifier == 'thermal_alarm.error' for e in events[baseline:]))
                            self.until(lambda: self.call(get_status, GetStatus.Request()).route_status.state == 3)
                            self.assertFalse(self.running)
                            self.assertFalse([e for e in events[baseline:] if e.identifier == 'alert.temperature'])
                            self.assertEqual(len(snapshots), photo_count)
                    self.reject_config = self.suppress_fresh = False
                    task = route['route']['waypoints'][0]['tasks'][0]
                    task.pop('data', None)
                    task.update(type='infrared_alarm', trigger_timeout_seconds=1)
                    path.write_text(json.dumps(route))
                    baseline = len(events)
                    self.sample = DiagnosticStatus(level=DiagnosticStatus.OK, values=[
                        KeyValue(key='alarm_active', value='false'),
                        KeyValue(key='temperature_c', value='31.5')])
                    response = self.call(start_route, StartRoute.Request(route_config_path=str(path)))
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: any(e.identifier == 'alert.temperature' for e in events[baseline:]))
                    report = [e for e in events[baseline:] if e.identifier == 'alert.temperature'][-1]
                    fields = {f.identifier: f.value for f in report.output_data}
                    self.assertEqual(report.type, 'info')
                    self.assertEqual(json.loads(fields['algorithm_result']),
                                     {'detail': [], 'imageUrl': '', 'existException': 0})
                    self.assertEqual(snapshots[-1].camera_type, 'alarm_snapshot:thermal')
                    self.assertEqual(json.loads(fields['media_urls']), ['/tmp/thermal_reporting_mock.jpg'])
                    self.until(lambda: self.call(get_status, GetStatus.Request()).route_status.state == 3)
                except Exception:
                    log.flush()
                    print((directory / 'node.log').read_text()[-12000:])
                    raise
                finally:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    for server in servers:
                        server.destroy()
                    self.node.destroy_node()
                    rclpy.shutdown()




def _accept_navigation_policy(request, response):
    response.results = [SetParametersResult(successful=True) for _ in request.parameters]
    return response

if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
