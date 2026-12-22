"""Exercise the real TaskHub against local mocks; never use the robot ROS domain."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '186'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from control_msgs.action import FollowJointTrajectory
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters, GetParameters
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from inspection_interfaces.action import CaptureMedia
from inspection_interfaces.msg import PlatformEvent, SensorMeasurement, SensorSample
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints


class SingleDetectionChain(unittest.TestCase):
    def spin(self, seconds=.2):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def until(self, predicate, timeout=12):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.assertTrue(predicate(), 'Timed out waiting for mock condition')

    def call(self, client, request):
        future = client.call_async(request)
        self.until(future.done, 15)
        return future.result()

    def trigger(self, name):
        client = self.node.create_client(Trigger, '/' + name)
        self.assertTrue(client.wait_for_service(timeout_sec=5))
        try:
            response = self.call(client, Trigger.Request())
            self.assertTrue(response.success, response.message)
        finally:
            self.node.destroy_client(client)

    def status(self):
        return self.call(self.get_status, GetStatus.Request()).route_status.state

    def start(self, directory, expect_sensor_start=True, **kwargs):
        task = dict(id=101, type='atmospheric_alarm', multi_waypoint='false',
                    trigger_timeout_seconds=1, timeout=8, failure_handling='skip')
        task.update(kwargs)
        route = {'route': {'name': 'single_detection_mock', 'waypoints': [
            {'id': 1, 'frame_id': 'map_000', 'position': [0, 0, 0], 'tasks': [task,
                {'id': 102, 'type': 'gimbal', 'timeout': 5,
                 'data': {'command_type': 'angle', 'pan_joint': 0., 'tilt_joint': 0.}}]},
            {'id': 2, 'frame_id': 'map_000', 'position': [1, 0, 0], 'tasks': [
                {'id': 201, 'type': 'wait', 'duration': 2}]}]}}
        path = directory / 'route.yaml'
        path.write_text(json.dumps(route))
        self.base_nav, self.base_gimbal = len(self.nav), len(self.gimbal)
        self.base_starts = self.starts
        response = self.call(self.start_route, StartRoute.Request(route_config_path=str(path)))
        self.assertTrue(response.success, response.message)
        if expect_sensor_start:
            self.until(lambda: self.starts > self.base_starts)

    def completed(self):
        end = time.monotonic() + 15
        state = self.status()
        while state != 3 and time.monotonic() < end:
            self.assertNotIn(state, (4, 5))
            self.spin(.1)
            state = self.status()
        self.assertEqual(state, 3)

    def test_single_point_and_interval_lifecycle(self):
        rclpy.init()
        self.node = rclpy.create_node('single_detection_chain_mock')
        self.node.create_service(SetParameters, '/next_goal_policy',
            lambda request, response: _accept_navigation_policy(request, response))
        self.nav, self.gimbal, self.plays, self.snapshots = [], [], [], []
        self.starts, self.stops = 0, 0
        threshold_requests = []
        active_acoustic_threshold = None
        self.sensor_mode = 'alarm'
        self.smoke_duration = 2
        self.smoke_running = False
        self.reject_start = self.reject_stop = False
        self.delay_snapshot = False
        self.pending_snapshot = None
        self.delay_stop = False
        self.pending_stop = None
        self.x = 0.
        self.trace = []
        events = []

        def navigate(handle):
            self.nav.append(handle.request)
            self.trace.append('nav')
            handle.succeed()
            return NavigateToPose.Result()

        def gimbal(handle):
            self.gimbal.append(handle.request)
            self.trace.append('gimbal')
            handle.succeed()
            return FollowJointTrajectory.Result(error_code=0)

        async def capture(handle):
            self.snapshots.append(handle.request)
            if self.delay_snapshot:
                self.pending_snapshot = Future()
                await self.pending_snapshot
            handle.succeed()
            return CaptureMedia.Result(success=True, media_uris=['/tmp/mock_alarm.jpg'])

        def parameters(request, response):
            values = {p.name: p.value for p in request.parameters}
            if 'play' in values and values['play'].bool_value:
                self.plays.append(values['alarm_category'].string_value)
            response.results = [SetParametersResult(successful=True)] * len(request.parameters)
            return response

        def task_thresholds(source):
            def apply(request, response):
                nonlocal active_acoustic_threshold
                fields = {
                    p.name: (p.value.double_value if p.value.type == ParameterType.PARAMETER_DOUBLE
                             else p.value.bool_value if p.value.type == ParameterType.PARAMETER_BOOL
                             else list(p.value.double_array_value))
                    for p in request.parameters
                }
                threshold_requests.append((source, fields))
                if source == 'acoustic':
                    active_acoustic_threshold = fields['spl_alarm_threshold_db']
                return parameters(request, response)
            return apply

        def acoustic_stop(request, response):
            nonlocal active_acoustic_threshold
            active_acoustic_threshold = None
            return ok(request, response)

        def start(request, response):
            self.starts += 1
            self.trace.append('start')
            response.success = not self.reject_start
            return response

        async def stop(request, response):
            self.stops += 1
            self.trace.append('stop')
            if self.delay_stop:
                self.pending_stop = Future()
                await self.pending_stop
            response.success = not self.reject_stop
            return response

        def ok(request, response):
            response.success = True
            return response

        def publish():
            odom = Odometry()
            odom.header.frame_id = 'map_000'
            odom.pose.pose.orientation.w = 1.
            odom.pose.pose.position.x = self.x
            self.odom.publish(odom)
            self.gas_sensor.publish(DiagnosticStatus(values=[
                KeyValue(key='concentration', value='2.5'),
            ]))
            if active_acoustic_threshold is not None:
                self.acoustic_sensor.publish(DiagnosticStatus(values=[
                    KeyValue(key='source_spl_max_db', value='42'),
                    KeyValue(key='spl_alarm_threshold_db', value=str(active_acoustic_threshold)),
                ]))
            if self.sensor_mode == 'silent':
                return
            self.atmospheric_samples.publish(SensorSample(
                stamp=self.node.get_clock().now().to_msg(), sensor_id='atmospheric',
                measurements=[SensorMeasurement(metric='temperature', unit='C',
                                                value=22.0, valid=self.sensor_mode != 'communication_error')]))
            alarm = self.sensor_mode == 'alarm'
            valid = self.sensor_mode != 'communication_error'
            status = DiagnosticStatus(name='atmospheric_mock', level=bytes([2 if alarm or not valid else 0]),
                                      message='mock measurement' if valid else 'CRC failure')
            if valid:
                status.values = [KeyValue(key='smoke_alarm', value='true' if alarm else 'false'),
                                 KeyValue(key='smoke_ppm', value='10001' if alarm else '0'),
                                 KeyValue(key='smoke_max', value='10000')]
            self.sensor.publish(status)
            smoke = DiagnosticStatus(name='smoke_mock', level=status.level,
                                     message=status.message)
            smoke.values = [KeyValue(key='alarm_active', value='true' if alarm else 'false'),
                            KeyValue(key='alarm_type', value='smoke_alarm')]
            self.smoke_sensor.publish(smoke)

        def smoke_parameters(request, response):
            self.assertEqual(request.names, ['detection_duration_seconds'])
            response.values = [ParameterValue(type=2, integer_value=self.smoke_duration)]
            return response

        def smoke_start(request, response):
            response = start(request, response)
            self.smoke_running = response.success
            return response

        async def smoke_stop(request, response):
            # Route initialization also stops idle monitors. Only an active
            # observation participates in the delayed-stop test handshake.
            if not self.smoke_running:
                return ok(request, response)
            response = await stop(request, response)
            if response.success:
                self.smoke_running = False
            return response

        servers = [ActionServer(self.node, NavigateToPose, '/multi_map_navigate_to_pose', navigate),
                   ActionServer(self.node, FollowJointTrajectory, '/follow_joint_trajectory', gimbal),
                   ActionServer(self.node, CaptureMedia, '/capture_media', capture,
                                callback_group=ReentrantCallbackGroup())]
        self.node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', ok)
        self.node.create_service(SetParameters, '/alarm_aggregator_node/set_parameters', parameters)
        self.node.create_service(SetParameters, '/light_manager/set_parameters', parameters)
        self.node.create_service(Trigger, '/monitor/atmospheric/start', start)
        self.node.create_service(Trigger, '/monitor/atmospheric/stop', stop,
                                 callback_group=ReentrantCallbackGroup())
        self.node.create_service(Trigger, '/monitor/acoustic/start', start)
        self.node.create_service(Trigger, '/monitor/acoustic/stop', acoustic_stop)
        self.node.create_service(Trigger, '/monitor/gas/start', start)
        for source in ('gas', 'atmospheric', 'acoustic'):
            self.node.create_service(SetParameters, f'/monitor/{source}/set_task_thresholds',
                                     task_thresholds(source))
        self.node.create_service(Trigger, '/monitor/smoke/start', smoke_start)
        self.node.create_service(Trigger, '/monitor/smoke/stop', smoke_stop,
                                 callback_group=ReentrantCallbackGroup())
        self.node.create_service(GetParameters, '/hik_smoke_alarm_node/get_parameters', smoke_parameters)
        for source in ('gas', 'thermal_camera', 'ultrahigh'):
            self.node.create_service(Trigger, f'/monitor/{source}/stop', ok)
        self.odom = self.node.create_publisher(Odometry, '/odometry_multi_maps', 10)
        self.sensor = self.node.create_publisher(DiagnosticStatus, '/monitor/atmospheric/status', 10)
        self.atmospheric_samples = self.node.create_publisher(
            SensorSample, '/monitor/atmospheric/samples', qos_profile_sensor_data)
        self.gas_sensor = self.node.create_publisher(DiagnosticStatus, '/monitor/gas/status', 10)
        self.smoke_sensor = self.node.create_publisher(DiagnosticStatus, '/monitor/smoke/status', 10)
        self.acoustic_sensor = self.node.create_publisher(DiagnosticStatus, '/monitor/acoustic/status', 10)
        self.audio_done = self.node.create_publisher(Empty, '/alarm_aggregator/playback_completed', 10)
        self.node.create_timer(.05, publish)
        self.node.create_subscription(PlatformEvent, '/platform/action_events', events.append, 100)

        with tempfile.TemporaryDirectory(prefix='single_detection_chain_') as temp:
            directory = Path(temp)
            with (directory / 'node.log').open('w') as log:
                process = subprocess.Popen([sys.argv[1], '--ros-args',
                    '-p', f'runtime_log_directory:={temp}',
                    '-p', 'inspection_report_enabled:=false',
                    '-p', 'energy_usage_recording_enabled:=false'], stdout=log, stderr=subprocess.STDOUT)
                try:
                    self.start_route = self.node.create_client(StartRoute, '/start_route')
                    self.get_status = self.node.create_client(GetStatus, '/get_status')
                    self.assertTrue(self.start_route.wait_for_service(timeout_sec=20))
                    self.spin(1)
                    # Abnormal sample: both audio and snapshot must finish before task 102.
                    self.delay_snapshot = True
                    self.delay_stop = True
                    self.start(directory, trigger_timeout_seconds=30)
                    self.until(lambda: len(self.plays) == 1 and self.pending_snapshot is not None)
                    self.spin(1.3)  # Alarm ends observation, but existing output waits remain.
                    self.assertEqual(len(self.gimbal), self.base_gimbal)
                    self.assertEqual(len(self.nav), self.base_nav + 1)
                    self.audio_done.publish(Empty())
                    self.spin(.3)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)  # Snapshot still running.
                    self.pending_snapshot.set_result(True)
                    self.until(lambda: self.pending_stop is not None)
                    self.spin(.3)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)  # Stop acknowledgment still pending.
                    self.delay_stop = False
                    self.pending_stop.set_result(True)
                    self.until(lambda: len(self.nav) == self.base_nav + 2)
                    self.assertEqual(self.trace[-3:], ['stop', 'gimbal', 'nav'])
                    self.x = 10.  # Previously this rearmed the old task's alarm.
                    self.spin(.6)
                    self.assertEqual(len(self.plays), 1)
                    self.assertEqual(len(self.snapshots), 1)
                    self.completed()
                    complete = [e for e in events if e.identifier == 'atmospheric_alarm.complete'][-1]
                    self.assertEqual({f.identifier: f.value for f in complete.output_data}['triggered'], 'true')
                    report = [e for e in events if e.identifier == 'alert.atmospheric'][-1]
                    self.assertEqual(report.type, 'alert')
                    fields = {field.identifier: field.value for field in report.output_data}
                    self.assertEqual(json.loads(fields['algorithm_result']),
                                     {'detail': [], 'imageUrl': '', 'existException': 1})
                    self.assertEqual(json.loads(fields['primary_violation'])['metric'], 'smoke_ppm')
                    self.assertEqual(self.snapshots[-1].camera_type, 'alarm_snapshot:visible')
                    self.delay_snapshot = False

                    # Normal data finishes successfully without manufacturing an alarm.
                    self.sensor_mode = 'normal'
                    self.start(directory)
                    self.completed()
                    self.assertEqual(len(self.plays), 1)
                    complete = [e for e in events if e.identifier == 'atmospheric_alarm.complete'][-1]
                    self.assertEqual({f.identifier: f.value for f in complete.output_data}['triggered'], 'false')
                    report = [e for e in events if e.identifier == 'alert.atmospheric'][-1]
                    self.assertEqual(report.type, 'info')
                    fields = {field.identifier: field.value for field in report.output_data}
                    self.assertEqual(json.loads(fields['algorithm_result']),
                                     {'detail': [], 'imageUrl': '', 'existException': 0})
                    self.assertEqual(json.loads(fields['media_urls']), ['/tmp/mock_alarm.jpg'])

                    self.start(directory, data={'temperature_min_c': 5.0, 'temperature_max_c': 35.0,
                                                'smoke_min_ppm': 0.0, 'smoke_max_ppm': 10000.0})
                    self.completed()
                    self.assertEqual(threshold_requests[-1],
                                     ('atmospheric', {'temperature': [5.0, 35.0], 'smoke': [0.0, 10000.0]}))

                    self.start(directory, type='gas_alarm', data={
                        'sensor_1_unit': 'ppm', 'sensor_1_low_alarm': 10.0, 'sensor_1_high_alarm': 20.0,
                    })
                    self.completed()
                    self.assertEqual(threshold_requests[-1], ('gas', {'1:ppm:concentration': [10.0, 20.0]}))
                    self.assertTrue(any(e.identifier == 'gas_alarm.complete' for e in events))

                    self.start(directory, type='sensor_detect', trigger_timeout_seconds=2, data={
                        'sensor_id': 'atmospheric',
                        'thresholds': [{'metric': 'temperature', 'unit': 'C', 'max': 25.0}],
                    })
                    self.completed()
                    self.assertTrue(any(e.identifier == 'sensor_detect.complete' for e in events))

                    self.start(directory, type='acoustic_alarm', data={
                        'freq_lower': 1000.0, 'freq_upper': 8000.0, 'spl_alarm_threshold_db': 80.0,
                    })
                    self.completed()
                    self.assertEqual(threshold_requests[-1], ('acoustic', {
                        'freq_lower': 1000.0, 'freq_upper': 8000.0, 'spl_alarm_threshold_db': 80.0,
                        'spl_alarm_enable': True,
                    }))
                    self.assertIsNone(active_acoustic_threshold)
                    self.assertTrue(any(e.identifier == 'acoustic_alarm.complete' for e in events))

                    # No valid readings, output timeout and stop failure use default skip.
                    for mode in ('silent', 'communication_error'):
                        self.sensor_mode = mode
                        before = self.stops
                        self.start(directory)
                        self.completed()
                        self.assertGreater(self.stops, before)
                        self.assertEqual(len(self.gimbal), self.base_gimbal + 1)
                    self.sensor_mode = 'normal'
                    self.reject_start = True
                    self.start(directory)
                    self.completed()
                    self.reject_start = False
                    self.reject_stop = True
                    self.start(directory)
                    self.completed()
                    self.reject_stop = False

                    self.sensor_mode = 'alarm'
                    plays = len(self.plays)
                    self.start(directory, timeout=2)
                    self.until(lambda: len(self.plays) > plays)
                    self.completed()  # Output waits end normally at the task deadline, after cleanup.

                    # Cancellation discards an old capture, including after a new same-id route starts.
                    self.delay_snapshot = True
                    captures = len(self.snapshots)
                    self.start(directory)
                    self.until(lambda: len(self.snapshots) > captures and self.pending_snapshot is not None)
                    old_snapshot = self.pending_snapshot
                    self.trigger('cancel_route')
                    alert_count = sum(e.identifier == 'alert.atmospheric' and e.type == 'alert' for e in events)
                    self.sensor_mode = 'normal'
                    self.delay_snapshot = False
                    self.start(directory)
                    old_snapshot.set_result(True)
                    self.completed()
                    self.assertEqual(sum(e.identifier == 'alert.atmospheric' and e.type == 'alert'
                                         for e in events), alert_count)

                    # Pause restarts the single observation instead of advancing on a stale completion.
                    self.start(directory, trigger_timeout_seconds=2)
                    before = self.starts
                    self.trigger('pause_route')
                    self.spin(.2)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)
                    self.trigger('resume_route')
                    self.until(lambda: self.starts > before)
                    self.completed()

                    # Explicit interval configuration retains its nonblocking lifecycle.
                    self.sensor_mode = 'normal'
                    self.start(directory, multi_waypoint=True, end_waypoint_id=2,
                               trigger_timeout_seconds=30)
                    self.until(lambda: len(self.nav) == self.base_nav + 2, 3)
                    self.completed()
                    alarm_errors = [{f.identifier: f.value for f in e.output_data}
                                    for e in events if e.identifier == 'atmospheric_alarm.error']
                    errors = [fields['reason'] for fields in alarm_errors]
                    for fields in alarm_errors:
                        self.assertEqual(fields['message'], '单点检测失败')
                        self.assertNotIn('error', fields)
                    self.assertIn('No valid sensor sample received', errors)
                    self.assertNotIn('Single-point detection timed out', errors)
                    self.assertIn('Detection monitor/output stop not confirmed', errors)

                    # Task timeout caps the camera's observation duration; task-level
                    # trigger_timeout_seconds remains irrelevant for smoke.
                    self.sensor_mode = 'normal'
                    self.smoke_duration = 2
                    errors_before = sum(e.identifier == 'smoke_alarm.error' for e in events)
                    self.start(directory, type='smoke_alarm', trigger_timeout_seconds=99, timeout=1,
                               max_retry=2, failure_handling='return_to_safety')
                    started_at = time.monotonic()
                    self.until(lambda: len(self.gimbal) == self.base_gimbal + 1, 1.8)
                    self.assertLess(time.monotonic() - started_at, 1.8)
                    self.assertEqual(sum(e.identifier == 'smoke_alarm.error' for e in events), errors_before)
                    self.until(lambda: len(self.nav) == self.base_nav + 2)
                    self.assertEqual(self.trace[-3:], ['stop', 'gimbal', 'nav'])
                    self.completed()

                    # One smoke alarm produces one bounded audio request and waits
                    # for playback, then confirms stop before continuing.
                    self.sensor_mode = 'alarm'
                    self.smoke_duration = 60
                    plays = len(self.plays)
                    self.start(directory, type='smoke_alarm')
                    self.until(lambda: len(self.plays) > plays)
                    self.spin(1.2)
                    self.assertEqual(len(self.plays), plays + 1)
                    self.assertEqual(self.plays[-1], 'smoke')
                    self.assertEqual(len(self.gimbal), self.base_gimbal)
                    self.audio_done.publish(Empty())
                    self.until(lambda: len(self.gimbal) == self.base_gimbal + 1, 2)
                    self.completed()
                    complete = [e for e in events if e.identifier == 'smoke_alarm.complete'][-1]
                    self.assertEqual({f.identifier: f.value for f in complete.output_data}['triggered'], 'true')

                    # Real default values: 30-second task timeout truncates a
                    # 60-second normal observation and stops before advancing.
                    self.sensor_mode = 'normal'
                    self.smoke_duration = 60
                    errors_before = sum(e.identifier == 'smoke_alarm.error' for e in events)
                    self.start(directory, type='smoke_alarm', timeout=30)
                    started_at = time.monotonic()
                    self.spin(28)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)
                    self.until(lambda: len(self.gimbal) == self.base_gimbal + 1, 5)
                    self.assertLess(time.monotonic() - started_at, 33)
                    self.assertEqual(sum(e.identifier == 'smoke_alarm.error' for e in events), errors_before)
                    self.until(lambda: len(self.nav) == self.base_nav + 2)
                    self.assertEqual(self.trace[-3:], ['stop', 'gimbal', 'nav'])
                    self.completed()

                    self.sensor_mode = 'normal'
                    self.smoke_duration = 5
                    self.start(directory, type='smoke_alarm')
                    stops = self.stops
                    self.trigger('cancel_route')
                    self.until(lambda: self.stops > stops, 2)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)

                    # Pause closes immediately; resume observes a fresh full window.
                    self.smoke_duration = 2
                    self.start(directory, type='smoke_alarm')
                    starts, stops = self.starts, self.stops
                    self.trigger('pause_route')
                    self.until(lambda: self.stops > stops, 2)
                    self.trigger('resume_route')
                    self.until(lambda: self.starts > starts)
                    self.spin(1.1)
                    self.assertEqual(len(self.gimbal), self.base_gimbal)
                    self.completed()

                    self.sensor_mode = 'communication_error'
                    self.smoke_duration = 1
                    self.start(directory, type='smoke_alarm')
                    self.completed()
                    self.assertTrue(any(e.identifier == 'smoke_alarm.error' for e in events))

                    # Invalid camera config must fail without enabling detection.
                    self.smoke_duration = 0
                    starts = self.starts
                    self.start(directory, expect_sensor_start=False, type='smoke_alarm')
                    self.completed()
                    self.assertEqual(self.starts, starts)
                    print('single-point integration: alarm/audio/snapshot, stale callbacks, normal/no-data, '
                          'start/stop failure, timeout/skip, pause/resume, interval regression, '
                          'camera-configured smoke duration/cancel/invalid-config passed', flush=True)
                except BaseException:
                    print((directory / 'node.log').read_text(), file=sys.stderr)
                    raise
                finally:
                    if self.pending_snapshot and not self.pending_snapshot.done():
                        self.pending_snapshot.set_result(True)
                    if self.pending_stop and not self.pending_stop.done():
                        self.pending_stop.set_result(True)
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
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
