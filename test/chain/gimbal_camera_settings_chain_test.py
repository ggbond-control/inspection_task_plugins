"""Exercise camera task parsing, service dispatch, capture selection and result events."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '226'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

import rclpy
from inspection_interfaces.action import CaptureMedia
from inspection_interfaces.msg import AlgorithmCommand, AlgorithmResult, AlgorithmSessionEvent, PlatformEvent
from inspection_interfaces.srv import StartRoute, UploadMedia, ValidateRouteWaypoints
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters, SetParametersAtomically
from rclpy.action import ActionServer
from rclpy.parameter import parameter_value_to_python


class GimbalCameraSettingsChain(unittest.TestCase):
    def test_route_settings_and_capture(self):
        rclpy.init()
        node = rclpy.create_node('gimbal_camera_settings_chain')
        trace, events = [], {}
        commands = []
        algorithm_starts, algorithm_stops = {}, {}
        brightness_attempts = 0
        algorithm_events = node.create_publisher(
            AlgorithmSessionEvent, '/algorithm_transport/session_events', 10)
        algorithm_results = node.create_publisher(AlgorithmResult, '/algorithm_transport/results', 10)

        def camera_settings(request, response):
            nonlocal brightness_attempts
            values = {p.name: parameter_value_to_python(p.value) for p in request.parameters}
            trace.append(values)
            response.result.successful = values != {'level': 65} or brightness_attempts > 0
            if not response.result.successful:
                response.result.reason = 'mock brightness mismatch'
                brightness_attempts += 1
            return response

        def validate(_request, response):
            response.success = True
            return response

        def policy(request, response):
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response

        def navigate(handle):
            handle.succeed()
            return NavigateToPose.Result()

        def photo(label):
            def capture(handle):
                trace.append(label)
                handle.succeed()
                return CaptureMedia.Result(success=True, media_uris=['file:///tmp/camera.jpg'])
            return capture

        def upload(request, response):
            trace.append(('upload', request.task_id))
            if request.task_id == '110':
                time.sleep(1.2)
            response.success = True
            response.public_url = 'https://example.test/camera.jpg'
            return response

        def algorithm_command(command):
            if command.command == 'start':
                commands.append((command.task_id, json.loads(command.request_params_json)))
                algorithm_starts[command.task_id] = time.monotonic()
                if command.task_id == 109:
                    return
                algorithm_events.publish(AlgorithmSessionEvent(
                    event_type='COMPLETED', task_id=command.task_id, request_id=command.request_id,
                    algorithm_code=command.algorithm_code, reason='single_result_received'))
            elif command.task_id == 109:
                algorithm_stops[command.task_id] = time.monotonic()
                algorithm_results.publish(AlgorithmResult(
                    task_id=command.task_id, request_id=command.request_id,
                    algorithm_code=command.algorithm_code, sequence=1,
                    algorithm_result_json='{"existException": 1, "detail": []}'))

        def on_event(message):
            data = {field.identifier: field.value for field in message.output_data}
            events.setdefault(message.identifier, []).append((message.type, data))

        node.create_service(SetParametersAtomically, '/gimbal/set_camera_settings', camera_settings)
        node.create_service(SetParameters, '/next_goal_policy', policy)
        node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', validate)
        node.create_service(UploadMedia, '/platform/media/upload', upload)
        node.create_subscription(AlgorithmCommand, '/algorithm_transport/commands', algorithm_command, 10)
        node.create_subscription(PlatformEvent, '/platform/action_events', on_event, 100)
        actions = [
            ActionServer(node, NavigateToPose, '/multi_map_navigate_to_pose', navigate),
            ActionServer(node, CaptureMedia, '/capture_media', photo('default')),
            ActionServer(node, CaptureMedia, '/capture_media_with_camera_settings', photo('configured')),
        ]
        start = node.create_client(StartRoute, '/start_route')
        tasks = [
            dict(id=101, type='set_gimbal_fill_light', data={'enabled': True}),
            dict(id=102, type='set_gimbal_brightness', max_retry=1, data={'level': 65}),
            dict(id=103, type='set_gimbal_iris', data={'mode': 'iris_first', 'value': 2.8}),
            dict(id=104, type='capture', data={'mode': 'photo', 'use_camera_settings': True}),
            dict(id=105, type='set_gimbal_fill_light', data={'enabled': False}),
            dict(id=106, type='set_gimbal_iris', data={'mode': 'auto'}),
            dict(id=107, type='capture', data={'mode': 'photo'}),
            dict(id=108, type='call_algorithm', data={
                'algo_name': 'meter_reading', 'conf': 0.8, 'use_camera_settings': True}),
            dict(id=109, type='call_algorithm', timeout=1, max_retry=1, data={
                'algo_name': 'meter_reading', 'conf': 0.8}),
            dict(id=110, type='call_algorithm', timeout=1, max_retry=1, data={
                'algo_name': 'meter_reading', 'conf': 0.8}),
        ]
        route = {'route': {'name': 'camera-settings-test', 'waypoints': [
            {'id': 1, 'frame_id': 'map', 'position': [1.0, 0, 0], 'tasks': tasks}]}}
        try:
            with tempfile.TemporaryDirectory(prefix='gimbal-settings-') as directory:
                path = Path(directory) / 'route.yaml'
                path.write_text(json.dumps(route))
                with (Path(directory) / 'task-hub.log').open('w+') as log:
                    process = subprocess.Popen([
                        sys.argv[1], '--ros-args', '-p', f'runtime_log_directory:={directory}',
                        '-p', 'inspection_report_enabled:=false', '-p', 'energy_usage_recording_enabled:=false',
                    ], stdout=log, stderr=subprocess.STDOUT)
                    try:
                        self.assertTrue(start.wait_for_service(timeout_sec=12))
                        future = start.call_async(StartRoute.Request(route_config_path=str(path)))
                        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
                        self.assertTrue(future.done())
                        self.assertTrue(future.result().success, future.result().message)
                        deadline = time.monotonic() + 15
                        while 'task.complete' not in events and time.monotonic() < deadline:
                            self.assertIsNone(process.poll(), 'TaskHub exited during the route')
                            rclpy.spin_once(node, timeout_sec=.05)
                        self.assertIn('task.complete', events)
                        self.assertEqual(trace, [
                            {'enabled': True}, {'level': 65}, {'level': 65},
                            {'mode': 'iris_first', 'value': 2.8}, 'configured',
                            {'enabled': False}, {'mode': 'auto'}, 'default',
                            'configured', ('upload', '108'),
                            'default', ('upload', '109'), 'default', ('upload', '110'),
                        ])
                        payload = {'conf': 0.8, 'imageUrl': 'https://example.test/camera.jpg'}
                        self.assertEqual(commands, [(108, payload), (109, payload)])
                        self.assertLess(algorithm_stops[109] - algorithm_starts[109], 1.5)
                        self.assertEqual(
                            [(severity, data['task_id'], data['error_code'])
                             for severity, data in events['algorithm.error']],
                            [('error', '109', 'ALGORITHM_TIMEOUT'), ('error', '110', 'ALGORITHM_TIMEOUT')],
                        )
                        for _, data in events['algorithm.error']:
                            self.assertEqual(data['message'], '算法调用超时')
                            self.assertTrue(data['reason'])
                            self.assertNotIn('error_message', data)
                        self.assertNotIn('alert.algorithm.results', events)
                        severity, failure = events['set_gimbal_brightness.error'][0]
                        self.assertEqual(severity, 'error')
                        self.assertEqual(failure['message'], '云台亮度设置失败')
                        self.assertEqual(failure['reason'], 'mock brightness mismatch')
                        self.assertNotIn('error', failure)
                        for event_type, expected in [
                            ('set_gimbal_fill_light', [{'enabled': True}, {'enabled': False}]),
                            ('set_gimbal_brightness', [{'level': 65}]),
                            ('set_gimbal_iris', [{'mode': 'iris_first', 'value': 2.8}, {'mode': 'auto'}]),
                        ]:
                            completed = events[f'{event_type}.complete']
                            self.assertEqual([kind for kind, _ in completed], ['info'] * len(expected))
                            self.assertEqual([json.loads(data['applied']) for _, data in completed], expected)
                    except BaseException:
                        log.seek(0)
                        print(log.read()[-12000:], file=sys.stderr)
                        raise
                    finally:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait()
        finally:
            for action in actions:
                action.destroy()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
