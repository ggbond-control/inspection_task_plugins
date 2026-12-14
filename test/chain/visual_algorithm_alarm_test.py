"""Run the common result callback with mock audio only, on an isolated ROS domain."""
import http.server
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '178'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from inspection_interfaces.msg import AlgorithmCommand, AlgorithmResult, AlgorithmSessionEvent, PlatformEvent
from inspection_interfaces.srv import AckAlgorithmResult, StartRoute, ValidateRouteWaypoints
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer


class VisualAlarmTest(unittest.TestCase):
    def test_common_results(self):
        rclpy.init()
        node = rclpy.create_node('visual_algorithm_alarm_test')
        plays, acks, lights = [], [], []
        platform_events = []
        commands = []
        command_sub = node.create_subscription(
            AlgorithmCommand, '/algorithm_transport/commands', commands.append, 100)
        node.create_subscription(PlatformEvent, '/platform/action_events', platform_events.append, 100)
        reject_audio = False

        def audio(request, response):
            values = {p.name: p.value for p in request.parameters}
            if 'play' in values and values['play'].bool_value:
                plays.append(values['alarm_category'].string_value)
                self.assertEqual([p.name for p in request.parameters], ['alarm_category', 'play'])
            response.results = [SetParametersResult(successful=not reject_audio)] * len(request.parameters)
            return response

        def light(request, response):
            lights.append(request)
            response.results = [SetParametersResult(successful=True)] * len(request.parameters)
            return response

        def ack(request, response):
            acks.append(request)
            response.accepted = True
            return response

        def accept(_, response):
            response.success = True
            return response

        def navigate(goal):
            goal.succeed()
            return NavigateToPose.Result()

        def publish_odometry():
            msg = Odometry()
            msg.header.frame_id = 'map_000'
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.pose.orientation.w = 1.
            odometry.publish(msg)

        navigation = ActionServer(node, NavigateToPose, '/multi_map_navigate_to_pose', navigate)
        odometry = node.create_publisher(Odometry, '/odometry_multi_maps', 10)
        node.create_timer(.05, publish_odometry)
        node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', accept)
        def policy(request, response):
            response.results = [SetParametersResult(successful=True)] * len(request.parameters)
            return response

        node.create_service(SetParameters, '/next_goal_policy', policy)
        node.create_service(SetParameters, '/alarm_aggregator_node/set_parameters', audio)
        node.create_service(SetParameters, '/light_manager/set_parameters', light)
        node.create_service(AckAlgorithmResult, '/algorithm_transport/ack_result', ack)
        sessions = node.create_publisher(AlgorithmSessionEvent, '/algorithm_transport/session_events', 10)
        results = node.create_publisher(AlgorithmResult, '/algorithm_transport/results', 10)

        def until(condition, timeout=8):
            deadline = time.monotonic() + timeout
            while not condition() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.03)
            self.assertTrue(condition())

        def spin(duration=.2):
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.02)

        def session(name, streaming=True, algorithm='cable', task_id=901, **overrides):
            fields = dict(event_type='RECOVERED', state='ACTIVE', request_id=name,
                          task_id=task_id, algorithm_code=algorithm, streaming=streaming)
            sessions.publish(AlgorithmSessionEvent(**(fields | overrides)))
            spin()

        def result(name, seq, exception, algorithm='cable', raw=None, url='', success=True,
                   task_id=901):
            before = len(acks)
            results.publish(AlgorithmResult(
                request_id=name, task_id=task_id, algorithm_code=algorithm, sequence=seq,
                algorithm_result_json=raw if raw is not None else json.dumps(
                    {'existException': exception, 'imageUrl': url})))
            until(lambda: len(acks) > before)
            self.assertEqual(acks[-1].success, success)
            spin(.05)

        def reported_results(request_id):
            return [event for event in platform_events
                    if event.identifier in {'algorithm.result', 'alert.algorithm.results'}
                    and any(field.identifier == 'request_id' and field.value == request_id
                            for field in event.output_data)]

        def reported_errors(request_id):
            return [event for event in platform_events if event.identifier == 'algorithm.error'
                    and any(field.identifier == 'request_id' and field.value == request_id
                            for field in event.output_data)]

        def stop_commands(request_id):
            return [command for command in commands
                    if command.command == 'stop' and command.request_id == request_id]

        release = threading.Event()

        class FailedImage(http.server.BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path == '/success.jpg':
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.end_headers()
                    self.wfile.write(b'\xff\xd8\xffalgorithm-result-image')
                    return
                release.wait(6)
                self.send_error(500)

            def log_message(self, *args):
                pass

        server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), FailedImage)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        with tempfile.TemporaryDirectory(prefix='visual_alarm_') as temp:
            with (Path(temp) / 'node.log').open('w') as log:
                process = subprocess.Popen([
                    sys.argv[1], '--ros-args', '-p', f'runtime_log_directory:={temp}',
                    '-p', f'algorithm_result_image_directory:={temp}/images',
                    '-p', 'algorithm_result_image_max_attempts:=1'], stdout=log, stderr=subprocess.STDOUT)
                try:
                    until(lambda: sessions.get_subscription_count() > 0 and
                          results.get_subscription_count() > 0 and
                          command_sub.get_publisher_count() > 0, 20)
                    spin(.5)
                    session('idle', state='RUNNING')
                    until(lambda: len(stop_commands('idle')) == 1)
                    command = stop_commands('idle')[0]
                    self.assertEqual((command.task_id, command.algorithm_code, command.streaming,
                                      command.reason),
                                     (901, 'cable', True, 'recovered_outside_active_route'))
                    session('idle', state='RUNNING')
                    spin(2)
                    session('idle', state='RUNNING')
                    self.assertEqual(len(stop_commands('idle')), 1)
                    log.flush()
                    warning = 'Stopping recovered algorithm request idle outside the active route'
                    self.assertEqual((Path(temp) / 'node.log').read_text().count(warning), 1)
                    spin(6)
                    session('idle', state='RUNNING')
                    until(lambda: len(stop_commands('idle')) == 2)
                    log.flush()
                    self.assertEqual((Path(temp) / 'node.log').read_text().count(warning), 2)
                    for state in ('STOP_PENDING', 'DRAINING', 'COMPLETED', 'FAILED'):
                        session('idle-' + state, state=state)
                        session('idle-' + state, state=state)
                        self.assertEqual(stop_commands('idle-' + state), [])
                        session('idle', state=state)
                    self.assertEqual(len(stop_commands('idle')), 2)
                    session('pending-start', state='START_PENDING', streaming=False)
                    until(lambda: len(stop_commands('pending-start')) == 1)
                    self.assertFalse(stop_commands('pending-start')[0].streaming)
                    result('idle', 1, 1, success=False)

                    # Keep the route active while replaying transport sessions for a later task.
                    route_path = Path(temp) / 'route.yaml'
                    route_path.write_text(json.dumps({'route': {'name': 'algorithm_recovery',
                        'waypoints': [{'id': 1, 'frame_id': 'map_000', 'position': [0, 0, 0],
                                       'tasks': [{'id': 900, 'type': 'wait', 'duration': 90},
                                                 {'id': 901, 'type': 'call_algorithm',
                                                  'data': {'algo_name': 'cable', 'conf': .8}}]}]}}))
                    start = node.create_client(StartRoute, '/start_route')
                    self.assertTrue(start.wait_for_service(timeout_sec=5))
                    future = start.call_async(StartRoute.Request(route_config_path=str(route_path)))
                    until(future.done)
                    self.assertTrue(future.result().success, future.result().message)

                    session('stale', task_id=902, state='RUNNING')
                    until(lambda: len(stop_commands('stale')) == 1)
                    self.assertEqual(stop_commands('stale')[0].task_id, 902)
                    result('stale', 1, 1, task_id=902, success=False)

                    session('error')
                    session('error', event_type='ERROR', state='FAILED',
                            error_code='STOP_UNCONFIRMED', error_message='no stop acknowledgement')
                    until(lambda: len(reported_errors('error')) == 1)
                    result('error', 1, 1, success=False)
                    session('error', event_type='COMPLETED')
                    self.assertEqual(len(reported_errors('error')), 1)

                    session('timeout', streaming=False)
                    session('timeout', streaming=False, event_type='COMPLETED',
                            state='COMPLETED', reason='result_timeout')
                    until(lambda: len(reported_errors('timeout')) == 1)
                    self.assertTrue(any(field.identifier == 'error_code' and
                                        field.value == 'ALGORITHM_TIMEOUT'
                                        for field in reported_errors('timeout')[0].output_data))
                    result('timeout', 1, 1, success=False)

                    session('stream', state='RUNNING')
                    session('stream', state='RUNNING')
                    session('stream', task_id=902, state='RUNNING')
                    self.assertEqual(stop_commands('stream'), [])
                    result('stream', 1, 0)
                    result('stream', 2, None, raw='{broken', success=False)
                    result('stream', 3, '1')
                    result('inactive', 1, 1, success=False)
                    result('stream', 4, 1, algorithm='wrong', success=False)
                    self.assertEqual(plays, [])
                    result('stream', 4, 1)
                    until(lambda: len(plays) == 1)
                    result('stream', 4, 1)  # redelivery
                    result('stream', 5, 1)  # sustained fault
                    result('stream', 6, 0)
                    result('stream', 6, 0)  # duplicates cannot count as recovery
                    result('stream', 3, 0)  # stale frame cannot rearm
                    result('stream', 7, 0)
                    result('stream', 8, 1)  # two normals are insufficient
                    self.assertEqual(len(plays), 1)
                    for seq in (9, 10, 11):
                        result('stream', seq, 0)
                    result('stream', 12, 1)
                    until(lambda: len(plays) == 2)
                    until(lambda: any(field.identifier == 'sequence' and field.value == '12'
                                      for event in reported_results('stream')
                                      for field in event.output_data))
                    self.assertTrue(all(event.identifier == 'alert.algorithm.results'
                                        for event in reported_results('stream')))

                    session('single-meter', streaming=False, algorithm='meter_pointer_gauge')
                    readings = {'detail': [{'value': 1.42, 'unit': 'MPa'}]}
                    result('single-meter', 1, None, algorithm='meter_pointer_gauge',
                           raw=json.dumps(readings))
                    until(lambda: len(reported_results('single-meter')) == 1)
                    delivered = reported_results('single-meter')[0]
                    self.assertEqual((delivered.identifier, delivered.type), ('algorithm.result', 'info'))
                    fields = {field.identifier: field.value for field in delivered.output_data}
                    self.assertEqual(fields['exist_exception'], '0')
                    self.assertEqual(json.loads(fields['algorithm_result'])['detail'], readings['detail'])

                    session('single-normal', streaming=False, algorithm='helmet_detection')
                    result('single-normal', 1, 0, algorithm='helmet_detection')
                    until(lambda: len(reported_results('single-normal')) == 1)
                    delivered = reported_results('single-normal')[0]
                    self.assertEqual((delivered.identifier, delivered.type), ('algorithm.result', 'info'))
                    self.assertEqual(len(plays), 2)

                    session('single', streaming=False, algorithm='helmet_detection')
                    result('single', 0, 1, algorithm='helmet_detection')
                    until(lambda: len(plays) == 3)
                    self.assertEqual(plays[-1], 'helmet_detection')
                    until(lambda: len(reported_results('single')) == 1)
                    delivered = reported_results('single')[0]
                    self.assertEqual((delivered.identifier, delivered.type), ('alert.algorithm.results', 'alert'))
                    # Session remains until CLOSED event; late frames must not replay audio.
                    result('single', 1, 1, algorithm='helmet_detection')
                    self.assertEqual(len(plays), 3)
                    session('image_failure')
                    before = len(acks)
                    results.publish(AlgorithmResult(
                        request_id='image_failure', task_id=901, algorithm_code='cable', sequence=1,
                        algorithm_result_json=json.dumps({'existException': 1,
                            'imageUrl': f'http://127.0.0.1:{server.server_port}/fail.jpg'})))
                    until(lambda: len(plays) == 4)
                    self.assertEqual(len(acks), before)  # audio precedes blocked image fetch
                    release.set()
                    until(lambda: len(acks) > before)
                    self.assertTrue(acks[-1].success)
                    reject_audio = True
                    session('rejected_audio')
                    result('rejected_audio', 1, 1)
                    until(lambda: len(plays) == 5)
                    session('image_success')
                    result_url = f'http://127.0.0.1:{server.server_port}/success.jpg'
                    result('image_success', 1, 1, url=result_url)
                    until(lambda: any(e.identifier == 'alert.algorithm.results' and
                        any(f.identifier == 'request_id' and f.value == 'image_success'
                            for f in e.output_data) for e in platform_events))
                    delivered = next(e for e in platform_events if
                        e.identifier == 'alert.algorithm.results' and
                        any(f.identifier == 'request_id' and f.value == 'image_success'
                            for f in e.output_data))
                    fields = {f.identifier: f.value for f in delivered.output_data}
                    local_image = Path(fields['algorithm_local_image_path'])
                    self.assertEqual(local_image.read_bytes(), b'\xff\xd8\xffalgorithm-result-image')
                    self.assertEqual(json.loads(fields['algorithm_result'])['imageUrl'], result_url)
                    self.assertEqual(json.loads(fields['media_urls']), [result_url])
                    self.assertEqual(plays, ['visual_algorithm'] * 2 + ['helmet_detection'] +
                                     ['visual_algorithm'] * 3)

                    for algorithm, category in [('object_detection', 'helmet_detection'),
                                                ('leak_client', 'leak_detection')]:
                        session(algorithm, streaming=True, algorithm=algorithm)
                        before = len(plays)
                        result(algorithm, 1, 0, algorithm=algorithm)
                        self.assertEqual(len(plays), before)
                        result(algorithm, 2, 1, algorithm=algorithm)
                        until(lambda: len(plays) == before + 1)
                        self.assertEqual(plays[-1], category)
                    self.assertEqual(lights, [])
                except BaseException:
                    log.flush()
                    print((Path(temp) / 'node.log').read_text(), file=sys.stderr)
                    raise
                finally:
                    release.set()
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=8)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    server.shutdown()
                    server.server_close()
                    navigation.destroy()
                    node.destroy_node()
                    rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
