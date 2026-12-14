"""Exercise installed plugins against an independently built TaskHub node."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '217'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from inspection_interfaces.action import CaptureMedia
from inspection_interfaces.msg import PlatformEvent
from inspection_interfaces.srv import ControlAlarmOutput, GetStatus, StartRoute, ValidateRouteWaypoints
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionServer, GoalResponse
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger


class TaskPluginChain(unittest.TestCase):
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

    def test_discovered_plugins_execute_and_report(self):
        rclpy.init()
        self.node = rclpy.create_node('plugin_chain_mock')
        self.addCleanup(rclpy.shutdown)
        self.addCleanup(self.node.destroy_node)
        calls, messages, events, properties = [], [], [], []
        arrivals, light_requests = [], []
        remove_capture_on_arrival = False

        def trigger(_request, response):
            calls.append('trigger')
            response.success = len(calls) > 1
            response.message = 'mock rejection' if not response.success else 'acknowledged'
            return response

        def accept(_request, response):
            response.success = True
            return response

        def policy(request, response):
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response

        def light(request, response):
            light_requests.append({
                parameter.name: (parameter.value.bool_value if parameter.name == 'enable' else
                                 parameter.value.integer_value if parameter.name == 'blink_period_ms' else
                                 parameter.value.string_value)
                for parameter in request.parameters
            })
            return policy(request, response)

        def navigate(handle):
            nonlocal capture
            arrivals.append(handle.request.pose.pose.position.x)
            if remove_capture_on_arrival and capture:
                # Start topology validation requires the provider. Remove it before task dispatch.
                capture.destroy()
                capture = None
                time.sleep(.5)
            handle.succeed()
            return NavigateToPose.Result()

        self.node.create_service(Trigger, '/plugin_test/trigger', trigger)
        for name in ('/next_goal_policy', '/alarm_aggregator_node/set_parameters'):
            self.node.create_service(SetParameters, name, policy)
        self.node.create_service(SetParameters, '/light_manager/set_parameters', light)
        self.node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', accept)
        for source in ('gas', 'thermal_camera', 'smoke', 'atmospheric', 'ultrahigh', 'acoustic'):
            self.node.create_service(Trigger, f'/monitor/{source}/stop', accept)
        navigation = ActionServer(self.node, NavigateToPose, '/multi_map_navigate_to_pose', navigate)
        self.addCleanup(navigation.destroy)
        rejected_captures = []

        def reject_capture(goal):
            if goal.task_id == 21:
                rejected_captures.append(goal.task_id)
            return GoalResponse.REJECT

        capture = ActionServer(self.node, CaptureMedia, '/capture_media',
                               lambda _: CaptureMedia.Result(), goal_callback=reject_capture)
        self.addCleanup(lambda: capture and capture.destroy())
        self.node.create_subscription(String, '/plugin_test/command',
                                      lambda msg: messages.append(msg.data), 10)
        self.node.create_subscription(PlatformEvent, '/platform/action_events', events.append, 100)
        self.node.create_subscription(String, '/task_hub/properties',
                                      lambda msg: properties.append(json.loads(msg.data)),
                                      qos_profile_sensor_data)
        sensor = self.node.create_publisher(DiagnosticStatus, '/plugin_test/status', 10)
        gas = self.node.create_publisher(DiagnosticStatus, '/monitor/gas/status', 10)
        atmospheric = self.node.create_publisher(DiagnosticStatus, '/monitor/atmospheric/status', 10)
        acoustic = self.node.create_publisher(DiagnosticStatus, '/monitor/acoustic/status', 10)
        fill_light = self.node.create_publisher(String, '/gimbal/fill_light/state', 1)
        gas_reading = DiagnosticStatus(values=[
            KeyValue(key='sensor.1.concentration', value='2.5'),
        ])
        atmospheric_reading = DiagnosticStatus(values=[
            KeyValue(key='temperature_c', value='23.5'),
        ])
        acoustic_reading = DiagnosticStatus(values=[
            KeyValue(key='source_spl_max_db', value='42'),
        ])
        odometry = self.node.create_publisher(Odometry, '/odometry_multi_maps', 10)
        sample = DiagnosticStatus(name='mock_pressure', message='normal', level=DiagnosticStatus.OK)

        def publish():
            message = Odometry()
            message.header.frame_id = 'map_000'
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.pose.pose.orientation.w = 1.
            odometry.publish(message)
            sensor.publish(sample)
            gas.publish(gas_reading)
            atmospheric.publish(atmospheric_reading)
            acoustic.publish(acoustic_reading)

        self.node.create_timer(.05, publish)
        with tempfile.TemporaryDirectory(prefix='task_plugin_chain_') as directory:
            base = Path(directory)
            route_path = base / 'route.yaml'
            route = {'route': {'name': 'plugin_chain', 'waypoints': [
                {'id': 1, 'frame_id': 'map_000', 'position': [0, 0, 0], 'tasks': [
                    {'id': 11, 'type': 'service_topic', 'timeout': 4, 'max_retry': 1,
                     'data': {'service': '/plugin_test/trigger'}},
                    {'id': 12, 'type': 'service_topic', 'timeout': 4,
                     'data': {'topic': '/plugin_test/command', 'message': 'sample request'}},
                    {'id': 13, 'type': 'diagnostic_sensor', 'timeout': 15,
                     'trigger_timeout_seconds': 10,
                     'data': {'topic': '/plugin_test/status', 'alarm_level': 1}},
                ]},
            ]}}
            log_path = base / 'hub.log'
            binary = Path(get_package_prefix('inspection_task_hub')) / 'lib/inspection_task_hub/task_hub_node'
            with log_path.open('w') as log:
                process = subprocess.Popen([str(binary), '--ros-args',
                    '-p', f'runtime_log_directory:={directory}',
                    '-p', 'inspection_report_enabled:=false',
                    '-p', 'energy_usage_recording_enabled:=false'], stdout=log, stderr=subprocess.STDOUT)
                try:
                    start = self.node.create_client(StartRoute, '/start_route')
                    status = self.node.create_client(GetStatus, '/get_status')
                    self.assertTrue(start.wait_for_service(timeout_sec=15))

                    alarm = self.node.create_client(ControlAlarmOutput, '/task_hub/alarm_output')
                    self.assertTrue(alarm.wait_for_service(timeout_sec=5))
                    response = self.call(alarm, ControlAlarmOutput.Request(
                        active=True, alarm_category='gas', light_color='red',
                        light_mode='blink', blink_period_ms=750))
                    self.assertTrue(response.success, response.message)
                    self.assertEqual(light_requests[-1], {
                        'enable': True, 'light_color': 'red', 'light_mode': 'blink',
                        'blink_period_ms': 750,
                    })
                    response = self.call(alarm, ControlAlarmOutput.Request(active=False))
                    self.assertTrue(response.success, response.message)
                    self.assertEqual(light_requests[-1], {'enable': False})
                    self.until(lambda: any(
                        any(sensor['concentration'] == 2.5 for sensor in snapshot.get('gas_sensor', []))
                        and snapshot.get('atmospheric_sensor', {}).get('online')
                        and snapshot.get('acoustic', {}).get('source_spl_max_db') == 42
                        for snapshot in properties))

                    self.assertNotIn('fill_light_on', properties[-1]['gimbal'])
                    self.until(lambda: fill_light.get_subscription_count() > 0)
                    for value, expected in [('true', True), ('false', False)]:
                        fill_light.publish(String(data=value))
                        self.until(lambda: properties[-1]['gimbal'].get('fill_light_on') is expected)
                    fill_light.publish(String(data='null'))
                    self.until(lambda: 'fill_light_on' not in properties[-1]['gimbal'])

                    def start_route():
                        route_path.write_text(json.dumps(route))
                        return self.call(start, StartRoute.Request(route_config_path=str(route_path)))

                    action = route['route']['waypoints'][0]['tasks'][0]
                    action['multi_waypoint'] = True
                    self.assertFalse(start_route().success)
                    del action['multi_waypoint']

                    response = start_route()
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: messages == ['sample request'])
                    self.assertEqual(calls, ['trigger', 'trigger'])
                    self.until(lambda: any(
                        snapshot.get('diagnostic_sensor', {}).get('online')
                        and snapshot['diagnostic_sensor']['name'] == 'mock_pressure'
                        for snapshot in properties))
                    sample.level = DiagnosticStatus.WARN
                    sample.message = 'mock threshold exceeded'
                    self.until(lambda: any(event.identifier == 'alert.diagnostic_sensor'
                                           for event in events))
                    self.until(lambda: any(event.identifier == 'diagnostic_sensor.complete'
                                           for event in events))
                    self.until(lambda: self.call(status, GetStatus.Request()).route_status.state == 3)
                    self.until(lambda: properties and not properties[-1]['diagnostic_sensor']['online'])
                    self.assertTrue(any(event.identifier == 'diagnostic_sensor.start' for event in events))

                    events.clear()
                    properties.clear()
                    arrivals.clear()
                    sample.level = DiagnosticStatus.OK
                    route['route']['name'] = 'plugin_interval'
                    sensor_task = route['route']['waypoints'][0]['tasks'][2]
                    sensor_task['end_waypoint_id'] = 2
                    route['route']['waypoints'][0]['tasks'] = [
                        sensor_task, {'id': 14, 'type': 'wait', 'duration': 3},
                    ]
                    route['route']['waypoints'].append(
                        {'id': 2, 'frame_id': 'map_000', 'position': [2, 0, 0]})
                    response = start_route()
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: any(
                        snapshot['diagnostic_sensor']['online'] for snapshot in properties))
                    sample.level = DiagnosticStatus.WARN
                    self.until(lambda: any(event.identifier == 'alert.diagnostic_sensor'
                                           for event in events))
                    self.until(lambda: any(event.identifier == 'diagnostic_sensor.complete'
                                           for event in events))
                    self.until(lambda: self.call(status, GetStatus.Request()).route_status.state == 3)
                    self.assertEqual(arrivals, [0., 2.])
                    self.until(lambda: properties and not properties[-1]['diagnostic_sensor']['online'])
                    events.clear()
                    arrivals.clear()
                    stop_message = '报警监控停止请求已执行'
                    previous_monitor_stops = log_path.read_text().count(stop_message)
                    route['route']['name'] = 'rejected_background_capture'
                    route_path = base / 'rejected_background_capture.yaml'
                    route['route']['waypoints'][0]['tasks'] = [
                        {'id': 21, 'type': 'capture', 'end_waypoint_id': 2,
                         'data': {'mode': 'video'}},
                    ]
                    response = start_route()
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: any(event.identifier == 'video.error' for event in events))
                    self.until(lambda: self.call(status, GetStatus.Request()).route_status.state == 3)
                    self.until(lambda: any(event.identifier == 'task.complete' for event in events))
                    self.until(lambda: log_path.read_text().count(stop_message) > previous_monitor_stops)
                    self.assertEqual(rejected_captures, [21])
                    self.assertEqual(arrivals, [0., 2.])
                    self.assertEqual(sum(event.identifier == 'video.error' for event in events), 1)
                    self.assertFalse(any(event.identifier == 'video.complete' for event in events))
                    runtime_logs = list(base.glob('*rejected_background_capture*'))
                    self.assertTrue(runtime_logs)
                    self.assertFalse(any('no active goal to cancel' in path.read_text()
                                         for path in runtime_logs if path.is_file()))
                    remove_capture_on_arrival = True
                    events.clear()
                    arrivals.clear()
                    previous_monitor_stops = log_path.read_text().count(stop_message)
                    route['route']['name'] = 'unavailable_background_capture'
                    route_path = base / 'unavailable_background_capture.yaml'
                    response = start_route()
                    self.assertTrue(response.success, response.message)
                    self.until(lambda: any(event.identifier == 'video.error' for event in events))
                    self.until(lambda: self.call(status, GetStatus.Request()).route_status.state == 3)
                    self.until(lambda: any(event.identifier == 'task.complete' for event in events))
                    self.until(lambda: log_path.read_text().count(stop_message) > previous_monitor_stops)
                    self.assertEqual(arrivals, [0., 2.])
                    errors = [event for event in events if event.identifier == 'video.error']
                    self.assertEqual(len(errors), 1)
                    self.assertTrue(any(field.identifier == 'reason' and 'unavailable' in field.value
                                        for field in errors[0].output_data), errors[0].output_data)
                except BaseException:
                    print(log_path.read_text(), flush=True)
                    raise
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait()
                self.assertEqual(process.returncode, 0, log_path.read_text())
                for name in ('ServiceTopic', 'DiagnosticSensor', 'AlarmLight', 'SensorProperties',
                             'TriggerTask', 'MotionCommand', 'GimbalTask', 'ObstacleSnapshot'):
                    self.assertIn(f'Loaded task hub plugin: inspection_task_plugins/{name}',
                                  log_path.read_text())


if __name__ == '__main__':
    unittest.main()
