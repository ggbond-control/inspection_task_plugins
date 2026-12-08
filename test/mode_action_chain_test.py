"""Real TaskHub with local mocks: independent modes, confirmation, cancellation and cleanup."""
import copy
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

os.environ['ROS_DOMAIN_ID'] = '227'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters, SetParametersAtomically
from std_msgs.msg import String
from std_srvs.srv import Trigger
from inspection_interfaces.msg import PlatformEvent
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints

class ModeChain(unittest.TestCase):
    def until(self, predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate(): return
            time.sleep(.02)
        self.fail('Timed out waiting for mode chain condition')

    def call(self, client, request):
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def test_independent_modes_and_lifecycle(self):
        rclpy.init()
        node = rclpy.create_node('mode_action_chain_mock')
        group = ReentrantCallbackGroup()
        trace, events, held = [], [], []
        values = dict(mode='normal', policy='avoid')
        hold, reject = False, False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pubs = {key: node.create_publisher(String, topic, qos) for key, topic in
                [('mode', '/perception/mode_state'), ('policy', '/navigation/obstacle_policy_state')]}
        def confirm(key, value, command):
            values[key] = value
            pubs[key].publish(String(data=json.dumps(dict(schema_version=1, command_id=command, **{key: value}))))
        def handler(key):
            def apply(request, response):
                nonlocal reject
                fields = {p.name: p.value.string_value for p in request.parameters}
                value, command = fields[key], fields['command_id']
                trace.append(('sent', key, value))
                if reject and value in ('window', 'stop'):
                    reject = False
                    response.result.reason = 'explicit rejection'
                    return response
                response.result.successful = True
                if hold and value in ('window', 'stop'): held.append((key, value, command))
                else: confirm(key, value, command)
                return response
            return apply
        def policy(request, response):
            self.assertNotIn('obstacle_policy', [p.name for p in request.parameters])
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response
        def navigate(handle):
            # Normal timestamps are no longer an instruction channel.
            self.assertGreater(handle.request.pose.header.stamp.sec, 1)
            trace.append(('nav', values['mode'], values['policy']))
            handle.succeed()
            return NavigateToPose.Result()
        def validate(request, response):
            response.success = True
            return response
        node.create_service(SetParameters, '/next_goal_policy', policy, callback_group=group)
        for key, endpoint in [('mode', '/perception/set_mode'), ('policy', '/navigation/set_obstacle_policy')]:
            node.create_service(SetParametersAtomically, endpoint, handler(key), callback_group=group)
        node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', validate, callback_group=group)
        node.create_subscription(PlatformEvent, '/platform/action_events', events.append, 100)
        action = ActionServer(node, NavigateToPose, '/multi_map_navigate_to_pose', navigate, callback_group=group)
        clients = {name: node.create_client(typ, endpoint, callback_group=group) for name, typ, endpoint in
            [('start', StartRoute, '/start_route'), ('status', GetStatus, '/get_status'),
             ('resume', Trigger, '/resume_route'), ('cancel', Trigger, '/cancel_route')]}
        executor = MultiThreadedExecutor(num_threads=5)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        process = None
        try:
            with tempfile.TemporaryDirectory(prefix='mode-chain-') as tmp:
                directory = Path(tmp)
                path = directory / 'route.yaml'
                with (directory / 'node.log').open('w+') as log:
                    process = subprocess.Popen([sys.argv[1], '--ros-args', '-p', 'inspection_report_enabled:=false',
                        '-p', 'energy_usage_recording_enabled:=false', '-p', f'runtime_log_directory:={directory}'],
                        stdout=log, stderr=subprocess.STDOUT)
                    try:
                        self.assertTrue(clients['start'].wait_for_service(timeout_sec=15))
                        def state(): return self.call(clients['status'], GetStatus.Request()).route_status.state
                        def begin(doc):
                            path.write_text(json.dumps(doc))
                            result = self.call(clients['start'], StartRoute.Request(route_config_path=str(path)))
                            self.assertTrue(result.success, result.message)
                        def start_blocked():
                            self.assertFalse(self.call(clients['start'], StartRoute.Request(route_config_path=str(path))).success)
                        points = [dict(id=i, frame_id='map', position=[float(i), 0., 0.], tasks=[]) for i in range(1, 5)]
                        points[0]['tasks'] = [dict(id=101, type='set_perception_mode', mode='window', timeout=1, max_retry=1)]
                        points[1]['tasks'] = [dict(id=201, type='set_obstacle_policy', policy='stop', timeout=1)]
                        points[2]['tasks'] = [dict(id=301, type='set_perception_mode', reset=True, timeout=1)]
                        route = dict(route=dict(name='modes', waypoints=points))
                        hold = True
                        begin(route)
                        self.until(lambda: bool(held))
                        self.until(lambda: state() == 2)
                        self.assertEqual([t for t in trace if t[0] == 'nav'], [('nav', 'normal', 'avoid')])
                        self.assertFalse(self.call(clients['resume'], Trigger.Request()).success)
                        start_blocked()
                        key, value, command = held.pop()
                        for bad in [dict(schema_version=2, command_id=command, mode=value),
                                    dict(schema_version=True, command_id=command, mode=value),
                                    dict(schema_version=1, command_id='old', mode=value),
                                    dict(schema_version=1, command_id=command, mode='close')]:
                            pubs[key].publish(String(data=json.dumps(bad)))
                            time.sleep(.04)
                        self.assertFalse(self.call(clients['resume'], Trigger.Request()).success)
                        hold = False
                        confirm(key, value, command)
                        time.sleep(.25)
                        self.assertEqual(state(), 2)
                        self.assertTrue(self.call(clients['resume'], Trigger.Request()).success)
                        self.until(lambda: state() == 3)
                        self.until(lambda: values == dict(mode='normal', policy='avoid'))
                        self.assertEqual([t for t in trace if t[0] == 'nav'], [
                            ('nav', 'normal', 'avoid'), ('nav', 'window', 'avoid'),
                            ('nav', 'window', 'stop'), ('nav', 'normal', 'stop')])
                        self.until(lambda: any(e.identifier == 'set_obstacle_policy.complete' for e in events))
                        self.assertTrue(any(e.identifier == 'set_perception_mode.timeout' for e in events))
                        time.sleep(1.6)
                        # Explicit rejection can retry, whereas unknown results cannot.
                        trace.clear()
                        reject = True
                        begin(route)
                        self.until(lambda: state() == 3)
                        self.until(lambda: values == dict(mode='normal', policy='avoid'))
                        self.assertEqual(trace.count(('sent', 'mode', 'window')), 2)
                        time.sleep(1.6)
                        # Missing old confirmation cannot block the successor.
                        trace.clear()
                        hold = True
                        begin(route)
                        self.until(lambda: bool(held))
                        old_confirmation = held.pop()
                        self.assertTrue(self.call(clients['cancel'], Trigger.Request()).success)
                        time.sleep(1.3)
                        self.assertEqual(state(), 5)
                        begin(route)
                        self.until(lambda: bool(held))
                        self.until(lambda: state() == 2)
                        nav_count = len([t for t in trace if t[0] == 'nav'])
                        confirm(*old_confirmation)
                        time.sleep(.3)
                        self.assertEqual(state(), 2)
                        self.assertFalse(self.call(clients['resume'], Trigger.Request()).success)
                        self.assertEqual(len([t for t in trace if t[0] == 'nav']), nav_count)
                        hold = False
                        confirm(*held.pop())
                        time.sleep(.3)
                        self.assertTrue(self.call(clients['resume'], Trigger.Request()).success)
                        self.until(lambda: state() == 3)
                        self.until(lambda: values == dict(mode='normal', policy='avoid'))
                    except BaseException:
                        log.flush(); log.seek(0); print(log.read()[-16000:]); raise
        finally:
            if process:
                process.send_signal(signal.SIGINT)
                try: process.wait(timeout=8)
                except subprocess.TimeoutExpired: process.kill(); process.wait()
            action.destroy()
            executor.shutdown()
            thread.join(timeout=5)
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
