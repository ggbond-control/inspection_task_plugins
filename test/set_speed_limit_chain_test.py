"""Real TaskHub, local ROS mocks: speed tasks, late replies and route cleanup."""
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

os.environ['ROS_DOMAIN_ID'] = '226'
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


class SpeedLimitChain(unittest.TestCase):
    def until(self, predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(.02)
        self.fail('Timed out waiting for mock condition')

    def call(self, client, request):
        future = client.call_async(request)
        self.until(future.done)
        return future.result()

    def test_tasks_timeout_cancel_cleanup_and_next_route(self):
        rclpy.init()
        node = rclpy.create_node('speed_limit_chain_mock')
        group = ReentrantCallbackGroup()
        trace, events = [], []
        pending_policy = []
        release = threading.Event()
        gated = False
        rejected_once = False
        reject_next = False
        hold_confirmation = False
        held_states = []

        def policy(request, response):
            pending_policy.append(next(p.value.double_value for p in request.parameters
                                       if p.name == 'speed_limit_mps'))
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response

        def navigate(handle):
            trace.append(('nav', pending_policy.pop(0)))
            handle.succeed()
            return NavigateToPose.Result()

        speed_state = node.create_publisher(String, '/navigation/speed_limit_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def speed_values(request):
            fields = {p.name: p.value for p in request.parameters}
            value = 0. if fields['reset'].bool_value else fields['speed_limit_mps'].double_value
            return value, fields['command_id'].string_value
        def confirm_speed(value, command):
            if value == .5 and hold_confirmation:
                held_states.append((value, command))
                return
            speed_state.publish(String(data=json.dumps(dict(schema_version=1, command_id=command,
                speed_limit_mps=value, effective_limit_mps=min(2.2, value) if value else 2.2))))
        def speed(request, response):
            nonlocal gated, reject_next, rejected_once
            value, command = speed_values(request)
            trace.append(('speed_sent', value))
            if value == .5 and gated:
                release.wait(20)
            if value == .5 and reject_next:
                reject_next = False
                rejected_once = True
                response.result.reason = 'mock explicit rejection'
                return response
            response.result.successful = True
            confirm_speed(value, command)
            trace.append(('speed_applied', value))
            return response

        def validate(request, response):
            response.success = True
            return response

        node.create_service(SetParameters, '/next_goal_policy', policy, callback_group=group)
        node.create_service(SetParametersAtomically, '/navigation/set_speed_limit', speed, callback_group=group)
        node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', validate, callback_group=group)
        node.create_subscription(PlatformEvent, '/platform/action_events', events.append, 100)
        action = ActionServer(node, NavigateToPose, '/multi_map_navigate_to_pose', navigate,
                              callback_group=group)
        start = node.create_client(StartRoute, '/start_route', callback_group=group)
        status = node.create_client(GetStatus, '/get_status', callback_group=group)
        resume = node.create_client(Trigger, '/resume_route', callback_group=group)
        cancel = node.create_client(Trigger, '/cancel_route', callback_group=group)
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        process = None
        try:
            with tempfile.TemporaryDirectory(prefix='speed-limit-chain-') as temporary:
                directory = Path(temporary)
                path = directory / 'route.yaml'
                with (directory / 'node.log').open('w+') as log:
                    process = subprocess.Popen([sys.argv[1], '--ros-args',
                        '-p', 'inspection_report_enabled:=false',
                        '-p', 'energy_usage_recording_enabled:=false',
                        '-p', f'runtime_log_directory:={directory}'], stdout=log, stderr=subprocess.STDOUT)
                    try:
                        self.assertTrue(start.wait_for_service(timeout_sec=15))
                        def state():
                            return self.call(status, GetStatus.Request()).route_status.state
                        def begin(route):
                            path.write_text(json.dumps(route))
                            result = self.call(start, StartRoute.Request(route_config_path=str(path)))
                            self.assertTrue(result.success, result.message)
                        points = [dict(id=i, frame_id='map', position=[float(i), 0., 0.], tasks=[])
                                  for i in range(1, 5)]
                        for point, target in zip(points, [dict(speed_limit_mps=.5, reset='false'),
                                                        dict(speed_limit_mps=2.), dict(reset='true')]):
                            point['tasks'] = [dict(id=point['id']*100, type='set_speed_limit',
                                timing='after_arrival', timeout=1, max_retry=1, **target)]
                        route = dict(route=dict(name='speed_tasks', navigation_defaults=dict(
                            arrival_mode='position_only', speed_limit_mps=1.), waypoints=points))
                        gated = True
                        begin(route)
                        self.until(lambda: ('speed_sent', .5) in trace)
                        self.until(lambda: state() == 2)
                        self.assertEqual([v for kind, v in trace if kind == 'nav'], [1.])
                        self.assertFalse(self.call(resume, Trigger.Request()).success)
                        self.assertFalse(self.call(start, StartRoute.Request(route_config_path=str(path))).success)
                        release.set()
                        self.until(lambda: ('speed_applied', .5) in trace)
                        time.sleep(.3)
                        self.assertEqual(state(), 2)
                        self.assertTrue(self.call(resume, Trigger.Request()).success)
                        self.until(lambda: state() == 3)
                        self.until(lambda: ('speed_applied', 0.) in trace)
                        self.assertEqual([v for kind, v in trace if kind == 'nav'], [1., .5, 2., 1.])
                        self.until(lambda: any(e.identifier == 'set_speed_limit.complete' for e in events))
                        self.assertTrue(any(e.identifier == 'set_speed_limit.timeout' for e in events))
                        time.sleep(.2)

                        # Service success alone cannot confirm a command; invalid/unrelated state is ignored.
                        trace.clear()
                        gated = False
                        hold_confirmation = True
                        begin(route)
                        self.until(lambda: bool(held_states))
                        self.until(lambda: state() == 2)
                        value, command = held_states.pop()
                        for bad in [dict(schema_version=2, command_id=command, speed_limit_mps=value, effective_limit_mps=value),
                                    dict(schema_version=1, command_id='old-command', speed_limit_mps=value, effective_limit_mps=value),
                                    dict(schema_version=1, command_id=command, speed_limit_mps=.6, effective_limit_mps=.6),
                                    dict(schema_version=1, command_id=command, speed_limit_mps=value, effective_limit_mps=2.),
                                    dict(schema_version=1, command_id=command)]:
                            speed_state.publish(String(data=json.dumps(bad)))
                            time.sleep(.03)
                        self.assertFalse(self.call(resume, Trigger.Request()).success)
                        self.assertEqual([v for kind, v in trace if kind == 'nav'], [1.])
                        hold_confirmation = False
                        confirm_speed(value, command)
                        time.sleep(.3)
                        self.assertEqual(state(), 2)
                        self.assertTrue(self.call(resume, Trigger.Request()).success)
                        self.until(lambda: state() == 3)
                        self.until(lambda: ('speed_applied', 0.) in trace)
                        time.sleep(.2)

                        # An explicit rejection may retry; a late cancelled result may not advance navigation.
                        trace.clear()
                        gated, reject_next = False, True
                        begin(route)
                        self.until(lambda: state() == 3)
                        self.until(lambda: ('speed_applied', 0.) in trace)
                        self.assertTrue(rejected_once)
                        self.assertEqual([v for kind, v in trace if kind == 'speed_sent'].count(.5), 2)
                        time.sleep(.2)
                        trace.clear()
                        gated = True
                        release.clear()
                        begin(route)
                        self.until(lambda: ('speed_sent', .5) in trace)
                        self.assertTrue(self.call(cancel, Trigger.Request()).success)
                        timeout_count = sum(e.identifier == 'set_speed_limit.timeout' for e in events)
                        time.sleep(1.3)  # A cancelled pending request cannot report the task paused.
                        self.assertEqual(state(), 5)
                        self.assertEqual(sum(e.identifier == 'set_speed_limit.timeout' for e in events), timeout_count)
                        # Admission and navigation must work while the cancelled
                        # service call is still blocked at the old server.
                        begin(dict(route=dict(name='no_inherited_speed', waypoints=[points[-1]])))
                        self.until(lambda: state() == 3)
                        self.assertEqual([v for kind, v in trace if kind == 'nav'], [1., 0.])
                        completed_count = sum(e.identifier == 'set_speed_limit.complete' for e in events)
                        release.set()
                        self.until(lambda: ('speed_applied', .5) in trace)
                        time.sleep(.3)
                        self.assertEqual(state(), 3)
                        self.assertEqual(sum(e.identifier == 'set_speed_limit.complete' for e in events), completed_count)
                    except BaseException:
                        log.flush()
                        log.seek(0)
                        print(log.read()[-18000:])
                        raise
        finally:
            release.set()
            if process is not None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            action.destroy()
            executor.shutdown()
            thread.join(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
