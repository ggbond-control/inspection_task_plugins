"""Verify waypoint stream control, retry, timeout, and platform events."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

os.environ["ROS_DOMAIN_ID"] = "228"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

import rclpy
from inspection_interfaces.msg import PlatformEvent
from inspection_interfaces.srv import StartRoute, ValidateRouteWaypoints
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters, SetParametersAtomically
from rclpy.action import ActionServer
from rclpy.parameter import parameter_value_to_python


class LiveStreamPolicyChain(unittest.TestCase):
    def test_policy_commands_and_route_progress(self):
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("live_stream_policy_chain")
        self.addCleanup(node.destroy_node)
        requests = []
        events = []

        def set_policy(request, response):
            parameters = {p.name: parameter_value_to_python(p.value) for p in request.parameters}
            requests.append(parameters)
            response.result.successful = len(requests) != 2
            if not response.result.successful:
                response.result.reason = "mock stop failure"
            return response

        def validate(_request, response):
            response.success = True
            return response

        def nav_policy(request, response):
            response.results = [SetParametersResult(successful=True) for _ in request.parameters]
            return response

        def navigate(handle):
            handle.succeed()
            return NavigateToPose.Result()

        def capture_event(event):
            fields = {field.identifier: field.value for field in event.output_data}
            events.append((event.identifier, fields))

        policy_service = node.create_service(
            SetParametersAtomically, "/platform/live_stream/set_policy", set_policy)
        node.create_service(ValidateRouteWaypoints, "/validate_route_waypoints", validate)
        node.create_service(SetParameters, "/next_goal_policy", nav_policy)
        navigation = ActionServer(node, NavigateToPose, "/multi_map_navigate_to_pose", navigate)
        self.addCleanup(navigation.destroy)
        node.create_subscription(PlatformEvent, "/platform/action_events", capture_event, 100)
        start = node.create_client(StartRoute, "/start_route")

        def task(task_id, policy, timeout=5, retries=0):
            return {"id": task_id, "type": "set_live_stream_policy", "timing": "after_arrival",
                    "timeout": timeout, "max_retry": retries, "failure_handling": "skip",
                    "data": {"policy": policy}}

        with tempfile.TemporaryDirectory(prefix="live-stream-policy-") as directory:
            path = Path(directory) / "route.yaml"
            with (Path(directory) / "task-hub.log").open("w+") as log:
                process = subprocess.Popen([
                    sys.argv[1], "--ros-args", "-p", f"runtime_log_directory:={directory}",
                    "-p", "inspection_report_enabled:=false", "-p", "energy_usage_recording_enabled:=false",
                ], stdout=log, stderr=subprocess.STDOUT)
                try:
                    self.assertTrue(start.wait_for_service(timeout_sec=10))

                    def run_route(name, tasks):
                        path.write_text(json.dumps({"route": {"name": name, "waypoints": [
                            {"id": index, "position": [float(index), 0, 0], "frame_id": "map", "tasks": [action]}
                            for index, action in enumerate(tasks, start=1)
                        ]}}))
                        events.clear()
                        future = start.call_async(StartRoute.Request(route_config_path=str(path)))
                        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
                        self.assertTrue(future.done(), "start_route reply timed out")
                        self.assertTrue(future.result().success, future.result().message)
                        deadline = time.monotonic() + 15
                        while not any(method == "task.complete" for method, _ in events):
                            self.assertIsNone(process.poll(), "TaskHub exited")
                            self.assertLess(time.monotonic(), deadline, events)
                            rclpy.spin_once(node, timeout_sec=0.05)
                        return [(method, fields) for method, fields in events
                                if method.startswith("set_live_stream_policy.")]

                    results = run_route("stream-switch", [task(201, "task_scoped"), task(202, "disabled", retries=1)])
                    self.assertEqual(requests, [{"live_stream_push_policy": policy}
                                                for policy in ("task_scoped", "disabled", "disabled")])
                    self.assertEqual([(method, fields["task_id"], fields["policy"]) for method, fields in results], [
                        ("set_live_stream_policy.complete", "201", "task_scoped"),
                        ("set_live_stream_policy.error", "202", "disabled"),
                        ("set_live_stream_policy.complete", "202", "disabled"),
                    ])
                    self.assertEqual(results[1][1]["reason"], "mock stop failure")

                    node.destroy_service(policy_service)
                    results = run_route("stream-timeout", [task(203, "always", timeout=1)])
                    self.assertEqual([method for method, _ in results], ["set_live_stream_policy.timeout"])
                    self.assertIn("before deadline", results[0][1]["reason"])
                except AssertionError:
                    log.seek(0)
                    print(log.read(), file=sys.stderr)
                    raise
                finally:
                    if process.poll() is None:
                        process.send_signal(signal.SIGINT)
                        try:
                            process.wait(timeout=8)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait()


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
