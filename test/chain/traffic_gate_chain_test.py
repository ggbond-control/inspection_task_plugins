#!/usr/bin/env python3
"""Native TaskHub optional capabilities and zero-motion protected route."""

from inspection_interfaces.srv import StartRoute
from std_srvs.srv import Trigger
import rclpy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

os.environ["ROS_DOMAIN_ID"] = "208"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"


def wait(future, node):
    deadline = time.monotonic() + 5
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    assert future.done(), "service timeout"
    return future.result()


def run(executable, enabled):
    with tempfile.TemporaryDirectory(prefix="traffic-gate-") as directory:
        root = Path(directory)
        with (root / "hub.log").open("w") as log:
            process = subprocess.Popen(
                [
                    executable,
                    "--ros-args",
                    "-p",
                    "runtime_log_directory:=" + str(root / "runtime"),
                    "-p",
                    "traffic_control_enabled:=" + str(enabled).lower(),
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            rclpy.init()
            node = rclpy.create_node("traffic_gate_test")
            try:
                client = node.create_client(
                    Trigger, "/task_hub/traffic/capabilities")
                start = node.create_client(StartRoute, "/start_route")
                assert start.wait_for_service(timeout_sec=10)
                if enabled:
                    assert client.wait_for_service(timeout_sec=3)
                    response = wait(client.call_async(Trigger.Request()), node)
                    assert response.success
                    value = json.loads(response.message)
                    assert set(value) == {"instance_id", "owned_pause", "runtime_insertion", "region_observation"}
                    assert value["instance_id"] and value["owned_pause"] is True
                    assert value["runtime_insertion"] is True and value["region_observation"] is True
                    assert (json.loads(wait(client.call_async(
                        Trigger.Request()), node).message) == value)
                else:
                    assert not client.wait_for_service(timeout_sec=1)
                path = root / "guarded.yaml"
                def reject(marker, reason):
                    path.write_text(json.dumps({"route": {
                        "name": "guarded", "traffic_control": marker,
                        "waypoints": [{"id": 1, "position": [0, 0, 0]}],
                    }}))
                    result = wait(start.call_async(
                        StartRoute.Request(route_config_path=str(path))), node)
                    assert not result.success and reason in result.message, result.message

                marker = {"required": True, "config_digest": "a" * 64, "context": {
                    "round_id": "round", "request_id": "guarded", "reset_id": "",
                    "robot": "robot", "session": "session", "taskhub_instance": "other-instance",
                    "owner": "owner", "revision": 1,
                }}
                if enabled:
                    reject(dict(marker, config_digest="invalid"), "invalid traffic configuration digest")
                    reject(marker, "traffic context/TaskHub instance mismatch")
                else:
                    reject(marker, "Unregistered route field: route.traffic_control")
                assert (
                    node.count_services(
                        "/multi_map_navigate_to_pose/_action/send_goal")
                    == 0
                )
                print(
                    "TaskHub capabilities stable; guarded start rejected without a navigation provider"
                )
            finally:
                node.destroy_node()
                rclpy.shutdown()
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


if __name__ == "__main__":
    run(sys.argv[1], enabled=True)
    run(sys.argv[1], enabled=False)
