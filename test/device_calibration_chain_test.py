#!/usr/bin/env python3
"""Run real TaskHub with mock navigation/gimbal servers in an isolated ROS domain."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
import yaml

# Set before importing/initializing ROS; no connection to the hardware ROS domain.
os.environ["ROS_DOMAIN_ID"] = "174"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
os.environ["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, SetParameters
from inspection_interfaces.srv import GetStatus, StartRoute, ValidateRouteWaypoints


class DeviceCalibrationChainTest(unittest.TestCase):
    def test_start_route_to_real_ros_gimbal_goal(self):
        with tempfile.TemporaryDirectory(prefix="device_calibration_chain_") as directory:
            self.directory = Path(directory)
            self.calibration = self.directory / "calibration.yaml"
            self.goals = []
            self.nav_count = 0
            self.change_on_navigation = False
            rclpy.init()
            self.node = rclpy.create_node("device_calibration_chain_mock")
            self.node.create_service(SetParameters, '/next_goal_policy',
                lambda request, response: _accept_navigation_policy(request, response))
            nav = ActionServer(self.node, NavigateToPose, "multi_map_navigate_to_pose", self.navigate)
            gimbal = ActionServer(self.node, FollowJointTrajectory, "follow_joint_trajectory", self.gimbal)
            validation = self.node.create_service(
                ValidateRouteWaypoints, "/validate_route_waypoints", self.validate)
            self.odom = self.node.create_publisher(Odometry, "/odometry_horizon", 10)
            timer = self.node.create_timer(0.05, self.publish_odometry)
            log_path = self.directory / "task_hub.log"
            with log_path.open("w") as log:
                process = subprocess.Popen([
                    sys.argv[1], "--ros-args",
                    "-p", f"runtime_log_directory:={self.directory}",
                    "-p", "inspection_report_enabled:=false",
                    "-p", "energy_usage_recording_enabled:=false",
                ], stdout=log, stderr=subprocess.STDOUT)
                try:
                    start = self.node.create_client(StartRoute, "/start_route")
                    self.assertTrue(start.wait_for_service(timeout_sec=20))
                    # Give DDS discovery and the odometry subscription time to settle.
                    self.spin_for(1)
                    get = self.node.create_client(GetParameters, "/task_hub_node/get_parameters")
                    self.assertTrue(get.wait_for_service(timeout_sec=5))
                    default = self.call(get, GetParameters.Request(names=["device_calibration_file"]))
                    self.assertEqual(
                        Path(default.values[0].string_value),
                        Path(get_package_share_directory("inspection_task_plugins"))
                        / "config/device_calibration/d1m.yaml")
                    # Default package path works without a launch/bringup override.
                    default_calibration = yaml.safe_load(Path(default.values[0].string_value).read_text())
                    offset = default_calibration['gimbal']['mount_offset']
                    self.execute_route(start, legacy=False)
                    self.check_goals(self.goals[-2:], offset)

                    setter = self.node.create_client(SetParameters, "/task_hub_node/set_parameters")
                    self.assertTrue(setter.wait_for_service(timeout_sec=5))
                    request = SetParameters.Request(parameters=[Parameter(
                        name="device_calibration_file", value=ParameterValue(
                            type=ParameterType.PARAMETER_STRING, string_value=str(self.calibration)))])
                    self.assertTrue(self.call(setter, request).results[0].successful)
                    self.write_calibration([0.31, -0.04, 0.42])
                    self.change_on_navigation = True
                    self.execute_route(start, legacy=True)
                    self.check_goals(self.goals[-2:], [0.31, -0.04, 0.42])
                    # Navigation callback changed the file after start: only a new route sees it.
                    self.execute_route(start, legacy=False)
                    self.check_goals(self.goals[-2:], [0.51, 0.12, 0.62])

                    for invalid in ("version: 1\ngimbal:\n  mount_offset: [1, 2]\n", None):
                        if invalid is None:
                            self.calibration.unlink()
                        else:
                            self.calibration.write_text(invalid)
                        before = (self.nav_count, len(self.goals))
                        response = self.call(start, StartRoute.Request(
                            route_config_path=str(self.write_route())))
                        self.assertFalse(response.success)
                        self.assertIn("Invalid device calibration", response.message)
                        self.spin_for(0.3)
                        self.assertEqual(before, (self.nav_count, len(self.goals)))

                    # Missing calibration does not block angle-only routes.
                    self.execute_route(start, command="angle")
                    self.assertEqual(self.goals[-1].trajectory.joint_names, ["pan_joint", "tilt_joint"])
                    self.assertIn("Device calibration: path=" + default.values[0].string_value,
                                  log_path.read_text())
                    print(json.dumps({"passed": True, "navigation_goals": self.nav_count,
                                      "gimbal_goals": len(self.goals),
                                      "coverage": ["default file", "parameter override", "legacy ignored",
                                                   "snapshot", "reload", "invalid/missing blocks execution",
                                                   "angle without calibration", "13-joint payload and metadata"]}), flush=True)
                except BaseException:
                    print(log_path.read_text(), file=sys.stderr)
                    raise
                finally:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                    nav.destroy()
                    gimbal.destroy()
                    self.node.destroy_timer(timer)
                    self.node.destroy_service(validation)
                    self.node.destroy_node()
                    rclpy.shutdown()

    def call(self, client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=15)
        self.assertTrue(future.done(), "Service timed out")
        return future.result()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def publish_odometry(self):
        message = Odometry()
        message.header.frame_id = "world"
        message.child_frame_id = "horizon"
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.pose.pose.position.x = 2.0
        message.pose.pose.position.y = -1.0
        message.pose.pose.position.z = 0.4
        message.pose.pose.orientation.w = 1.0
        self.odom.publish(message)

    def navigate(self, handle):
        self.nav_count += 1
        if self.change_on_navigation:
            self.write_calibration([0.51, 0.12, 0.62])
            self.change_on_navigation = False
        handle.succeed()
        return NavigateToPose.Result()

    def gimbal(self, handle):
        self.goals.append(handle.request)
        handle.succeed()
        return FollowJointTrajectory.Result(error_code=0)

    def validate(self, request, response):
        response.success = True
        response.message = "mock waypoint validation"
        return response

    def write_calibration(self, offset):
        self.calibration.write_text(f"version: 1\ngimbal:\n  mount_offset: {offset}\n")

    def write_route(self, legacy=False, command="dual_coordinate"):
        route = {"route": {"name": "calibration_chain", "waypoints": [{
            "id": 1, "frame_id": "map_000", "position": [2, -1, .4],
            "orientation": [0, 0, 0, 1], "arrival_action": "execute_tasks", "tasks": [
                {"id": task_id, "type": "gimbal", "timing": "after_arrival", "timeout": 10,
                 "data": {"command_type": command, "target_position": [4, 1, 1.2],
                          "pan_joint": 10.0, "tilt_joint": 5.0}}
                for task_id in (101, 102)]}]}}
        if legacy:
            route["route"]["gimbal_config"] = {"gimbal_mount_offset": [99, 99, 99]}
        path = self.directory / "route.yaml"
        path.write_text(json.dumps(route))  # JSON is valid YAML.
        return path

    def execute_route(self, client, legacy=False, command="dual_coordinate"):
        before = len(self.goals)
        response = self.call(client, StartRoute.Request(
            route_config_path=str(self.write_route(legacy, command))))
        self.assertTrue(response.success, response.message)
        status = self.node.create_client(GetStatus, "/get_status")
        self.assertTrue(status.wait_for_service(timeout_sec=5))
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            self.spin_for(.1)
            state = self.call(status, GetStatus.Request()).route_status.state
            if state == 3:
                break
            self.assertNotIn(state, (4, 5))
        self.assertEqual(state, 3, "Route did not complete")
        self.assertEqual(len(self.goals), before + 2)

    def check_goals(self, goals, offset):
        for goal in goals:
            self.assertEqual(len(goal.trajectory.joint_names), 13)
            self.assertEqual(goal.trajectory.joint_names[-3:],
                             ["mount_offset_x", "mount_offset_y", "mount_offset_z"])
            self.assertEqual(list(goal.trajectory.points[0].positions),
                             [4, 1, 1.2, 2, -1, .4, 0, 0, 0, 1] + offset)
            metadata = dict(field.split("=", 1) for field in goal.trajectory.header.frame_id.split(";"))
            self.assertEqual(metadata["command_type"], "dual_coordinate")
            for name, value in zip(("mount_offset_x", "mount_offset_y", "mount_offset_z"), offset):
                self.assertAlmostEqual(float(metadata[name]), value)




def _accept_navigation_policy(request, response):
    response.results = [SetParametersResult(successful=True) for _ in request.parameters]
    return response

if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
