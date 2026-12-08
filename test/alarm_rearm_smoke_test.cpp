#include "monitoring/alarm_monitor_manager.hpp"
#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"

#include <chrono>
#include <atomic>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

namespace {

bool wait_until(const std::function<bool()>& predicate, std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(20ms);
  }
  return predicate();
}

bool yaml_contains_alarm_task(const std::string& yaml_path, const std::string& task_type) {
  const auto config = YAML::LoadFile(yaml_path);
  const auto waypoints = config["route"]["waypoints"];
  if (!waypoints || !waypoints.IsSequence()) {
    return false;
  }

  for (const auto& waypoint : waypoints) {
    const auto tasks = waypoint["tasks"];
    if (!tasks || !tasks.IsSequence()) {
      continue;
    }
    for (const auto& task : tasks) {
      if (task["type"] && task["type"].as<std::string>() == task_type) {
        return true;
      }
    }
  }
  return false;
}

diagnostic_msgs::msg::DiagnosticStatus make_status(
    const std::string& name,
    const std::string& message,
    bool thermal) {
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = name;
  status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  status.message = message;

  if (thermal) {
    diagnostic_msgs::msg::KeyValue active;
    active.key = "alarm_active";
    active.value = "true";
    status.values.push_back(active);

    diagnostic_msgs::msg::KeyValue temperature;
    temperature.key = "temperature_c";
    temperature.value = "88.0";
    status.values.push_back(temperature);
    for (const auto& field : std::vector<std::pair<std::string, std::string>>{
        {"alarm_type", "thermal_alarm"}, {"alarm_level", "1"}, {"alarm_rule_code", "0"},
        {"rule_temperature_c", "60"}, {"alarm_rule_temperature_c", "70"}}) {
      status.values.push_back(
          diagnostic_msgs::msg::KeyValue().set__key(field.first).set__value(field.second));
    }
  }

  return status;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);

  if (argc > 1 && (!yaml_contains_alarm_task(argv[1], "infrared_alarm") ||
                   !yaml_contains_alarm_task(argv[1], "gas_alarm"))) {
    std::cerr << "YAML does not contain both infrared_alarm and gas_alarm: " << argv[1] << "\n";
    rclcpp::shutdown();
    return 1;
  }

  auto manager_node = std::make_shared<rclcpp::Node>("alarm_rearm_smoke_manager");
  auto mock_node = std::make_shared<rclcpp::Node>("alarm_rearm_smoke_mock");

  auto gas_start = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/gas/start",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
        response->message = "gas start ok";
      });
  auto thermal_start = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/thermal_camera/start",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
        response->message = "thermal start ok";
      });
  std::atomic<int> camera_play_count{0};
  std::atomic<int> stop_count{0};
  std::atomic<int> light_stop_count{0};
  auto aggregator = mock_node->create_service<rcl_interfaces::srv::SetParameters>(
      "/alarm_aggregator_node/set_parameters",
      [&camera_play_count, &stop_count](
          const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
          std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
        bool play = false;
        std::string category;
        for (const auto& parameter : request->parameters) {
          if (parameter.name == "play") {
            play = parameter.value.bool_value;
          } else if (parameter.name == "alarm_category") {
            category = parameter.value.string_value;
          }
        }
        if (play && category == "camera") {
          ++camera_play_count;
        } else if (!play) {
          ++stop_count;
        }
        response->results.resize(request->parameters.size());
        for (auto& result : response->results) {
          result.successful = true;
        }
      });
  (void)gas_start;
  (void)thermal_start;
  (void)aggregator;

  auto gas_pub = mock_node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/monitor/gas/status", 10);
  auto thermal_pub = mock_node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/monitor/thermal_camera/status", 10);
  auto playback_completed_pub = mock_node->create_publisher<std_msgs::msg::Empty>(
      "/alarm_aggregator/playback_completed", 10);

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(manager_node);
  executor.add_node(mock_node);
  std::thread spin_thread([&executor]() { executor.spin(); });

  inspection_task_hub::AlarmMonitorManager manager(manager_node.get(), {
      [](const inspection_task_hub::AlarmLightCommand&) { return true; },
      [&]() { ++light_stop_count; return true; }});
  inspection_task_hub::ThermalCameraMonitor thermal_camera(manager_node.get(), "/monitor/thermal_camera", 5.0);
  thermal_camera.set_status_callback([&](const auto& status) { manager.on_thermal_camera_status(status); });
  inspection_task_hub::GasMonitor gas(manager_node.get(), "/monitor/gas", 15.0);
  gas.set_status_callback([&](const auto& status) { manager.on_gas_status(status); });
  if (!manager.initialize()) {
    std::cerr << "AlarmMonitorManager initialize failed\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  std::atomic<int> gas_count{0};
  std::atomic<int> infrared_count{0};
  manager.set_alarm_callback([&](const inspection_task_hub::AlarmEvent& event) {
    if (event.alarm_task_type == "gas_alarm") {
      ++gas_count;
    } else if (event.alarm_task_type == "infrared_alarm") {
      ++infrared_count;
    }
    return true;
  });

  manager.set_gas_monitor_active(true, "gas_alarm");
  manager.set_thermal_camera_monitor_active(true, "infrared_alarm");
  if (!gas.start_with_retry(3) || !thermal_camera.start_with_retry(3)) {
    std::cerr << "Failed to start alarm monitors\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.0;
  pose.position.y = 0.0;
  manager.update_robot_pose(pose);

  gas_pub->publish(make_status("gas_sensor", "gas alarm", false));
  if (!wait_until([&]() { return gas_count == 1; }, 7s)) {
    std::cerr << "Initial gas alarm did not trigger\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  manager.notify_route_resumed();

  gas_pub->publish(make_status("gas_sensor", "gas alarm again", false));
  std::this_thread::sleep_for(300ms);
  if (gas_count != 1) {
    std::cerr << "Same task type gas_alarm was not suppressed after resume\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  thermal_pub->publish(make_status("thermal_camera", "thermal alarm", true));
  if (!wait_until([&]() { return infrared_count == 1; }, 7s)) {
    std::cerr << "Different task type infrared_alarm was incorrectly suppressed\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  playback_completed_pub->publish(std_msgs::msg::Empty{});
  if (!wait_until([&]() { return light_stop_count.load() >= 1; }, 5s) || stop_count.load() != 0) {
    std::cerr << "Playback completion must stop the light without clearing newer audio\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  thermal_pub->publish(make_status("thermal_camera", "continuous thermal alarm", true));
  std::this_thread::sleep_for(300ms);
  if (infrared_count != 1 || camera_play_count.load() != 1) {
    std::cerr << "Continuous thermal alarm replayed after playback completion\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  auto normal_thermal = make_status("thermal_camera", "normal", true);
  normal_thermal.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  for (auto& value : normal_thermal.values) {
    if (value.key == "alarm_active") {
      value.value = "false";
    }
  }
  for (int i = 0; i < 3; ++i) {
    thermal_pub->publish(normal_thermal);
    std::this_thread::sleep_for(50ms);
  }
  thermal_pub->publish(make_status("thermal_camera", "new thermal alarm", true));
  if (!wait_until([&]() { return infrared_count == 2 && camera_play_count.load() == 2; }, 7s)) {
    std::cerr << "Thermal alarm did not replay after three normal confirmations\n";
    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return 1;
  }

  std::cout << "alarm_rearm_smoke_test passed: bounded playback reset and thermal rearm verified\n";

  executor.cancel();
  spin_thread.join();
  rclcpp::shutdown();
  return 0;
}
