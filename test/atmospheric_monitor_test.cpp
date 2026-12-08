#include "monitoring/alarm_monitor_manager.hpp"
#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

using namespace std::chrono_literals;

namespace
{
diagnostic_msgs::msg::DiagnosticStatus status_with_smoke_alarm(bool active, bool camera_smoke)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = active ? diagnostic_msgs::msg::DiagnosticStatus::ERROR :
    diagnostic_msgs::msg::DiagnosticStatus::OK;
  if (camera_smoke) {
    status.name = "smoke_detector";
    status.message = active ? "烟雾报警" : "烟雾检测正常";
    status.values.push_back(diagnostic_msgs::msg::KeyValue()
      .set__key("alarm_active").set__value(active ? "true" : "false"));
    status.values.push_back(diagnostic_msgs::msg::KeyValue()
      .set__key("alarm_type").set__value("smoke_alarm"));
    return status;
  }
  status.name = "sensor_atmospheric";
  status.message = active ? "大气传感器报警: 烟雾浓度超限" : "大气传感器运行正常";
  const char* keys[] = {
    "temperature_alarm", "humidity_alarm", "pm1_alarm", "pm25_alarm", "pm10_alarm"};
  for (const auto* key : keys) {
    status.values.push_back(diagnostic_msgs::msg::KeyValue().set__key(key).set__value("false"));
  }
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_alarm").set__value(active ? "true" : "false"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_ppm").set__value(active ? "10001" : "0"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_min").set__value("0"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_max").set__value("10000"));
  return status;
}
}  // namespace

int main(int argc, char** argv)
{
  const bool camera_smoke = argc > 1 && std::string(argv[1]) == "smoke";
  const std::string category = camera_smoke ? "smoke" : "atmospheric";
  const std::string prefix = "/monitor/" + category;
  rclcpp::init(argc, argv);
  auto manager_node = std::make_shared<rclcpp::Node>("atmospheric_monitor_manager_test");
  auto mock_node = std::make_shared<rclcpp::Node>("atmospheric_monitor_mock_test");
  std::atomic<int> play_count{0};
  std::atomic<int> stop_count{0};
  std::atomic<int> light_stop_count{0};
  std::atomic<bool> audio_category_ok{true};
  std::atomic<bool> reject_audio{false};
  auto audio = mock_node->create_service<rcl_interfaces::srv::SetParameters>(
      "/alarm_aggregator_node/set_parameters",
      [&](const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
          std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
        bool play = false;
        std::string requested_category;
        for (const auto& parameter : request->parameters) {
          if (parameter.name == "play") play = parameter.value.bool_value;
          if (parameter.name == "alarm_category") requested_category = parameter.value.string_value;
        }
        if (play) {
          if (requested_category != category) audio_category_ok = false;
          ++play_count;
        } else {
          ++stop_count;
        }
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = !play || !reject_audio.load();
        response->results.assign(request->parameters.size(), result);
      });
  auto completed = mock_node->create_publisher<std_msgs::msg::Empty>(
      "/alarm_aggregator/playback_completed", 10);
  auto start = mock_node->create_service<std_srvs::srv::Trigger>(
      prefix + "/start",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
      });
  auto stop = mock_node->create_service<std_srvs::srv::Trigger>(
      prefix + "/stop",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
      });
  auto publisher = mock_node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      prefix + "/status", 10);
  (void)start;
  (void)stop;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(manager_node);
  executor.add_node(mock_node);
  std::thread spin([&executor]() {executor.spin();});

  inspection_task_hub::AlarmMonitorManager manager(manager_node.get(), {
      [](const inspection_task_hub::AlarmLightCommand&) { return true; },
      [&]() { ++light_stop_count; return true; }});
  std::atomic<int> alarm_count{0};
  std::atomic<bool> category_ok{false};
  std::atomic<bool> accept_alarm{true};
  manager.initialize();
  manager.set_alarm_callback([&](const inspection_task_hub::AlarmEvent& event) {
    if (camera_smoke) {
      category_ok = event.category == inspection_task_hub::AlarmCategory::SMOKE &&
        event.alarm_category_str == "smoke" && event.alarm_task_type == "smoke_alarm" &&
        event.smoke_alarm_type == "smoke_alarm";
    } else {
      category_ok = event.category == inspection_task_hub::AlarmCategory::ATMOSPHERIC &&
        event.alarm_category_str == "atmospheric" &&
        event.alarm_task_type == "atmospheric_alarm" && event.task_id == 205 &&
        event.atmospheric_violations.size() == 1 &&
        event.atmospheric_violations.front().metric == "smoke_ppm" &&
        event.atmospheric_violations.front().unit == "ppm" &&
        event.atmospheric_violations.front().high_threshold == 10000.0 &&
        event.atmospheric_violations.front().alarm_direction == "high";
    }
    ++alarm_count;
    return accept_alarm.load();
  });
  inspection_task_hub::GasMonitor atmospheric(manager_node.get(), "/monitor/atmospheric", 15.0);
  atmospheric.set_status_callback([&](const auto& status) { manager.on_atmospheric_status(status); });
  inspection_task_hub::ThermalCameraMonitor smoke(manager_node.get(), "/monitor/smoke", 30.0);
  smoke.set_status_callback([&](const auto& status) { manager.on_smoke_status(status); });
  bool ok;
  if (camera_smoke) {
    manager.set_smoke_monitor_active(true);
    ok = smoke.start_with_retry(1);
  } else {
    manager.set_atmospheric_monitor_active(true, "atmospheric_alarm", 205, false);
    ok = atmospheric.start_with_retry(3);
  }

  diagnostic_msgs::msg::DiagnosticStatus communication_error;
  communication_error.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  communication_error.name = "sensor_atmospheric";
  communication_error.message = "CRC 校验失败";
  publisher->publish(communication_error);
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 0 && play_count.load() == 0;

  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (play_count.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(20ms);
  }
  ok = ok && alarm_count.load() == 1 && category_ok.load() &&
       play_count.load() == 1 && audio_category_ok.load();
  auto wait_for = [](const std::function<bool()>& condition) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (!condition() && std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(20ms);
    }
    return condition();
  };
  for (int i = 0; i < 3; ++i) publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 1 && play_count.load() == 1;
  completed->publish(std_msgs::msg::Empty{});
  ok = wait_for([&] { return light_stop_count.load() >= 1 && stop_count.load() == 0; }) && ok;
  // Audio self-resets; completion only stops the light and preserves fault suppression.
  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  std::this_thread::sleep_for(250ms);
  ok = ok && play_count.load() == 1;
  for (int i = 0; i < 3; ++i) {
    publisher->publish(status_with_smoke_alarm(false, camera_smoke));
    std::this_thread::sleep_for(50ms);
  }
  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  ok = wait_for([&] { return play_count.load() == 2; }) && ok;
  ok = ok && alarm_count.load() == 2;
  manager.reset_alarm_rearm_state();
  accept_alarm = false;
  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  ok = wait_for([&] { return alarm_count.load() == 3; }) && ok;
  ok = ok && play_count.load() == 2;
  accept_alarm = true;
  reject_audio = true;
  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  ok = wait_for([&] { return play_count.load() == 3; }) && ok;
  ok = ok && alarm_count.load() == 4;
  // Inactive monitoring never announces, even if the sensor still publishes an alarm.
  if (camera_smoke) {
    manager.set_smoke_monitor_active(false);
    smoke.stop();
  } else {
    manager.set_atmospheric_monitor_active(false);
    atmospheric.stop();
  }
  publisher->publish(status_with_smoke_alarm(true, camera_smoke));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 4 && play_count.load() == 3;

  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
