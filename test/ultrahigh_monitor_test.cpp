#include "monitoring/alarm_monitor_manager.hpp"
#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <functional>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/empty.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

using namespace std::chrono_literals;

namespace
{
diagnostic_msgs::msg::DiagnosticStatus ultrahigh_status(int alarm_level, bool valid)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = alarm_level == 1 ? diagnostic_msgs::msg::DiagnosticStatus::WARN :
    diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  status.name = "sensor_rs485/ultrahigh";
  status.message = "ultrahigh test status";
  const auto add = [&status](const std::string& key, const std::string& value) {
    status.values.push_back(
        diagnostic_msgs::msg::KeyValue().set__key(key).set__value(value));
  };
  add("alarm_level", std::to_string(alarm_level));
  add("alarm_level_text", alarm_level == 1 ? "warning" : "alarm");
  add("alarm_level_valid", valid ? "true" : "false");
  add("discharge_type", "3");
  add("discharge_type_text", "surface_discharge");
  add("discharge_type_valid", "true");
  add("signal_peak_dbm", "-42.0");
  add("signal_peak_valid", "true");
  add("signal_mean_dbm", "-55.0");
  add("signal_mean_valid", "true");
  add("discharge_frequency_hz", "50");
  add("discharge_frequency_valid", "true");
  add("correlation_50hz_percent", "88.0");
  add("correlation_50hz_valid", "true");
  add("correlation_100hz_percent", "12.0");
  add("correlation_100hz_valid", "true");
  return status;
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto manager_node = std::make_shared<rclcpp::Node>("ultrahigh_monitor_manager_test");
  auto mock_node = std::make_shared<rclcpp::Node>("ultrahigh_monitor_mock_test");
  std::atomic<int> start_count{0};
  std::atomic<int> stop_count{0};
  std::atomic<int> audio_play_count{0};
  std::atomic<int> audio_stop_count{0};
  std::atomic<int> light_start_count{0};
  std::atomic<int> light_stop_count{0};
  std::atomic<bool> audio_category_ok{true};
  std::atomic<bool> reject_audio{false};
  auto audio = mock_node->create_service<rcl_interfaces::srv::SetParameters>(
      "/alarm_aggregator_node/set_parameters",
      [&](const std::shared_ptr<rcl_interfaces::srv::SetParameters::Request> request,
          std::shared_ptr<rcl_interfaces::srv::SetParameters::Response> response) {
        bool play = false;
        std::string category;
        for (const auto& parameter : request->parameters) {
          if (parameter.name == "play") play = parameter.value.bool_value;
          if (parameter.name == "alarm_category") category = parameter.value.string_value;
        }
        if (play) {
          if (category != "ultrahigh") audio_category_ok = false;
          ++audio_play_count;
        } else {
          ++audio_stop_count;
        }
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = !play || !reject_audio.load();
        response->results.assign(request->parameters.size(), result);
      });
  auto completed = mock_node->create_publisher<std_msgs::msg::Empty>(
      "/alarm_aggregator/playback_completed", 10);
  auto start = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/ultrahigh/start",
      [&start_count](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ++start_count;
        response->success = true;
      });
  auto stop = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/ultrahigh/stop",
      [&stop_count](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        ++stop_count;
        response->success = true;
      });
  auto publisher = mock_node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/monitor/ultrahigh/status", 10);
  (void)start;
  (void)stop;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(manager_node);
  executor.add_node(mock_node);
  std::thread spin([&executor]() {executor.spin();});

  inspection_task_hub::AlarmMonitorManager manager(manager_node.get(), {
      [&](const inspection_task_hub::AlarmLightCommand&) { ++light_start_count; return true; },
      [&]() { ++light_stop_count; return true; }});
  std::atomic<int> alarm_count{0};
  std::atomic<bool> event_ok{false};
  std::atomic<bool> accept_alarm{true};
  bool ok = manager.initialize();
  manager.set_alarm_callback([&](const inspection_task_hub::AlarmEvent& event) {
    event_ok = event.category == inspection_task_hub::AlarmCategory::ULTRAHIGH &&
      event.alarm_category_str == "ultrahigh" &&
      event.alarm_task_type == "ultrahigh_alarm" && event.task_id == 206 &&
      event.ultrahigh_alarm_level == 2 &&
      event.ultrahigh_discharge_type == 3 &&
      event.has_ultrahigh_signal_peak && event.ultrahigh_signal_peak_dbm == -42.0 &&
      event.has_ultrahigh_discharge_frequency &&
      event.ultrahigh_discharge_frequency_hz == 50.0;
    ++alarm_count;
    return accept_alarm.load();
  });
  inspection_task_hub::GasMonitor ultrahigh(manager_node.get(), "/monitor/ultrahigh", 15.0);
  ultrahigh.set_status_callback([&](const auto& status) { manager.on_ultrahigh_status(status); });
  manager.set_ultrahigh_monitor_active(true, "ultrahigh_alarm", 206, false);
  ok = ok && ultrahigh.start_with_retry(3);

  publisher->publish(ultrahigh_status(2, false));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 0;

  publisher->publish(ultrahigh_status(1, true));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 0 && audio_play_count.load() == 0;

  publisher->publish(ultrahigh_status(3, true));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 0 && audio_play_count.load() == 0;

  const auto wait_for = [](const std::function<bool()>& condition) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (!condition() && std::chrono::steady_clock::now() < end) {
      std::this_thread::sleep_for(20ms);
    }
    return condition();
  };

  publisher->publish(ultrahigh_status(2, true));
  ok = wait_for([&] { return audio_play_count.load() == 1 && light_start_count.load() == 1; }) && ok;
  ok = ok && alarm_count.load() == 1 && event_ok.load() && audio_category_ok.load();
  for (int i = 0; i < 3; ++i) publisher->publish(ultrahigh_status(2, true));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 1 && audio_play_count.load() == 1;

  completed->publish(std_msgs::msg::Empty{});
  ok = wait_for([&] { return audio_stop_count.load() == 0 && light_stop_count.load() == 1; }) && ok;
  publisher->publish(ultrahigh_status(2, true));
  std::this_thread::sleep_for(250ms);
  ok = ok && audio_play_count.load() == 1;
  for (int i = 0; i < 3; ++i) {
    publisher->publish(ultrahigh_status(0, true));
    std::this_thread::sleep_for(50ms);
  }
  publisher->publish(ultrahigh_status(2, true));
  ok = wait_for([&] { return audio_play_count.load() == 2 && light_start_count.load() == 2; }) && ok;
  ok = ok && alarm_count.load() == 2;

  manager.reset_alarm_rearm_state();
  accept_alarm = false;
  publisher->publish(ultrahigh_status(2, true));
  ok = wait_for([&] { return alarm_count.load() == 3; }) && ok;
  ok = ok && audio_play_count.load() == 2;
  accept_alarm = true;
  reject_audio = true;
  publisher->publish(ultrahigh_status(2, true));
  ok = wait_for([&] { return audio_play_count.load() == 3 && light_start_count.load() == 3; }) && ok;
  ok = ok && alarm_count.load() == 4;
  ok = ultrahigh.stop() && ok;
  publisher->publish(ultrahigh_status(2, true));
  std::this_thread::sleep_for(250ms);
  ok = ok && alarm_count.load() == 4 && audio_play_count.load() == 3;
  ok = ok && start_count.load() == 1 && stop_count.load() == 1;

  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
