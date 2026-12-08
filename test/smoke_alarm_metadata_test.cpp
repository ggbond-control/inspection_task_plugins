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

using namespace std::chrono_literals;

namespace {

diagnostic_msgs::msg::DiagnosticStatus smoke_alarm_status() {
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  status.name = "smoke_detector";
  status.message = "检测到烟雾";
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("alarm_active").set__value("true"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("alarm_type").set__value("smoke_alarm"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("alarm_subtype_code").set__value("1"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("visible_channel").set__value("1"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("artifact_path").set__value("/tmp/smoke_alarm.jpg"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("artifact_path").set__value("/tmp/smoke_visible.jpg"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_rect_x").set__value("0.469"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_rect_y").set__value("0.245"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_rect_width").set__value("0.367"));
  status.values.push_back(
      diagnostic_msgs::msg::KeyValue().set__key("smoke_rect_height").set__value("0.687"));
  return status;
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto manager_node = std::make_shared<rclcpp::Node>("smoke_alarm_metadata_manager_test");
  auto mock_node = std::make_shared<rclcpp::Node>("smoke_alarm_metadata_mock_test");
  auto start = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/smoke/start",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
      });
  auto stop = mock_node->create_service<std_srvs::srv::Trigger>(
      "/monitor/smoke/stop",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
         std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = true;
      });
  auto publisher = mock_node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      "/monitor/smoke/status", 10);
  (void)start;
  (void)stop;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(manager_node);
  executor.add_node(mock_node);
  std::thread spin([&executor]() { executor.spin(); });

  inspection_task_hub::AlarmMonitorManager manager(manager_node.get());
  inspection_task_hub::ThermalCameraMonitor smoke(manager_node.get(), "/monitor/smoke", 30.0);
  smoke.set_status_callback([&](const auto& status) { manager.on_smoke_status(status); });
  std::atomic<int> alarm_count{0};
  std::atomic<bool> metadata_ok{false};
  bool ok = manager.initialize();
  manager.set_alarm_callback([&](const inspection_task_hub::AlarmEvent& event) {
    metadata_ok = event.category == inspection_task_hub::AlarmCategory::SMOKE &&
        event.alarm_category_str == "smoke" && event.has_smoke_rect &&
        event.smoke_alarm_type == "smoke_alarm" &&
        event.smoke_alarm_subtype_code == 1 && event.smoke_visible_channel == 1 &&
        event.media_uris.size() == 2 && event.media_uris[0] == "/tmp/smoke_alarm.jpg" &&
        event.media_uris[1] == "/tmp/smoke_visible.jpg" &&
        event.smoke_rect_x == 0.469 && event.smoke_rect_y == 0.245 &&
        event.smoke_rect_width == 0.367 && event.smoke_rect_height == 0.687;
    ++alarm_count;
    return true;
  });
  manager.set_smoke_monitor_active(true, "smoke_alarm");
  ok = ok && smoke.start_with_retry(1);

  publisher->publish(smoke_alarm_status());
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (alarm_count.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(20ms);
  }
  ok = ok && alarm_count.load() == 1 && metadata_ok.load();
  smoke.stop();

  executor.cancel();
  spin.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
