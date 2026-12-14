#include <chrono>
#include <mutex>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "monitoring/sensor_properties.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_hub {
std::string thermal_camera_properties(const diagnostic_msgs::msg::DiagnosticStatus& status);
}

namespace inspection_task_plugins {

class SensorPropertiesPlugin final : public inspection_task_hub::ITaskPlugin {
 public:
  void initialize(inspection_task_hub::TaskPluginContext& context) override {
    auto& node = context.node();
    register_sensor(context, node, "gas_sensor", "gas_properties_status_topic", gas_, gas_properties);
    register_sensor(context, node, "atmospheric_sensor", "atmospheric_properties_status_topic",
                    atmospheric_, atmospheric_properties);
    register_sensor(context, node, "acoustic", "acoustic_status_topic", acoustic_, acoustic_properties);

    register_sensor(context, node, "gimbal.ir", "thermal_camera_status_topic", thermal_,
                    [](const Status& status) {
                      return "{\"thermal_camera\":" +
                          inspection_task_hub::thermal_camera_properties(status) + "}";
                    });

    context.register_property("gimbal.fill_light_on", [this]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return std::chrono::steady_clock::now() - fill_light_received_at_ <
             std::chrono::seconds(15) ? fill_light_on_ : std::string{};
    });
    fill_light_sub_ = node.create_subscription<std_msgs::msg::String>(
        "/gimbal/fill_light/state", rclcpp::QoS(1).reliable(),
        [this](const std_msgs::msg::String& message) {
          std::lock_guard<std::mutex> lock(mutex_);
          fill_light_on_ = message.data == "true" || message.data == "false" ? message.data : "";
          fill_light_received_at_ = std::chrono::steady_clock::now();
        });

    overlay_ = node.create_subscription<std_msgs::msg::String>(
        node.get_parameter("acoustic_overlay_stream_status_topic").as_string(), qos_,
        [logger = node.get_logger(), clock = node.get_clock()](const std_msgs::msg::String& message) {
          const auto first = message.data.find_first_not_of(" \t\r\n");
          const auto last = message.data.find_last_not_of(" \t\r\n");
          if (first == std::string::npos || message.data[first] != '{' || message.data[last] != '}') {
            RCLCPP_WARN_THROTTLE(logger, *clock, 5000, "Invalid acoustic overlay stream status payload");
          }
        });
  }

 private:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  using Formatter = std::string (*)(const Status&);

  void register_sensor(inspection_task_hub::TaskPluginContext& context, rclcpp::Node& node,
                       const std::string& field, const char* parameter, std::string& value,
                       Formatter format) {
    context.register_property(field, [this, &value]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return value;
    });
    subscriptions_.push_back(node.create_subscription<Status>(
        node.get_parameter(parameter).as_string(), qos_, [this, &value, format](const Status& status) {
          auto reading = format(status);
          std::lock_guard<std::mutex> lock(mutex_);
          value = std::move(reading);
        }));
  }

  std::mutex mutex_;
  std::string gas_{
        "[{\"id\":\"1\",\"gas\":\"HF\",\"concentration\":0,\"unit\":\"ppm\",\"threshold\":1.0},"
        "{\"id\":\"2\",\"gas\":\"SO2\",\"concentration\":0,\"unit\":\"ppm\",\"threshold\":2.0},"
        "{\"id\":\"3\",\"gas\":\"CH4\",\"concentration\":0,\"unit\":\"%LEL\",\"threshold\":20.0},"
        "{\"id\":\"4\",\"gas\":\"H2S\",\"concentration\":0,\"unit\":\"ppm\",\"threshold\":15.0}]"};
  std::string atmospheric_{"{\"online\":false}"};
  std::string acoustic_;
  std::string thermal_;
  std::string fill_light_on_;
  std::chrono::steady_clock::time_point fill_light_received_at_{};
  rclcpp::QoS qos_ = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  std::vector<rclcpp::Subscription<Status>::SharedPtr> subscriptions_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr overlay_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr fill_light_sub_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::SensorPropertiesPlugin, inspection_task_hub::ITaskPlugin)
