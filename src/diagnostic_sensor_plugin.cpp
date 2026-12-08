#include <chrono>
#include <mutex>
#include <optional>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <nlohmann/json.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/rclcpp.hpp>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace hub = inspection_task_hub;

class DiagnosticMonitor : public hub::IMonitor {
 public:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  explicit DiagnosticMonitor(rclcpp::Node& node) : node_(node) {}

  bool start(const hub::Event& command, ReportSample report) override {
    if (!command.raw_config) return false;
    const auto data = (*command.raw_config)["data"];
    const auto topic = data["topic"].as<std::string>();
    const auto level = data["alarm_level"].as<unsigned>(Status::ERROR);
    auto source = std::make_shared<Source>();
    subscription_ = subscribe(topic, source, std::move(report), level);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_source_ = std::move(source);
    }
    return true;
  }

  bool stop() override {
    subscription_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    active_source_.reset();
    return true;
  }

  std::string property() const {
    std::shared_ptr<Source> source;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      source = active_source_;
    }
    if (!source) return R"({"online":false})";
    std::lock_guard<std::mutex> lock(source->mutex);
    const bool online = source->level && *source->level != Status::STALE &&
        std::chrono::steady_clock::now() - source->updated < std::chrono::seconds(3);
    nlohmann::json value{{"online", online}};
    if (source->level) {
      value["level"] = *source->level;
      value["name"] = source->name;
      value["message"] = source->message;
    }
    return value.dump();
  }

 private:
  struct Source {
    std::mutex mutex;
    std::optional<uint8_t> level;
    std::string name;
    std::string message;
    std::chrono::steady_clock::time_point updated;
  };

  rclcpp::Subscription<Status>::SharedPtr subscribe(
      const std::string& topic, std::shared_ptr<Source> source, ReportSample report, unsigned threshold) {
    return node_.create_subscription<Status>(
        topic, rclcpp::SensorDataQoS(),
        [source = std::move(source), report = std::move(report), threshold](Status::ConstSharedPtr status) {
          {
            std::lock_guard<std::mutex> lock(source->mutex);
            source->level = status->level;
            source->name = status->name;
            source->message = status->message;
            source->updated = std::chrono::steady_clock::now();
          }
          if (status->level < Status::STALE) {
            report({status->name, status->message, status->level, status->level >= threshold});
          }
        });
  }

  rclcpp::Node& node_;
  mutable std::mutex mutex_;
  std::shared_ptr<Source> active_source_;
  rclcpp::Subscription<Status>::SharedPtr subscription_;
};

class DiagnosticSensorPlugin : public hub::ITaskPlugin {
 public:
  void initialize(hub::TaskPluginContext& context) override {
    auto& node = context.node();
    auto monitor = std::make_shared<DiagnosticMonitor>(node);
    hub::TaskConfigOptions options;
    options.consumes_data = true;
    context.register_config("diagnostic_sensor", [node = &node](
        hub::TaskDef&, const YAML::Node&, const YAML::Node& data) {
      const auto topic = data["topic"].as<std::string>();
      if (topic.empty()) throw std::invalid_argument("diagnostic_sensor data.topic is empty");
      rclcpp::expand_topic_or_service_name(topic, node->get_name(), node->get_namespace(), false);
      const auto level = data["alarm_level"].as<unsigned>(DiagnosticMonitor::Status::ERROR);
      if (level != DiagnosticMonitor::Status::WARN && level != DiagnosticMonitor::Status::ERROR) {
        throw std::invalid_argument("diagnostic_sensor data.alarm_level must be 1 or 2");
      }
    }, std::move(options));
    context.register_monitor("diagnostic_sensor", monitor);
    context.register_property("diagnostic_sensor", [monitor]() { return monitor->property(); });
  }
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::DiagnosticSensorPlugin, inspection_task_hub::ITaskPlugin)
