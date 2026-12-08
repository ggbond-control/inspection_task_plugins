#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "monitoring/localization_loss_monitor.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using inspection_task_hub::ITaskPlugin;
using inspection_task_hub::TaskPluginContext;

class LocalizationHealthPlugin : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& context) override {
    auto& node = context.node();
    const auto topic = node.declare_parameter<std::string>(
        "localization_health_topic", "/localization_health");
    const auto timeout = node.declare_parameter<double>("localization_health_timeout_seconds", 0.5);
    if (!std::isfinite(timeout) || timeout <= 0.0) {
      throw std::invalid_argument("localization_health_timeout_seconds must be finite and positive");
    }
    monitor_ = LocalizationLossMonitor(timeout);
    const auto health = context.health_hooks();
    subscription_ = node.create_subscription<DiagnosticArray>(
        topic, rclcpp::QoS(1),
        [this, clock = node.get_clock(), health](const DiagnosticArray& message) {
          const auto execution_id = health.active_route_execution_id();
          if (!execution_id) return;
          const double steady_now = std::chrono::duration<double>(
              std::chrono::steady_clock::now().time_since_epoch()).count();
          const auto reason = monitor_.observe(
              message, clock->now().nanoseconds(), steady_now, *execution_id);
          if (reason) {
            health.fail_route(*execution_id, "LOCALIZATION_LOST",
                "Localization lost for at least 2 seconds: " + *reason);
          }
        });
  }

 private:
  LocalizationLossMonitor monitor_;
  rclcpp::Subscription<DiagnosticArray>::SharedPtr subscription_;
};

class ModuleHeartbeatPlugin : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& context) override {
    auto& node = context.node();
    const auto health = context.health_hooks();
    const auto modules = node.declare_parameter<std::vector<std::string>>(
        "heartbeat_modules", {"navigation", "gimbal"});
    std::unordered_set<std::string> registered;
    for (const auto& module : modules) {
      if (module.empty() || !registered.insert(module).second) {
        throw std::invalid_argument("heartbeat_modules requires unique, nonempty module names");
      }
      const auto topic = node.declare_parameter<std::string>(
          module + "_heartbeat_topic", "/inspection_task_hub/heartbeat/" + module);
      subscriptions_.push_back(node.create_subscription<DiagnosticArray>(
          topic, 10, [report = health.report_module_health, module](const DiagnosticArray& message) {
            const bool ok = !message.status.empty() &&
                std::all_of(message.status.begin(), message.status.end(), [](const auto& status) {
                  return status.level < DiagnosticStatus::ERROR;
                });
            report(module, ok);
          }));
      health.register_module(module);
    }
  }

 private:
  std::vector<rclcpp::Subscription<DiagnosticArray>::SharedPtr> subscriptions_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::LocalizationHealthPlugin, inspection_task_hub::ITaskPlugin)
PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::ModuleHeartbeatPlugin, inspection_task_hub::ITaskPlugin)
