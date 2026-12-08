#include "executors/business_task_config.hpp"

#include <algorithm>
#include <map>

#include <pluginlib/class_list_macros.hpp>

#include "plugins/trigger_service.hpp"

namespace inspection_task_plugins {
namespace hub = inspection_task_hub;

class TriggerTaskPlugin final : public hub::ITaskPlugin, public hub::ITaskExecutor {
 public:
  void initialize(hub::TaskPluginContext& context) override {
    auto& node = context.node();
    logger_ = node.get_logger();
    log_ = context.log_event_callback();
    publish_ = context.action_event_callback();
    error_ = context.error_event_callback();
    complete_ = context.task_result_callback();
    timeout_ = std::chrono::milliseconds(static_cast<int64_t>(
        std::max(0.1, node.get_parameter("trigger_service_timeout_seconds").as_double()) * 1000.0));
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    for (const auto* type : {"stand", "lie"}) {
      auto name = node.get_parameter(std::string(type) + "_service_name").as_string();
      if (name.rfind("~/", 0) == 0) {
        name = std::string("/") + node.get_name() + "/" + name.substr(2);
      }
      auto& client = clients_[type];
      if (!name.empty()) {
        client = node.create_client<std_srvs::srv::Trigger>(
            name, rclcpp::ServicesQoS(), group_);
      }
    }
    register_trigger_alarm_config([&context](const auto& type, auto parser, auto options) {
    context.register_config(type, std::move(parser), std::move(options));
  });
  context.register_executor(*this);
  }

  std::vector<hub::TaskExecutorRoute> routes() const override {
    return {{"stand", hub::kExecuteRegisteredTask}, {"lie", hub::kExecuteRegisteredTask}};
  }

  void execute(const hub::Event& event, hub::ExecutorContext&) override {
    if (!rclcpp::ok()) return;
    const auto& type = event.task_type;
    const bool stand = type == "stand";
    const auto action = stand ? "StandTrigger" : "LieTrigger";
    const auto task = "task_id=" + std::to_string(event.task_id);
    const std::vector<hub::PluginEventField> fields{
        {"waypoint_id", "航点ID", "text", std::to_string(event.waypoint_id), ""}};
    publish_(event, type + ".start", stand ? "站立开始" : "趴下开始", "info", fields);
    log_("ACTION_TX", std::string(action) + " goal: " + task);
    const bool success = hub::call_trigger_service(logger_, log_, clients_.at(type), type, timeout_);
    log_("ACTION_RX", std::string(action) + " event: result " + task +
        ", success=" + (success ? "true" : "false"));
    std::string reason;
    if (success) {
      publish_(event, type + ".complete", stand ? "站立完成" : "趴下完成", "info", fields);
    } else {
      reason = type + " Trigger request failed";
      error_(event, type + ".error", stand ? "站立失败" : "趴下失败", reason);
    }
    complete_(event, success, reason);
  }

 private:
  rclcpp::Logger logger_ = rclcpp::get_logger("TriggerTaskPlugin");
  hub::TaskPluginContext::LogEvent log_;
  hub::TaskPluginContext::ActionEvent publish_;
  hub::TaskPluginContext::ErrorEvent error_;
  hub::TaskPluginContext::TaskResult complete_;
  std::chrono::milliseconds timeout_{};
  rclcpp::CallbackGroup::SharedPtr group_;
  std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> clients_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::TriggerTaskPlugin, inspection_task_hub::ITaskPlugin)
