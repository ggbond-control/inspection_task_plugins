#include "executors/business_task_config.hpp"

#include <algorithm>
#include <map>
#include <mutex>
#include <optional>

#include <pluginlib/class_list_macros.hpp>

#include <std_srvs/srv/trigger.hpp>

#include "app/route_service_future.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace hub = inspection_task_hub;

class TriggerTaskPlugin final : public hub::ITaskPlugin, public hub::ITaskExecutor {
 public:
  void initialize(hub::TaskPluginContext& context) override {
    auto& node = context.node();
    log_ = context.log_event_callback();
    publish_ = context.action_event_callback();
    error_ = context.error_event_callback();
    complete_ = context.task_result_callback();
    timeout_ = std::chrono::milliseconds(static_cast<int64_t>(
        std::max(0.1, node.get_parameter("trigger_service_timeout_seconds").as_double()) * 1000.0));
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    hub::TaskConfigOptions options;
    options.execution.runtime_timeout = true;
    options.execution.restart_after_pause = true;
    for (const auto* type : {"stand", "lie"}) {
      context.register_config(type, [](auto&, const auto&, const auto&) {}, options);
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
    publish_(event, type + ".start", stand ? "站立开始" : "趴下开始", "info",
             waypoint_fields(event));
    log_("ACTION_TX", std::string(stand ? "StandTrigger" : "LieTrigger") +
        " goal: task_id=" + std::to_string(event.task_id));
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      pending_.emplace(PendingTrigger{
          event, clients_.at(type), std::chrono::steady_clock::now() + timeout_, {}});
      try_send(*pending_);
    } catch (const std::exception& error) {
      cancel();
      finish(event, false, error.what());
    }
  }

  void poll() override {
    hub::Event event;
    bool success = false;
    std::string reason;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!pending_) return;
      auto& pending = *pending_;
      try {
        if (pending.request &&
            pending.request->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
          const auto response = pending.request->get();
          success = response && response->success;
          reason = response ? response->message : "empty response";
        } else if (!pending.client) {
          reason = "client not configured";
        } else if (std::chrono::steady_clock::now() >= pending.deadline) {
          reason = pending.request ? "response timed out" : "service unavailable before deadline";
        } else {
          try_send(pending);
          return;
        }
      } catch (const std::exception& error) {
        reason = error.what();
      }
      event = std::move(pending.event);
      pending_.reset();
    }
    finish(event, success, reason);
  }

  void cancel() override {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.reset();
  }

  void on_pause() override { cancel(); }

 private:
  using Trigger = std_srvs::srv::Trigger;
  struct PendingTrigger {
    hub::Event event;
    rclcpp::Client<Trigger>::SharedPtr client;
    std::chrono::steady_clock::time_point deadline;
    std::optional<hub::RouteServiceFuture<Trigger>> request;
  };

  static void try_send(PendingTrigger& pending) {
    if (!pending.request && pending.client && pending.client->service_is_ready()) {
      pending.request.emplace(pending.client, std::make_shared<Trigger::Request>());
    }
  }

  static std::vector<hub::PluginEventField> waypoint_fields(const hub::Event& event) {
    return {{"waypoint_id", "航点ID", "text", std::to_string(event.waypoint_id), ""}};
  }

  void finish(const hub::Event& event, bool success, const std::string& detail) {
    const auto& type = event.task_type;
    const bool stand = type == "stand";
    log_("ACTION_RX", std::string(stand ? "StandTrigger" : "LieTrigger") +
        " event: result task_id=" + std::to_string(event.task_id) +
        ", success=" + (success ? "true" : "false") + ", message=" + detail);
    std::string reason;
    if (success) {
      publish_(event, type + ".complete", stand ? "站立完成" : "趴下完成", "info",
               waypoint_fields(event));
    } else {
      reason = type + " Trigger request failed";
      if (!detail.empty()) reason += ": " + detail;
      error_(event, type + ".error", stand ? "站立失败" : "趴下失败", reason);
    }
    complete_(event, success, reason);
  }

  hub::TaskPluginContext::LogEvent log_;
  hub::TaskPluginContext::ActionEvent publish_;
  hub::TaskPluginContext::ErrorEvent error_;
  hub::TaskPluginContext::TaskResult complete_;
  std::chrono::milliseconds timeout_{};
  rclcpp::CallbackGroup::SharedPtr group_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> clients_;
  std::mutex mutex_;
  std::optional<PendingTrigger> pending_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::TriggerTaskPlugin, inspection_task_hub::ITaskPlugin)
