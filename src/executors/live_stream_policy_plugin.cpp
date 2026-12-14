#include <chrono>
#include <future>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>

#include "app/route_service_future.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace {

namespace hub = inspection_task_hub;
using Service = rcl_interfaces::srv::SetParametersAtomically;
using namespace std::chrono_literals;

constexpr char kTaskType[] = "set_live_stream_policy";
constexpr char kPolicyParameter[] = "live_stream_push_policy";

void parse_policy(hub::TaskDef& task, const YAML::Node& node, const YAML::Node& data) {
  if (!task.timeout_seconds || node["end_waypoint_id"]) {
    throw std::invalid_argument("set_live_stream_policy requires a positive timeout and a single waypoint");
  }
  if (!data.IsMap() || data.size() != 1 || !data["policy"].IsScalar()) {
    throw std::invalid_argument("set_live_stream_policy requires only data.policy");
  }
  const auto policy = data["policy"].as<std::string>();
  if (policy != "disabled" && policy != "always" && policy != "task_scoped") {
    throw std::invalid_argument("set_live_stream_policy data.policy must be disabled, always, or task_scoped");
  }
  task.parameters["policy"] = policy;
}

}  // namespace

class LiveStreamPolicyPlugin final : public hub::ITaskPlugin, public hub::ITaskExecutor {
 public:
  void initialize(hub::TaskPluginContext& context) override {
    client_ = context.node().create_client<Service>(
        "/platform/live_stream/set_policy", rclcpp::ServicesQoS(), context.reentrant_callback_group());
    result_ = context.task_result_callback();
    publish_ = context.action_event_callback();

    hub::TaskConfigOptions options;
    options.consumes_data = true;
    options.supports_multi_waypoint = false;
    options.execution.runtime_timeout = true;
    options.execution.restart_after_pause = true;
    options.execution.result_display_name = "Video stream policy";
    context.register_config(kTaskType, parse_policy, std::move(options));
    context.register_executor(*this);
  }

  std::vector<hub::TaskExecutorRoute> routes() const override {
    return {{kTaskType, hub::kExecuteRegisteredTask}};
  }

  void execute(const hub::Event& event, hub::ExecutorContext&) override {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = Pending{event, std::chrono::steady_clock::now() +
        std::chrono::seconds(event.timeout_seconds), {}};
  }

  void poll() override {
    std::optional<Pending> finished;
    bool success = false;
    bool timed_out = false;
    std::string reason;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!pending_) return;
      auto& pending = *pending_;
      try {
        if (pending.future && pending.future->wait_for(0s) == std::future_status::ready) {
          const auto response = pending.future->get();
          success = response && response->result.successful;
          reason = response ? response->result.reason : "video stream policy service returned no response";
        } else if (std::chrono::steady_clock::now() >= pending.deadline) {
          timed_out = true;
          reason = pending.future ? "video stream policy service timed out"
                                  : "video stream policy service unavailable before deadline";
        } else {
          if (!pending.future && client_->service_is_ready()) {
            auto request = std::make_shared<Service::Request>();
            request->parameters.push_back(rclcpp::Parameter(
                kPolicyParameter, pending.event.task_parameters.at("policy")).to_parameter_msg());
            pending.future.emplace(client_, request);
          }
          return;
        }
      } catch (const std::exception& error) {
        reason = error.what();
      }
      finished = std::move(pending_);
      pending_.reset();
    }
    finished->future.reset();
    const auto& event = finished->event;
    const std::string suffix = success ? ".complete" : timed_out ? ".timeout" : ".error";
    const std::string name = success ? "视频流策略设置完成" : timed_out ? "视频流策略设置超时" : "视频流策略设置失败";
    std::vector<hub::PluginEventField> fields{
        {"task_id", "动作ID", "integer", std::to_string(event.task_id), {}},
        {"waypoint_id", "航点ID", "integer", std::to_string(event.waypoint_id), {}},
        {"policy", "推流策略", "text", event.task_parameters.at("policy"), {}}};
    if (!success) {
      if (reason.empty()) reason = "video stream policy rejected";
      fields.push_back({"message", "中文说明", "text", name, {}});
      fields.push_back({"reason", "失败原因", "text", reason, {}});
    }
    publish_(event, std::string(kTaskType) + suffix, name, success ? "info" : "error", fields);
    result_(event, success, reason);
  }

  void cancel() override {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_.reset();
  }

  void on_pause() override { cancel(); }

 private:
  struct Pending {
    hub::Event event;
    std::chrono::steady_clock::time_point deadline;
    std::optional<hub::RouteServiceFuture<Service>> future;
  };

  rclcpp::Client<Service>::SharedPtr client_;
  hub::TaskPluginContext::TaskResult result_;
  hub::TaskPluginContext::ActionEvent publish_;
  std::mutex mutex_;
  std::optional<Pending> pending_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::LiveStreamPolicyPlugin, inspection_task_hub::ITaskPlugin)
