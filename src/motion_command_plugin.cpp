#include "executors/business_task_config.hpp"

#include <cmath>

#include <nlohmann/json.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <std_msgs/msg/string.hpp>

#include "app/route_service_future.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
using namespace inspection_task_hub;

namespace {

PluginEventField event_field(std::string identifier, std::string name,
                             std::string type, std::string value) {
  return {std::move(identifier), std::move(name), std::move(type), std::move(value), {}};
}

}  // namespace

class MotionCommandExecutor final : public ITaskExecutor, public ITaskPlugin {
 public:
  std::vector<TaskExecutorRoute> routes() const override;
  void execute(const Event& event, ExecutorContext& context) override;
  void initialize(TaskPluginContext& context) override;
  void poll() override;
  void cancel() override;

 private:
  TaskPluginContext::LogEvent log_;
  TaskPluginContext::ActionEvent publish_;
  TaskPluginContext::ErrorEvent error_;
  TaskPluginContext::TaskResult result_;
  TaskPluginContext::RouteCommandHooks route_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::mutex pending_route_commands_mutex_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_gait_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr speed_limit_client_;
  struct PendingModeCommand {
    Event event;
    std::string command_id;
    bool confirmed = false, timeout_reported = false;
    RouteServiceFuture<rcl_interfaces::srv::SetParametersAtomically> future;
    std::chrono::steady_clock::time_point deadline;
  };
  std::map<std::string, rclcpp::Client<rcl_interfaces::srv::SetParametersAtomically>::SharedPtr> mode_clients_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> mode_state_subs_;
  std::chrono::steady_clock::time_point next_mode_cleanup_attempt_{};
  struct PendingSpeedCommand {
    Event event;
    std::string command_id;
    struct Confirmation {
      double speed_limit_mps;
      double effective_limit_mps;
    };
    std::optional<Confirmation> confirmation;
    RouteServiceFuture<rcl_interfaces::srv::SetParametersAtomically> future;
    std::chrono::steady_clock::time_point deadline;
    bool timeout_reported = false;
  };
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr speed_limit_state_sub_;
  std::chrono::steady_clock::time_point next_speed_cleanup_attempt_{};
  struct PendingGaitCommand {
    Event event;
    RouteServiceFuture<rcl_interfaces::srv::SetParameters> future;
    std::chrono::steady_clock::time_point deadline;
    bool timeout_reported = false;
  };
  std::optional<PendingModeCommand> pending_mode_;
  std::optional<PendingSpeedCommand> pending_speed_;
  std::optional<PendingGaitCommand> pending_gait_;

  void send_mode_command(const Event& event);
  void poll_mode_command();
  void on_mode_state(const std::string& kind, const std_msgs::msg::String& message);
  void send_set_speed_limit_command(const Event& event);
  void poll_set_speed_limit_command();
  void on_speed_limit_state(std_msgs::msg::String::ConstSharedPtr message);
  void send_set_gait_command(const Event& event);
  void poll_set_gait_command();
  void on_execute_set_gait_task(const Event& event);
};

std::vector<TaskExecutorRoute> MotionCommandExecutor::routes() const {
  return {{"set_perception_mode", "execute_mode_task"},
          {"set_obstacle_policy", "execute_mode_task"},
          {"set_speed_limit", "execute_set_speed_limit_task"},
          {"set_gait", "execute_set_gait_task"}};
}

void MotionCommandExecutor::execute(const Event& event, ExecutorContext&) {
  if (event.event_type == "execute_mode_task") send_mode_command(event);
  else if (event.event_type == "execute_set_speed_limit_task") send_set_speed_limit_command(event);
  else if (event.event_type == "execute_set_gait_task") on_execute_set_gait_task(event);
}

void MotionCommandExecutor::initialize(TaskPluginContext& context) {
  auto& node = context.node();
  log_ = context.log_event_callback();
  publish_ = context.action_event_callback();
  error_ = context.error_event_callback();
  result_ = context.task_result_callback();
  route_ = context.route_command_hooks();
  group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto set_gait_service_resolved = node.get_parameter("set_gait_service_name").as_string();
  if (set_gait_service_resolved.rfind("~/", 0) == 0) {
    set_gait_service_resolved = std::string("/") + node.get_name() + "/" +
        set_gait_service_resolved.substr(2);
  }
  if (!set_gait_service_resolved.empty()) {
    set_gait_client_ = node.create_client<rcl_interfaces::srv::SetParameters>(
        set_gait_service_resolved, rclcpp::ServicesQoS(), group_);
  }
  for (const std::string kind : {"set_perception_mode", "set_obstacle_policy"}) {
    const std::string endpoint = kind == "set_perception_mode" ? "/perception/set_mode" : "/navigation/set_obstacle_policy";
    const std::string topic = kind == "set_perception_mode" ? "/perception/mode_state" : "/navigation/obstacle_policy_state";
    mode_clients_[kind] = node.create_client<rcl_interfaces::srv::SetParametersAtomically>(
        endpoint, rclcpp::ServicesQoS(), group_);
    mode_state_subs_.push_back(node.create_subscription<std_msgs::msg::String>(
        topic, rclcpp::QoS(1).reliable().transient_local(),
        [this, kind](std_msgs::msg::String::ConstSharedPtr message) { on_mode_state(kind, *message); }));
  }
  speed_limit_client_ = node.create_client<rcl_interfaces::srv::SetParametersAtomically>(
      "/navigation/set_speed_limit", rclcpp::ServicesQoS(), group_);
  speed_limit_state_sub_ = node.create_subscription<std_msgs::msg::String>(
      "/navigation/speed_limit_state", rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr message) { on_speed_limit_state(message); });
  register_motion_config([&context](const auto& type, auto parser, auto options) {
    context.register_config(type, std::move(parser), std::move(options));
  });
  context.register_executor(*this);
}

void MotionCommandExecutor::poll() {
  poll_mode_command();
  poll_set_speed_limit_command();
  poll_set_gait_command();
}

void MotionCommandExecutor::cancel() {
  std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
  pending_mode_.reset();
  pending_speed_.reset();
  pending_gait_.reset();
  next_mode_cleanup_attempt_ = {};
  next_speed_cleanup_attempt_ = {};
}

void MotionCommandExecutor::on_execute_set_gait_task(const Event& event) {
  if (!rclcpp::ok()) {
    return;
  }

  const std::string& gait = std::any_cast<const SetGaitTaskConfig&>(event.plugin_payload).gait;
  log_("ACTION_TX", "SetGait goal: " + std::string("task_id=" + std::to_string(event.task_id) + ", gait=" + gait));
  send_set_gait_command(event);
}

void MotionCommandExecutor::send_mode_command(const Event& event) {
  try {
    const auto client = mode_clients_.at(event.mode_action);
    if (!client->service_is_ready()) {
      result_(event, false, "Mode service unavailable");
      return;
    }
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (pending_mode_) throw std::runtime_error("previous mode command has not settled");
    PendingModeCommand command;
    command.event = event;
    command.command_id = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
        ":" + std::to_string(event.mode_request_id);
    auto request = std::make_shared<rcl_interfaces::srv::SetParametersAtomically::Request>();
    request->parameters = {
        rclcpp::Parameter(event.mode_action == "set_perception_mode" ? "mode" : "policy", event.mode_value).to_parameter_msg(),
        rclcpp::Parameter("command_id", command.command_id).to_parameter_msg()};
    command.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(event.timeout_seconds);
    command.future = RouteServiceFuture<rcl_interfaces::srv::SetParametersAtomically>(client, request);
    pending_mode_ = std::move(command);
  } catch (const std::exception& error) {
    result_(event, false, error.what());
  }
}
void MotionCommandExecutor::on_mode_state(const std::string& kind, const std_msgs::msg::String& message) {
  try {
    const auto state = nlohmann::json::parse(message.data);
    const auto key = kind == "set_perception_mode" ? "mode" : "policy";
    if (!state.is_object() || !state.contains("schema_version") || !state["schema_version"].is_number_integer() ||
        state["schema_version"] != 1 || !state.contains("command_id") || !state["command_id"].is_string() ||
        !state.contains(key) || !state[key].is_string()) return;
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (pending_mode_ && pending_mode_->event.mode_action == kind &&
        state["command_id"] == pending_mode_->command_id &&
        state[key] == pending_mode_->event.mode_value) pending_mode_->confirmed = true;
  } catch (const std::exception&) {}
}
void MotionCommandExecutor::poll_mode_command() {
  std::optional<PendingModeCommand> completed;
  std::optional<Event> timed_out;
  bool pending = false;
  {
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (pending_mode_) {
      auto& command = *pending_mode_;
      bool settled = false;
      if (command.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
          auto response = command.future.get();
          settled = !response || !response->result.successful || command.confirmed;
        } catch (const std::exception&) { settled = true; }
      }
      if (settled) { completed = std::move(command); pending_mode_.reset(); }
      else {
        pending = true;
        if (!command.timeout_reported && std::chrono::steady_clock::now() >= command.deadline) {
          command.timeout_reported = true;
          timed_out = command.event;
        }
      }
    }
  }
  if (timed_out) {
    route_.suspend_until_result(*timed_out);
    if (!timed_out->mode_cleanup && route_.route_state() == RouteStateEnum::PAUSED) {
      route_.publish_route_paused();
      error_(*timed_out, timed_out->mode_action + ".timeout", "模式设置结果未知", "Waiting for response and matching state");
    }
  }
  if (completed) {
    bool success = false;
    std::string reason;
    try {
      const auto response = completed->future.get();
      success = response && response->result.successful && completed->confirmed;
      reason = response ? response->result.reason : "Mode service returned no response";
    } catch (const std::exception& error) { reason = error.what(); }
    const auto& event = completed->event;
    const auto route_state = route_.route_state();
    if (!event.mode_cleanup && !event.mode_initialization &&
        (route_state == RouteStateEnum::RUNNING || route_state == RouteStateEnum::PAUSED)) {
      if (success) publish_(event, event.mode_action + ".complete", "模式设置完成", "info",
          {event_field("task_id", "动作ID", "integer", std::to_string(event.task_id)),
           event_field("waypoint_id", "航点ID", "integer", std::to_string(event.waypoint_id)),
           event_field(event.mode_action == "set_perception_mode" ? "mode" : "policy",
               "生效设置", "string", event.mode_value)});
      else error_(event, event.mode_action + ".error", "模式设置失败", reason);
    }
    result_(event, success, reason);
  }
  if (!pending && std::chrono::steady_clock::now() >= next_mode_cleanup_attempt_) {
    if (const auto cleanup = route_.take_cleanup(RouteCommandResource::Mode)) {
      next_mode_cleanup_attempt_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      send_mode_command(*cleanup);
    }
  }
}

void MotionCommandExecutor::send_set_speed_limit_command(const Event& event) {
  auto fail = [this, &event](const std::string& reason) {
    if (!event.speed_limit_cleanup)
      error_(event, "set_speed_limit.error", "限速设置失败", reason);
    result_(event, false, reason);
  };
  if (!speed_limit_client_->service_is_ready()) {
    fail("Speed limit service unavailable");
    return;
  }
  log_("ACTION_TX", "SetSpeedLimit goal: task_id=" + std::to_string(event.task_id) +
      ", speed_limit_mps=" + std::to_string(event.speed_limit_mps));
  auto request = std::make_shared<rcl_interfaces::srv::SetParametersAtomically::Request>();
  // Task reset restores the route's initial value, already resolved by the coordinator.
  try {
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    PendingSpeedCommand pending;
    pending.event = event;
    pending.command_id = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
        ":" + std::to_string(event.speed_request_id);
    request->parameters = {
        rclcpp::Parameter("reset", event.speed_limit_cleanup || event.speed_limit_mps == 0.0).to_parameter_msg(),
        rclcpp::Parameter("speed_limit_mps", event.speed_limit_mps).to_parameter_msg(),
        rclcpp::Parameter("command_id", pending.command_id).to_parameter_msg()};
    pending.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(event.timeout_seconds);
    pending.future = RouteServiceFuture<rcl_interfaces::srv::SetParametersAtomically>(speed_limit_client_, request);
    pending_speed_ = std::move(pending);
  } catch (const std::exception& error) {
    fail(error.what());
  }
}

void MotionCommandExecutor::on_speed_limit_state(const std_msgs::msg::String::ConstSharedPtr message) {
  try {
    const auto state = nlohmann::json::parse(message->data);
    if (!state.at("schema_version").is_number_integer() || state.at("schema_version") != 1 ||
        !state.at("command_id").is_string() || !state.at("speed_limit_mps").is_number() ||
        !state.at("effective_limit_mps").is_number()) return;
    const double speed = state.at("speed_limit_mps").get<double>();
    const double effective = state.at("effective_limit_mps").get<double>();
    if (!std::isfinite(speed) || speed < 0.0 || !std::isfinite(effective) || effective <= 0.0 ||
        (speed > 0.0 && effective > speed + 1e-9)) return;
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (pending_speed_ && state.at("command_id").get<std::string>() == pending_speed_->command_id &&
        speed == pending_speed_->event.speed_limit_mps)
      pending_speed_->confirmation = PendingSpeedCommand::Confirmation{speed, effective};
  } catch (const nlohmann::json::exception&) {
    // Invalid or unrelated state must never confirm a pending command.
  }
}

void MotionCommandExecutor::poll_set_speed_limit_command() {
  std::optional<PendingSpeedCommand> completed;
  std::optional<Event> timed_out;
  bool pending = false;
  {
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (pending_speed_) {
      auto& command = *pending_speed_;
      bool settled = false;
      if (command.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
          const auto response = command.future.get();
          settled = !response || !response->result.successful || command.confirmation.has_value();
        } catch (const std::exception&) { settled = true; }
      }
      if (settled) {
        completed = std::move(pending_speed_);
        pending_speed_.reset();
      } else {
        pending = true;
        if (!command.timeout_reported && std::chrono::steady_clock::now() >= command.deadline) {
          command.timeout_reported = true;
          timed_out = command.event;
        }
      }
    }
  }
  if (timed_out) {
    route_.suspend_until_result(*timed_out);
    if (!timed_out->speed_limit_cleanup && route_.route_state() == RouteStateEnum::PAUSED) {
      route_.publish_route_paused();
      error_(*timed_out, "set_speed_limit.timeout", "限速设置结果未知",
                                   "Navigation is blocked until the service result and matching state arrive");
    }
  }
  if (completed) {
    bool success = false;
    std::string reason;
    try {
      const auto response = completed->future.get();
      success = response && response->result.successful && completed->confirmation.has_value();
      reason = response ? response->result.reason : "Speed limit service returned no response";
      const auto state = route_.route_state();
      if (!completed->event.speed_limit_cleanup &&
          (state == RouteStateEnum::RUNNING || state == RouteStateEnum::PAUSED)) {
        if (success) publish_(completed->event, "set_speed_limit.complete", "限速设置完成", "info",
            {event_field("task_id", "动作ID", "integer", std::to_string(completed->event.task_id)),
             event_field("waypoint_id", "航点ID", "integer", std::to_string(completed->event.waypoint_id)),
             event_field("reset", "恢复初始限速", "boolean", completed->event.speed_limit_reset ? "true" : "false"),
             event_field("speed_limit_mps", "目标限速", "number", std::to_string(completed->confirmation->speed_limit_mps)),
             event_field("effective_limit_mps", "生效上限", "number", std::to_string(completed->confirmation->effective_limit_mps))});
        else error_(completed->event, "set_speed_limit.error", "限速设置失败", reason);
      }
    } catch (const std::exception& error) { reason = error.what(); }
    log_("ACTION_RX", "SetSpeedLimit event: task_id=" + std::to_string(completed->event.task_id) +
        ", success=" + (success ? "true" : "false") + ", reason=" + reason);
    result_(completed->event, success, reason);
  }
  if (!pending && std::chrono::steady_clock::now() >= next_speed_cleanup_attempt_) {
    if (const auto cleanup = route_.take_cleanup(RouteCommandResource::SpeedLimit)) {
      next_speed_cleanup_attempt_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      send_set_speed_limit_command(*cleanup);
    }
  }
}

void MotionCommandExecutor::send_set_gait_command(const Event& event) {
  if (!set_gait_client_ || !set_gait_client_->service_is_ready()) {
    result_(event, false,
                                    "Set gait service unavailable");
    return;
  }
  const auto& gait = std::any_cast<const SetGaitTaskConfig&>(event.plugin_payload).gait;
  auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  rcl_interfaces::msg::Parameter parameter;
  parameter.name = "gait";
  parameter.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  parameter.value.string_value = gait;
  request->parameters.push_back(parameter);
  try {
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    PendingGaitCommand pending;
    pending.event = event;
    pending.deadline = std::chrono::steady_clock::now() +
        std::chrono::seconds(std::max(1U, event.timeout_seconds));
    pending.future = RouteServiceFuture<rcl_interfaces::srv::SetParameters>(set_gait_client_, request);
    pending_gait_ = std::move(pending);
    log_("SERVICE_TX", "SetParameters set_gait request sent: gait=" + gait);
  } catch (const std::exception& exc) {
    result_(event, false, exc.what());
  }
}

void MotionCommandExecutor::poll_set_gait_command() {
  std::optional<PendingGaitCommand> completed;
  std::optional<Event> timed_out;
  {
    std::lock_guard<std::mutex> lock(pending_route_commands_mutex_);
    if (!pending_gait_) return;
    auto& pending = *pending_gait_;
    if (pending.future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      completed = std::move(pending_gait_);
      pending_gait_.reset();
    } else if (!pending.timeout_reported && std::chrono::steady_clock::now() >= pending.deadline) {
      pending.timeout_reported = true;
      timed_out = pending.event;
    }
  }
  // Do not hold the ROS request mutex while entering the coordinator.
  if (timed_out) {
    route_.suspend_until_result(*timed_out);
    log_("SERVICE_RX", "Set gait timed out; waiting for late result, gait=" + std::any_cast<const SetGaitTaskConfig&>(timed_out->plugin_payload).gait);
    if (route_.route_state() == RouteStateEnum::PAUSED) {
      route_.publish_route_paused();
      error_(*timed_out, "set_gait.timeout", "步态切换结果未知",
                                   "Service response timeout; navigation remains blocked");
    }
  }
  if (!completed) return;
  bool success = false;
  std::string reason;
  try {
    const auto response = completed->future.get();
    if (response && response->results.size() == 1) {
      success = response->results.front().successful;
      reason = response->results.front().reason;
    } else {
      reason = "Set gait response must contain exactly one result";
    }
  } catch (const std::exception& exc) {
    reason = exc.what();
  }
  const auto& event = completed->event;
  const auto& gait = std::any_cast<const SetGaitTaskConfig&>(event.plugin_payload).gait;
  log_("ACTION_RX", "SetGait event: result task_id=" + std::to_string(event.task_id) +
      ", gait=" + gait + ", success=" + (success ? "true" : "false") + ", reason=" + reason);
  if (route_.route_state() == RouteStateEnum::RUNNING ||
      route_.route_state() == RouteStateEnum::PAUSED) {
    if (success) {
      publish_(event, "set_gait.complete", "步态切换完成", "info",
          {event_field("task_id", "动作ID", "integer", std::to_string(event.task_id)),
           event_field("waypoint_id", "航点ID", "integer", std::to_string(event.waypoint_id)),
           event_field("gait", "目标步态", "text", gait)});
    }
    else error_(event, "set_gait.error", "步态切换失败", reason);
  }
  result_(event, success, reason);
}

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::MotionCommandExecutor, inspection_task_hub::ITaskPlugin)
