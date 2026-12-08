#include <algorithm>
#include <chrono>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
using namespace inspection_task_hub;

namespace {

class LightController {
 public:
  explicit LightController(rclcpp::Node* node,
                           const std::string& service_name = "/light_manager/set_parameters");

  bool start_alarm_light(const AlarmLightCommand& command);
  bool stop_alarm_light();

 private:
  bool call_set_parameters(const std::vector<rclcpp::Parameter>& parameters,
                           const std::string& operation);

  rclcpp::Node* node_;
  std::string service_name_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr client_;
};

int clamp_blink_period_ms(int blink_period_ms) {
  return std::max(100, std::min(blink_period_ms, 5000));
}

LightController::LightController(rclcpp::Node* node, const std::string& service_name)
    : node_(node), service_name_(service_name) {
  if (!node_) {
    RCLCPP_ERROR(rclcpp::get_logger("LightController"), "Node pointer is null");
    return;
  }

  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  client_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      service_name_, rclcpp::ServicesQoS(), callback_group_);
}

bool LightController::start_alarm_light(const AlarmLightCommand& command) {
  return call_set_parameters(
      {
          rclcpp::Parameter("enable", true),
          rclcpp::Parameter("light_color", command.color),
          rclcpp::Parameter("light_mode", command.mode),
          rclcpp::Parameter("blink_period_ms", clamp_blink_period_ms(command.blink_period_ms)),
      },
      "start_alarm_light");
}

bool LightController::stop_alarm_light() {
  return call_set_parameters({rclcpp::Parameter("enable", false)}, "stop_alarm_light");
}

bool LightController::call_set_parameters(const std::vector<rclcpp::Parameter>& parameters,
                                          const std::string& operation) {
  if (!node_ || !client_) {
    RCLCPP_ERROR(rclcpp::get_logger("LightController"), "LightController: node or client is null");
    return false;
  }

  if (!client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "LightController: service %s unavailable", service_name_.c_str());
    return false;
  }

  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.reserve(parameters.size());
  for (const auto& parameter : parameters) {
    req->parameters.push_back(parameter.to_parameter_msg());
  }

  auto future = client_->async_send_request(req);
  if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_WARN(node_->get_logger(), "LightController: service %s timeout", service_name_.c_str());
    return false;
  }

  const auto resp = future.get();
  if (resp->results.empty()) {
    RCLCPP_WARN(node_->get_logger(), "LightController: %s failed, empty response", operation.c_str());
    return false;
  }

  for (const auto& result : resp->results) {
    if (!result.successful) {
      RCLCPP_WARN(node_->get_logger(),
                  "LightController: %s failed: %s",
                  operation.c_str(),
                  result.reason.c_str());
      return false;
    }
  }
  return true;
}

}  // namespace

class AlarmLightPlugin final : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& context) override {
    controller_ = std::make_unique<LightController>(&context.node());
    context.register_alarm_light({
        [this](const AlarmLightCommand& command) { return controller_->start_alarm_light(command); },
        [this]() { return controller_->stop_alarm_light(); }});
  }

 private:
  std::unique_ptr<LightController> controller_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::AlarmLightPlugin, inspection_task_hub::ITaskPlugin)
