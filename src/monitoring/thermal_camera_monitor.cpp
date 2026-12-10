#include "monitoring/thermal_camera_monitor.hpp"

#include <chrono>

namespace inspection_task_hub {

ThermalCameraMonitor::ThermalCameraMonitor(rclcpp::Node* node,
                                           const std::string& prefix,
                                           double service_timeout)
    : node_(node), prefix_(prefix), service_timeout_(service_timeout) {

  if (!node_) {
    RCLCPP_ERROR(rclcpp::get_logger("ThermalCameraMonitor"), "Node pointer is null");
    return;
  }

  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  start_client_ = node_->create_client<std_srvs::srv::Trigger>(
      prefix_ + "/start", rclcpp::ServicesQoS(), callback_group_);
  stop_client_ = node_->create_client<std_srvs::srv::Trigger>(
      prefix_ + "/stop", rclcpp::ServicesQoS(), callback_group_);
  set_parameters_client_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      prefix_ + "/set_parameters", rclcpp::ServicesQoS(), callback_group_);

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  status_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
      prefix_ + "/status", 10,
      [this](const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
        this->on_status_message(msg);
      }, options);
}

bool ThermalCameraMonitor::set_alarm_threshold(double threshold_c, std::string* message) {
  return set_alarm_config("global_threshold", threshold_c, std::nullopt, message);
}

bool ThermalCameraMonitor::set_alarm_config(const std::string& mode,
                                            std::optional<double> global_threshold_c,
                                            std::optional<double> regional_threshold_c,
                                            std::string* message) {
  ThermalAlarmConfig config;
  config.restore_defaults = false;
  config.mode = mode;
  config.global_threshold_c = global_threshold_c;
  config.regional_threshold_c = regional_threshold_c;
  return configure(config, message);
}

bool ThermalCameraMonitor::configure(const ThermalAlarmConfig& config, std::string* message) {
  const auto fail = [&](const std::string& text) {
    if (message) *message = text;
    return false;
  };
  if (!node_ || !set_parameters_client_) return fail("thermal monitor unavailable");
  if (!set_parameters_client_->wait_for_service(std::chrono::seconds(1))) {
    return fail("thermal camera SetParameters service unavailable");
  }
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  std::string token;
  if (config.restore_defaults) {
    req->parameters.push_back(rclcpp::Parameter("restore_defaults", true).to_parameter_msg());
  } else {
    req->parameters.push_back(rclcpp::Parameter("thermal_alarm_mode", config.mode).to_parameter_msg());
    if (config.global_threshold_c) req->parameters.push_back(
        rclcpp::Parameter("alarm_threshold_c", *config.global_threshold_c).to_parameter_msg());
    if (config.regional_threshold_c) req->parameters.push_back(
        rclcpp::Parameter("regional_threshold_c", *config.regional_threshold_c).to_parameter_msg());
    if (config.mode == "selected_region_threshold") {
      if (!config.selected_region_id || !config.selected_region_threshold_c) {
        return fail("missing selected region configuration");
      }
      token = std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
          "_" + std::to_string(++config_sequence_);
      req->parameters.push_back(rclcpp::Parameter("selected_region_id", *config.selected_region_id).to_parameter_msg());
      req->parameters.push_back(rclcpp::Parameter("selected_region_threshold_c", *config.selected_region_threshold_c).to_parameter_msg());
      req->parameters.push_back(rclcpp::Parameter("thermal_config_token", token).to_parameter_msg());
    }
  }
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    latest_status_.reset();
    expected_config_token_ = token;
    expected_region_id_ = config.selected_region_id;
    expected_region_threshold_ = config.selected_region_threshold_c;
  }
  auto future = set_parameters_client_->async_send_request(req);
  if (future.wait_for(std::chrono::duration<double>(service_timeout_)) != std::future_status::ready) {
    set_parameters_client_->remove_pending_request(future);
    return fail("thermal camera SetParameters timeout");
  }
  auto response = future.get();
  if (!response || response->results.size() != req->parameters.size()) return fail("incomplete thermal configuration response");
  for (const auto& result : response->results) {
    if (!result.successful) return fail(result.reason);
  }
  if (!token.empty()) {
    std::unique_lock<std::mutex> lock(status_mutex_);
    if (!status_condition_.wait_for(lock, std::chrono::duration<double>(service_timeout_),
        [&]() {return latest_status_.has_value();})) {
      return fail("no valid sample matching selected region configuration");
    }
  }
  if (message) *message = "thermal alarm configuration applied";
  return true;
}

bool ThermalCameraMonitor::start() {
  const bool was_started = started_;
  if (!node_ || !start_client_) {
    RCLCPP_ERROR(rclcpp::get_logger("ThermalCameraMonitor"), "ThermalCameraMonitor: node or start_client is null");
    return false;
  }

  if (!start_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: service %s/start unavailable", prefix_.c_str());
    return false;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = start_client_->async_send_request(req);

  auto timeout = std::chrono::duration<double>(service_timeout_);
  if (future.wait_for(timeout) != std::future_status::ready) {
    start_client_->remove_pending_request(future);
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: service %s/start timeout", prefix_.c_str());
    return false;
  }

  const auto resp = future.get();
  if (resp && resp->success) {
    started_ = true;
    RCLCPP_INFO(node_->get_logger(),
                "ThermalCameraMonitor: %s/start success=true, message=%s",
                prefix_.c_str(), resp->message.c_str());
    return true;
  }

  // An unsuccessful repeated start does not stop an existing subscription.
  started_ = was_started;
  const std::string response_message = resp ? resp->message : "empty response";
  RCLCPP_WARN(node_->get_logger(),
              "ThermalCameraMonitor: %s/start success=false, message=%s",
              prefix_.c_str(), response_message.c_str());
  return false;
}

bool ThermalCameraMonitor::start_with_retry(size_t max_attempts) {
  if (max_attempts == 0) {
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: max_attempts is 0, skip start");
    return false;
  }

  for (size_t attempt = 1; attempt <= max_attempts; ++attempt) {
    if (start()) {
      if (attempt > 1) {
        RCLCPP_INFO(node_->get_logger(),
                    "ThermalCameraMonitor: %s/start succeeded on retry %zu/%zu",
                    prefix_.c_str(), attempt, max_attempts);
      }
      return true;
    }

    RCLCPP_WARN(node_->get_logger(),
                "ThermalCameraMonitor: %s/start attempt %zu/%zu failed",
                prefix_.c_str(), attempt, max_attempts);
  }

  RCLCPP_ERROR(node_->get_logger(),
               "ThermalCameraMonitor: %s/start failed after %zu attempts",
               prefix_.c_str(), max_attempts);
  return false;
}

bool ThermalCameraMonitor::stop() {
  if (!node_ || !stop_client_) {
    RCLCPP_ERROR(rclcpp::get_logger("ThermalCameraMonitor"), "ThermalCameraMonitor: node or stop_client is null");
    return false;
  }

  if (!stop_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: service %s/stop unavailable", prefix_.c_str());
    return false;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = stop_client_->async_send_request(req);

  auto timeout = std::chrono::duration<double>(service_timeout_);
  if (future.wait_for(timeout) != std::future_status::ready) {
    stop_client_->remove_pending_request(future);
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: service %s/stop timeout", prefix_.c_str());
    return false;
  }

  const auto resp = future.get();
  if (resp && resp->success) {
    started_ = false;
    return true;
  }

  RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: %s/stop failed: %s",
              prefix_.c_str(), resp ? resp->message.c_str() : "empty response");
  return false;
}

void ThermalCameraMonitor::set_status_callback(StatusCallback callback) {
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_callback_ = std::move(callback);
}

void ThermalCameraMonitor::unsubscribe() {
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_callback_ = nullptr;
}

std::optional<ThermalCameraStatus> ThermalCameraMonitor::get_latest_status() const {
  std::lock_guard<std::mutex> lock(status_mutex_);
  return latest_status_;
}

void ThermalCameraMonitor::on_status_message(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
  if (!msg) {
    return;
  }

  // 只有在监控被显式启动后才处理状态消息
  if (!started_) {
    return;
  }

  ThermalCameraStatus status;
  std::string error_msg;
  if (!parse_thermal_camera_status(*msg, &status, &error_msg)) {
    RCLCPP_WARN(node_->get_logger(), "ThermalCameraMonitor: failed to parse status: %s", error_msg.c_str());
    return;
  }

  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (!expected_config_token_.empty() &&
        (status.config_token != expected_config_token_ ||
         status.mode != "selected_region_threshold" || !status.selected_region_valid ||
         !std::isfinite(status.temperature_c) ||
         status.selected_region_id != expected_region_id_ ||
         !expected_region_threshold_ || !std::isfinite(status.selected_region_threshold_c) ||
         std::abs(status.selected_region_threshold_c - *expected_region_threshold_) > 0.001)) {
      return;
    }
    latest_status_ = status;
    status_condition_.notify_all();
  }

  RCLCPP_DEBUG(node_->get_logger(),
               "ThermalCameraMonitor: status update - level=%d, name=%s, message=%s, alarm_active=%s",
               status.level,
               status.name.c_str(),
               status.message.c_str(),
               status.alarm_active ? "true" : "false");

  StatusCallback callback;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    callback = status_callback_;
  }

  if (callback) {
    callback(status);
  }
}

}  // namespace inspection_task_hub
