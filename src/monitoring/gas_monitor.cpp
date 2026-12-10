#include "monitoring/gas_monitor.hpp"

#include <chrono>

namespace inspection_task_hub {

GasMonitor::GasMonitor(rclcpp::Node* node, const std::string& prefix, double service_timeout)
    : node_(node), prefix_(prefix), service_timeout_(service_timeout) {

  if (!node_) {
    RCLCPP_ERROR(rclcpp::get_logger("GasMonitor"), "Node pointer is null");
    return;
  }

  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  start_client_ = node_->create_client<std_srvs::srv::Trigger>(
      prefix_ + "/start", rclcpp::ServicesQoS(), callback_group_);
  stop_client_ = node_->create_client<std_srvs::srv::Trigger>(
      prefix_ + "/stop", rclcpp::ServicesQoS(), callback_group_);

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  status_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
      prefix_ + "/status", 10,
      [this](const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
        this->on_status_message(msg);
      }, options);
}

bool GasMonitor::start() {
  return start_once() == StartResult::SUCCESS;
}

GasMonitor::StartResult GasMonitor::start_once() {
  if (!node_ || !start_client_) {
    RCLCPP_ERROR(rclcpp::get_logger("GasMonitor"), "GasMonitor: node or start_client is null");
    return StartResult::FAILURE;
  }

  if (!start_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: service %s/start unavailable", prefix_.c_str());
    return StartResult::FAILURE;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = start_client_->async_send_request(req);

  auto timeout = std::chrono::duration<double>(service_timeout_);
  if (future.wait_for(timeout) != std::future_status::ready) {
    start_client_->remove_pending_request(future);
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: service %s/start timeout", prefix_.c_str());
    return StartResult::TIMEOUT;
  }

  const auto resp = future.get();
  if (resp && resp->success) {
    started_ = true;
    RCLCPP_INFO(node_->get_logger(),
                "GasMonitor: %s/start success=true, message=%s",
                prefix_.c_str(), resp->message.c_str());
    return StartResult::SUCCESS;
  }

  started_ = false;
  const std::string response_message = resp ? resp->message : "empty response";
  RCLCPP_WARN(node_->get_logger(),
              "GasMonitor: %s/start success=false, message=%s",
              prefix_.c_str(), response_message.c_str());
  return StartResult::FAILURE;
}

bool GasMonitor::start_with_retry(size_t max_attempts) {
  if (max_attempts == 0) {
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: max_attempts is 0, skip start");
    return false;
  }

  for (size_t attempt = 1; attempt <= max_attempts; ++attempt) {
    const auto result = start_once();
    if (result == StartResult::SUCCESS) {
      if (attempt > 1) {
        RCLCPP_INFO(node_->get_logger(),
                    "GasMonitor: %s/start succeeded on retry %zu/%zu",
                    prefix_.c_str(), attempt, max_attempts);
      }
      return true;
    }

    // A client timeout does not cancel the server's ongoing startup probe.
    if (result == StartResult::TIMEOUT) {
      RCLCPP_WARN(node_->get_logger(),
                  "GasMonitor: %s/start attempt %zu/%zu timed out; skip retries while server may still be starting",
                  prefix_.c_str(), attempt, max_attempts);
      return false;
    }

    RCLCPP_WARN(node_->get_logger(),
                "GasMonitor: %s/start attempt %zu/%zu failed",
                prefix_.c_str(), attempt, max_attempts);
  }

  RCLCPP_ERROR(node_->get_logger(),
               "GasMonitor: %s/start failed after %zu attempts",
               prefix_.c_str(), max_attempts);
  return false;
}

bool GasMonitor::stop() {
  if (!node_ || !stop_client_) {
    RCLCPP_ERROR(rclcpp::get_logger("GasMonitor"), "GasMonitor: node or stop_client is null");
    return false;
  }

  if (!stop_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: service %s/stop unavailable", prefix_.c_str());
    return false;
  }

  auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto future = stop_client_->async_send_request(req);

  auto timeout = std::chrono::duration<double>(service_timeout_);
  if (future.wait_for(timeout) != std::future_status::ready) {
    stop_client_->remove_pending_request(future);
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: service %s/stop timeout", prefix_.c_str());
    return false;
  }

  const auto resp = future.get();
  if (resp && resp->success) {
    started_ = false;
    return true;
  }

  RCLCPP_WARN(node_->get_logger(), "GasMonitor: %s/stop failed: %s",
              prefix_.c_str(), resp ? resp->message.c_str() : "empty response");
  return false;
}

void GasMonitor::set_status_callback(StatusCallback callback) {
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_callback_ = std::move(callback);
}

void GasMonitor::unsubscribe() {
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_callback_ = nullptr;
}

std::optional<GasStatus> GasMonitor::get_latest_status() const {
  std::lock_guard<std::mutex> lock(status_mutex_);
  return latest_status_;
}

void GasMonitor::on_status_message(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
  if (!msg) {
    return;
  }

  GasStatus status;
  std::string error_msg;
  if (!parse_diagnostic_status(*msg, &status, &error_msg)) {
    RCLCPP_WARN(node_->get_logger(), "GasMonitor: failed to parse status: %s", error_msg.c_str());
    return;
  }

  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    latest_status_ = status;
  }

  RCLCPP_DEBUG(node_->get_logger(),
               "GasMonitor: status update - level=%s, name=%s, message=%s",
               level_to_string(status.level),
               status.name.c_str(),
               status.message.c_str());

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
