#pragma once

#include "monitoring/alarm_status.hpp"

#include <functional>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace inspection_task_hub {

class GasMonitor {
 public:
  using StatusCallback = std::function<void(const GasStatus&)>;

  explicit GasMonitor(
      rclcpp::Node* node,
      const std::string& prefix = "/monitor/gas",
      double service_timeout = 5.0);

  bool start();
  bool start_with_retry(size_t max_attempts = 3);
  bool stop();

  void set_status_callback(StatusCallback callback);
  void unsubscribe();

  std::optional<GasStatus> get_latest_status() const;

  bool is_started() const { return started_; }

 private:
  enum class StartResult { SUCCESS, FAILURE, TIMEOUT };
  StartResult start_once();

  void on_status_message(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg);

  rclcpp::Node* node_;
  std::string prefix_;
  double service_timeout_;
  bool started_{false};

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;

  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_sub_;

  std::optional<GasStatus> latest_status_;
  mutable std::mutex status_mutex_;

  StatusCallback status_callback_;
};

}  // namespace inspection_task_hub
