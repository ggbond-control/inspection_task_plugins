#pragma once

#include "monitoring/thermal_camera_status.hpp"
#include "monitoring/thermal_alarm_config.hpp"

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

namespace inspection_task_hub {

class ThermalCameraMonitor {
 public:
  using StatusCallback = std::function<void(const ThermalCameraStatus&)>;

  explicit ThermalCameraMonitor(
      rclcpp::Node* node,
      const std::string& prefix = "/monitor/thermal_camera",
      double service_timeout = 5.0);

  bool start();
  bool start_with_retry(size_t max_attempts = 3);
  bool stop();
  bool set_alarm_threshold(double threshold_c, std::string* message = nullptr);
  bool set_alarm_config(const std::string& mode,
                        std::optional<double> global_threshold_c,
                        std::optional<double> regional_threshold_c,
                        std::string* message = nullptr);

  bool configure(const ThermalAlarmConfig& config, std::string* message = nullptr);

  void set_status_callback(StatusCallback callback);
  void unsubscribe();

  std::optional<ThermalCameraStatus> get_latest_status() const;

  bool is_started() const { return started_; }

 private:
  void on_status_message(const diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg);

  rclcpp::Node* node_;
  std::string prefix_;
  double service_timeout_;
  std::atomic<bool> started_{false};

  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_parameters_client_;

  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_sub_;

  std::optional<ThermalCameraStatus> latest_status_;
  mutable std::mutex status_mutex_;

  StatusCallback status_callback_;
  std::condition_variable status_condition_;
  std::string expected_config_token_;
  std::optional<int> expected_region_id_;
  std::optional<double> expected_region_threshold_;
  uint64_t config_sequence_{0};
};

}  // namespace inspection_task_hub
