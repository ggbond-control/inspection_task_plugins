#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <inspection_sensor_sdk/sensor_contract.hpp>
#include <nlohmann/json.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {

struct GenericSensorSpec {
  std::string id;
  std::string name;
  std::string prefix;
  std::string property_key;
  std::string task_type;
  uint8_t alarm_level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  double property_timeout_sec = 15.0;
  std::string offline_property_json;
  bool register_health = false;
  bool requires_rearm = true;
  bool require_descriptor = true;
};

struct DescriptorState {
  std::mutex mutex;
  std::condition_variable cv;
  bool received = false;
  bool valid = false;
  std::string error;
  inspection_sensor_sdk::DescriptorValidationResult info;
};

// Parse and validate the generic_sensors_json parameter payload.
// Throws std::invalid_argument on malformed JSON or invalid field values.
std::vector<GenericSensorSpec> parse_generic_sensors_json(const std::string& json_text);

// Convert a YAML node (map, sequence, scalar, or null) to nlohmann::json.
nlohmann::json yaml_to_json(const YAML::Node& node);

// Normalize a ROS topic/service prefix by stripping trailing slashes.
std::string normalize_sensor_prefix(const std::string& prefix);

class GenericSensorMonitor final : public inspection_task_hub::IMonitor {
 public:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  using Trigger = std_srvs::srv::Trigger;
  using SetParameters = rcl_interfaces::srv::SetParameters;

  GenericSensorMonitor(
      rclcpp::Node& node,
      rclcpp::CallbackGroup::SharedPtr callback_group,
      inspection_task_hub::TaskPluginContext::LogEvent log_event,
      std::chrono::milliseconds service_timeout,
      std::map<std::string, GenericSensorSpec> sensors,
      std::optional<GenericSensorSpec> fixed_sensor = std::nullopt,
      std::map<std::string, std::shared_ptr<DescriptorState>> descriptors = {});

  bool start(const inspection_task_hub::Event& command, ReportSample report) override;
  bool stop() override;

 private:
  rclcpp::Client<Trigger>::SharedPtr get_trigger_client(const std::string& service_name);
  rclcpp::Client<SetParameters>::SharedPtr get_params_client(const std::string& service_name);
  bool set_parameter(const std::string& prefix,
                     const rcl_interfaces::msg::Parameter& parameter,
                     bool log_as_error);

  rclcpp::Node& node_;
  rclcpp::Logger logger_;
  rclcpp::CallbackGroup::SharedPtr group_;
  inspection_task_hub::TaskPluginContext::LogEvent log_;
  std::chrono::milliseconds service_timeout_;
  std::map<std::string, GenericSensorSpec> sensors_;
  std::optional<GenericSensorSpec> fixed_sensor_;
  std::map<std::string, std::shared_ptr<DescriptorState>> descriptors_;

  std::mutex mutex_;
  std::string active_prefix_;
  bool config_applied_ = false;
  rclcpp::Subscription<Status>::SharedPtr subscription_;
  std::map<std::string, rclcpp::Client<Trigger>::SharedPtr> trigger_clients_;
  std::map<std::string, rclcpp::Client<SetParameters>::SharedPtr> param_clients_;
};

class GenericSensorPlugin final : public inspection_task_hub::ITaskPlugin {
 public:
  void initialize(inspection_task_hub::TaskPluginContext& context) override;

 private:
  struct PropertyEntry {
    std::mutex mutex;
    std::string value;
    std::chrono::steady_clock::time_point updated{};
    bool has_value = false;
    std::chrono::duration<double> timeout{};
    std::string offline_json;
  };

  struct HealthState {
    std::mutex mutex;
    bool has_status = false;
    bool status_healthy = false;
  };

  std::vector<std::shared_ptr<PropertyEntry>> property_entries_;
  std::vector<std::shared_ptr<DescriptorState>> descriptor_states_;
  std::vector<std::shared_ptr<HealthState>> health_states_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> property_subscriptions_;
  std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> descriptor_subscriptions_;
  std::vector<rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr>
      health_subscriptions_;
};

}  // namespace inspection_task_plugins
