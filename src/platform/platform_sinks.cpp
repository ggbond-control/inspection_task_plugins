#include "platform/platform_event_adapter.hpp"
#include "platform/energy_usage_recorder.hpp"
#include "platform/inspection_report_manager.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>

#include <json/json.h>
#include <pluginlib/class_list_macros.hpp>

namespace inspection_task_plugins {
namespace {

using namespace inspection_task_hub;

struct BatteryCapacityInfo {
  double value{0.0};
  std::string unit;
};

BatteryCapacityInfo load_battery_capacity_info(const std::string& configured_path) {
  std::string path = configured_path;
  if (path.empty()) {
    return {};
  }

  std::ifstream input(path);
  Json::Value config;
  Json::CharReaderBuilder builder;
  std::string error;
  if (!input || !Json::parseFromStream(builder, input, &config, &error)) {
    return {};
  }

  if (!config["Battery_RC"].isNumeric() ||
      !config["Battery_RC_unit"].isString()) {
    return {};
  }
  const double value = config["Battery_RC"].asDouble();
  std::string unit = config["Battery_RC_unit"].asString();
  unit.erase(std::remove_if(unit.begin(), unit.end(),
                            [](unsigned char ch) { return std::isspace(ch) != 0; }),
             unit.end());
  std::transform(unit.begin(), unit.end(), unit.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  if (unit == "ah") unit = "Ah";
  if (unit == "wh") unit = "Wh";
  if (!std::isfinite(value) || value <= 0.0 || (unit != "Ah" && unit != "Wh")) {
    return {};
  }
  return {value, unit};
}

// Both sinks use the existing field mappings. Only the ROS publisher adds
// transport correlation fields and filters ordinary streaming results.
class FormattedEventSink : public IPlatformSink {
 public:
  void on_navigation_begin(const NavigationOutputStart& start) override {
    adapter_.publish_navigation_start(start.event);
  }

  void on_event(OutputEventKind kind, const Event& event) override {
    adapter_.emit(kind, event);
  }

  void on_action_event(const Event& event, const std::string& identifier, const std::string& name,
                       const std::string& type, const OutputFields& fields) override {
    adapter_.publish_action_event(event, identifier, name, type, fields);
  }

  void on_error_event(const Event& event, const std::string& identifier, const std::string& name,
                      const std::string& error) override {
    adapter_.publish_error_event(event, identifier, name, error);
  }

  void on_alarm_event(const AlarmEvent& event, uint32_t task_id,
                      const std::vector<std::string>& media, std::optional<bool> abnormal) override {
    adapter_.publish_alarm_triggered(event, task_id, media, abnormal);
  }

  void on_route_failure(const Event& event, const std::string& message,
                        bool navigation_stop_confirmed) override {
    adapter_.publish_route_failure(event, message, navigation_stop_confirmed);
  }

 protected:
  PlatformEventAdapter adapter_;
};

}  // namespace

class PlatformEventsSink : public FormattedEventSink {
 public:
  void initialize(rclcpp::Node& node, const PlatformSinkContext& context) override {
    adapter_.initialize(context);
    adapter_.initialize_publisher(node, "/platform/action_events");
  }
};

class InspectionReportSink : public FormattedEventSink {
 public:
  void initialize(rclcpp::Node& node, const PlatformSinkContext& context) override {
    logger_ = node.get_logger();
    const auto runtime_log_dir = node.get_parameter("runtime_log_directory").as_string();
    node.declare_parameter<bool>("inspection_report_enabled", true);
    node.declare_parameter<std::string>("inspection_report_name", "常规巡检");
    node.declare_parameter<std::string>("inspection_report_device_sn", "unknown");
    node.declare_parameter<std::string>("inspection_report_device_status_path", "");
    // Existing bringup still supplies this parameter; the report now reads the static file.
    node.declare_parameter<double>("inspection_report_battery_capacity_ah", 0.0);
    node.declare_parameter<bool>("inspection_report_copy_local_media", true);
    const auto report_battery_capacity = load_battery_capacity_info(
        node.get_parameter("inspection_report_device_status_path").as_string());
    if (report_battery_capacity.value > 0.0) {
      RCLCPP_INFO(node.get_logger(), "Inspection report battery capacity: %.2f %s",
                  report_battery_capacity.value, report_battery_capacity.unit.c_str());
    } else {
      RCLCPP_WARN(node.get_logger(),
                  "Inspection report battery capacity is unavailable; configure device_status in Bringup");
    }
    inspection_report_manager_.configure(
        node.get_parameter("inspection_report_enabled").as_bool(), runtime_log_dir,
        node.get_parameter("inspection_report_name").as_string(),
        node.get_parameter("inspection_report_device_sn").as_string(),
        report_battery_capacity.value, report_battery_capacity.unit,
        node.get_parameter("inspection_report_copy_local_media").as_bool());
    adapter_.initialize(context,
        [this](const std::string& identifier, const std::string& name, const std::string& type,
               const OutputFields& output) {
          std::vector<InspectionReportField> fields;
          fields.reserve(output.size());
          for (const auto& field : output) fields.push_back({field.identifier, field.value});
          inspection_report_manager_.record_event(identifier, name, type, fields);
        });
  }

  void on_route_begin(const RouteOutputStart& start) override {
    if (inspection_report_manager_.begin_route(
            start.config_path, start.route, start.inspection_id, start.battery_percent)) {
      RCLCPP_INFO(logger_, "Inspection report session: %s", report_directory().c_str());
      inspection_report_manager_.record_event(
          "task.start", "巡检开始", "info",
          {{"message", "Route inspection started"}, {"route_config_path", start.config_path}});
    }
  }

  void on_route_closed(const RouteOutputFinish& finish) override {
    inspection_report_manager_.finish_route(finish.state, finish.battery_percent);
  }

  void on_report_event(const std::string& identifier, const std::string& name,
                       const std::string& type, const ReportFields& input,
                       const std::string& directory) override {
    std::vector<InspectionReportField> fields;
    fields.reserve(input.size());
    for (const auto& [key, value] : input) fields.push_back({key, value});
    inspection_report_manager_.record_event(identifier, name, type, fields,
                                             std::chrono::system_clock::now(), directory);
  }

  void on_algorithm_input(uint32_t waypoint, uint32_t task_id, const std::string& algorithm,
                          const std::string& uri) override {
    adapter_.record_algorithm_input(waypoint, task_id, algorithm, uri);
  }

  bool report_active() const override { return inspection_report_manager_.active(); }
  std::string report_directory() const override {
    return inspection_report_manager_.report_directory();
  }

 private:
  rclcpp::Logger logger_{rclcpp::get_logger("inspection_report")};
  InspectionReportManager inspection_report_manager_;
};

class EnergyUsageSink : public IPlatformSink {
 public:
  void initialize(rclcpp::Node& node, const PlatformSinkContext& context) override {
    navigation_pose_ = context.navigation_pose;
    const auto runtime_log_dir = node.get_parameter("runtime_log_directory").as_string();
    node.declare_parameter<bool>("energy_usage_recording_enabled", true);
    // Kept for deployments that configured the old single JSONL output path.
    node.declare_parameter<std::string>("energy_usage_log_path", "");
    node.declare_parameter<std::string>("energy_usage_route_log_path", "");
    node.declare_parameter<bool>("energy_usage_segment_recording_enabled", false);
    node.declare_parameter<std::string>("energy_usage_segment_log_path", "");
    node.declare_parameter<std::string>("energy_usage_active_checkpoint_path", "");
    const auto energy_usage_recording_enabled = node.get_parameter("energy_usage_recording_enabled").as_bool();
    auto energy_usage_route_log_path = node.get_parameter("energy_usage_route_log_path").as_string();
    if (energy_usage_route_log_path.empty()) {
      energy_usage_route_log_path = node.get_parameter("energy_usage_log_path").as_string();
    }
    if (energy_usage_route_log_path.empty()) {
      energy_usage_route_log_path =
          (std::filesystem::path(runtime_log_dir) / "energy_records" /
           "energy_route_records.jsonl")
              .string();
    }
    const auto energy_usage_segment_recording_enabled = node.get_parameter("energy_usage_segment_recording_enabled").as_bool();
    auto energy_usage_segment_log_path = node.get_parameter("energy_usage_segment_log_path").as_string();
    if (energy_usage_segment_log_path.empty()) {
      energy_usage_segment_log_path =
          (std::filesystem::path(runtime_log_dir) / "energy_records" /
           "energy_segment_records.jsonl")
              .string();
    }
    auto energy_usage_active_checkpoint_path = node.get_parameter("energy_usage_active_checkpoint_path").as_string();
    if (energy_usage_active_checkpoint_path.empty()) {
      energy_usage_active_checkpoint_path =
          (std::filesystem::path(runtime_log_dir) / "energy_records" /
           "energy_route_active.json")
              .string();
    }
    energy_usage_recorder_.configure(
        energy_usage_recording_enabled, energy_usage_route_log_path,
        energy_usage_segment_recording_enabled, energy_usage_segment_log_path,
        energy_usage_active_checkpoint_path);
    if (energy_usage_recording_enabled) {
      RCLCPP_INFO(node.get_logger(), "Energy route records file: %s",
                  energy_usage_route_log_path.c_str());
      if (energy_usage_segment_recording_enabled) {
        RCLCPP_INFO(node.get_logger(), "Energy segment records file: %s",
                    energy_usage_segment_log_path.c_str());
      }
    }
  }

  void on_route_begin(const RouteOutputStart& start) override {
    energy_usage_recorder_.begin_route(start.config_path, start.route, start.battery_percent);
  }

  void on_route_finish(const RouteOutputFinish& finish) override {
    energy_usage_recorder_.finish_route(finish.state, finish.battery_percent);
  }

  void on_navigation_begin(const NavigationOutputStart& start) override {
    energy_usage_recorder_.begin_navigation_segment(
        start.event.waypoint_id, start.target_pose, start.battery_percent, navigation_pose_());
  }

  void on_navigation_finish(const NavigationOutputFinish& finish) override {
    energy_usage_recorder_.finish_navigation_segment(
        finish.waypoint_id, finish.success, finish.battery_percent);
  }

  void on_odometry(const OutputOdometryPose& odometry) override {
    energy_usage_recorder_.update_odometry(odometry.pose);
  }

 private:
  std::function<std::optional<geometry_msgs::msg::Pose>()> navigation_pose_;
  EnergyUsageRecorder energy_usage_recorder_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::PlatformEventsSink, inspection_task_hub::IPlatformSink)
PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::InspectionReportSink, inspection_task_hub::IPlatformSink)
PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::EnergyUsageSink, inspection_task_hub::IPlatformSink)
