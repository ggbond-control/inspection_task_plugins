#include <iostream>
#include "executors/media_task_config.hpp"

#include "core/route/route_yaml_utils.hpp"
#include "core/model/event_bus.hpp"

namespace inspection_task_hub::task_config {

using route_yaml::route_boolean;

namespace {
struct CaptureTaskConfig {
  bool use_camera_settings = false;
  bool configured = false;
  std::string mode = "photo";  // "video" or "photo"
  std::string camera_type = "visible";
  uint32_t recording_seconds = 0;
  uint32_t photo_count = 1;
  double photo_interval_seconds = 0.5;
  double focal_length = 35.0;
  double zoom_level = 1.0;
  uint32_t command_timeout_seconds = 5;
};

CaptureTaskConfig& capture_config(TaskDef& task) {
  if (!task.plugin_payload.has_value()) task.plugin_payload.emplace<CaptureTaskConfig>();
  return std::any_cast<CaptureTaskConfig&>(task.plugin_payload);
}
}  // namespace

CameraRouteDefaults camera_route_defaults(const RouteDef& route) {
  const auto entry = route.plugin_config.find("gimbal_config");
  return entry == route.plugin_config.end() ? CameraRouteDefaults{} :
      std::any_cast<const CameraRouteDefaults&>(entry->second);
}

RouteConfigOptions camera_route_options() {
  return {
      [](const YAML::Node& node, RouteDef& route) {
        if (!node) return;
        CameraRouteDefaults defaults;
        if (node["default_camera_type"]) defaults.camera_type = node["default_camera_type"].as<std::string>();
        if (node["default_command_timeout_seconds"]) {
          defaults.command_timeout_seconds = node["default_command_timeout_seconds"].as<uint32_t>();
        }
        if (node["default_timeout_seconds"]) {
          defaults.command_timeout_seconds = node["default_timeout_seconds"].as<uint32_t>();
        }
        if (node["gimbal_mount_offset"]) {
          std::cerr << "Warning: route.gimbal_config.gimbal_mount_offset is deprecated and ignored; "
                    << "use the local device_calibration_file instead (route: " << route.source_path << ")"
                    << std::endl;
        }
        route.plugin_config["gimbal_config"] = std::move(defaults);
      },
      [](const RouteDef& route) {
        const auto defaults = camera_route_defaults(route);
        YAML::Node node;
        node["default_camera_type"] = defaults.camera_type;
        node["default_command_timeout_seconds"] = defaults.command_timeout_seconds;
        return node;
      }};
}

bool uses_camera_settings(const TaskDef& task) {
  if (const auto* capture = std::any_cast<CaptureTaskConfig>(&task.plugin_payload)) {
    return capture->use_camera_settings;
  }
  const auto* algorithm = std::any_cast<AlgorithmTaskConfig>(&task.plugin_payload);
  return algorithm && algorithm->use_camera_settings;
}

void parse_capture(TaskDef& task, const YAML::Node& node, const YAML::Node& data_node) {
  if (task.task_type != "capture" && !node["capture"]) return;
  auto& config = capture_config(task);
  if (task.task_type == "capture") config.configured = true;
  YAML::Node capture_node;
  if (data_node.IsDefined() && data_node.IsMap()) {
    capture_node = data_node;
  } else if (node["capture"] && node["capture"].IsMap()) {
    capture_node = node["capture"];
  }
  if (capture_node.IsDefined() && capture_node.IsMap() && (task.task_type == "capture" || node["capture"])) {
    if (capture_node["mode"]) {
      config.mode = capture_node["mode"].as<std::string>();
    }
    if (capture_node["use_camera_settings"]) {
      config.use_camera_settings = route_boolean(capture_node["use_camera_settings"],
          "capture.data.use_camera_settings");
    }
    if (capture_node["camera_type"]) {
      config.camera_type = capture_node["camera_type"].as<std::string>();
    }
    if (capture_node["recording_seconds"]) {
      config.recording_seconds = capture_node["recording_seconds"].as<uint32_t>();
    }
    if (capture_node["photo_count"]) {
      config.photo_count = capture_node["photo_count"].as<uint32_t>();
    }
    if (capture_node["photo_interval_seconds"]) {
      config.photo_interval_seconds = capture_node["photo_interval_seconds"].as<double>();
    }
    if (capture_node["focal_length"]) {
      config.focal_length = capture_node["focal_length"].as<double>();
    }
    if (capture_node["zoom_level"]) {
      config.zoom_level = capture_node["zoom_level"].as<double>();
    }
    if (capture_node["command_timeout_seconds"]) {
      config.command_timeout_seconds =
          capture_node["command_timeout_seconds"].as<uint32_t>();
    }
    config.configured = true;
  }
}

void parse_capture_alias(TaskDef& task, const YAML::Node& node) {
  auto& config = capture_config(task);
  if (task.task_type == "capture_video") {
    task.task_type = "capture";
    config.mode = "video";
    if (node["recording_seconds"]) {
      config.recording_seconds = node["recording_seconds"].as<uint32_t>();
    }
    config.configured = true;
  } else if (task.task_type == "capture_photo") {
    task.task_type = "capture";
    config.mode = "photo";
    if (node["photo_count"]) {
      config.photo_count = node["photo_count"].as<uint32_t>();
    }
    if (node["photo_interval_seconds"]) {
      config.photo_interval_seconds = node["photo_interval_seconds"].as<double>();
    }
    if (node["focal_length"]) {
      config.focal_length = node["focal_length"].as<double>();
    }
    if (node["zoom_level"]) {
      config.zoom_level = node["zoom_level"].as<double>();
    }
    config.configured = true;
  }

  // Backward compatibility: legacy "photo"/"visual_inspection" now maps to capture-photo.
  if (task.task_type == "photo" || task.task_type == "visual_inspection") {
    task.task_type = "capture";
    config.mode = "photo";
    config.configured = true;
  }
}


TaskConfigOptions capture_config_options() {
  TaskConfigOptions options;
  options.phase = TaskConfigPhase::AfterCamera;
  options.consumes_data = true;
  options.legacy_field = "capture";
  options.execution.result_display_name = "Capture";
  options.execution.event_type = "execute_capture_task";
  options.execution.prepare_session = [](const TaskDef& task, bool start, Event& event) {
    event.event_type = start ? "execute_capture_task" : "execute_multi_waypoint_capture";
    event.message = (start ? "Multi-waypoint capture task " : "Multi-waypoint task ") +
        std::to_string(task.task_id) + (start ? " started, will stop at waypoint " : " stopping at waypoint ") +
        std::to_string(task.end_waypoint_id) + (start ? "" : " command=stop");
    event.recording_seconds = 0;
  };
  options.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef&, Event& event) {
    event.message = "Execute capture task " + std::to_string(task.task_id);
    event.qw = 1.0;
  };
  options.retain_raw_config = false;
  options.apply_defaults = [](TaskDef& task, const RouteDef& route) {
    auto& config = capture_config(task);
    const auto defaults = camera_route_defaults(route);
    config.camera_type = defaults.camera_type;
    config.command_timeout_seconds = defaults.command_timeout_seconds;
  };
  options.validate = [](const TaskDef& task) {
    const auto* config = std::any_cast<CaptureTaskConfig>(&task.plugin_payload);
    if (config && config->use_camera_settings && (task.multi_waypoint || config->mode != "photo")) {
      throw std::runtime_error("use_camera_settings requires a single-point photo or algorithm task");
    }
  };
  options.serialize = [](const TaskDef& task) {
    YAML::Node node(YAML::NodeType::Map);
    const auto* parsed = std::any_cast<CaptureTaskConfig>(&task.plugin_payload);
    if (parsed && parsed->configured) {
      const auto& config = *parsed;
      YAML::Node capture;
      capture["mode"] = config.mode;
      capture["camera_type"] = config.camera_type;
      capture["recording_seconds"] = config.recording_seconds;
      capture["photo_count"] = config.photo_count;
      capture["photo_interval_seconds"] = config.photo_interval_seconds;
      capture["focal_length"] = config.focal_length;
      capture["zoom_level"] = config.zoom_level;
      capture["command_timeout_seconds"] = config.command_timeout_seconds;
      if (config.use_camera_settings) capture["use_camera_settings"] = true;
      node["data"] = capture;
    }
    return node;
  };
  options.prepare_command = [](const TaskDef& task, Event& event) {
    const auto* config = std::any_cast<CaptureTaskConfig>(&task.plugin_payload);
    if (!config) return;
    event.capture_mode = config->mode;
    event.camera_type = config->camera_type;
    if (!task.multi_waypoint) {
      event.message += " mode=" + config->mode;
      event.timeout_seconds = config->command_timeout_seconds;
      event.use_camera_settings = config->use_camera_settings;
    }
    event.recording_seconds = config->recording_seconds;
    event.photo_count = config->photo_count;
    event.photo_interval_seconds = config->photo_interval_seconds;
    event.focal_length = config->focal_length;
    event.zoom_level = config->zoom_level;
  };
  return options;
}

TaskConfigOptions capture_alias_options() {
  auto options = capture_config_options();
  options.phase = TaskConfigPhase::AfterCamera;
  options.consumes_data = false;
  return options;
}

}  // namespace inspection_task_hub::task_config
