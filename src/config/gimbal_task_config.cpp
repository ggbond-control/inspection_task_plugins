#include "executors/business_task_config.hpp"
#include "executors/device_calibration.hpp"
#include "executors/media_task_config.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "executors/manual_focus_calibration.hpp"
#include "core/route/route_yaml_utils.hpp"

namespace inspection_task_plugins {

using route_yaml::route_boolean;

void parse_setting(TaskDef& task, const YAML::Node& node, const YAML::Node& data_node) {
  if (!data_node.IsMap() || !task.timeout_seconds || node["end_waypoint_id"]) {
    throw std::runtime_error(task.task_type + " requires data, a positive timeout and a single waypoint");
  }
  auto& setting = task.plugin_payload.emplace<GimbalSetting>();
  if (task.task_type == "set_gimbal_fill_light") {
    if (data_node.size() != 1 || !data_node["enabled"]) {
      throw std::runtime_error(task.task_type + " requires only data.enabled");
    }
    setting.enabled = route_boolean(data_node["enabled"], task.task_type + ".data.enabled");
  } else if (task.task_type == "set_gimbal_brightness") {
    if (data_node.size() != 1 || !data_node["level"] || data_node["level"].Tag() == "!") {
      throw std::runtime_error(task.task_type + " requires only integer data.level");
    }
    setting.level = data_node["level"].as<int>();
    if (setting.level < 0 || setting.level > 100) {
      throw std::runtime_error(task.task_type + " data.level must be in [0, 100]");
    }
  } else {
    setting.mode = data_node["mode"].as<std::string>();
    if (setting.mode == "iris_first" && data_node.size() == 2 && data_node["value"] &&
        data_node["value"].Tag() != "!") {
      setting.value = data_node["value"].as<double>();
      const double raw = setting.value * 100.0;
      if (!std::isfinite(raw) || raw < 1 || raw > std::numeric_limits<int>::max() ||
          std::abs(raw - std::round(raw)) > 1e-6) {
        throw std::runtime_error("set_gimbal_iris data.value must be a positive f-number with at most two decimals");
      }
    } else if (setting.mode != "auto" || data_node.size() != 1) {
      throw std::runtime_error("set_gimbal_iris requires mode auto or mode iris_first with value");
    }
  }
}

void parse_gimbal_pose(TaskDef& task, const YAML::Node& node, const YAML::Node& data_node) {
  // Parse gimbal task pose using normalized format and keep backward compatibility.
  auto* existing = std::any_cast<GimbalTaskConfig>(&task.plugin_payload);
  auto& config = existing ? *existing : task.plugin_payload.emplace<GimbalTaskConfig>();
  YAML::Node gimbal_node;
  if (data_node.IsDefined() && data_node.IsMap()) {
    gimbal_node = data_node;
  } else if (node["gimbal_pose"] && node["gimbal_pose"].IsMap()) {
    gimbal_node = node["gimbal_pose"];
  }
  if (gimbal_node.IsDefined() && gimbal_node.IsMap() && (task.task_type == "gimbal" || node["gimbal_pose"])) {

    if (gimbal_node["command_type"]) {
      config.command_type = gimbal_node["command_type"].as<std::string>();
    }

    // Preferred schema: explicit pan/tilt joints.
    if (gimbal_node["pan_joint"]) {
      config.pan_joint = gimbal_node["pan_joint"].as<double>();
    }
    if (gimbal_node["tilt_joint"]) {
      config.tilt_joint = gimbal_node["tilt_joint"].as<double>();
    }
    if (gimbal_node["zoom_level"]) {
      config.zoom_level = gimbal_node["zoom_level"].as<double>();
    }
    if (gimbal_node["target_position"] && gimbal_node["target_position"].IsSequence() &&
        gimbal_node["target_position"].size() >= 3) {
      config.target_x = gimbal_node["target_position"][0].as<double>();
      config.target_y = gimbal_node["target_position"][1].as<double>();
      config.target_z = gimbal_node["target_position"][2].as<double>();
    }

    // Backward compatibility: previous schema encoded pan/tilt in position[0]/position[1].
    if (gimbal_node["position"]) {
      const auto pos = gimbal_node["position"];
      if (pos.IsSequence() && pos.size() >= 2) {
        config.pan_joint = pos[0].as<double>();
        config.tilt_joint = pos[1].as<double>();
      }
    }

    // Backward compatibility: scalar keys used by some old configs.
    if (gimbal_node["x"]) {
      config.pan_joint = gimbal_node["x"].as<double>();
    }
    if (gimbal_node["y"]) {
      config.tilt_joint = gimbal_node["y"].as<double>();
    }
    if (gimbal_node["target_x"]) {
      config.target_x = gimbal_node["target_x"].as<double>();
    }
    if (gimbal_node["target_y"]) {
      config.target_y = gimbal_node["target_y"].as<double>();
    }
    if (gimbal_node["target_z"]) {
      config.target_z = gimbal_node["target_z"].as<double>();
    }

    if (gimbal_node["target_frame_id"]) {
      config.target_frame_id = gimbal_node["target_frame_id"].as<std::string>();
      if (config.target_frame_id.empty()) {
        throw std::runtime_error("gimbal target_frame_id must not be empty");
      }
    }
    if (config.command_type == "dual_coordinate" &&
        (!std::isfinite(config.target_x) ||
         !std::isfinite(config.target_y) ||
         !std::isfinite(config.target_z))) {
      throw std::runtime_error("gimbal target coordinates must be finite");
    }

    if (gimbal_node["camera_type"]) {
      config.camera_type = gimbal_node["camera_type"].as<std::string>();
    }
    if (gimbal_node["calibration_type"]) {
      config.calibration_type = gimbal_node["calibration_type"].as<std::string>();
    }
    if (gimbal_node["calibration_hint"]) {
      config.calibration_hint = gimbal_node["calibration_hint"].as<std::string>();
    }
    if (gimbal_node["platform_case_id"]) {
      config.platform_case_id = gimbal_node["platform_case_id"].as<std::string>();
    }
    if (gimbal_node["focus"]) {
      throw std::runtime_error(
        "gimbal data.focus is no longer supported; use focus_mode and manual_focus_position");
    }
    if (gimbal_node["focus_mode"] && !gimbal_node["focus_mode"].IsNull()) {
      config.focus_mode = gimbal_node["focus_mode"].as<std::string>();
      if (!config.focus_mode.empty() &&
          config.focus_mode != "center" &&
          config.focus_mode != "foreground" &&
          config.focus_mode != "manual") {
        throw std::runtime_error("gimbal focus_mode must be center, foreground or manual");
      }
    }
    // An absent/null/empty mode disables the entire task focus configuration.
    if (!config.focus_mode.empty() && gimbal_node["manual_focus_position"] &&
        !gimbal_node["manual_focus_position"].IsNull()) {
      const auto position_node = gimbal_node["manual_focus_position"];
      if (!position_node.IsScalar()) {
        throw std::runtime_error("gimbal manual_focus_position must be an integer or empty");
      }
      if (!position_node.Scalar().empty()) {
        const auto position = position_node.as<int64_t>();
        if (position < 0 || position > std::numeric_limits<int32_t>::max()) {
          throw std::runtime_error("gimbal manual_focus_position must be in [0, 2147483647]");
        }
        config.manual_focus_position = static_cast<int32_t>(position);
      }
    }
    if (config.focus_mode == "manual" &&
        config.manual_focus_position == 0) {
      const bool sequence_target = gimbal_node["target_position"] &&
          gimbal_node["target_position"].IsSequence() &&
          gimbal_node["target_position"].size() >= 3;
      const bool scalar_target = gimbal_node["target_x"] && gimbal_node["target_y"];
      if (config.command_type != "dual_coordinate" ||
          (!sequence_target && !scalar_target)) {
        throw std::runtime_error(
            "automatic manual focus requires dual_coordinate and explicit target_position or target_x/target_y");
      }
    }
    if (config.focus_mode != "manual" &&
        config.manual_focus_position != 0) {
      throw std::runtime_error("gimbal manual_focus_position is only valid with focus_mode=manual");
    }
    if (gimbal_node["command_timeout_seconds"]) {
      config.command_timeout_seconds =
          gimbal_node["command_timeout_seconds"].as<uint32_t>();
    }
    if (gimbal_node["timeout_seconds"]) {
      config.command_timeout_seconds = gimbal_node["timeout_seconds"].as<uint32_t>();
    }
  }
}

void validate_task_camera_config(const TaskDef& task, RouteDef::CoordinateType coordinate_type) {
  const auto& focus = std::any_cast<const GimbalTaskConfig&>(task.plugin_payload);
  if (task.task_type == "gimbal" && focus.focus_mode == "manual" &&
      focus.manual_focus_position == 0) {
    if (coordinate_type == RouteDef::CoordinateType::GPS) {
      throw std::runtime_error("automatic manual focus requires metric map coordinates, not GPS");
    }
    const auto calibration_path = ament_index_cpp::get_package_share_directory(
        "inspection_task_plugins") + "/config/manual_focus_calibration.yaml";
    manual_focus_fit(calibration_path, focus.zoom_level);
    // Keep zero as the automatic sentinel; resolve against live odometry
    // for every execution, retry and repeat, without mutating the route.
  }
}

namespace {

constexpr char calibration_key[] = "inspection_task_plugins.gimbal.calibration";

const DeviceCalibration* route_calibration(const RouteDef& route) {
  const auto found = route.plugin_config.find(calibration_key);
  return found == route.plugin_config.end() ? nullptr : std::any_cast<DeviceCalibration>(&found->second);
}

}  // namespace

void prepare_gimbal_calibration(RouteDef& route, std::vector<Event>& notices,
                                const std::function<std::string()>& calibration_path) {
  const bool required = std::any_of(route.waypoints.begin(), route.waypoints.end(), [](const auto& waypoint) {
    return std::any_of(waypoint.tasks.begin(), waypoint.tasks.end(), [](const TaskDef& task) {
      const auto* config = std::any_cast<GimbalTaskConfig>(&task.plugin_payload);
      return config && config->command_type == "dual_coordinate";
    });
  });
  if (!required) return;

  auto calibration = load_device_calibration(calibration_path());
  const auto& offset = calibration.gimbal_mount_offset;
  Event notice{};
  notice.event_type = "device_calibration_loaded";
  notice.level = "INFO";
  notice.message = "Device calibration: path=" + calibration.source_path +
      " version=" + std::to_string(calibration.version) +
      " mount_offset=[" + std::to_string(offset[0]) + "," +
      std::to_string(offset[1]) + "," + std::to_string(offset[2]) + "] meters";
  route.plugin_config.emplace(calibration_key, std::move(calibration));
  notices.push_back(std::move(notice));
}

void register_gimbal_config(const RegisterConfig& add) {
  TaskConfigOptions pose;
  pose.consumes_data = true;
  pose.legacy_field = "gimbal_pose";
  pose.apply_defaults = [](TaskDef& task, const RouteDef& route) {
    auto& config = task.plugin_payload.emplace<GimbalTaskConfig>();
    const auto defaults = task_config::camera_route_defaults(route);
    config.camera_type = defaults.camera_type;
    config.command_timeout_seconds = defaults.command_timeout_seconds;
  };
  pose.validate_in_route = [](const TaskDef& task, const RouteDef& route) {
    validate_task_camera_config(task, route.coordinate_type);
  };
  pose.retain_raw_config = false;
  pose.serialize = [](const TaskDef& task) {
    const auto& config = std::any_cast<const GimbalTaskConfig&>(task.plugin_payload);
    YAML::Node gimbal;
    gimbal["command_type"] = config.command_type;
    gimbal["pan_joint"] = config.pan_joint;
    gimbal["tilt_joint"] = config.tilt_joint;
    gimbal["zoom_level"] = config.zoom_level;
    gimbal["target_frame_id"] = config.target_frame_id;
    gimbal["target_position"] = YAML::Node(YAML::NodeType::Sequence);
    gimbal["target_position"].push_back(config.target_x);
    gimbal["target_position"].push_back(config.target_y);
    gimbal["target_position"].push_back(config.target_z);
    gimbal["camera_type"] = config.camera_type;
    gimbal["calibration_type"] = config.calibration_type;
    gimbal["calibration_hint"] = config.calibration_hint;
    gimbal["platform_case_id"] = config.platform_case_id;
    if (!config.focus_mode.empty()) {
      gimbal["focus_mode"] = config.focus_mode;
      if (config.focus_mode == "manual") {
        gimbal["manual_focus_position"] = config.manual_focus_position;
      }
    }
    gimbal["command_timeout_seconds"] = config.command_timeout_seconds;
    YAML::Node fields;
    fields["data"] = gimbal;
    return fields;
  };
  pose.execution.result_display_name = "Gimbal";
  pose.execution.event_type = "execute_gimbal_task";
  pose.execution.wait_for_readiness = [](const TaskDef& task) {
    return std::any_cast<const GimbalTaskConfig&>(task.plugin_payload).command_type == "dual_coordinate";
  };
  pose.execution.prepare = [](const TaskDef& task, const RouteDef& route, const WaypointDef& waypoint,
                              Event& event) {
    const auto& config = std::any_cast<const GimbalTaskConfig&>(task.plugin_payload);
    event.message = "Execute gimbal task " + std::to_string(task.task_id);
    GimbalCommand command;
    command.config = config;
    command.expected_robot_pose = {waypoint.x, waypoint.y, waypoint.z, waypoint.qx,
                                   waypoint.qy, waypoint.qz, waypoint.qw};
    if (const auto* calibration = route_calibration(route)) {
      command.mount_offset = calibration->gimbal_mount_offset;
    }
    event.timeout_seconds = config.command_timeout_seconds;
    event.platform_case_id = config.platform_case_id;
    event.plugin_payload = std::move(command);
  };
  add("gimbal", parse_gimbal_pose, std::move(pose));

  TaskConfigOptions setting;
  setting.consumes_data = true;
  setting.supports_multi_waypoint = false;
  setting.execution.event_type = "execute_gimbal_setting";
  setting.execution.runtime_timeout = true;
  setting.execution.restart_after_pause = true;
  setting.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef& waypoint,
                                 Event& event) {
    event.frame_id = waypoint.frame_id;
    event.plugin_payload = task.plugin_payload;
  };
  for (const auto* type : {"set_gimbal_fill_light", "set_gimbal_brightness", "set_gimbal_iris"}) {
    add(type, parse_setting, setting);
  }
}

}  // namespace inspection_task_plugins
