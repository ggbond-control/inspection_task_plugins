#include "executors/business_task_config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>
#include <stdexcept>

#include "core/route/route_yaml_utils.hpp"
#include "rclcpp/rclcpp.hpp"

namespace inspection_task_plugins {

using route_yaml::route_boolean;

void parse_mode(TaskDef& task, const YAML::Node& node, const YAML::Node&) {
  auto& config = task.plugin_payload.emplace<SetModeTaskConfig>();
  const auto key = task.task_type == "set_perception_mode" ? "mode" : "policy";
  if (node["reset"]) config.reset = route_boolean(node["reset"], task.task_type + ".reset");
  if (config.reset) {
    if (node[key].IsDefined()) throw std::runtime_error(task.task_type + ": reset and value are mutually exclusive");
  } else {
    if (!node[key] || !node[key].IsScalar()) throw std::runtime_error(task.task_type + " requires " + key);
    config.value = node[key].as<std::string>();
    const auto& value = config.value;
    if (task.task_type == "set_perception_mode" ? (value != "normal" && value != "window" && value != "close")
                                               : (value != "avoid" && value != "stop"))
      throw std::runtime_error(task.task_type + ": invalid value");
  }
  if (task.timeout_seconds == 0) throw std::runtime_error(task.task_type + ": timeout must be positive");
  if (node["end_waypoint_id"].IsDefined() || task.multi_waypoint)
    throw std::runtime_error(task.task_type + ": use separate waypoint actions, not multi_waypoint");
}

void parse_speed(TaskDef& task, const YAML::Node& node, const YAML::Node&) {
  auto& config = task.plugin_payload.emplace<SetSpeedLimitTaskConfig>();
  const bool has_speed = static_cast<bool>(node["speed_limit_mps"]);
  if (node["reset"]) config.reset = route_boolean(node["reset"],
      "route.waypoints[].tasks[id=" + std::to_string(task.task_id) + "].reset");
  if (config.reset) {
    if (has_speed) throw std::runtime_error("set_speed_limit reset and speed_limit_mps are mutually exclusive");
  } else {
    if (!has_speed) throw std::runtime_error("set_speed_limit requires speed_limit_mps or reset: true");
    const double speed = node["speed_limit_mps"].as<double>();
    if (!std::isfinite(speed) || speed <= 0.0)
      throw std::runtime_error("set_speed_limit speed_limit_mps must be finite and positive");
    config.speed_limit_mps = speed;
  }
  if (task.timeout_seconds == 0) throw std::runtime_error("set_speed_limit timeout must be positive");
}

void parse_gait(TaskDef& task, const YAML::Node& node, const YAML::Node&) {
  auto& config = task.plugin_payload.emplace<SetGaitTaskConfig>();
  if (node["gait"]) {
    config.gait = node["gait"].as<std::string>();
  } else if (node["set_gait"] && node["set_gait"].IsMap() && node["set_gait"]["gait"]) {
    config.gait = node["set_gait"]["gait"].as<std::string>();
  } else {
    const auto it = task.parameters.find("gait");
    if (it != task.parameters.end() && !it->second.empty()) {
      config.gait = it->second;
    }
  }
  std::transform(config.gait.begin(), config.gait.end(),
                 config.gait.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
  if (config.gait == "CRAWLWALK") {
    config.gait = "CRAWL_WALK";
  }
  const std::set<std::string> gait_names = {
      "WALK", "OBSTACLE", "SLOPE", "RUN", "STAIR_SOLID", "STAIR_ACC",
      "STAIR45_ACC", "L_WALK", "MOUNTAIN", "SILENT", "L_STAIR", "STAIR",
      "CRAWL_WALK", "CLIMB", "SLIM", "DSB"};
  if (!gait_names.count(config.gait) || task.timeout_seconds == 0) {
    throw std::runtime_error("Invalid set_gait target or timeout for task " +
                             std::to_string(task.task_id));
  }
  RCLCPP_INFO(rclcpp::get_logger("RouteManager"),
              "解析 set_gait 任务: task_id=%u, gait=%s",
              task.task_id, config.gait.c_str());
}

void register_motion_config(const RegisterConfig& add) {
  TaskConfigOptions mode;
  mode.supports_multi_waypoint = false;
  mode.retain_raw_config = false;
  mode.serialize = [](const TaskDef& task) {
    YAML::Node fields;
    const auto& config = std::any_cast<const SetModeTaskConfig&>(task.plugin_payload);
    if (config.reset) fields["reset"] = true;
    else fields[task.task_type == "set_perception_mode" ? "mode" : "policy"] = config.value;
    return fields;
  };
  mode.execution.runtime_timeout = true;
  mode.execution.event_type = "execute_mode_task";
  mode.execution.resource = RouteCommandResource::Mode;
  mode.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef&, Event& event) {
    const auto& config = std::any_cast<const SetModeTaskConfig&>(task.plugin_payload);
    if (!config.reset) event.mode_value = config.value;
  };
  mode.execution.initial_mode = [](const NavigationOptions& nav) { return nav.perception_mode; };
  mode.execution.cleanup_mode = "normal";
  add("set_perception_mode", parse_mode, mode);
  mode.execution.initial_mode = [](const NavigationOptions& nav) { return nav.obstacle_policy; };
  mode.execution.cleanup_mode = "avoid";
  add("set_obstacle_policy", parse_mode, mode);

  TaskConfigOptions speed;
  speed.supports_multi_waypoint = false;
  speed.retain_raw_config = false;
  speed.serialize = [](const TaskDef& task) {
    YAML::Node fields;
    const auto& config = std::any_cast<const SetSpeedLimitTaskConfig&>(task.plugin_payload);
    if (config.reset) fields["reset"] = true;
    else fields["speed_limit_mps"] = config.speed_limit_mps;
    return fields;
  };
  speed.execution.runtime_timeout = true;
  speed.execution.event_type = "execute_set_speed_limit_task";
  speed.execution.resource = RouteCommandResource::SpeedLimit;
  speed.execution.prepare = [](const TaskDef& task, const RouteDef& route, const WaypointDef&, Event& event) {
    const auto& config = std::any_cast<const SetSpeedLimitTaskConfig&>(task.plugin_payload);
    event.speed_limit_reset = config.reset;
    event.speed_limit_mps = config.reset ? route.navigation_defaults.speed_limit_mps : config.speed_limit_mps;
  };
  add("set_speed_limit", parse_speed, std::move(speed));

  TaskConfigOptions gait;
  gait.supports_multi_waypoint = false;
  gait.retain_raw_config = false;
  gait.serialize = [](const TaskDef& task) {
    YAML::Node fields;
    fields["gait"] = std::any_cast<const SetGaitTaskConfig&>(task.plugin_payload).gait;
    return fields;
  };
  gait.execution.runtime_timeout = true;
  gait.execution.event_type = "execute_set_gait_task";
  gait.execution.resource = RouteCommandResource::Locomotion;
  gait.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef&, Event& event) {
    event.plugin_payload = task.plugin_payload;
    const auto& config = std::any_cast<const SetGaitTaskConfig&>(task.plugin_payload);
    event.message = "Execute set_gait task " + std::to_string(task.task_id) + " gait=" + config.gait;
  };
  add("set_gait", parse_gait, std::move(gait));
}

}  // namespace inspection_task_plugins
