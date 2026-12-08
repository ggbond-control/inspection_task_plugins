#pragma once

#include "core/config/task_config_parser.hpp"

namespace inspection_task_hub::task_config {

struct CameraRouteDefaults {
  std::string camera_type = "visible";
  uint32_t command_timeout_seconds = 5;
};

CameraRouteDefaults camera_route_defaults(const RouteDef& route);
RouteConfigOptions camera_route_options();

struct AlgorithmTaskConfig {
  bool use_camera_settings = false;
};

bool uses_camera_settings(const TaskDef& task);

void parse_capture(TaskDef&, const YAML::Node&, const YAML::Node&);
void parse_capture_alias(TaskDef&, const YAML::Node&);
void parse_algorithm(TaskDef&, const YAML::Node&, const YAML::Node&);
void parse_legacy_algorithm(TaskDef&, const YAML::Node&, const YAML::Node&);
void parse_thermal(TaskDef&, const YAML::Node&, const YAML::Node&);
void validate_thermal_task_overlaps(const RouteDef&);
TaskConfigOptions capture_config_options();
TaskConfigOptions capture_alias_options();
TaskConfigOptions algorithm_config_options();
TaskConfigOptions thermal_config_options();

}  // namespace inspection_task_hub::task_config
