#include "executors/media_task_config.hpp"

#include <stdexcept>

#include "core/route/route_yaml_utils.hpp"

namespace inspection_task_hub::task_config {

using route_yaml::route_boolean;

void parse_algorithm(TaskDef& task, const YAML::Node&, const YAML::Node& parameters_node) {
  if (parameters_node.IsMap() && parameters_node["use_camera_settings"]) {
    task.use_camera_settings = route_boolean(parameters_node["use_camera_settings"],
        "call_algorithm.data.use_camera_settings");
  }
  const auto algo_name = task.parameters.find("algo_name");
  const auto conf = task.parameters.find("conf");
  if (algo_name == task.parameters.end() || algo_name->second.empty()) {
    throw std::runtime_error("call_algorithm task requires data.algo_name");
  }
  if (conf == task.parameters.end() || conf->second.empty()) {
    throw std::runtime_error("call_algorithm task requires data.conf");
  }
  size_t parsed = 0;
  try {
    (void)std::stod(conf->second, &parsed);
  } catch (const std::exception&) {
    throw std::runtime_error("call_algorithm data.conf must be numeric");
  }
  if (parsed != conf->second.size()) {
    throw std::runtime_error("call_algorithm data.conf must be numeric");
  }
  for (const auto& key : {std::string("callbackIntervalSeconds"),
                          std::string("callback_interval_seconds")}) {
    const auto interval = task.parameters.find(key);
    if (interval == task.parameters.end() || interval->second.empty()) continue;
    size_t interval_parsed = 0;
    try {
      (void)std::stod(interval->second, &interval_parsed);
    } catch (const std::exception&) {
      throw std::runtime_error("call_algorithm callbackIntervalSeconds must be numeric");
    }
    if (interval_parsed != interval->second.size()) {
      throw std::runtime_error("call_algorithm callbackIntervalSeconds must be numeric");
    }
    break;
  }
}


void parse_legacy_algorithm(TaskDef& task, const YAML::Node& node, const YAML::Node& parameters) {
  task.task_type = "call_algorithm";
  task.parameters.emplace("algo_name", "meter_reading");
  task.parameters.emplace("conf", "0.8");
  parse_algorithm(task, node, parameters);
}

TaskConfigOptions algorithm_config_options() {
  TaskConfigOptions options;
  options.phase = TaskConfigPhase::BeforeCamera;
  options.retain_raw_config = false;
  return options;
}

}  // namespace inspection_task_hub::task_config
