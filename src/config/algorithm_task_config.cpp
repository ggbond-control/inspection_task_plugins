#include "executors/media_task_config.hpp"

#include <stdexcept>

#include "core/route/route_yaml_utils.hpp"
#include "core/model/event_bus.hpp"

namespace inspection_task_hub::task_config {

using route_yaml::route_boolean;

void parse_algorithm(TaskDef& task, const YAML::Node&, const YAML::Node& parameters_node) {
  auto& config = task.plugin_payload.emplace<AlgorithmTaskConfig>();
  if (parameters_node.IsMap() && parameters_node["use_camera_settings"]) {
    config.use_camera_settings = route_boolean(parameters_node["use_camera_settings"],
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
  options.execution.restart_after_charge = true;
  options.execution.result_display_name = "Algorithm";
  options.execution.event_type = "execute_call_algorithm";
  options.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef&, Event& event) {
    event.message = "Starting algorithm task " + std::to_string(task.task_id);
  };
  options.execution.prepare_session = [](const TaskDef& task, bool start, Event& event) {
    event.event_type = start ? "execute_algorithm_stream_start" : "execute_algorithm_stream_stop";
    event.message = "Algorithm stream task " + std::to_string(task.task_id) + (start ? " started" : " stopping");
    const auto name = task.parameters.find("algo_name");
    if (name != task.parameters.end()) event.algorithm_name = name->second;
  };
  options.execution.prepare_timeout = [](const TaskDef& task, Event& event) {
    event.event_type = "execute_algorithm_stop";
    event.algorithm_error_code = "ALGORITHM_TIMEOUT";
    event.message = event.algorithm_error_message =
        "Algorithm task timed out after " + std::to_string(task.timeout_seconds) + "s";
    const auto name = task.parameters.find("algo_name");
    if (name != task.parameters.end()) event.algorithm_name = name->second;
  };
  options.validate = [](const TaskDef& task) {
    if (task.multi_waypoint && uses_camera_settings(task)) {
      throw std::runtime_error("use_camera_settings requires a single-point photo or algorithm task");
    }
  };
  options.phase = TaskConfigPhase::BeforeCamera;
  options.retain_raw_config = false;
  return options;
}

}  // namespace inspection_task_hub::task_config
