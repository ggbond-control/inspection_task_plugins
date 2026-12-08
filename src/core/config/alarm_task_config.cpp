#include "executors/media_task_config.hpp"

#include <algorithm>
#include <stdexcept>

#include "monitoring/thermal_alarm_config.hpp"

namespace inspection_task_hub::task_config {

void parse_thermal(TaskDef& task, const YAML::Node&, const YAML::Node&) {
  try { (void)parse_thermal_alarm_config(task.parameters); }
  catch (const std::exception& error) {
    throw std::runtime_error("thermal task " + std::to_string(task.task_id) + ": " + error.what());
  }
}

void validate_thermal_task_overlaps(const RouteDef& route) {
  const auto waypoint_index = [&route](uint32_t id) {
    const auto it = std::find_if(route.waypoints.begin(), route.waypoints.end(),
        [id](const WaypointDef& wp) { return wp.waypoint_id == id; });
    return static_cast<size_t>(it - route.waypoints.begin());
  };
  // A camera has one active thermal configuration. Reject overlapping selected
  // region actions instead of letting a later action overwrite its owner.
  struct ThermalInterval {size_t end; const TaskDef* task;};
  std::vector<ThermalInterval> thermal_intervals;
  for (size_t i = 0; i < route.waypoints.size(); ++i) {
    // Follow execution order even when YAML lists the two timings out of order.
    for (const auto timing : {TaskTimingEnum::BEFORE_NEXT_WAYPOINT, TaskTimingEnum::AFTER_ARRIVAL}) {
      for (const auto& task : route.waypoints[i].tasks) {
        if (task.timing != timing) continue;
        if (task.task_type != "thermal_alarm" && task.task_type != "infrared_alarm") continue;
        const auto config = parse_thermal_alarm_config(task.parameters);
        const size_t end = task.multi_waypoint ? waypoint_index(task.end_waypoint_id) : i;
        for (const auto& previous : thermal_intervals) {
          const auto previous_config = parse_thermal_alarm_config(previous.task->parameters);
          const bool selected = config.mode == "selected_region_threshold" ||
              previous_config.mode == "selected_region_threshold";
          if (selected && i < previous.end &&
              (previous.task->multi_waypoint || task.multi_waypoint)) {
            throw std::runtime_error("overlapping thermal camera tasks " +
                std::to_string(previous.task->task_id) + " and " + std::to_string(task.task_id));
          }
        }
        thermal_intervals.push_back({end, &task});
      }
    }
  }

}


TaskConfigOptions thermal_config_options() {
  TaskConfigOptions options;
  options.phase = TaskConfigPhase::BeforeCamera;
  options.retain_raw_config = false;
  return options;
}

}  // namespace inspection_task_hub::task_config
