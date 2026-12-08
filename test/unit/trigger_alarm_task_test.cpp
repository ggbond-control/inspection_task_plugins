#include "business_config_test_support.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "core/coordinator/task_coordinator.hpp"
#include "core/route/route_manager.hpp"

namespace {

std::filesystem::path write_route(const std::string& filename,
                                  const std::string& task_yaml) {
  const auto path = std::filesystem::temp_directory_path() / filename;
  std::ofstream out(path);
  out << "route:\n";
  out << "  name: \"trigger_alarm_task_test\"\n";
  out << "  waypoints:\n";
  out << "    - id: 1\n";
  out << "      name: \"W1\"\n";
  out << "      frame_id: \"map\"\n";
  out << "      position: [0.0, 0.0, 0.0]\n";
  out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
  out << "      tasks:\n";
  out << task_yaml;
  return path;
}

bool require(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << std::endl;
    return false;
  }
  return true;
}

bool has_event(const std::vector<inspection_task_hub::Event>& events,
               const std::string& event_type,
               uint32_t task_id) {
  for (const auto& event : events) {
    if (event.event_type == event_type && event.task_id == task_id) {
      return true;
    }
  }
  return false;
}

}  // namespace

int main() {
  bool ok = true;

  const auto full_alarm_path = write_route(
      "inspection_task_hub_trigger_alarm_full.yaml",
      "        - id: 101\n"
      "          type: \"trigger_alarm\"\n"
      "          parameters:\n"
      "            alarm_type: \"infrared_alarm\"\n"
      "            alarm_category: \"thermal_camera\"\n"
      "            message: \"active full alarm\"\n");

  inspection_task_hub::RouteManager route_manager;
  inspection_task_plugins::test::register_trigger_alarm(route_manager);
  inspection_task_hub::RouteDef route;
  ok &= require(route_manager.load_route(full_alarm_path.string(), route), "load full alarm route");
  ok &= require(std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(route.waypoints[0].tasks[0].plugin_payload).alarm_type == "infrared_alarm",
                "alarm_type should parse from parameters");
  ok &= require(std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(route.waypoints[0].tasks[0].plugin_payload).alarm_category == "thermal_camera",
                "alarm_category should parse from parameters");
  ok &= require(!std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(route.waypoints[0].tasks[0].plugin_payload).pause_route,
                "pause_route should default to false");

  inspection_task_hub::TaskCoordinator full_alarm_coordinator;
  inspection_task_plugins::test::register_trigger_alarm(full_alarm_coordinator.get_route_manager());
  ok &= require(full_alarm_coordinator.start_route(full_alarm_path.string()),
                "start full alarm route");
  full_alarm_coordinator.process_route();
  full_alarm_coordinator.on_waypoint_reached(1);
  full_alarm_coordinator.process_route();
  full_alarm_coordinator.on_alarm_triggered(101, "infrared_alarm");
  const auto& full_history = full_alarm_coordinator.get_event_bus().get_history();
  ok &= require(full_alarm_coordinator.get_route_state() != inspection_task_hub::RouteStateEnum::PAUSED,
                "alarm should not pause route");
  ok &= require(has_event(full_history, "trigger_alarm_requested", 101),
                "full alarm should publish trigger_alarm_requested");
  ok &= require(has_event(full_history, "alarm_triggered", 101),
                "full alarm should publish alarm_triggered with task id");
  ok &= require(has_event(full_history, "alarm_executor_execute", 101),
                "full alarm should publish alarm_executor_execute with task id");

  const auto executor_only_path = write_route(
      "inspection_task_hub_trigger_alarm_executor_only.yaml",
      "        - id: 201\n"
      "          type: \"trigger_alarm\"\n"
      "          parameters:\n"
      "            alarm_type: \"gas_alarm\"\n"
      "            message: \"executor only\"\n"
      "            pause_route: \"false\"\n");

  const auto legacy_pause_path = write_route(
      "inspection_task_hub_trigger_alarm_legacy_pause.yaml",
      "        - id: 301\n"
      "          type: \"trigger_alarm\"\n"
      "          parameters:\n"
      "            alarm_type: \"gas_alarm\"\n"
      "            pause_route: \"true\"\n");

  inspection_task_hub::RouteManager executor_route_manager;
  inspection_task_plugins::test::register_trigger_alarm(executor_route_manager);
  inspection_task_hub::RouteDef executor_route;
  ok &= require(executor_route_manager.load_route(executor_only_path.string(), executor_route),
                "load executor-only route");
  ok &= require(!std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(executor_route.waypoints[0].tasks[0].plugin_payload).pause_route,
                "pause_route false should parse");

  inspection_task_hub::RouteManager legacy_route_manager;
  inspection_task_plugins::test::register_trigger_alarm(legacy_route_manager);
  inspection_task_hub::RouteDef legacy_route;
  ok &= require(legacy_route_manager.load_route(legacy_pause_path.string(), legacy_route),
                "load legacy pause route");
  ok &= require(!std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(legacy_route.waypoints[0].tasks[0].plugin_payload).pause_route,
                "legacy pause_route true should be ignored");

  const auto atmospheric_path = write_route(
      "inspection_task_hub_trigger_alarm_atmospheric.yaml",
      "        - id: 401\n"
      "          type: \"trigger_alarm\"\n"
      "          parameters:\n"
      "            alarm_type: \"atmospheric_alarm\"\n"
      "            message: \"atmospheric threshold alarm\"\n");
  inspection_task_hub::RouteDef atmospheric_route;
  ok &= require(route_manager.load_route(atmospheric_path.string(), atmospheric_route),
                "load atmospheric trigger route");
  ok &= require(
      std::any_cast<const inspection_task_plugins::TriggerAlarmConfig&>(atmospheric_route.waypoints[0].tasks[0].plugin_payload).alarm_category ==
          "atmospheric",
      "atmospheric_alarm should infer atmospheric category");

  inspection_task_hub::TaskCoordinator executor_only_coordinator;
  inspection_task_plugins::test::register_trigger_alarm(executor_only_coordinator.get_route_manager());
  executor_only_coordinator.get_event_bus().subscribe(
      "trigger_alarm_requested",
      [&executor_only_coordinator](const inspection_task_hub::Event& event) {
        if (!event.pause_route) {
          executor_only_coordinator.trigger_alarm_executor(event.task_id, event.alarm_type, event.message);
        }
      });
  ok &= require(executor_only_coordinator.start_route(executor_only_path.string()),
                "start executor-only route");
  executor_only_coordinator.process_route();
  executor_only_coordinator.on_waypoint_reached(1);
  executor_only_coordinator.process_route();
  const auto& executor_history = executor_only_coordinator.get_event_bus().get_history();
  ok &= require(executor_only_coordinator.get_route_state() != inspection_task_hub::RouteStateEnum::PAUSED,
                "executor-only alarm should not pause route");
  ok &= require(has_event(executor_history, "trigger_alarm_requested", 201),
                "executor-only route should publish trigger_alarm_requested");
  ok &= require(!has_event(executor_history, "alarm_triggered", 201),
                "executor-only route should not publish alarm_triggered");
  ok &= require(has_event(executor_history, "alarm_executor_execute", 201),
                "executor-only route should publish alarm_executor_execute");

  std::filesystem::remove(full_alarm_path);
  std::filesystem::remove(executor_only_path);
  std::filesystem::remove(legacy_pause_path);
  std::filesystem::remove(atmospheric_path);

  if (!ok) {
    return EXIT_FAILURE;
  }

  std::cout << "PASS trigger_alarm_task_test" << std::endl;
  return EXIT_SUCCESS;
}
