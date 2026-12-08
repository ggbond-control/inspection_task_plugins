#include "executors/media_task_config.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "core/route/route_manager.hpp"
#include "core/coordinator/task_coordinator.hpp"

namespace {

void register_algorithm_config(inspection_task_hub::RouteManager& manager) {
  namespace config = inspection_task_hub::task_config;
  auto& parsers = manager.task_config_parsers();
  parsers.add_plugin("call_algorithm", config::parse_algorithm, config::algorithm_config_options());
  parsers.add_plugin("call_num_algo", config::parse_legacy_algorithm, config::algorithm_config_options());
}

std::filesystem::path write_route(unsigned int first_task_timeout = 30) {
  const auto path = std::filesystem::temp_directory_path() /
                    "inspection_task_hub_call_num_algo_task.yaml";
  std::ofstream out(path);
  out << "route:\n";
  out << "  name: \"call_num_algo_task_test\"\n";
  out << "  waypoints:\n";
  out << "    - id: 4\n";
  out << "      name: \"W4\"\n";
  out << "      frame_id: \"map\"\n";
  out << "      position: [0.0, 0.0, 0.0]\n";
  out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
  out << "      tasks:\n";
  out << "        - id: 401\n";
  out << "          type: \"call_num_algo\"\n";
  out << "          timing: \"after_arrival\"\n";
  out << "          timeout: " << first_task_timeout << "\n";
  out << "          max_retry: 1\n";
  out << "          failure_handling: \"skip\"\n";
  out << "          data:\n";
  out << "            meter_id: \"4-1\"\n";
  out << "        - id: 402\n";
  out << "          type: \"call_num_algo\"\n";
  out << "          timing: \"after_arrival\"\n";
  out << "          timeout: 30\n";
  out << "          max_retry: 1\n";
  out << "          failure_handling: \"skip\"\n";
  out << "        - id: 403\n";
  out << "          type: \"call_algorithm\"\n";
  out << "          timing: \"after_arrival\"\n";
  out << "          timeout: 30\n";
  out << "          max_retry: 1\n";
  out << "          failure_handling: \"skip\"\n";
  out << "          data:\n";
  out << "            algo_name: \"abcd\"\n";
  out << "            conf: 0.8\n";
  out << "            callbackIntervalSeconds: 2.0\n";
  return path;
}

bool require(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << std::endl;
    return false;
  }
  return true;
}

int count_events(const std::vector<inspection_task_hub::Event>& events,
                 const std::string& event_type) {
  int count = 0;
  for (const auto& event : events) {
    if (event.event_type == event_type) {
      ++count;
    }
  }
  return count;
}

}  // namespace

int main() {
  const auto path = write_route();
  bool ok = true;

  inspection_task_hub::RouteManager route_manager;
  register_algorithm_config(route_manager);
  inspection_task_hub::RouteDef route;
  ok &= require(route_manager.load_route(path.string(), route), "load route");
  ok &= require(route.waypoints.size() == 1, "expected one waypoint");
  ok &= require(route.waypoints[0].tasks.size() == 3, "expected algorithm tasks");
  ok &= require(route.waypoints[0].tasks[0].task_type == "call_algorithm",
                "legacy task should normalize to call_algorithm");
  ok &= require(route.waypoints[0].tasks[0].parameters.at("meter_id") == "4-1",
                "meter_id should parse from data");
  ok &= require(route.waypoints[0].tasks[1].task_type == "call_algorithm",
                "legacy task should normalize to call_algorithm");
  ok &= require(route.waypoints[0].tasks[2].task_type == "call_algorithm",
                "call_algorithm task should parse");
  ok &= require(route.waypoints[0].tasks[2].parameters.at("algo_name") == "abcd",
                "arbitrary algo_name should pass through unchanged");
  ok &= require(route.waypoints[0].tasks[2].parameters.at("conf") == "0.8",
                "conf should parse from data");
  ok &= require(route.waypoints[0].tasks[2].parameters.at("callbackIntervalSeconds") == "2.0",
                "callback interval should parse from data");

  inspection_task_hub::TaskCoordinator coordinator;
  register_algorithm_config(coordinator.get_route_manager());
  ok &= require(coordinator.start_route(path.string()), "start route");
  coordinator.get_event_bus().subscribe(
      "execute_call_algorithm", [&coordinator](const inspection_task_hub::Event& event) {
        coordinator.on_algorithm_task_result(event.task_id, true, true, {},
                                             event.route_execution_id, event.execution_id);
      });
  coordinator.process_route();
  coordinator.on_waypoint_reached(4);
  coordinator.process_route();
  coordinator.process_route();
  coordinator.process_route();
  coordinator.process_route();
  coordinator.process_route();

  const auto& history = coordinator.get_event_bus().get_history();
  ok &= require(count_events(history, "execute_call_algorithm") == 3,
                "all algorithm tasks should wait for and receive a result");
  ok &= require(count_events(history, "task_failed") == 0,
                "algorithm tasks should not fail with successful callbacks");
  ok &= require(coordinator.get_route_state() == inspection_task_hub::RouteStateEnum::COMPLETED,
                "route should complete after virtual tasks");

  inspection_task_hub::TaskCoordinator retry_coordinator;
  register_algorithm_config(retry_coordinator.get_route_manager());
  ok &= require(retry_coordinator.start_route(path.string()), "start retry route");
  std::vector<inspection_task_hub::Event> attempts;
  retry_coordinator.get_event_bus().subscribe(
      "execute_call_algorithm", [&attempts](const inspection_task_hub::Event& event) {
        attempts.push_back(event);
      });
  retry_coordinator.process_route();
  retry_coordinator.on_waypoint_reached(4);
  retry_coordinator.process_route();
  retry_coordinator.process_route();
  ok &= require(attempts.size() == 1, "next task must wait for the first attempt");
  if (!attempts.empty()) {
    const auto first = attempts.front();
    retry_coordinator.on_algorithm_task_result(first.task_id, false, true, "stopped after timeout",
                                               first.route_execution_id, first.execution_id);
    retry_coordinator.process_route();
    ok &= require(attempts.size() == 2 && attempts.back().task_id == first.task_id,
                  "confirmed stop allows the next attempt");
    if (attempts.size() == 2) {
      const auto retry = attempts.back();
      retry_coordinator.on_algorithm_task_result(first.task_id, true, true, {},
                                                 first.route_execution_id, first.execution_id);
      retry_coordinator.process_route();
      ok &= require(attempts.size() == 2, "old callback must not advance the current attempt");
      retry_coordinator.on_algorithm_task_result(retry.task_id, false, true, "algorithm busy",
                                                 retry.route_execution_id, retry.execution_id, false);
      retry_coordinator.process_route();
      ok &= require(attempts.size() == 3 && attempts.back().task_id == 402,
                    "skip must advance after a terminal algorithm failure");
      retry_coordinator.on_algorithm_task_result(retry.task_id, false, true, "late algorithm error",
                                                 retry.route_execution_id, retry.execution_id);
      const auto& retry_history = retry_coordinator.get_event_bus().get_history();
      ok &= require(count_events(retry_history, "task_failed_skipped") == 1 &&
                        count_events(retry_history, "task_failed") == 0,
                    "late errors must not fail the route or repeat the skip");
    }
  }

  inspection_task_hub::TaskCoordinator timeout_coordinator;
  register_algorithm_config(timeout_coordinator.get_route_manager());
  ok &= require(timeout_coordinator.start_route(write_route(1).string()), "start timeout route");
  std::vector<inspection_task_hub::Event> deadline_attempts;
  timeout_coordinator.get_event_bus().subscribe(
      "execute_call_algorithm", [&deadline_attempts](const inspection_task_hub::Event& event) {
        deadline_attempts.push_back(event);
      });
  timeout_coordinator.process_route();
  timeout_coordinator.on_waypoint_reached(4);
  timeout_coordinator.process_route();
  ok &= require(deadline_attempts.size() == 1, "first timeout test attempt starts");
  if (!deadline_attempts.empty()) {
    const auto first = deadline_attempts.front();
    timeout_coordinator.on_algorithm_task_result(first.task_id, false, true, "temporary error",
                                                 first.route_execution_id, first.execution_id);
    timeout_coordinator.process_route();
    ok &= require(deadline_attempts.size() == 2 &&
                      deadline_attempts.back().algorithm_deadline == first.algorithm_deadline,
                  "a retry shares the first attempt's deadline");
    const auto last = deadline_attempts.back();
    std::this_thread::sleep_until(first.algorithm_deadline);
    timeout_coordinator.process_route();
    timeout_coordinator.on_algorithm_task_result(last.task_id, true, true, {},
                                                 last.route_execution_id, last.execution_id);
    timeout_coordinator.process_route();
    const auto& timeout_history = timeout_coordinator.get_event_bus().get_history();
    ok &= require(count_events(timeout_history, "execute_algorithm_stop") == 1 &&
                      count_events(timeout_history, "task_failed_skipped") == 1 &&
                      count_events(timeout_history, "task_completed") == 0,
                  "deadline stops and skips the attempt once, even with a late result");
    ok &= require(deadline_attempts.size() == 3 && deadline_attempts.back().task_id == 402,
                  "route continues without waiting for the bridge to confirm stop");
  }

  std::filesystem::remove(path);
  if (!ok) {
    return EXIT_FAILURE;
  }

  std::cout << "PASS call_num_algo_task_test" << std::endl;
  return EXIT_SUCCESS;
}
