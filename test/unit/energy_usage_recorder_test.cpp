#include "platform/energy_usage_recorder.hpp"

#include <cassert>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include <unistd.h>

namespace {

std::string read_file(const std::filesystem::path& path) {
  std::ifstream input(path);
  std::ostringstream content;
  content << input.rdbuf();
  return content.str();
}

inspection_task_hub::RouteDef make_route() {
  inspection_task_hub::RouteDef route;
  route.route_name = "energy_test_route";
  inspection_task_hub::WaypointDef waypoint;
  waypoint.waypoint_id = 1;
  waypoint.frame_id = "company2";
  waypoint.x = 3.0;
  waypoint.y = 4.0;
  route.waypoints.push_back(waypoint);
  return route;
}

geometry_msgs::msg::Pose pose(double x, double y) {
  geometry_msgs::msg::Pose value;
  value.position.x = x;
  value.position.y = y;
  value.orientation.w = 1.0;
  return value;
}

}  // namespace

int main() {
  const auto root = std::filesystem::temp_directory_path() /
                    ("inspection_task_hub_energy_usage_" + std::to_string(::getpid()));
  const auto route_path = root / "energy_route_records.jsonl";
  const auto segment_path = root / "energy_segment_records.jsonl";
  const auto checkpoint_path = root / "energy_route_active.json";
  const auto route = make_route();

  inspection_task_hub::EnergyUsageRecorder summary_recorder;
  summary_recorder.configure(true, route_path.string(), false, segment_path.string(),
                             checkpoint_path.string());
  summary_recorder.begin_route("/tmp/ignored.yaml", route, 80);
  summary_recorder.update_odometry(pose(0.0, 0.0));
  summary_recorder.begin_navigation_segment(1, pose(3.0, 4.0), 80, pose(0.0, 0.0));
  summary_recorder.update_odometry(pose(3.0, 4.0));
  summary_recorder.finish_navigation_segment(1, true, 78);
  summary_recorder.finish_route(inspection_task_hub::RouteStateEnum::COMPLETED, 78);

  const std::string summary = read_file(route_path);
  assert(summary.find("\"schema_version\":1") != std::string::npos);
  assert(summary.find("\"record_type\":\"route_summary\"") != std::string::npos);
  assert(summary.find("\"frame_id\":\"company2\"") != std::string::npos);
  assert(summary.find("\"battery_drop_percent\":2") != std::string::npos);
  assert(summary.find("route_config_path") == std::string::npos);
  assert(summary.find("model_hint") == std::string::npos);
  assert(!std::filesystem::exists(segment_path));

  const std::string checkpoint = read_file(checkpoint_path);
  assert(checkpoint.find("\"active\":false") != std::string::npos);
  assert(checkpoint.find("\"route_state\":\"COMPLETED\"") != std::string::npos);

  inspection_task_hub::EnergyUsageRecorder segment_recorder;
  const auto segment_route_path = root / "energy_route_records_with_segments.jsonl";
  segment_recorder.configure(true, segment_route_path.string(), true, segment_path.string(),
                             checkpoint_path.string());
  segment_recorder.begin_route("/tmp/ignored.yaml", route, 70);
  segment_recorder.update_odometry(pose(0.0, 0.0));
  segment_recorder.begin_navigation_segment(1, pose(3.0, 4.0), 70, pose(0.0, 0.0));
  segment_recorder.update_odometry(pose(3.0, 4.0));
  segment_recorder.finish_navigation_segment(1, true, 69);
  segment_recorder.finish_route(inspection_task_hub::RouteStateEnum::COMPLETED, 69);

  const std::string segment = read_file(segment_path);
  assert(segment.find("\"record_type\":\"nav_segment\"") != std::string::npos);
  assert(segment.find("\"session_id\"") != std::string::npos);
  assert(segment.find("\"frame_id\":\"company2\"") != std::string::npos);
  return 0;
}
