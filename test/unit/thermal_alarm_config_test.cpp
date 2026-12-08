#include <gtest/gtest.h>
#include "monitoring/thermal_alarm_config.hpp"
#include "core/route/route_manager.hpp"
#include "executors/media_task_config.hpp"
#include <filesystem>
#include <fstream>
#include <unistd.h>

using namespace inspection_task_hub;

namespace {
void register_thermal_config(RouteManager& manager) {
  auto& parsers = manager.task_config_parsers();
  for (const auto* type : {"thermal_alarm", "infrared_alarm"}) {
    parsers.add_plugin(type, task_config::parse_thermal, task_config::thermal_config_options());
    parsers.add_monitor(type, true, false, true);
  }
  parsers.add_route_validator(task_config::validate_thermal_task_overlaps);
}
}  // namespace

TEST(ThermalAlarmConfig, ThreeModesAndDefaultRestoration) {
  EXPECT_TRUE(parse_thermal_alarm_config({}).restore_defaults);
  auto selected = parse_thermal_alarm_config({{"thermal_alarm_mode", "selected_region_threshold"},
      {"selected_region_id", "2"}, {"selected_region_threshold_c", "60"}});
  EXPECT_EQ(selected.selected_region_id, 2);
  EXPECT_EQ(selected.selected_region_threshold_c, 60.0);
  EXPECT_FALSE(selected.restore_defaults);
  EXPECT_EQ(parse_thermal_alarm_config({{"alarm_threshold_c", "70"}}).global_threshold_c, 70.0);
  EXPECT_EQ(parse_thermal_alarm_config({{"global_threshold_c", "80"}}).global_threshold_c, 80.0);
  EXPECT_EQ(parse_thermal_alarm_config({{"thermal_alarm_mode", "regional_threshold"},
      {"regional_threshold_c", "8"}}).regional_threshold_c, 8.0);
}

TEST(ThermalAlarmConfig, RejectInvalidAndMissingFields) {
  std::map<std::string, std::string> good{{"thermal_alarm_mode", "selected_region_threshold"},
      {"selected_region_id", "2"}, {"selected_region_threshold_c", "60"}};
  for (const auto* field : {"selected_region_id", "selected_region_threshold_c"}) {
    auto p = good; p.erase(field); EXPECT_THROW(parse_thermal_alarm_config(p), std::invalid_argument);
  }
  for (const auto* id : {"0", "-1", "1.5", "2x", "", "999999999999999999999"}) {
    auto p = good; p["selected_region_id"] = id;
    EXPECT_THROW(parse_thermal_alarm_config(p), std::invalid_argument);
  }
  for (const auto* value : {"nan", "inf", "1000.1", "-100.1", "60x", ""}) {
    auto p = good; p["selected_region_threshold_c"] = value;
    EXPECT_THROW(parse_thermal_alarm_config(p), std::invalid_argument);
  }
  auto p = good; p["alarm_threshold_c"] = "80";
  EXPECT_THROW(parse_thermal_alarm_config(p), std::invalid_argument);
  EXPECT_THROW(parse_thermal_alarm_config({{"thermal_alarm_mode", "wrong"}}), std::invalid_argument);
}

TEST(ThermalAlarmConfig, RouteRoundTripAndOverlappingCameraOwnership) {
  const auto path = std::filesystem::temp_directory_path() /
      ("selected_thermal_route_" + std::to_string(getpid()) + ".yaml");
  auto doc = YAML::Load(R"yaml(
route:
  waypoints:
    - id: 1
      position: [0, 0, 0]
      tasks:
        - id: 101
          type: thermal_alarm
          multi_waypoint: true
          end_waypoint_id: 3
          data: {thermal_alarm_mode: selected_region_threshold, selected_region_id: 2, selected_region_threshold_c: 60.0}
    - id: 2
      position: [1, 0, 0]
    - id: 3
      position: [2, 0, 0]
)yaml");
  const auto write = [&]() {std::ofstream(path) << doc;};
  RouteManager manager; RouteDef route;
  register_thermal_config(manager);
  write(); ASSERT_TRUE(manager.load_route(path.string(), route)) << manager.get_last_error();
  ASSERT_TRUE(manager.save_route(path.string(), route));
  ASSERT_TRUE(manager.load_route(path.string(), route));
  EXPECT_EQ(route.waypoints[0].tasks[0].parameters.at("selected_region_id"), "2");
  doc["route"]["waypoints"][1]["tasks"].push_back(YAML::Load(
      "{id: 201, type: infrared_alarm, data: {thermal_alarm_mode: global_threshold, alarm_threshold_c: 80.0}}"));
  write(); EXPECT_FALSE(manager.load_route(path.string(), route));
  EXPECT_NE(manager.get_last_error().find("overlapping thermal"), std::string::npos);
  doc["route"]["waypoints"][1].remove("tasks");
  // A pre-arrival background action executes before an after-arrival action,
  // regardless of their order in YAML.
  auto background = YAML::Clone(doc["route"]["waypoints"][0]["tasks"][0]);
  background["timing"] = "before_arrival";
  auto tasks = YAML::Node(YAML::NodeType::Sequence);
  tasks.push_back(YAML::Load(
      "{id: 102, type: thermal_alarm, multi_waypoint: false, data: {thermal_alarm_mode: global_threshold, alarm_threshold_c: 80.0}}"));
  tasks.push_back(background);
  doc["route"]["waypoints"][0]["tasks"] = tasks;
  write(); EXPECT_FALSE(manager.load_route(path.string(), route));
  EXPECT_NE(manager.get_last_error().find("overlapping thermal"), std::string::npos);
  doc["route"]["waypoints"][0]["tasks"] = YAML::Node(YAML::NodeType::Sequence);
  doc["route"]["waypoints"][0]["tasks"].push_back(background);
  doc["route"]["waypoints"][0]["tasks"][0]["data"]["selected_region_id"] = 0;
  write(); EXPECT_FALSE(manager.load_route(path.string(), route));
  std::filesystem::remove(path);
}

TEST(ThermalAlarmConfig, ShippedExampleLoadsBothActionLifecycles) {
  const auto path = std::filesystem::path(THERMAL_EXAMPLE_ROUTE);
  RouteManager manager; RouteDef route;
  register_thermal_config(manager);
  ASSERT_TRUE(manager.load_route(path.string(), route)) << manager.get_last_error();
  ASSERT_EQ(route.waypoints.size(), 3U);
  const auto& single = route.waypoints[0].tasks[0];
  EXPECT_FALSE(single.multi_waypoint);
  EXPECT_EQ(parse_thermal_alarm_config(single.parameters).selected_region_id, 2);
  const auto& background = route.waypoints[1].tasks[0];
  EXPECT_TRUE(background.multi_waypoint);
  EXPECT_EQ(background.end_waypoint_id, 3U);
  EXPECT_EQ(parse_thermal_alarm_config(background.parameters).selected_region_id, 5);
}
