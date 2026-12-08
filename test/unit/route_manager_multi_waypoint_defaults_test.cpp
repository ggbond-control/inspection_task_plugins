#include "business_config_test_support.hpp"
#include <cstdlib>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>

#include "core/route/route_manager.hpp"

namespace {

std::filesystem::path write_test_route() {
  const auto path = std::filesystem::temp_directory_path() /
                    "inspection_task_hub_multi_waypoint_defaults.yaml";
  std::ofstream out(path);
  out << "route:\n";
  out << "  name: \"multi_waypoint_defaults\"\n";
  out << "  waypoints:\n";
  for (int i = 1; i <= 3; ++i) {
    out << "    - id: " << i << "\n";
    out << "      name: \"W" << i << "\"\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [" << i << ".0, 0.0, 0.0]\n";
    out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
    out << "      tasks:\n";
    if (i == 1) {
      out << "        - id: 101\n";
      out << "          type: \"gas_alarm\"\n";
      out << "          multi_waypoint: true\n";
    } else if (i == 2) {
      out << "        - id: 201\n";
      out << "          type: \"thermal_alarm\"\n";
      out << "          end_waypoint_id: 3\n";
    } else {
      out << "        - id: 301\n";
      out << "          type: \"capture\"\n";
      out << "          multi_waypoint: false\n";
      out << "          end_waypoint_id: 3\n";
      out << "          capture:\n";
      out << "            mode: \"photo\"\n";
    }
  }
  return path;
}

bool require(bool condition, const std::string& message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << std::endl;
    return false;
  }
  return true;
}

bool require_near(double actual, double expected, double tolerance, const std::string& message) {
  return require(std::fabs(actual - expected) <= tolerance, message);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2) {
    inspection_task_hub::RouteManager manager;
    inspection_task_plugins::test::register_gimbal(manager);
    inspection_task_hub::RouteDef route;
    if (!manager.load_route(argv[1], route)) {
      std::cerr << "FAIL: GPS route load failed" << std::endl;
      return EXIT_FAILURE;
    }

    bool ok = true;
    ok &= require(route.coordinate_type == inspection_task_hub::RouteDef::CoordinateType::GPS,
                  "route must use GPS coordinates");
    ok &= require(!route.waypoints.empty(), "GPS route must contain waypoints");
    for (const auto& waypoint : route.waypoints) {
      ok &= require(waypoint.tasks.empty(), "GPS trajectory waypoint must not have tasks");
      ok &= require(waypoint.x >= -90.0 && waypoint.x <= 90.0,
                    "GPS latitude must be within [-90, 90] after YAML conversion");
      ok &= require(waypoint.y >= -180.0 && waypoint.y <= 180.0,
                    "GPS longitude must be within [-180, 180] after YAML conversion");
    }
    if (!ok) {
      return EXIT_FAILURE;
    }
    std::cout << "PASS GPS route: " << route.waypoints.size() << " waypoints" << std::endl;
    return EXIT_SUCCESS;
  }

  const auto path = write_test_route();

  inspection_task_hub::RouteManager manager;
  inspection_task_plugins::test::register_gimbal(manager);
  manager.task_config_parsers().add_monitor("gas_alarm", true);
  manager.task_config_parsers().add_monitor("thermal_alarm", true);
  inspection_task_hub::RouteDef route;
  if (!manager.load_route(path.string(), route)) {
    std::cerr << "FAIL: load_route failed" << std::endl;
    return EXIT_FAILURE;
  }

  bool ok = true;
  ok &= require(route.waypoints.size() == 3, "expected 3 waypoints");
  ok &= require(route.waypoints[0].tasks.size() == 1, "expected waypoint 1 task");
  ok &= require(route.waypoints[1].tasks.size() == 1, "expected waypoint 2 task");
  ok &= require(route.waypoints[2].tasks.size() == 1, "expected waypoint 3 task");

  const auto& default_end = route.waypoints[0].tasks[0];
  ok &= require(default_end.multi_waypoint, "multi_waypoint true should be preserved");
  ok &= require(default_end.end_waypoint_id == 3,
                "missing end_waypoint_id should default to last waypoint id");

  const auto& legacy = route.waypoints[1].tasks[0];
  ok &= require(legacy.multi_waypoint, "legacy end_waypoint_id should imply multi_waypoint");
  ok &= require(legacy.end_waypoint_id == 3, "legacy end_waypoint_id should be preserved");

  const auto& explicit_false = route.waypoints[2].tasks[0];
  ok &= require(!explicit_false.multi_waypoint,
                "multi_waypoint false should override end_waypoint_id presence");
  ok &= require(explicit_false.end_waypoint_id == 3,
                "end_waypoint_id remains a stored end-point value");

  const auto yaw_path = std::filesystem::temp_directory_path() /
                        "inspection_task_hub_yaw_orientation.yaml";
  {
    std::ofstream out(yaw_path);
    out << "route:\n";
    out << "  name: \"yaw_orientation\"\n";
    out << "  charge_config:\n";
    out << "    count: 2\n";
    out << "    charge_pose:\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [5.0, 6.0, 0.0]\n";
    out << "      yaw: 90.0\n";
    out << "    charge_stations:\n";
    out << "      - id: \"near\"\n";
    out << "        name: \"Near Station\"\n";
    out << "        enabled: true\n";
    out << "        frame_id: \"map\"\n";
    out << "        position: [1.0, 1.0, 0.0]\n";
    out << "        yaw: 90.0\n";
    out << "      - id: \"disabled\"\n";
    out << "        enabled: false\n";
    out << "        frame_id: \"map\"\n";
    out << "        position: [2.0, 2.0, 0.0]\n";
    out << "        orientation: [0.0, 0.0, 0.0, 1.0]\n";
    out << "  waypoints:\n";
    out << "    - id: 1\n";
    out << "      name: \"YawOnly\"\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [1.0, 2.0, 0.0]\n";
    out << "      yaw: 90.0\n";
    out << "      tasks: []\n";
    out << "    - id: 2\n";
    out << "      name: \"OrientationPreferred\"\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [2.0, 3.0, 0.0]\n";
    out << "      yaw: 90.0\n";
    out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
    out << "      tasks: []\n";
  }

  inspection_task_hub::RouteDef yaw_route;
  if (!manager.load_route(yaw_path.string(), yaw_route)) {
    std::cerr << "FAIL: load_route yaw route failed" << std::endl;
    std::filesystem::remove(path);
    std::filesystem::remove(yaw_path);
    return EXIT_FAILURE;
  }

  constexpr double kTolerance = 1e-9;
  constexpr double kExpected = 0.7071067811865476;
  ok &= require(yaw_route.waypoints.size() == 2, "expected 2 yaw test waypoints");
  ok &= require_near(yaw_route.waypoints[0].qx, 0.0, kTolerance, "yaw qx should be zero");
  ok &= require_near(yaw_route.waypoints[0].qy, 0.0, kTolerance, "yaw qy should be zero");
  ok &= require_near(yaw_route.waypoints[0].qz, kExpected, kTolerance, "yaw qz should be sin(yaw/2)");
  ok &= require_near(yaw_route.waypoints[0].qw, kExpected, kTolerance, "yaw qw should be cos(yaw/2)");
  ok &= require_near(yaw_route.waypoints[1].qz, 0.0, kTolerance, "orientation should remain authoritative over yaw");
  ok &= require_near(yaw_route.waypoints[1].qw, 1.0, kTolerance, "orientation qw should be preserved");
  ok &= require_near(manager.get_charge_config().charge_pose.qz, kExpected, kTolerance,
                     "first charge station yaw qz should be sin(yaw/2)");
  ok &= require_near(manager.get_charge_config().charge_pose.qw, kExpected, kTolerance,
                     "first charge station yaw qw should be cos(yaw/2)");
  ok &= require(manager.get_charge_config().charge_stations.size() == 2,
                "expected 2 charge stations");
  ok &= require(manager.get_charge_config().charge_stations[0].id == "near",
                "first charge station id should be parsed");
  ok &= require(manager.get_charge_config().charge_stations[0].name == "Near Station",
                "first charge station name should be parsed");
  ok &= require(manager.get_charge_config().charge_stations[0].enabled,
                "first charge station enabled should be parsed");
  ok &= require(!manager.get_charge_config().charge_stations[1].enabled,
                "second charge station enabled=false should be parsed");
  ok &= require_near(manager.get_charge_config().charge_stations[0].pose.qz, kExpected, kTolerance,
                     "charge station yaw qz should be sin(yaw/2)");
  ok &= require_near(manager.get_charge_config().charge_stations[0].pose.qw, kExpected, kTolerance,
                     "charge station yaw qw should be cos(yaw/2)");

  const auto enabled_path = std::filesystem::temp_directory_path() /
                            "inspection_task_hub_waypoint_if_enable.yaml";
  {
    std::ofstream out(enabled_path);
    out << "route:\n";
    out << "  name: \"waypoint_if_enable\"\n";
    out << "  repeat:\n";
    out << "    count: 2\n";
    out << "    from_waypoint_id: 2\n";
    out << "    to_waypoint_id: 3\n";
    out << "  waypoints:\n";
    for (int i = 1; i <= 4; ++i) {
      out << "    - id: " << i << "\n";
      out << "      name: \"W" << i << "\"\n";
      if (i == 1 || i == 4) {
        out << "      ifEnable: false\n";
      }
      out << "      frame_id: \"map\"\n";
      out << "      position: [" << i << ".0, 0.0, 0.0]\n";
      out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
      if (i == 2) {
        out << "      tasks:\n";
        out << "        - id: 202\n";
        out << "          type: \"gas_alarm\"\n";
        out << "          multi_waypoint: true\n";
      } else {
        out << "      tasks: []\n";
      }
    }
  }

  inspection_task_hub::RouteDef enabled_route;
  if (!manager.load_route(enabled_path.string(), enabled_route)) {
    std::cerr << "FAIL: load_route ifEnable route failed" << std::endl;
    std::filesystem::remove(path);
    std::filesystem::remove(yaw_path);
    std::filesystem::remove(enabled_path);
    return EXIT_FAILURE;
  }
  ok &= require(enabled_route.waypoints.size() == 2, "expected disabled waypoints to be filtered");
  ok &= require(enabled_route.waypoints[0].waypoint_id == 2, "first enabled waypoint should be id=2");
  ok &= require(enabled_route.waypoints[1].waypoint_id == 3, "second enabled waypoint should be id=3");
  ok &= require(enabled_route.waypoints[0].tasks[0].end_waypoint_id == 3,
                "default multi-waypoint end should use last enabled waypoint");

  const auto invalid_end_path = std::filesystem::temp_directory_path() /
                                "inspection_task_hub_waypoint_if_enable_invalid_end.yaml";
  {
    std::ofstream out(invalid_end_path);
    out << "route:\n";
    out << "  name: \"invalid_end\"\n";
    out << "  waypoints:\n";
    out << "    - id: 1\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [1.0, 0.0, 0.0]\n";
    out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
    out << "      tasks:\n";
    out << "        - id: 101\n";
    out << "          type: \"gas_alarm\"\n";
    out << "          multi_waypoint: true\n";
    out << "          end_waypoint_id: 2\n";
    out << "    - id: 2\n";
    out << "      ifEnable: false\n";
    out << "      frame_id: \"map\"\n";
    out << "      position: [2.0, 0.0, 0.0]\n";
    out << "      orientation: [0.0, 0.0, 0.0, 1.0]\n";
    out << "      tasks: []\n";
  }
  inspection_task_hub::RouteDef invalid_end_route;
  ok &= require(!manager.load_route(invalid_end_path.string(), invalid_end_route),
                "multi-waypoint end should reject disabled waypoint");

  const auto gps_path = std::filesystem::temp_directory_path() /
                        "inspection_task_hub_gps_coordinate_type.yaml";
  {
    std::ofstream out(gps_path);
    out << "route:\n";
    out << "  name: \"gps_route\"\n";
    out << "  coordinate_type: gps\n";
    out << "  waypoints:\n";
    out << "    - id: 1\n";
    out << "      frame_id: \"wgs84_enu\"\n";
    out << "      position: [121.473701, 31.230416, 12.3]\n";
    out << "      yaw: 0.0\n";
    out << "      tasks: []\n";
  }
  inspection_task_hub::RouteDef gps_route;
  ok &= require(manager.load_route(gps_path.string(), gps_route), "GPS route should load");
  ok &= require(gps_route.coordinate_type == inspection_task_hub::RouteDef::CoordinateType::GPS,
                "coordinate_type gps should be preserved");
  ok &= require_near(gps_route.waypoints[0].x, 31.230416, kTolerance,
                     "GPS latitude should be converted from YAML position[1]");
  ok &= require_near(gps_route.waypoints[0].y, 121.473701, kTolerance,
                     "GPS longitude should be converted from YAML position[0]");
  ok &= require(gps_route.waypoints[0].navigation.arrival_mode == "precise",
                "GPS yaw 0 without tasks must retain explicit/default precise arrival");

  const auto focus_path = std::filesystem::temp_directory_path() /
                          "inspection_task_hub_gimbal_focus.yaml";
  {
    std::ofstream out(focus_path);
    out << "route:\n"
        << "  name: gimbal_focus\n"
        << "  waypoints:\n"
        << "    - id: 1\n"
        << "      frame_id: map\n"
        << "      position: [0.0, 0.0, 0.0]\n"
        << "      orientation: [0.0, 0.0, 0.0, 1.0]\n"
        << "      tasks:\n"
        << "        - id: 101\n"
        << "          type: gimbal\n"
        << "          data:\n"
        << "            command_type: angle\n"
        << "            focus_mode: manual\n"
        << "            manual_focus_position: 28750\n";
  }
  inspection_task_hub::RouteDef focus_route;
  ok &= require(manager.load_route(focus_path.string(), focus_route),
                "valid gimbal focus route should load");
  if (!focus_route.waypoints.empty() && !focus_route.waypoints[0].tasks.empty()) {
    const auto& focus = std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(focus_route.waypoints[0].tasks[0].plugin_payload);
    ok &= require(focus.focus_mode == "manual", "gimbal focus mode should parse");
    ok &= require(focus.manual_focus_position == 28750,
                  "manual focus position should parse");
  }
  const auto focus_saved_path = std::filesystem::temp_directory_path() /
                                "inspection_task_hub_gimbal_focus_saved.yaml";
  ok &= require(manager.save_route(focus_saved_path.string(), focus_route),
                "gimbal focus route should serialize");
  inspection_task_hub::RouteDef focus_reloaded;
  ok &= require(manager.load_route(focus_saved_path.string(), focus_reloaded),
                "serialized gimbal focus route should reload");
  if (!focus_reloaded.waypoints.empty() && !focus_reloaded.waypoints[0].tasks.empty()) {
    ok &= require(std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(focus_reloaded.waypoints[0].tasks[0].plugin_payload).focus_mode == "manual" &&
                  std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(focus_reloaded.waypoints[0].tasks[0].plugin_payload).manual_focus_position == 28750,
                  "gimbal focus should survive route serialization");
  }
  const auto invalid_focus_path = std::filesystem::temp_directory_path() /
                                  "inspection_task_hub_gimbal_focus_invalid.yaml";
  {
    std::ofstream out(invalid_focus_path);
    out << "route:\n"
        << "  name: invalid_gimbal_focus\n"
        << "  waypoints:\n"
        << "    - id: 1\n"
        << "      frame_id: map\n"
        << "      position: [0.0, 0.0, 0.0]\n"
        << "      orientation: [0.0, 0.0, 0.0, 1.0]\n"
        << "      tasks: [{id: 101, type: gimbal, data: {focus_mode: manual}}]\n";
  }
  inspection_task_hub::RouteDef invalid_focus_route;
  ok &= require(!manager.load_route(invalid_focus_path.string(), invalid_focus_route),
                "manual focus without a position should be rejected");
  const auto nested_focus_path = std::filesystem::temp_directory_path() /
                                 "inspection_task_hub_gimbal_focus_nested.yaml";
  {
    std::ofstream out(nested_focus_path);
    out << "route:\n"
        << "  name: legacy_nested_gimbal_focus\n"
        << "  waypoints:\n"
        << "    - id: 1\n"
        << "      frame_id: map\n"
        << "      position: [0.0, 0.0, 0.0]\n"
        << "      orientation: [0.0, 0.0, 0.0, 1.0]\n"
        << "      tasks: [{id: 101, type: gimbal, data: {focus: {mode: center}}}]\n";
  }
  inspection_task_hub::RouteDef nested_focus_route;
  ok &= require(!manager.load_route(nested_focus_path.string(), nested_focus_route),
                "nested focus object should be rejected with flat schema");

  for (const auto& data : {"{}", "{focus_mode: \"\"}", "{focus_mode: null}",
                          "{focus_mode: \"\", manual_focus_position: 28750}",
                          "{focus_mode: null, manual_focus_position: null}"}) {
    {
      std::ofstream out(invalid_focus_path);
      out << "route:\n  name: disabled_focus\n  waypoints:\n"
          << "    - id: 1\n      position: [0, 0, 0]\n      tasks:\n"
          << "        - id: 101\n          type: gimbal\n          data: " << data << "\n";
    }
    inspection_task_hub::RouteDef disabled_focus_route;
    const bool loaded = manager.load_route(invalid_focus_path.string(), disabled_focus_route);
    ok &= require(loaded, std::string("disabled focus should load: ") + data);
    if (loaded) {
      const auto& config = std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(disabled_focus_route.waypoints.at(0).tasks.at(0).plugin_payload);
      ok &= require(config.focus_mode.empty() && config.manual_focus_position == 0,
                    "disabled focus must not retain mode or manual position");
      ok &= require(manager.save_route(focus_saved_path.string(), disabled_focus_route),
                    "disabled focus should serialize");
      const auto saved = YAML::LoadFile(focus_saved_path.string());
      const auto saved_data = saved["route"]["waypoints"][0]["tasks"][0]["data"];
      ok &= require(!saved_data["focus_mode"] && !saved_data["manual_focus_position"],
                    "disabled focus fields should be omitted when saving");
    }
  }

  std::filesystem::remove(path);
  std::filesystem::remove(yaw_path);
  std::filesystem::remove(enabled_path);
  std::filesystem::remove(invalid_end_path);
  std::filesystem::remove(gps_path);
  std::filesystem::remove(focus_path);
  std::filesystem::remove(focus_saved_path);
  std::filesystem::remove(invalid_focus_path);
  std::filesystem::remove(nested_focus_path);
  if (!ok) {
    return EXIT_FAILURE;
  }

  std::cout << "PASS route_manager_multi_waypoint_defaults_test" << std::endl;
  return EXIT_SUCCESS;
}
