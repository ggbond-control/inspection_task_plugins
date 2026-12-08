#include "business_config_test_support.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "executors/manual_focus_calibration.hpp"
#include "core/route/route_manager.hpp"
using namespace inspection_task_hub;
using inspection_task_plugins::calibrated_manual_focus;

namespace {
bool load(const std::string& data, RouteDef& route, std::string* error = nullptr) {
  static unsigned index = 0;
  const auto path = std::filesystem::temp_directory_path() /
      ("focus_calibration_" + std::to_string(++index) + ".yaml");
  {
    std::ofstream out(path);
    out << "route:\n  name: focus_test\n  waypoints:\n"
           "    - id: 1\n      frame_id: map_000\n      position: [10, 20, 999]\n"
           "      tasks:\n        - id: 101\n          type: gimbal\n          data:\n" << data;
  }
  RouteManager manager;
  inspection_task_plugins::test::register_gimbal(manager);
  const bool ok = manager.load_route(path.string(), route);
  if (error) *error = manager.get_last_error();
  std::filesystem::remove(path);
  return ok;
}
const std::string base = "            command_type: dual_coordinate\n"
                         "            target_position: [13, 20, -999]\n"
                         "            zoom_level: 5\n            focus_mode: manual\n";
}
TEST(ManualFocus, EmptyFormsRemainAutomaticUntilExecution) {
  for (const auto& value : {std::string(), std::string("null"), std::string("\"\""), std::string("0"), std::string("\"0\"")}) {
    RouteDef route;
    ASSERT_TRUE(load(base + "            manual_focus_position: " + value + "\n", route));
    const auto& focus = std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload);
    EXPECT_EQ(focus.manual_focus_position, 0);
    EXPECT_EQ(focus.target_frame_id, "world");
  }
  RouteDef route;
  ASSERT_TRUE(load(base, route));
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload).manual_focus_position, 0);
}
TEST(ManualFocus, ExplicitValueBypassesCalibrationAndAngleAllowed) {
  RouteDef route;
  ASSERT_TRUE(load("            command_type: angle\n            focus_mode: manual\n"
                   "            manual_focus_position: 45561\n", route));
  const auto& focus = std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload);
  EXPECT_EQ(focus.manual_focus_position, 45561);
}
TEST(ManualFocus, RejectsMissingTargetUnsupportedZoomAndBadValue) {
  RouteDef route;
  EXPECT_FALSE(load("            command_type: angle\n            focus_mode: manual\n", route));
  EXPECT_FALSE(load("            command_type: dual_coordinate\n            focus_mode: manual\n", route));
  EXPECT_FALSE(load(base + "            manual_focus_position: -1\n", route));
  EXPECT_FALSE(load(base + "            manual_focus_position: abc\n", route));
  EXPECT_FALSE(load(base + "            manual_focus_position: 1.5\n", route));
  auto unsupported = base;
  unsupported.replace(unsupported.find("zoom_level: 5"), 13, "zoom_level: 4");
  EXPECT_FALSE(load(unsupported, route));
  auto far = base;
  far.replace(far.find("[13, 20, -999]"), 14, "[30, 20, -999]");
  ASSERT_TRUE(load(far, route));
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload).manual_focus_position, 0);
}
TEST(ManualFocus, DisabledModeIgnoresFocusPosition) {
  for (const auto& mode : {"null", "\"\""}) {
    RouteDef route;
    ASSERT_TRUE(load(std::string("            focus_mode: ") + mode +
                     "\n            manual_focus_position: invalid\n", route));
    EXPECT_TRUE(std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload).focus_mode.empty());
  }
}
TEST(ManualFocus, CalibratedCurvesAreIntegerMonotonicAndBounded) {
  const auto path = std::string(CALIBRATION_SOURCE_PATH);
  const auto root = YAML::LoadFile(path);
  for (const auto& e : root["calibrations"]) {
    const double zoom = e["zoom_level"].as<double>();
    const double lo = e["fit"]["distance_min_m"].as<double>();
    const double hi = e["fit"]["distance_max_m"].as<double>();
    int32_t previous = std::numeric_limits<int32_t>::max();
    for (int i = 0; i <= 100; ++i) {
      const auto value = calibrated_manual_focus(path, zoom, lo+(hi-lo)*i/100);
      EXPECT_GT(value, 0);
      EXPECT_LE(value, previous);
      previous = value;
    }
    EXPECT_GT(calibrated_manual_focus(path, zoom, lo-0.01), 0);
    EXPECT_GT(calibrated_manual_focus(path, zoom, hi+0.01), 0);
  }
  EXPECT_THROW(calibrated_manual_focus(path, 4, 3), std::runtime_error);
  EXPECT_THROW(calibrated_manual_focus(path, 5, 0), std::runtime_error);
}

TEST(ManualFocus, Task1111DistanceExtrapolates) {
  RouteDef route;
  auto data = base;
  data.replace(data.find("[13, 20, -999]"), 14, "[-0.184, 20.046, 1.2]");
  ASSERT_TRUE(load(data, route));
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(route.waypoints.at(0).tasks.at(0).plugin_payload).manual_focus_position, 0);
  EXPECT_GT(calibrated_manual_focus(CALIBRATION_SOURCE_PATH, 5, 15.6672042496), 0);
}

TEST(ManualFocus, SavedRoutePreservesAutomaticIntentAndTargetFrame) {
  RouteDef route, reloaded;
  ASSERT_TRUE(load(base + "            target_frame_id: map_001\n", route));
  const auto path = std::filesystem::temp_directory_path() / "focus_auto_roundtrip.yaml";
  RouteManager manager;
  inspection_task_plugins::test::register_gimbal(manager);
  ASSERT_TRUE(manager.save_route(path.string(), route));
  ASSERT_TRUE(manager.load_route(path.string(), reloaded));
  std::filesystem::remove(path);
  const auto& focus = std::any_cast<const inspection_task_plugins::GimbalTaskConfig&>(reloaded.waypoints.at(0).tasks.at(0).plugin_payload);
  EXPECT_EQ(focus.manual_focus_position, 0);
  EXPECT_EQ(focus.target_frame_id, "map_001");
}

TEST(ManualFocus, RejectsNonFiniteTargetsAndEmptyFrame) {
  RouteDef route;
  ASSERT_FALSE(load(base + "            target_x: .nan\n", route));
  ASSERT_FALSE(load(base + "            target_frame_id: \"\"\n", route));
}
