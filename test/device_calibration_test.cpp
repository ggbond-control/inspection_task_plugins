#include "business_config_test_support.hpp"
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "core/coordinator/task_coordinator.hpp"

namespace inspection_task_hub {
namespace {

const auto& gimbal_command(const Event& event) {
  return std::any_cast<const inspection_task_plugins::GimbalCommand&>(event.plugin_payload);
}


class DeviceCalibrationTest : public ::testing::Test {
 protected:
  void SetUp() override {
    inspection_task_plugins::test::register_gimbal(coordinator.get_route_manager());
    dir = std::filesystem::temp_directory_path() /
          ("device_calibration_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    route_path = (dir / "route.yaml").string();
    calibration_path = (dir / "calibration.yaml").string();
    WriteCalibration("[0.23, -0.02, 0.25]");
    WriteRoute();
    coordinator.get_route_manager().task_config_parsers().add_route_preparer(
        [this](RouteDef& route, std::vector<Event>& notices) {
          inspection_task_plugins::prepare_gimbal_calibration(route, notices,
              [this]() { return calibration_path; });
        });
    coordinator.get_event_bus().subscribe("device_calibration_loaded", [this](const Event& event) {
      calibration_notices.push_back(event.message);
    });
    coordinator.get_event_bus().subscribe("execute_gimbal_task", [this](const Event& e) {
      commands.push_back(e);
    });
    coordinator.get_event_bus().subscribe("waypoint_goal_requested", [this](const Event&) {
      ++navigation_count;
    });
  }
  void TearDown() override { std::filesystem::remove_all(dir); }
  void WriteCalibration(const std::string& offset, int version = 1) {
    std::ofstream(calibration_path) << "version: " << version
        << "\ngimbal:\n  mount_offset: " << offset << "\n";
  }
  void WriteRoute(const std::string& command = "dual_coordinate") {
    std::ofstream(route_path) << R"yaml(route:
  name: calibration_test
  gimbal_config:
    gimbal_mount_offset: [99, 99, 99]
  waypoints:
    - id: 1
      position: [0, 0, 0]
      orientation: [0, 0, 0, 1]
      arrival_action: execute_tasks
      tasks:
        - id: 101
          type: gimbal
          timing: after_arrival
          max_retry: 1
          data:
            target_position: [4, 1, 1.2]
            command_type: )yaml" << command << "\n";
  }
  bool Start(std::string* error = nullptr) {
    return coordinator.start_route(route_path, error);
  }
  void Arrive() {
    coordinator.process_route();
    coordinator.on_waypoint_reached(1);
    coordinator.process_route();
  }
  std::filesystem::path dir;
  std::string route_path, calibration_path;
  TaskCoordinator coordinator;
  std::vector<Event> commands;
  std::vector<std::string> calibration_notices;
  int navigation_count = 0;
};

TEST_F(DeviceCalibrationTest, SynchronousGimbalFailureUsesRetryAndSkipImmediately) {
  coordinator.get_event_bus().subscribe("execute_gimbal_task", [this](const Event& event) {
    coordinator.on_gimbal_task_result(event.task_id, false, "missing horizon pose");
  });
  ASSERT_TRUE(Start());
  Arrive();
  for (int i = 0; i < 10; ++i) coordinator.process_route();
  EXPECT_EQ(commands.size(), 2U);  // Initial attempt plus one configured retry.
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::COMPLETED);
}

TEST_F(DeviceCalibrationTest, LocalFileOverridesLegacyRouteAndReachesCommand) {
  ASSERT_TRUE(Start());
  Arrive();
  ASSERT_EQ(commands.size(), 1U);
  ASSERT_EQ(calibration_notices.size(), 1U);
  EXPECT_NE(calibration_notices.front().find("mount_offset=[0.230000,-0.020000,0.250000] meters"),
            std::string::npos);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).mount_offset[0], .23);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).mount_offset[1], -.02);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).mount_offset[2], .25);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).config.target_x, 4);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).config.target_y, 1);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).config.target_z, 1.2);
}

TEST_F(DeviceCalibrationTest, SnapshotSurvivesFileChangePauseAndRetryThenReloadsOnNewStart) {
  ASSERT_TRUE(Start());
  WriteCalibration("[0.5, 0.1, 0.6]");
  ASSERT_TRUE(coordinator.pause_route());
  ASSERT_TRUE(coordinator.resume_route());
  Arrive();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_DOUBLE_EQ(gimbal_command(commands.back()).mount_offset[0], .23);
  coordinator.on_gimbal_task_result(101, false, "mock failure");
  for (int i = 0; i < 5; ++i) coordinator.process_route();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_DOUBLE_EQ(gimbal_command(commands.back()).mount_offset[0], .23);
  ASSERT_TRUE(coordinator.cancel_route());
  ASSERT_TRUE(Start());
  Arrive();
  ASSERT_EQ(commands.size(), 3U);
  EXPECT_DOUBLE_EQ(gimbal_command(commands.back()).mount_offset[0], .5);
  EXPECT_DOUBLE_EQ(gimbal_command(commands.back()).mount_offset[1], .1);
  EXPECT_DOUBLE_EQ(gimbal_command(commands.back()).mount_offset[2], .6);
}

TEST_F(DeviceCalibrationTest, InvalidCalibrationPreventsAnyExecution) {
  for (const auto& offset : {"[1, 2]", "[1, 2, 3, 4]", "[.nan, 0, 0]",
                             "[0, .inf, 0]", "[bad, 0, 0]", "['0.23', 0, 0]"}) {
    WriteCalibration(offset);
    std::string error;
    EXPECT_FALSE(Start(&error)) << offset;
    EXPECT_NE(error.find("Invalid device calibration"), std::string::npos) << error;
    EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::IDLE);
    coordinator.process_route();
    EXPECT_EQ(navigation_count, 0);
    EXPECT_TRUE(commands.empty());
  }
  WriteCalibration("[0, 0, 0]", 2);
  EXPECT_FALSE(Start());
  std::ofstream(calibration_path) << "version: 1\n";
  EXPECT_FALSE(Start());
  std::filesystem::remove(calibration_path);
  EXPECT_FALSE(Start());
}

TEST_F(DeviceCalibrationTest, ZeroOffsetIsValid) {
  WriteCalibration("[0, 0, 0]");
  ASSERT_TRUE(Start());
  Arrive();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_DOUBLE_EQ(gimbal_command(commands[0]).mount_offset[0], 0);
}

TEST_F(DeviceCalibrationTest, AngleRouteDoesNotRequireCalibration) {
  WriteRoute("angle");
  std::filesystem::remove(calibration_path);
  ASSERT_TRUE(Start());
  EXPECT_TRUE(calibration_notices.empty());
  Arrive();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_EQ(gimbal_command(commands[0]).config.command_type, "angle");
}

TEST_F(DeviceCalibrationTest, RouteSaveDoesNotExportLocalCalibration) {
  ASSERT_TRUE(Start());
  auto& manager = coordinator.get_route_manager();
  const auto saved = (dir / "saved.yaml").string();
  ASSERT_TRUE(manager.save_route(saved, manager.get_current_route()));
  const auto root = YAML::LoadFile(saved);
  EXPECT_FALSE(root["route"]["gimbal_config"]["gimbal_mount_offset"]);
  EXPECT_FALSE(root["route"]["device_calibration"]);
}

}  // namespace
}  // namespace inspection_task_hub
