#include "business_config_test_support.hpp"
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "core/coordinator/task_coordinator.hpp"

namespace inspection_task_hub {
namespace {

class SetSpeedLimitTaskTest : public ::testing::Test {
 protected:
  void SetUp() override {
    inspection_task_plugins::test::register_motion(coordinator.get_route_manager());
    path = (std::filesystem::temp_directory_path() /
            ("set_speed_limit_task_" + std::to_string(::getpid()) + ".yaml")).string();
    Write();
    coordinator.get_event_bus().subscribe("execute_set_speed_limit_task", [this](const Event& e) {
      commands.push_back(e);
    });
    coordinator.get_event_bus().subscribe("waypoint_goal_requested", [this](const Event& e) {
      goals.push_back(e.waypoint_id);
      limits.push_back(e.navigation.speed_limit_mps);
    });
  }
  void TearDown() override { std::filesystem::remove(path); }
  void Write(const std::string& extra = "", uint32_t timeout = 30) {
    std::ofstream out(path);
    out << R"yaml(route:
  name: speed_test
  charge_config:
    enabled: true
    charge_pose:
      frame_id: map
      position: [0.0, 0.0, 0.0]
      yaw: 0.0
  navigation_defaults: {speed_limit_mps: 1.0}
  waypoints:
    - id: 1
      frame_id: map
      position: [0.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 101
          type: set_speed_limit
          speed_limit_mps: 0.5
)yaml" << "          timeout: " << timeout << "\n" << extra << R"yaml(    - id: 2
      frame_id: map
      position: [1.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 201
          type: set_speed_limit
          reset: true
          timeout: 40
    - id: 3
      frame_id: map
      position: [2.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks: []
)yaml";
  }
  void Begin() {
    ASSERT_TRUE(coordinator.start_route(path));
    coordinator.process_route();
    EXPECT_EQ(goals, std::vector<uint32_t>({1}));
    coordinator.on_waypoint_reached(1);
    coordinator.process_route();
    ASSERT_EQ(commands.size(), 1U);
  }
  void Tick(int n = 5) { while (n--) coordinator.process_route(); }
  void Result(bool success, size_t index = 0) {
    const auto e = commands.at(index);
    coordinator.on_set_speed_limit_result(e.speed_request_id, success,
                                  success ? "confirmed" : "Controller rejected speed limit");
  }
  std::string path;
  TaskCoordinator coordinator;
  std::vector<Event> commands;
  std::vector<uint32_t> goals;
  std::vector<double> limits;
};

TEST_F(SetSpeedLimitTaskTest, BothBoundariesWaitForServiceResults) {
  Begin();
  EXPECT_EQ(commands[0].speed_limit_mps, 0.5);
  EXPECT_EQ(commands[0].timeout_seconds, 30U);
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  ASSERT_EQ(goals, std::vector<uint32_t>({1, 2}));
  coordinator.on_waypoint_reached(2);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_EQ(commands[1].speed_limit_mps, 1.0);
  EXPECT_EQ(commands[1].timeout_seconds, 40U);
  EXPECT_EQ(goals.size(), 2U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2, 3}));
  EXPECT_EQ(limits, std::vector<double>({1.0, 0.5, 1.0}));
}

TEST_F(SetSpeedLimitTaskTest, ConfirmedFailureStillSkipsByDefault) {
  Begin();
  Result(false);
  EXPECT_EQ(coordinator.get_task_state_manager().get_state(101), TaskStateEnum::FAILED);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2}));
}

TEST_F(SetSpeedLimitTaskTest, RetryWaitsForThePreviousResult) {
  Write("          max_retry: 1\n");
  Begin();
  Tick();
  EXPECT_EQ(commands.size(), 1U);
  Result(false);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_NE(commands[0].speed_request_id, commands[1].speed_request_id);
  Result(true, 0);  // An old result cannot complete the new attempt.
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_F(SetSpeedLimitTaskTest, TimeoutPausesAndLateSuccessRequiresExplicitResume) {
  Begin();
  const auto e = commands[0];
  coordinator.on_set_speed_limit_timeout(e.speed_request_id);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  EXPECT_FALSE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  EXPECT_EQ(goals.size(), 1U);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(goals.size(), 2U);
  EXPECT_EQ(commands.size(), 1U);
}

TEST_F(SetSpeedLimitTaskTest, TimeoutThenExplicitFailurePreservesSkipPolicy) {
  Begin();
  const auto e = commands[0];
  coordinator.on_set_speed_limit_timeout(e.speed_request_id);
  Result(false);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_F(SetSpeedLimitTaskTest, LateFailureDoesNotStartSafetyNavigationWhilePaused) {
  Write("          failure_handling: return_to_safety\n");
  Begin();
  const auto e = commands[0];
  coordinator.on_set_speed_limit_timeout(e.speed_request_id);
  Result(false);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  EXPECT_EQ(goals.size(), 1U);
  ASSERT_TRUE(coordinator.resume_route());
  EXPECT_EQ(goals.size(), 2U);
  EXPECT_EQ(coordinator.get_waypoint_state(), WaypointStateEnum::RETURNING_TO_SAFETY);
}

TEST_F(SetSpeedLimitTaskTest, CancelRetiresLateResultAndCleanupDoesNotBlockNewRoute) {
  Begin();
  ASSERT_TRUE(coordinator.cancel_route());
  Result(true);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::CANCELLED);
  EXPECT_EQ(goals.size(), 1U);
  EXPECT_EQ(commands.size(), 1U);
  auto cleanup = coordinator.take_speed_limit_cleanup_request();
  ASSERT_TRUE(cleanup);
  EXPECT_TRUE(cleanup->speed_limit_cleanup);
  coordinator.on_set_speed_limit_result(cleanup->speed_request_id, true, "cleared");
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  Result(true, 0);
  Tick();
  EXPECT_EQ(goals.size(), 2U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals.size(), 3U);
}

TEST_F(SetSpeedLimitTaskTest, CancelAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_set_speed_limit_timeout(old.speed_request_id);
  ASSERT_TRUE(coordinator.cancel_route());
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  const auto goal_count = goals.size();
  coordinator.on_set_speed_limit_result(old.speed_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 1);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_F(SetSpeedLimitTaskTest, FailureAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_set_speed_limit_timeout(old.speed_request_id);
  ASSERT_TRUE(coordinator.fail_route(coordinator.active_route_execution_id(), "TEST_FAULT", "injected"));
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  const auto goal_count = goals.size();
  coordinator.on_set_speed_limit_result(old.speed_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 1);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_F(SetSpeedLimitTaskTest, PauseKeepsSpeedAndDoesNotRedispatch) {
  Begin();
  ASSERT_TRUE(coordinator.pause_route());
  EXPECT_FALSE(coordinator.resume_route());
  Result(true);
  EXPECT_EQ(commands.size(), 1U);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(commands.size(), 1U);
  EXPECT_EQ(goals.size(), 2U);
}

TEST_F(SetSpeedLimitTaskTest, AutomaticChargeCannotBypassPendingSpeed) {
  Begin();
  coordinator.trigger_charge();
  EXPECT_NE(coordinator.get_waypoint_state(), WaypointStateEnum::CHARGING);
  EXPECT_FALSE(coordinator.check_and_trigger_pre_charge_if_needed(1));
  EXPECT_EQ(goals.size(), 1U);
}

TEST_F(SetSpeedLimitTaskTest, RejectsMultiWaypointSpeedTask) {
  Write("          multi_waypoint: true\n          end_waypoint_id: 2\n");
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_F(SetSpeedLimitTaskTest, RejectsZeroTimeout) {
  Write("", 0);
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_F(SetSpeedLimitTaskTest, BeforeNextWaypointMatchesExistingPreNavigationTiming) {
  Write("          timing: before_next_waypoint\n");
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_TRUE(goals.empty());
  Result(true);
  Tick();
  ASSERT_EQ(goals, std::vector<uint32_t>({1}));
  EXPECT_EQ(limits, std::vector<double>({0.5}));
}

TEST_F(SetSpeedLimitTaskTest, CompletedRouteCanStartSuccessorWithoutCleanupResponse) {
  Begin();
  Result(true);
  Tick();
  coordinator.on_waypoint_reached(2);
  Tick();
  Result(true, 1);
  Tick();
  coordinator.on_waypoint_reached(3);
  Tick();
  ASSERT_EQ(coordinator.get_route_state(), RouteStateEnum::COMPLETED);
  auto cleanup = coordinator.take_speed_limit_cleanup_request();
  ASSERT_TRUE(cleanup);
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 3U);
  // Neither the old successful command nor unfinished cleanup can finish the
  // new route's command, even though the YAML task IDs are reused.
  Result(true, 0);
  coordinator.on_set_speed_limit_result(cleanup->speed_request_id, true, "stale cleanup");
  Tick();
  EXPECT_EQ(commands.size(), 3U);
  EXPECT_EQ(goals.size(), 4U);
  Result(true, 2);
  Tick();
  EXPECT_EQ(goals.size(), 5U);
}

TEST_F(SetSpeedLimitTaskTest, InvalidTargetsAreRejectedAndActionsSurviveSaving) {
  for (const auto* bad : {"0", "-1", ".nan", ".inf", "true"}) {
    Write();
    std::ifstream input(path);
    std::string yaml((std::istreambuf_iterator<char>(input)), {});
    yaml.replace(yaml.find("speed_limit_mps: 0.5"), 20, std::string("speed_limit_mps: ") + bad);
    std::ofstream(path) << yaml;
    EXPECT_FALSE(coordinator.start_route(path)) << bad;
  }
  Write("          reset: true\n");
  EXPECT_FALSE(coordinator.start_route(path));
  Write();
  RouteManager manager;
  inspection_task_plugins::test::register_motion(manager);
  RouteDef route;
  ASSERT_TRUE(manager.load_route(path, route));
  ASSERT_TRUE(manager.save_route(path, route));
  ASSERT_TRUE(manager.load_route(path, route));
  EXPECT_DOUBLE_EQ(std::any_cast<const inspection_task_plugins::SetSpeedLimitTaskConfig&>(route.waypoints[0].tasks[0].plugin_payload).speed_limit_mps, .5);
  EXPECT_TRUE(std::any_cast<const inspection_task_plugins::SetSpeedLimitTaskConfig&>(route.waypoints[1].tasks[0].plugin_payload).reset);
}

}  // namespace
}  // namespace inspection_task_hub
