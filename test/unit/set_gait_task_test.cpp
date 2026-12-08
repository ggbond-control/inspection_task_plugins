#include "business_config_test_support.hpp"
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <utility>
#include <unistd.h>

#include "core/coordinator/task_coordinator.hpp"

namespace inspection_task_hub {
namespace {

class SetGaitTaskTest : public ::testing::Test {
 protected:
  void SetUp() override {
    inspection_task_plugins::test::register_motion(coordinator.get_route_manager());
    path = (std::filesystem::temp_directory_path() /
            ("set_gait_task_" + std::to_string(::getpid()) + ".yaml")).string();
    Write();
    coordinator.get_event_bus().subscribe("execute_set_gait_task", [this](const Event& e) {
      commands.push_back(e);
    });
    coordinator.get_event_bus().subscribe("waypoint_goal_requested", [this](const Event& e) {
      goals.push_back(e.waypoint_id);
    });
  }
  void TearDown() override { std::filesystem::remove(path); }
  void Write(const std::string& extra = "", uint32_t timeout = 30,
             const std::string& gait = "l_stair") {
    std::ofstream out(path);
    out << R"yaml(route:
  name: gait_test
  charge_config:
    enabled: true
    charge_pose:
      frame_id: map
      position: [0.0, 0.0, 0.0]
      yaw: 0.0
  waypoints:
    - id: 1
      frame_id: map
      position: [0.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 101
          type: set_gait
)yaml" << "          gait: " << gait << "\n"
       << "          timeout: " << timeout << "\n" << extra << R"yaml(    - id: 2
      frame_id: map
      position: [1.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 201
          type: set_gait
          gait: MOUNTAIN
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
    coordinator.on_set_gait_result(e.task_id, e.gait_request_id, success,
                                  success ? "confirmed" : "SDK rejected gait");
  }
  std::string path;
  TaskCoordinator coordinator;
  std::vector<Event> commands;
  std::vector<uint32_t> goals;
};

TEST_F(SetGaitTaskTest, BothBoundariesWaitForServiceResults) {
  Begin();
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::SetGaitTaskConfig&>(commands[0].plugin_payload).gait, "L_STAIR");
  EXPECT_EQ(commands[0].timeout_seconds, 30U);
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  ASSERT_EQ(goals, std::vector<uint32_t>({1, 2}));
  coordinator.on_waypoint_reached(2);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::SetGaitTaskConfig&>(commands[1].plugin_payload).gait, "MOUNTAIN");
  EXPECT_EQ(commands[1].timeout_seconds, 40U);
  EXPECT_EQ(goals.size(), 2U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2, 3}));
}

TEST_F(SetGaitTaskTest, ConfirmedFailureStillSkipsByDefault) {
  Begin();
  Result(false);
  EXPECT_EQ(coordinator.get_task_state_manager().get_state(101), TaskStateEnum::FAILED);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2}));
}

TEST_F(SetGaitTaskTest, RetryWaitsForThePreviousResult) {
  Write("          max_retry: 1\n");
  Begin();
  Tick();
  EXPECT_EQ(commands.size(), 1U);
  Result(false);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_NE(commands[0].gait_request_id, commands[1].gait_request_id);
  Result(true, 0);  // An old result cannot complete the new attempt.
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_F(SetGaitTaskTest, TimeoutPausesAndLateSuccessRequiresExplicitResume) {
  Begin();
  const auto e = commands[0];
  coordinator.on_set_gait_timeout(e.task_id, e.gait_request_id);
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

TEST_F(SetGaitTaskTest, TimeoutThenExplicitFailurePreservesSkipPolicy) {
  Begin();
  const auto e = commands[0];
  coordinator.on_set_gait_timeout(e.task_id, e.gait_request_id);
  Result(false);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_F(SetGaitTaskTest, LateFailureDoesNotStartSafetyNavigationWhilePaused) {
  Write("          failure_handling: return_to_safety\n");
  Begin();
  const auto e = commands[0];
  coordinator.on_set_gait_timeout(e.task_id, e.gait_request_id);
  Result(false);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  EXPECT_EQ(goals.size(), 1U);
  ASSERT_TRUE(coordinator.resume_route());
  EXPECT_EQ(goals.size(), 2U);
  EXPECT_EQ(coordinator.get_waypoint_state(), WaypointStateEnum::RETURNING_TO_SAFETY);
}

TEST_F(SetGaitTaskTest, CancelDoesNotRestoreGaitOrLetLateResultAdvance) {
  Begin();
  ASSERT_TRUE(coordinator.cancel_route());
  Result(true);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::CANCELLED);
  EXPECT_EQ(goals.size(), 1U);
  EXPECT_EQ(commands.size(), 1U);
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

TEST_F(SetGaitTaskTest, CancelAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_set_gait_timeout(old.task_id, old.gait_request_id);
  ASSERT_TRUE(coordinator.cancel_route());
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  const auto goal_count = goals.size();
  coordinator.on_set_gait_result(old.task_id, old.gait_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 1);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_F(SetGaitTaskTest, FailureAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_set_gait_timeout(old.task_id, old.gait_request_id);
  ASSERT_TRUE(coordinator.fail_route(coordinator.active_route_execution_id(), "TEST_FAULT", "injected"));
  ASSERT_TRUE(coordinator.start_route(path));
  coordinator.process_route();
  coordinator.on_waypoint_reached(1);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  const auto goal_count = goals.size();
  coordinator.on_set_gait_result(old.task_id, old.gait_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 1);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_F(SetGaitTaskTest, PauseKeepsGaitAndDoesNotRedispatch) {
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

TEST_F(SetGaitTaskTest, AutomaticChargeCannotBypassPendingGait) {
  Begin();
  coordinator.trigger_charge();
  EXPECT_NE(coordinator.get_waypoint_state(), WaypointStateEnum::CHARGING);
  EXPECT_FALSE(coordinator.check_and_trigger_pre_charge_if_needed(1));
  EXPECT_EQ(goals.size(), 1U);
}

TEST_F(SetGaitTaskTest, RejectsMultiWaypointGaitInsteadOfDispatchingCapture) {
  Write("          multi_waypoint: true\n          end_waypoint_id: 2\n");
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_F(SetGaitTaskTest, RejectsZeroTimeout) {
  Write("", 0);
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_F(SetGaitTaskTest, RejectsUnknownGait) {
  Write("", 30, "unknown_gait");
  EXPECT_FALSE(coordinator.start_route(path));
}

class D1SetGaitTaskTest : public SetGaitTaskTest,
                          public ::testing::WithParamInterface<std::pair<std::string, std::string>> {};

TEST_P(D1SetGaitTaskTest, NormalizesAndWaitsForDeviceConfirmation) {
  Write("", 30, GetParam().first);
  Begin();
  EXPECT_EQ(std::any_cast<const inspection_task_plugins::SetGaitTaskConfig&>(commands[0].plugin_payload).gait, GetParam().second);
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2}));
}

INSTANTIATE_TEST_SUITE_P(D1Postures, D1SetGaitTaskTest, ::testing::Values(
    std::make_pair("CrawlWalk", "CRAWL_WALK"),
    std::make_pair("crawl_walk", "CRAWL_WALK"),
    std::make_pair("Climb", "CLIMB"),
    std::make_pair("slim", "SLIM"),
    std::make_pair("DSB", "DSB")));

}  // namespace
}  // namespace inspection_task_hub
