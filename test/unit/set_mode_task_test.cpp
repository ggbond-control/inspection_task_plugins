#include "business_config_test_support.hpp"
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "core/coordinator/task_coordinator.hpp"

namespace inspection_task_hub {
namespace {

class SetModeTaskTest : public ::testing::TestWithParam<std::string> {
 protected:
  void SetUp() override {
    inspection_task_plugins::test::register_motion(coordinator.get_route_manager());
    path = (std::filesystem::temp_directory_path() /
            ("set_mode_task_" + std::to_string(::getpid()) + ".yaml")).string();
    Write();
    coordinator.get_event_bus().subscribe("execute_mode_task", [this](const Event& e) {
      commands.push_back(e);
    });
    coordinator.get_event_bus().subscribe("waypoint_goal_requested", [this](const Event& e) {
      goals.push_back(e.waypoint_id);
    });
  }
  void TearDown() override { std::filesystem::remove(path); }
  void Write(const std::string& extra = "", uint32_t timeout = 30) {
    std::ofstream out(path);
    out << R"yaml(route:
  name: mode_test
  charge_config:
    enabled: true
    charge_pose:
      frame_id: map
      position: [0.0, 0.0, 0.0]
      yaw: 0.0
  navigation_defaults: {perception_mode: normal}
  waypoints:
    - id: 1
      frame_id: map
      position: [0.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 101
          type: set_perception_mode
          mode: window
)yaml" << "          timeout: " << timeout << "\n" << extra << R"yaml(    - id: 2
      frame_id: map
      position: [1.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks:
        - id: 201
          type: set_perception_mode
          reset: true
          timeout: 40
    - id: 3
      frame_id: map
      position: [2.0, 0.0, 0.0]
      orientation: [0.0, 0.0, 0.0, 1.0]
      tasks: []
)yaml";
    out.close();
    if (GetParam() == "obstacle") {
      std::ifstream input(path);
      std::string yaml((std::istreambuf_iterator<char>(input)), {});
      for (const auto& [from, to] : std::vector<std::pair<std::string, std::string>>{
          {"perception_mode: normal", "obstacle_policy: avoid"},
          {"set_perception_mode", "set_obstacle_policy"}, {"mode: window", "policy: stop"}}) {
        size_t position = 0;
        while ((position = yaml.find(from, position)) != std::string::npos) {
          yaml.replace(position, from.size(), to); position += to.size();
        }
      }
      std::ofstream(path) << yaml;
    }
  }
  std::string target() const { return GetParam() == "obstacle" ? "stop" : "window"; }
  std::string initial() const { return GetParam() == "obstacle" ? "avoid" : "normal"; }
  void Begin() {
    ASSERT_TRUE(coordinator.start_route(path));
    EXPECT_EQ(coordinator.route_status().phase, inspection_interfaces::msg::RouteStatus::PREPARING);
    coordinator.process_route();
    ASSERT_EQ(commands.size(), 1U);
    EXPECT_TRUE(commands[0].mode_initialization);
    EXPECT_EQ(coordinator.route_status().phase, inspection_interfaces::msg::RouteStatus::PREPARING);
    coordinator.on_mode_result(commands[0].mode_request_id, true, "initialized");
    EXPECT_EQ(coordinator.route_status().phase, inspection_interfaces::msg::RouteStatus::WAITING);
    commands.clear();
    coordinator.process_route();
    EXPECT_EQ(goals, std::vector<uint32_t>({1}));
    coordinator.on_waypoint_reached(1);
    coordinator.process_route();
    ASSERT_EQ(commands.size(), 1U);
  }
  void Tick(int n = 5) { while (n--) coordinator.process_route(); }
  void Result(bool success, size_t index = 0) {
    const auto e = commands.at(index);
    coordinator.on_mode_result(e.mode_request_id, success,
                                  success ? "confirmed" : "Controller rejected mode");
  }
  std::string path;
  TaskCoordinator coordinator;
  std::vector<Event> commands;
  std::vector<uint32_t> goals;
};

TEST_P(SetModeTaskTest, BothBoundariesWaitForServiceResults) {
  Begin();
  EXPECT_EQ(commands[0].mode_value, target());
  EXPECT_EQ(commands[0].timeout_seconds, 30U);
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  ASSERT_EQ(goals, std::vector<uint32_t>({1, 2}));
  coordinator.on_waypoint_reached(2);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_EQ(commands[1].mode_value, initial());
  EXPECT_EQ(commands[1].timeout_seconds, 40U);
  EXPECT_EQ(goals.size(), 2U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2, 3}));

}

TEST_P(SetModeTaskTest, ConfirmedFailureStillSkipsByDefault) {
  Begin();
  Result(false);
  EXPECT_EQ(coordinator.get_task_state_manager().get_state(101), TaskStateEnum::FAILED);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  EXPECT_EQ(goals, std::vector<uint32_t>({1, 2}));
}

TEST_P(SetModeTaskTest, RetryWaitsForThePreviousResult) {
  Write("          max_retry: 1\n");
  Begin();
  Tick();
  EXPECT_EQ(commands.size(), 1U);
  Result(false);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_NE(commands[0].mode_request_id, commands[1].mode_request_id);
  Result(true, 0);  // An old result cannot complete the new attempt.
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_P(SetModeTaskTest, TimeoutPausesAndLateSuccessRequiresExplicitResume) {
  Begin();
  const auto e = commands[0];
  coordinator.on_mode_timeout(e.mode_request_id);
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

TEST_P(SetModeTaskTest, TimeoutThenExplicitFailurePreservesSkipPolicy) {
  Begin();
  const auto e = commands[0];
  coordinator.on_mode_timeout(e.mode_request_id);
  Result(false);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_P(SetModeTaskTest, LateFailureDoesNotStartSafetyNavigationWhilePaused) {
  Write("          failure_handling: return_to_safety\n");
  Begin();
  const auto e = commands[0];
  coordinator.on_mode_timeout(e.mode_request_id);
  Result(false);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::PAUSED);
  EXPECT_EQ(goals.size(), 1U);
  ASSERT_TRUE(coordinator.resume_route());
  EXPECT_EQ(goals.size(), 2U);
  EXPECT_EQ(coordinator.get_waypoint_state(), WaypointStateEnum::RETURNING_TO_SAFETY);
}

TEST_P(SetModeTaskTest, CancelRetiresLateResultAndCleanupBeforeNewRoute) {
  Begin();
  ASSERT_TRUE(coordinator.cancel_route());
  Result(true);
  Tick();
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::CANCELLED);
  EXPECT_EQ(goals.size(), 1U);
  EXPECT_EQ(commands.size(), 1U);
  auto cleanup = coordinator.take_mode_cleanup_request();
  ASSERT_TRUE(cleanup);
  EXPECT_TRUE(cleanup->mode_cleanup);
  coordinator.on_mode_result(cleanup->mode_request_id, true, "cleared");
  commands.clear();
  goals.clear();
  Begin();
  coordinator.on_mode_result(cleanup->mode_request_id, true, "stale cleanup");
  Tick();
  EXPECT_EQ(goals.size(), 1U);
  Result(true);
  Tick();
  EXPECT_EQ(goals.size(), 2U);
}

TEST_P(SetModeTaskTest, CancelAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_mode_timeout(old.mode_request_id);
  ASSERT_TRUE(coordinator.cancel_route());
  commands.clear();
  goals.clear();
  Begin();
  const auto goal_count = goals.size();
  coordinator.on_mode_result(old.mode_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 0);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_P(SetModeTaskTest, FailureAfterTimeoutDoesNotRequireOldReply) {
  Begin();
  const auto old = commands.back();
  coordinator.on_mode_timeout(old.mode_request_id);
  ASSERT_TRUE(coordinator.fail_route(coordinator.active_route_execution_id(), "TEST_FAULT", "injected"));
  commands.clear();
  goals.clear();
  Begin();
  const auto goal_count = goals.size();
  coordinator.on_mode_result(old.mode_request_id, true, "stale");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::RUNNING);
  Result(true, 0);
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_P(SetModeTaskTest, PauseKeepsModeAndDoesNotRedispatch) {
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

TEST_P(SetModeTaskTest, PauseBeforeInitializationCanResumeWithoutBypassingConfirmation) {
  ASSERT_TRUE(coordinator.start_route(path));
  ASSERT_TRUE(coordinator.pause_route());
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_TRUE(commands[0].mode_initialization);
  EXPECT_TRUE(goals.empty());
  Result(true);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1}));
}

TEST_P(SetModeTaskTest, LateInitializationCanResumeWithAnotherModeStillToInitialize) {
  std::ifstream input(path);
  std::string yaml((std::istreambuf_iterator<char>(input)), {});
  const std::string defaults = "  navigation_defaults:";
  const auto pos = yaml.find(defaults);
  ASSERT_NE(pos, std::string::npos);
  yaml.replace(pos, yaml.find('\n', pos) - pos,
               "  navigation_defaults: {perception_mode: normal, obstacle_policy: avoid}");
  std::ofstream(path) << yaml;
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  ASSERT_EQ(commands.size(), 1U);
  coordinator.on_mode_timeout(commands[0].mode_request_id);
  EXPECT_FALSE(coordinator.resume_route());
  Result(true);
  ASSERT_TRUE(coordinator.resume_route());
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_TRUE(commands[1].mode_initialization);
  EXPECT_NE(commands[0].mode_action, commands[1].mode_action);
  EXPECT_TRUE(goals.empty());
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals, std::vector<uint32_t>({1}));
}

TEST_P(SetModeTaskTest, AutomaticChargeCannotBypassPendingMode) {
  Begin();
  coordinator.trigger_charge();
  EXPECT_NE(coordinator.get_waypoint_state(), WaypointStateEnum::CHARGING);
  EXPECT_FALSE(coordinator.check_and_trigger_pre_charge_if_needed(1));
  EXPECT_EQ(goals.size(), 1U);
}

TEST_P(SetModeTaskTest, RejectsMultiWaypointModeTask) {
  Write("          multi_waypoint: true\n          end_waypoint_id: 2\n");
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_P(SetModeTaskTest, RejectsZeroTimeout) {
  Write("", 0);
  EXPECT_FALSE(coordinator.start_route(path));
}

TEST_P(SetModeTaskTest, BeforeNextWaypointMatchesExistingPreNavigationTiming) {
  Write("          timing: before_next_waypoint\n");
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_TRUE(commands[0].mode_initialization);
  Result(true);
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  EXPECT_TRUE(goals.empty());
  Result(true, 1);
  Tick();
  ASSERT_EQ(goals, std::vector<uint32_t>({1}));
}

TEST_P(SetModeTaskTest, CompletedRouteCanStartSuccessorWithoutCleanupResponse) {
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
  auto cleanup = coordinator.take_mode_cleanup_request();
  ASSERT_TRUE(cleanup);
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  const auto initialization = commands.back();
  ASSERT_TRUE(initialization.mode_initialization);
  const auto goal_count = goals.size();
  coordinator.on_mode_result(cleanup->mode_request_id, true, "stale cleanup");
  Tick();
  EXPECT_EQ(goals.size(), goal_count);
  coordinator.on_mode_result(initialization.mode_request_id, true, "new initialization");
  Tick();
  EXPECT_GT(goals.size(), goal_count);
}

TEST_P(SetModeTaskTest, InvalidTargetsAreRejectedAndActionsSurviveSaving) {
  for (const auto* bad : {"0", "-1", ".nan", ".inf", "true"}) {
    Write();
    std::ifstream input(path);
    std::string yaml((std::istreambuf_iterator<char>(input)), {});
    const auto field = GetParam() == "obstacle" ? std::string("policy: stop") : std::string("mode: window");
    const auto pos = yaml.find(field);
    ASSERT_NE(pos, std::string::npos);
    yaml.replace(pos, field.size(), (GetParam() == "obstacle" ? std::string("policy: ") : std::string("mode: ")) + bad);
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
  EXPECT_TRUE(std::any_cast<const inspection_task_plugins::SetModeTaskConfig&>(route.waypoints[1].tasks[0].plugin_payload).reset);
}

TEST_P(SetModeTaskTest, InitializationFailureCleanupCannotBlockSuccessor) {
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_TRUE(goals.empty());
  Result(false);
  EXPECT_EQ(coordinator.get_route_state(), RouteStateEnum::FAILED);
  auto cleanup = coordinator.take_mode_cleanup_request();
  ASSERT_TRUE(cleanup);
  EXPECT_EQ(cleanup->mode_value, initial());
  ASSERT_TRUE(coordinator.start_route(path));
  Tick();
  ASSERT_EQ(commands.size(), 2U);
  coordinator.on_mode_result(cleanup->mode_request_id, true, "stale cleanup");
  Tick();
  EXPECT_TRUE(goals.empty());
  Result(true, 1);
  Tick();
  EXPECT_EQ(goals.size(), 1U);
}

TEST_P(SetModeTaskTest, InitialModesBlockAutonomousChargeBeforeFirstTick) {
  ASSERT_TRUE(coordinator.start_route(path));
  EXPECT_FALSE(coordinator.check_and_trigger_pre_charge_if_needed(1));
  EXPECT_TRUE(goals.empty());
  coordinator.process_route();
  ASSERT_EQ(commands.size(), 1U);
  EXPECT_TRUE(commands[0].mode_initialization);
}

INSTANTIATE_TEST_SUITE_P(IndependentModes, SetModeTaskTest, ::testing::Values("perception", "obstacle"));
}  // namespace
}  // namespace inspection_task_hub
