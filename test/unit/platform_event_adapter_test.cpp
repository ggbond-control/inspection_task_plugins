#include <cmath>
#include <map>

#include <gtest/gtest.h>

#include "platform/platform_event_adapter.hpp"

namespace inspection_task_hub {
namespace {

TEST(PlatformEventAdapterTest, ReportsCrossWaypointSmokeFailureWithTaskAndWaypoint) {
  PlatformEventAdapter adapter;
  PlatformSinkContext context;
  context.odometry_pose = [] { return std::optional<OutputOdometryPose>{}; };
  std::map<std::string, std::string> fields;
  unsigned warnings = 0;
  adapter.initialize(context, [&](const auto& identifier, const auto&, const auto& severity,
                                   const OutputFields& output) {
    EXPECT_EQ(identifier, "multi_waypoint_failed");
    EXPECT_EQ(severity, "warning");
    ++warnings;
    for (const auto& field : output) fields.emplace(field.identifier, field.value);
  });

  Event event{};
  event.task_id = 42;
  event.waypoint_id = 7;
  event.task_type = "smoke_detection";
  event.reason = "Smoke monitor disconnected";
  adapter.emit(OutputEventKind::MultiWaypointFailed, event);

  EXPECT_EQ(warnings, 1u);
  EXPECT_EQ(fields.at("task_id"), "42");
  EXPECT_EQ(fields.at("waypoint_id"), "7");
  EXPECT_EQ(fields.at("reason"), "Smoke monitor disconnected");

  event.task_type = "call_algorithm";
  adapter.emit(OutputEventKind::MultiWaypointFailed, event);
  EXPECT_EQ(warnings, 1u);
}

TEST(PlatformEventAdapterTest, ExternalIdentityUsesEventWaypointAndLeavesExecutionIdUntouched) {
  PlatformEventAdapter adapter;
  PlatformSinkContext context;
  context.odometry_pose = [] { return std::optional<OutputOdometryPose>{}; };
  context.navigation_pose = [] { return std::optional<geometry_msgs::msg::Pose>{}; };
  context.waypoint = [](uint32_t id) -> std::optional<WaypointDef> {
    if (id != 7) return std::nullopt;
    WaypointDef waypoint;
    waypoint.waypoint_id = id;
    waypoint.waypoint_uid = "point_1792028217428_z8ge5crv7";
    waypoint.waypoint_name = "设备巡检点";
    return waypoint;
  };
  std::map<std::string, std::string> fields;
  adapter.initialize(context, [&](const auto&, const auto&, const auto&, const OutputFields& output) {
    fields.clear();
    for (const auto& field : output) ASSERT_TRUE(fields.emplace(field.identifier, field.value).second);
  });
  Event event{};
  event.waypoint_id = 7;
  adapter.publish_navigation_start(event);
  EXPECT_EQ(fields.at("waypoint_id"), "7");
  EXPECT_EQ(fields.at("waypoint_uid"), "point_1792028217428_z8ge5crv7");
  EXPECT_EQ(fields.at("name"), "设备巡检点");
  adapter.publish_error_event(event, "move.error", "导航失败", "failed");
  EXPECT_EQ(fields.at("waypoint_uid"), "point_1792028217428_z8ge5crv7");
  EXPECT_EQ(fields.at("waypoint_id"), "7");
  // A point-specific action can omit waypoint_id in its event fields.
  adapter.publish_action_event(event, "wait.complete", "等待完成", "info", {});
  EXPECT_EQ(fields.at("waypoint_uid"), "point_1792028217428_z8ge5crv7");
  event.waypoint_id = 8;  // Temporary point or an older route has no business metadata.
  adapter.publish_navigation_start(event);
  EXPECT_EQ(fields.at("waypoint_id"), "8");
  EXPECT_EQ(fields.at("waypoint_uid"), "");
  EXPECT_EQ(fields.count("name"), 0u);
}

TEST(PlatformEventAdapterTest, EmptyMetadataPreservesSingleRobotEventFields) {
  PlatformEventAdapter adapter;
  PlatformSinkContext context;
  context.odometry_pose = [] { return std::optional<OutputOdometryPose>{}; };
  context.navigation_pose = [] { return std::optional<geometry_msgs::msg::Pose>{}; };
  context.waypoint = [](uint32_t id) -> std::optional<WaypointDef> {
    WaypointDef waypoint;
    waypoint.waypoint_id = id;
    return waypoint;
  };
  std::map<std::string, std::string> fields;
  adapter.initialize(context, [&](const auto&, const auto&, const auto&, const OutputFields& output) {
    for (const auto& field : output) fields.emplace(field.identifier, field.value);
  });
  Event event{};
  event.waypoint_id = 1;
  adapter.publish_navigation_start(event);
  EXPECT_EQ(fields.at("waypoint_id"), "1");
  EXPECT_EQ(fields.at("waypoint_uid"), "");
  EXPECT_EQ(fields.count("name"), 0u);
}

TEST(PlatformEventAdapterTest, RuntimeParkingArrivalUsesLastNavigationGoal) {
  PlatformEventAdapter adapter;
  PlatformSinkContext context;
  context.odometry_pose = [] { return std::optional<OutputOdometryPose>{}; };
  context.navigation_pose = [] { return std::optional<geometry_msgs::msg::Pose>{}; };
  context.waypoint = [](uint32_t) { return std::optional<WaypointDef>{}; };
  std::map<std::string, std::string> fields;
  adapter.initialize(context, [&](const auto&, const auto&, const auto&, const OutputFields& output) {
    fields.clear();
    for (const auto& field : output) ASSERT_TRUE(fields.emplace(field.identifier, field.value).second);
  });
  Event goal{};
  goal.route_execution_id = "execution";
  goal.waypoint_id = 7;
  goal.frame_id = "map_000";
  goal.x = -0.1;
  goal.y = -11.1;
  goal.z = 0.281275;
  goal.qz = -std::sqrt(0.5);
  goal.qw = std::sqrt(0.5);
  adapter.publish_navigation_start(goal);
  Event arrival{};
  arrival.waypoint_id = 7;
  adapter.emit(OutputEventKind::NavigationReached, arrival);
  EXPECT_EQ(fields.at("pos_x"), "-0.100000");
  EXPECT_EQ(fields.at("pos_y"), "-11.100000");
  EXPECT_EQ(fields.at("pos_z"), "0.281275");
  EXPECT_DOUBLE_EQ(std::stod(fields.at("yaw")), 270.0);
  EXPECT_EQ(fields.at("frame_id"), "map_000");
  EXPECT_EQ(fields.at("waypoint_uid"), "");
  // A different point or execution must never inherit an earlier parking goal.
  arrival.route_execution_id = "other";
  adapter.emit(OutputEventKind::NavigationReached, arrival);
  EXPECT_EQ(fields.at("pos_x"), "0.000000");
  arrival.route_execution_id.clear();
  arrival.waypoint_id = 8;
  adapter.emit(OutputEventKind::NavigationReached, arrival);
  EXPECT_EQ(fields.at("pos_x"), "0.000000");
}

}  // namespace
}  // namespace inspection_task_hub
