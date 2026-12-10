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

}  // namespace
}  // namespace inspection_task_hub
