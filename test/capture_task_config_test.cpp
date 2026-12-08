#include <gtest/gtest.h>

#include "core/model/event_bus.hpp"
#include "executors/media_task_config.hpp"

namespace inspection_task_hub {
namespace {

TEST(CaptureTaskConfig, LegacyVideoAliasKeepsDefaultsAndRoundTripsThroughPlugin) {
  TaskConfigParserRegistry parsers;
  parsers.add_plugin("capture", task_config::parse_capture, task_config::capture_config_options());
  parsers.add_plugin("capture_video", [](auto& task, const auto& node, const auto&) {
    task_config::parse_capture_alias(task, node);
  }, task_config::capture_alias_options());

  RouteDef route;
  route.photo_defaults.camera_type = "thermal";
  route.photo_defaults.command_timeout_seconds = 19;
  const auto task = parsers.parse(
      YAML::Load("{id: 42, type: capture_video, recording_seconds: 8}"), route);
  EXPECT_EQ(task.task_type, "capture");

  Event command{};
  parsers.prepare_command(task, command);
  EXPECT_EQ(command.capture_mode, "video");
  EXPECT_EQ(command.camera_type, "thermal");
  EXPECT_EQ(command.recording_seconds, 8U);
  EXPECT_EQ(command.timeout_seconds, 19U);

  auto serialized = parsers.serialize(task);
  ASSERT_TRUE(serialized["data"].IsMap());
  EXPECT_EQ(serialized["data"]["mode"].as<std::string>(), "video");
  const auto reloaded = parsers.parse(serialized, route);
  Event reloaded_command{};
  parsers.prepare_command(reloaded, reloaded_command);
  EXPECT_EQ(reloaded_command.capture_mode, command.capture_mode);
  EXPECT_EQ(reloaded_command.camera_type, command.camera_type);
  EXPECT_EQ(reloaded_command.recording_seconds, command.recording_seconds);
  EXPECT_EQ(reloaded_command.timeout_seconds, command.timeout_seconds);

  EXPECT_THROW(parsers.parse(YAML::Load(
      "{id: 42, type: capture, data: {mode: video, use_camera_settings: yes}}"), route),
      std::runtime_error);
}

}  // namespace
}  // namespace inspection_task_hub
