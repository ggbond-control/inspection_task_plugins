#pragma once

#include <array>

#include "core/config/task_config_parser.hpp"
#include "core/model/event_bus.hpp"

namespace inspection_task_plugins {
using namespace inspection_task_hub;

struct GimbalTaskConfig {
  std::string command_type = "angle";  // "angle" or "dual_coordinate"
  double pan_joint = 0.0;
  double tilt_joint = 0.0;
  double zoom_level = 1.0;
  double target_x = 0.0;
  double target_y = 0.0;
  double target_z = 0.0;
  std::string target_frame_id = "world";
  std::string camera_type = "visible";
  std::string calibration_type = "none";
  std::string calibration_hint = "";
  std::string platform_case_id = "";
  std::string focus_mode;
  int32_t manual_focus_position = 0;
  uint32_t command_timeout_seconds = 5;
};

struct GimbalCommand {
  GimbalTaskConfig config;
  Pose3D expected_robot_pose;
  std::array<double, 3> mount_offset{};
  std::string control_source = "inspection_task";
};

struct GimbalSetting {
  bool enabled = false;
  int level = 0;
  std::string mode;
  double value = 0.0;
};

struct SetModeTaskConfig {
  std::string value;
  bool reset = false;
};

struct SetSpeedLimitTaskConfig {
  bool reset = false;
  double speed_limit_mps = 0.0;
};

struct SetGaitTaskConfig {
  std::string gait = "MOUNTAIN";
};

struct TriggerAlarmConfig {
  std::string alarm_type = "gas_alarm";
  std::string alarm_category = "gas";
  std::string message = "Manual alarm trigger";
  bool pause_route = false;
  std::string light_color;
  std::string light_mode;
  int light_blink_period_ms = 0;
};

using RegisterConfig = std::function<void(const std::string&, TaskConfigParserRegistry::Parser, TaskConfigOptions)>;

void register_gimbal_config(const RegisterConfig& add);
void prepare_gimbal_calibration(RouteDef& route, std::vector<Event>& notices,
                                const std::function<std::string()>& calibration_path);
void register_motion_config(const RegisterConfig& add);
void register_trigger_alarm_config(const RegisterConfig& add);

}  // namespace inspection_task_plugins
