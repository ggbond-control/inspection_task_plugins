#pragma once

#include "core/route/route_manager.hpp"
#include "executors/business_task_config.hpp"
#include "executors/media_task_config.hpp"

namespace inspection_task_plugins::test {

inline auto parser_registration(RouteManager& manager) {
  return [&manager](const auto& type, auto parser, auto options) {
    manager.task_config_parsers().add_plugin(type, std::move(parser), std::move(options));
  };
}

inline void register_motion(RouteManager& manager) {
  register_motion_config(parser_registration(manager));
}

inline void register_trigger_alarm(RouteManager& manager) {
  register_trigger_alarm_config(parser_registration(manager));
}

inline void register_gimbal(RouteManager& manager) {
  register_gimbal_config(parser_registration(manager));
  manager.task_config_parsers().add_route_config("gimbal_config", task_config::camera_route_options());
  manager.task_config_parsers().add_plugin("capture", task_config::parse_capture, task_config::capture_config_options());
}

}  // namespace inspection_task_plugins::test
