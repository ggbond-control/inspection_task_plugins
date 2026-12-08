#include "executors/business_task_config.hpp"

#include "rclcpp/rclcpp.hpp"

namespace inspection_task_plugins {

void parse_trigger_alarm(TaskDef& task, const YAML::Node&, const YAML::Node&) {
  auto& config = task.plugin_payload.emplace<TriggerAlarmConfig>();
  const auto alarm_type_it = task.parameters.find("alarm_type");
  if (alarm_type_it != task.parameters.end() && !alarm_type_it->second.empty()) {
    config.alarm_type = alarm_type_it->second;
  }

  const auto alarm_category_it = task.parameters.find("alarm_category");
  if (alarm_category_it != task.parameters.end() && !alarm_category_it->second.empty()) {
    config.alarm_category = alarm_category_it->second;
  } else if (config.alarm_type == "infrared_alarm" ||
             config.alarm_type == "thermal_alarm") {
    config.alarm_category = "thermal_camera";
  } else if (config.alarm_type == "smoke_alarm") {
    config.alarm_category = "smoke";
  } else if (config.alarm_type == "atmospheric_alarm") {
    config.alarm_category = "atmospheric";
  } else if (config.alarm_type == "ultrahigh_alarm") {
    config.alarm_category = "ultrahigh";
  }

  const auto message_it = task.parameters.find("message");
  if (message_it != task.parameters.end() && !message_it->second.empty()) {
    config.message = message_it->second;
  }

  config.pause_route = false;

  const auto light_color_it = task.parameters.find("light_color");
  if (light_color_it != task.parameters.end() && !light_color_it->second.empty()) {
    config.light_color = light_color_it->second;
  }

  const auto light_mode_it = task.parameters.find("light_mode");
  if (light_mode_it != task.parameters.end() && !light_mode_it->second.empty()) {
    config.light_mode = light_mode_it->second;
  }

  const auto light_period_it = task.parameters.find("light_blink_period_ms");
  if (light_period_it != task.parameters.end() && !light_period_it->second.empty()) {
    try {
      config.light_blink_period_ms = std::stoi(light_period_it->second);
    } catch (const std::exception&) {
      RCLCPP_WARN(rclcpp::get_logger("RouteManager"),
                  "trigger_alarm task %u has invalid light_blink_period_ms=%s",
                  task.task_id,
                  light_period_it->second.c_str());
    }
  }

  RCLCPP_INFO(rclcpp::get_logger("RouteManager"),
              "解析主动告警任务: task_id=%u, alarm_type=%s, pause_route=%s",
              task.task_id,
              config.alarm_type.c_str(),
              config.pause_route ? "true" : "false");
}

void register_trigger_alarm_config(const RegisterConfig& add) {
  TaskConfigOptions options;
  options.retain_raw_config = false;
  options.execution.event_type = "trigger_alarm_requested";
  options.execution.complete_after_publish = true;
  options.execution.completion_message = "Trigger alarm request published";
  options.execution.prepare = [](const TaskDef& task, const RouteDef&, const WaypointDef&, Event& event) {
    const auto& config = std::any_cast<const TriggerAlarmConfig&>(task.plugin_payload);
    event.timeout_seconds = 0;
    event.message = config.message;
    event.alarm_type = config.alarm_type;
    event.alarm_category = config.alarm_category;
    event.light_color = config.light_color;
    event.light_mode = config.light_mode;
    event.light_blink_period_ms = config.light_blink_period_ms;
    event.alarm_triggered = true;
    event.pause_route = config.pause_route;
    event.level = "WARNING";
    event.completion_event = "trigger_alarm_request_published";
    event.completion_detail = "Trigger alarm task " + std::to_string(task.task_id) +
        " requested alarm_type=" + config.alarm_type +
        ", pause_route=" + (config.pause_route ? "true" : "false");
  };
  add("trigger_alarm", parse_trigger_alarm, std::move(options));
}

}  // namespace inspection_task_plugins
