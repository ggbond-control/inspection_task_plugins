#pragma once

#include <atomic>
#include <unordered_map>
#include <unordered_set>

#include "executors/task_executor.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "plugins/task_plugin.hpp"

namespace inspection_task_hub {

struct AlarmEvent;

class CaptureTaskExecutor final : public ITaskExecutor {
 public:
  std::vector<TaskExecutorRoute> routes() const override;
  void execute(const Event& event, ExecutorContext& context) override;
  explicit CaptureTaskExecutor(TaskPluginContext& context);
  void load_alarm_snapshot_parameters();
  void initialize(const std::string& capture_action_name, const rclcpp::CallbackGroup::SharedPtr& group);
  const auto& client(bool with_camera_settings = false) const {
    return with_camera_settings ? camera_settings_capture_client_ : capture_action_client_;
  }

  bool mark_alarm_snapshot_requested(const AlarmEvent& event, uint32_t task_id);
  void clear_alarm_snapshot_requests();
  void request_alarm_snapshot(const AlarmEvent& event, uint32_t task_id);
  bool alarm_snapshots_pending(uint32_t task_id);
  std::vector<std::string> capture_single_detection_image(
      const Event& task, const AlarmEvent& result, bool abnormal);

 private:
  using CaptureMedia = inspection_interfaces::action::CaptureMedia;
  using GoalHandleCaptureMedia = TaskPluginContext::CaptureGoal;
  rclcpp::Node& node_;
  TaskPluginContext::MediaTaskHooks hooks_;
  TaskPluginContext::MediaEventHooks events_;
  TaskPluginContext::TaskResult result_;
  TaskPluginContext::ErrorEvent error_;
  TaskPluginContext::LogEvent log_;
  void log_action_tx(const std::string& name, const std::string& detail) const;
  void log_action_rx(const std::string& name, const std::string& detail) const;
  std::mutex action_future_mutex_;
  std::vector<std::shared_future<GoalHandleCaptureMedia::SharedPtr>> capture_goal_futures_;
  std::string capture_action_name_;
  rclcpp_action::Client<CaptureMedia>::SharedPtr capture_action_client_;
  rclcpp_action::Client<CaptureMedia>::SharedPtr camera_settings_capture_client_;
  bool alarm_snapshot_enabled_{true};
  std::string alarm_snapshot_camera_type_{"vis"};
  uint32_t alarm_snapshot_photo_count_{1};
  double alarm_snapshot_photo_interval_seconds_{0.0};
  double alarm_snapshot_min_interval_seconds_{2.0};
  std::mutex alarm_snapshot_mutex_;
  std::unordered_set<std::string> alarm_snapshot_active_keys_;
  std::unordered_map<std::string, std::chrono::steady_clock::time_point> alarm_snapshot_last_request_;

  static std::string alarm_snapshot_key(const AlarmEvent& event, uint32_t task_id);
  void release_alarm_snapshot_request(const AlarmEvent& event, uint32_t task_id);
  void on_execute_capture_task(const Event& event);
  void on_execute_multi_waypoint_capture(const Event& event);
};

}  // namespace inspection_task_hub
