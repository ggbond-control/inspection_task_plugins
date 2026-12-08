#pragma once

#include "executors/task_executor.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <condition_variable>
#include <unordered_map>
#include <std_msgs/msg/string.hpp>
#include <inspection_interfaces/msg/algorithm_command.hpp>
#include <inspection_interfaces/msg/algorithm_result.hpp>
#include <inspection_interfaces/msg/algorithm_session_event.hpp>
#include <inspection_interfaces/srv/ack_algorithm_result.hpp>
#include <inspection_interfaces/srv/upload_media.hpp>

#include "plugins/task_plugin.hpp"
#include "executors/algorithm_result_media_manager.hpp"
#include "monitoring/visual_algorithm_alarm_state.hpp"

namespace inspection_task_hub {

class CaptureTaskExecutor;
struct TaskDef;

class AlgorithmTaskExecutor final : public ITaskExecutor {
 public:
  std::vector<TaskExecutorRoute> routes() const override;
  void execute(const Event& event, ExecutorContext& context) override;
  AlgorithmTaskExecutor(TaskPluginContext& context, CaptureTaskExecutor& capture);
  void load_parameters();
  void initialize_transport(const rclcpp::CallbackGroup::SharedPtr& group);
  void initialize_capture(const std::string& capture_action_name, const rclcpp::CallbackGroup::SharedPtr& group);
  std::string current_platform_bid() const;
  void stop_all_algorithm_requests(const std::string& reason);
  void shutdown() { algorithm_result_media_manager_.shutdown(); }

 private:
  using CaptureMedia = inspection_interfaces::action::CaptureMedia;
  using GoalHandleCaptureMedia = TaskPluginContext::CaptureGoal;
  rclcpp::Node& node_;
  TaskPluginContext::MediaTaskHooks hooks_;
  TaskPluginContext::MediaEventHooks events_;
  TaskPluginContext::LogEvent log_;
  TaskPluginContext::TaskResult result_;
  void finish_task(Event event, bool success, const std::string& error, bool retry_allowed);
  CaptureTaskExecutor& capture_;
  std::string capture_action_name_;
  std::string algorithm_visible_stream_url_;
  std::string algorithm_visible_stream_url_topic_;
  std::mutex algorithm_visible_stream_url_mutex_;
  std::condition_variable algorithm_visible_stream_url_cv_;
  double algorithm_stream_url_wait_timeout_seconds_{10.0};
  bool algorithm_dynamic_stream_url_enabled_{true};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr algorithm_visible_stream_url_sub_;
  std::string current_platform_bid_;
  mutable std::mutex current_platform_bid_mutex_;
  rclcpp::Publisher<inspection_interfaces::msg::AlgorithmCommand>::SharedPtr algorithm_command_pub_;
  rclcpp::Subscription<inspection_interfaces::msg::AlgorithmSessionEvent>::SharedPtr
      algorithm_session_event_sub_;
  rclcpp::Subscription<inspection_interfaces::msg::AlgorithmResult>::SharedPtr algorithm_result_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr platform_bid_sub_;
  rclcpp::Client<inspection_interfaces::srv::AckAlgorithmResult>::SharedPtr algorithm_result_ack_client_;
  rclcpp::Client<inspection_interfaces::srv::UploadMedia>::SharedPtr algorithm_media_upload_client_;
  std::string algorithm_media_upload_service_name_;
  double algorithm_capture_timeout_seconds_{20.0};
  double algorithm_media_upload_timeout_seconds_{30.0};
  bool algorithm_input_image_report_enabled_{false};
  struct AlgorithmSession {
    VisualAlgorithmAlarmState voice_alarm;
    uint32_t task_id = 0;
    uint64_t execution_id = 0;
    bool streaming = false;
    std::string request_id;
    std::string algo_name;
    uint32_t result_sequence = 0;
    uint32_t last_sequence = 0;
    bool stop_requested = false;
    uint32_t waypoint_id = 0;
    std::string route_execution_id;
    std::chrono::steady_clock::time_point deadline{};
  };
  std::mutex algorithm_sessions_mutex_;
  std::unordered_map<std::string, AlgorithmSession> algorithm_sessions_;
  AlgorithmResultMediaManager algorithm_result_media_manager_;
  rclcpp_action::Client<inspection_interfaces::action::CaptureMedia>::SharedPtr
      algorithm_capture_action_client_;

  // Algorithm-center transport integration. MQTT is owned by inspection_platform_bridge.
  void start_algorithm_mqtt_request(const Event& event, bool streaming);
  bool prepare_single_image_algorithm_input(const Event& event, const TaskDef& task,
                                            std::string* image_url, std::string* error);
  std::string stop_algorithm_mqtt_request(const Event& event, const std::string& reason);
  void on_algorithm_session_event(
      const inspection_interfaces::msg::AlgorithmSessionEvent::SharedPtr msg);
  void on_algorithm_mqtt_result(const inspection_interfaces::msg::AlgorithmResult::SharedPtr msg);
  void acknowledge_algorithm_result(const std::string& request_id, uint32_t sequence,
                                    bool success, const std::string& error = "");
};

}  // namespace inspection_task_hub
