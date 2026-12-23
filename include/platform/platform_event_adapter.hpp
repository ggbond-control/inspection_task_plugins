#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>

#include "platform/platform_action_event_publisher.hpp"

namespace inspection_task_hub {

class PlatformEventAdapter {
 public:
  using ReportOutput = std::function<void(const std::string&, const std::string&,
                                          const std::string&, const OutputFields&)>;

  void initialize(const PlatformSinkContext& context, ReportOutput report = {});
  void initialize_publisher(rclcpp::Node& node, const std::string& topic);
  void emit(OutputEventKind kind, const Event& event);
  void publish_navigation_start(const Event& event);
  void publish_alarm_triggered(const AlarmEvent& event, uint32_t task_id,
                               const std::vector<std::string>& media_uris,
                               std::optional<bool> detection_abnormal);
  void publish_error_event(const Event& event, const std::string& identifier,
                           const std::string& name, const std::string& error);
  void publish_action_event(const Event& event, const std::string& identifier,
                            const std::string& name, const std::string& type,
                            const OutputFields& output_data);
  void record_algorithm_input(uint32_t waypoint, uint32_t id, const std::string& algorithm,
                              const std::string& uri);


  void publish_route_failure(const Event& event, const std::string& message,
                             bool navigation_stop_confirmed);

 private:
  void publish_charge_start(const Event& event, const std::string& mode);
  void publish_action_event(
      const std::string& tid,
      const std::string& identifier,
      const std::string& name,
      const std::string& type,
      const std::vector<PlatformActionEventPublisher::Field>& output_data = {});
  void publish_action_event(
      const std::string& identifier,
      const std::string& name,
      const std::string& type,
      const std::vector<PlatformActionEventPublisher::Field>& output_data = {});
  void publish_navigation_complete(const Event& event);
  void publish_capture_start(const Event& event);
  void publish_capture_complete(const Event& event);
  static std::string media_uris_json(const std::vector<std::string>& media_uris);
  void publish_call_num_algo_complete(const Event& event);
  void publish_algorithm_start(const Event& event);
  void publish_algorithm_complete(const Event& event);
  void publish_algorithm_error(const Event& event);
  void publish_algorithm_result(const Event& event, bool streaming);
  void publish_wait_start(const Event& event);
  void publish_wait_complete(const Event& event);
  void publish_alarm_detection_start(const Event& event);
  void publish_alarm_detection_complete(const Event& event);
  std::vector<PlatformActionEventPublisher::Field> alarm_location_fields(
      uint32_t alarm_waypoint_id = 0);
  static std::string alert_method_for_alarm(const AlarmEvent& event);
  void publish_task_paused();
  void publish_task_cancelled();
  void publish_task_complete(const Event& event);

  std::string current_frame_id() const;
  static std::string tid_for_platform_event(const Event& event);
  static bool platform_output_has_field(
      const std::vector<PlatformActionEventPublisher::Field>& output_data,
      const std::string& identifier);
  std::vector<PlatformActionEventPublisher::Field> with_platform_frame_id(
      const std::vector<PlatformActionEventPublisher::Field>& output_data) const;
  std::vector<PlatformActionEventPublisher::Field> with_waypoint_identity(
      const std::vector<PlatformActionEventPublisher::Field>& output_data,
      uint32_t waypoint_id = 0) const;

  PlatformSinkContext context_;
  ReportOutput report_;
  std::optional<Event> navigation_target_;
  std::mutex navigation_target_mutex_;
  std::unique_ptr<PlatformActionEventPublisher> platform_action_event_publisher_;
};

}  // namespace inspection_task_hub
