#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose.hpp>

#include "core/model/definitions.hpp"

namespace inspection_task_hub {

class EnergyUsageRecorder {
 public:
  void configure(bool enabled,
                 const std::string& route_output_path,
                 bool segment_recording_enabled,
                 const std::string& segment_output_path,
                 const std::string& active_checkpoint_path);

  void begin_route(const std::string& route_config_path,
                   const RouteDef& route,
                   int battery_percent);
  void finish_route(RouteStateEnum route_state, int battery_percent);

  void begin_navigation_segment(uint32_t waypoint_id,
                                const geometry_msgs::msg::Pose& target_pose,
                                int battery_percent,
                                const std::optional<geometry_msgs::msg::Pose>& current_pose);
  void finish_navigation_segment(uint32_t waypoint_id,
                                 bool success,
                                 int battery_percent);
  void update_odometry(const geometry_msgs::msg::Pose& pose);

 private:
  struct SegmentState {
    bool active = false;
    uint32_t to_waypoint_id = 0;
    std::optional<uint32_t> from_waypoint_id;
    std::optional<geometry_msgs::msg::Pose> start_pose;
    geometry_msgs::msg::Pose target_pose;
    int battery_start_percent = -1;
    double actual_distance_start_m = 0.0;
    std::chrono::system_clock::time_point start_time;
  };

  static std::string now_for_session_id();
  static std::int64_t timestamp_ms(std::chrono::system_clock::time_point time_point);
  static std::string route_state_to_string(RouteStateEnum state);
  static std::string json_escape(const std::string& value);
  static double planar_distance(const geometry_msgs::msg::Pose& a,
                                const geometry_msgs::msg::Pose& b);
  static std::string optional_double_json(const std::optional<double>& value);
  static std::string optional_uint_json(const std::optional<uint32_t>& value);

  void append_json_line_locked(const std::string& output_path, const std::string& json_line);
  void write_active_checkpoint_locked(bool active, RouteStateEnum route_state,
                                     int battery_percent,
                                     std::chrono::system_clock::time_point timestamp);
  std::optional<geometry_msgs::msg::Pose> first_waypoint_pose(const RouteDef& route) const;

  mutable std::recursive_mutex mutex_;
  bool enabled_ = false;
  std::string route_output_path_;
  bool segment_recording_enabled_ = false;
  std::string segment_output_path_;
  std::string active_checkpoint_path_;

  bool route_active_ = false;
  std::string session_id_;
  std::string route_config_path_;
  std::string route_name_;
  std::string route_frame_id_;
  std::chrono::system_clock::time_point route_start_time_;
  int route_battery_start_percent_ = -1;
  double route_total_planned_distance_m_ = 0.0;
  double route_actual_distance_start_m_ = 0.0;
  std::optional<geometry_msgs::msg::Pose> route_start_pose_;
  std::optional<uint32_t> last_reached_waypoint_id_;
  std::optional<geometry_msgs::msg::Pose> last_reached_pose_;

  bool has_last_odom_pose_ = false;
  geometry_msgs::msg::Pose last_odom_pose_;
  double total_odom_distance_m_ = 0.0;

  SegmentState segment_;
};

}  // namespace inspection_task_hub
