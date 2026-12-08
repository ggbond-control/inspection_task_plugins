#include "platform/energy_usage_recorder.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace inspection_task_hub {

void EnergyUsageRecorder::configure(bool enabled,
                                    const std::string& route_output_path,
                                    bool segment_recording_enabled,
                                    const std::string& segment_output_path,
                                    const std::string& active_checkpoint_path) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  enabled_ = enabled;
  route_output_path_ = route_output_path;
  segment_recording_enabled_ = segment_recording_enabled;
  segment_output_path_ = segment_output_path;
  active_checkpoint_path_ = active_checkpoint_path;
}

void EnergyUsageRecorder::begin_route(const std::string& route_config_path,
                                      const RouteDef& route,
                                      int battery_percent) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!enabled_ || route_output_path_.empty()) {
    return;
  }

  if (route_active_) {
    finish_route(RouteStateEnum::CANCELLED, battery_percent);
  }

  route_active_ = true;
  route_config_path_ = route_config_path;
  route_name_ = route.route_name;
  route_frame_id_ = route.waypoints.empty() ? "" : route.waypoints.front().frame_id;
  route_start_time_ = std::chrono::system_clock::now();
  route_battery_start_percent_ = battery_percent;
  route_actual_distance_start_m_ = total_odom_distance_m_;
  route_total_planned_distance_m_ = 0.0;
  route_start_pose_ = has_last_odom_pose_ ? std::optional<geometry_msgs::msg::Pose>(last_odom_pose_)
                                          : first_waypoint_pose(route);
  last_reached_waypoint_id_.reset();
  last_reached_pose_ = route_start_pose_;
  segment_ = SegmentState();

  for (size_t i = 1; i < route.waypoints.size(); ++i) {
    geometry_msgs::msg::Pose prev;
    prev.position.x = route.waypoints[i - 1].x;
    prev.position.y = route.waypoints[i - 1].y;
    prev.position.z = route.waypoints[i - 1].z;
    geometry_msgs::msg::Pose next;
    next.position.x = route.waypoints[i].x;
    next.position.y = route.waypoints[i].y;
    next.position.z = route.waypoints[i].z;
    route_total_planned_distance_m_ += planar_distance(prev, next);
  }

  session_id_ = now_for_session_id() + "_" + route.route_name;
  write_active_checkpoint_locked(true, RouteStateEnum::RUNNING, battery_percent,
                                 route_start_time_);
}

void EnergyUsageRecorder::finish_route(RouteStateEnum route_state, int battery_percent) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!enabled_ || !route_active_ || route_output_path_.empty()) {
    return;
  }

  if (segment_.active) {
    finish_navigation_segment(segment_.to_waypoint_id, false, battery_percent);
  }

  const auto now = std::chrono::system_clock::now();
  const double elapsed_sec = std::chrono::duration<double>(now - route_start_time_).count();
  const double actual_distance = std::max(0.0, total_odom_distance_m_ - route_actual_distance_start_m_);
  const int battery_drop = (route_battery_start_percent_ >= 0 && battery_percent >= 0)
                               ? route_battery_start_percent_ - battery_percent
                               : 0;

  std::ostringstream json;
  json << "{"
       << "\"schema_version\":1,"
       << "\"record_type\":\"route_summary\","
       << "\"session_id\":\"" << json_escape(session_id_) << "\","
       << "\"frame_id\":\"" << json_escape(route_frame_id_) << "\","
       << "\"route_name\":\"" << json_escape(route_name_) << "\","
       << "\"started_at\":" << timestamp_ms(route_start_time_) << ","
       << "\"ended_at\":" << timestamp_ms(now) << ","
       << "\"total_planned_distance_m\":" << std::fixed << std::setprecision(3)
       << route_total_planned_distance_m_ << ","
       << "\"total_actual_distance_m\":" << actual_distance << ","
       << "\"battery_start_percent\":" << route_battery_start_percent_ << ","
       << "\"battery_end_percent\":" << battery_percent << ","
       << "\"battery_drop_percent\":" << battery_drop << ","
       << "\"elapsed_sec\":" << elapsed_sec << ","
       << "\"route_state\":\"" << route_state_to_string(route_state) << "\""
       << "}";
  append_json_line_locked(route_output_path_, json.str());
  write_active_checkpoint_locked(false, route_state, battery_percent, now);

  route_active_ = false;
  segment_ = SegmentState();
}

void EnergyUsageRecorder::begin_navigation_segment(
    uint32_t waypoint_id,
    const geometry_msgs::msg::Pose& target_pose,
    int battery_percent,
    const std::optional<geometry_msgs::msg::Pose>& current_pose) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!enabled_ || !route_active_ || route_output_path_.empty()) {
    return;
  }

  if (segment_.active) {
    finish_navigation_segment(segment_.to_waypoint_id, false, battery_percent);
  }

  segment_ = SegmentState();
  segment_.active = true;
  segment_.to_waypoint_id = waypoint_id;
  segment_.from_waypoint_id = last_reached_waypoint_id_;
  segment_.start_pose = current_pose.has_value() ? current_pose : last_reached_pose_;
  segment_.target_pose = target_pose;
  segment_.battery_start_percent = battery_percent;
  segment_.actual_distance_start_m = total_odom_distance_m_;
  segment_.start_time = std::chrono::system_clock::now();
}

void EnergyUsageRecorder::finish_navigation_segment(uint32_t waypoint_id,
                                                    bool success,
                                                    int battery_percent) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (!enabled_ || !route_active_ || !segment_.active || route_output_path_.empty()) {
    return;
  }

  const auto now = std::chrono::system_clock::now();
  const double elapsed_sec = std::chrono::duration<double>(now - segment_.start_time).count();
  const auto planned_distance =
      segment_.start_pose.has_value()
          ? std::optional<double>(planar_distance(*segment_.start_pose, segment_.target_pose))
          : std::optional<double>();
  const double actual_distance = std::max(0.0, total_odom_distance_m_ - segment_.actual_distance_start_m);
  const int battery_drop = (segment_.battery_start_percent >= 0 && battery_percent >= 0)
                               ? segment_.battery_start_percent - battery_percent
                               : 0;

  if (segment_recording_enabled_ && !segment_output_path_.empty()) {
    std::ostringstream json;
    json << "{"
         << "\"schema_version\":1,"
         << "\"record_type\":\"nav_segment\","
         << "\"session_id\":\"" << json_escape(session_id_) << "\","
         << "\"frame_id\":\"" << json_escape(route_frame_id_) << "\","
         << "\"started_at\":" << timestamp_ms(segment_.start_time) << ","
         << "\"ended_at\":" << timestamp_ms(now) << ","
         << "\"from_waypoint_id\":" << optional_uint_json(segment_.from_waypoint_id) << ","
         << "\"to_waypoint_id\":" << waypoint_id << ","
         << "\"planned_distance_m\":" << optional_double_json(planned_distance) << ","
         << "\"actual_distance_m\":" << std::fixed << std::setprecision(3) << actual_distance << ","
         << "\"battery_start_percent\":" << segment_.battery_start_percent << ","
         << "\"battery_end_percent\":" << battery_percent << ","
         << "\"battery_drop_percent\":" << battery_drop << ","
         << "\"elapsed_sec\":" << elapsed_sec << ","
         << "\"nav_success\":" << (success ? "true" : "false")
         << "}";
    append_json_line_locked(segment_output_path_, json.str());
  }

  if (success) {
    last_reached_waypoint_id_ = waypoint_id;
    last_reached_pose_ = segment_.target_pose;
  }
  segment_ = SegmentState();
}

void EnergyUsageRecorder::update_odometry(const geometry_msgs::msg::Pose& pose) {
  std::lock_guard<std::recursive_mutex> lock(mutex_);
  if (has_last_odom_pose_) {
    total_odom_distance_m_ += planar_distance(last_odom_pose_, pose);
  }
  last_odom_pose_ = pose;
  has_last_odom_pose_ = true;
}

std::string EnergyUsageRecorder::now_for_session_id() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t now_c = std::chrono::system_clock::to_time_t(now);
  std::tm tm_buf{};
  localtime_r(&now_c, &tm_buf);
  std::ostringstream oss;
  oss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
  return oss.str();
}

std::int64_t EnergyUsageRecorder::timestamp_ms(std::chrono::system_clock::time_point time_point) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             time_point.time_since_epoch())
      .count();
}

std::string EnergyUsageRecorder::route_state_to_string(RouteStateEnum state) {
  switch (state) {
    case RouteStateEnum::IDLE:
      return "IDLE";
    case RouteStateEnum::RUNNING:
      return "RUNNING";
    case RouteStateEnum::PAUSED:
      return "PAUSED";
    case RouteStateEnum::COMPLETED:
      return "COMPLETED";
    case RouteStateEnum::FAILED:
      return "FAILED";
    case RouteStateEnum::CANCELLED:
      return "CANCELLED";
  }
  return "UNKNOWN";
}

std::string EnergyUsageRecorder::json_escape(const std::string& value) {
  std::ostringstream escaped;
  for (const char ch : value) {
    switch (ch) {
      case '\\':
        escaped << "\\\\";
        break;
      case '"':
        escaped << "\\\"";
        break;
      case '\n':
        escaped << "\\n";
        break;
      case '\r':
        escaped << "\\r";
        break;
      case '\t':
        escaped << "\\t";
        break;
      default:
        escaped << ch;
        break;
    }
  }
  return escaped.str();
}

double EnergyUsageRecorder::planar_distance(const geometry_msgs::msg::Pose& a,
                                            const geometry_msgs::msg::Pose& b) {
  const double dx = b.position.x - a.position.x;
  const double dy = b.position.y - a.position.y;
  return std::sqrt(dx * dx + dy * dy);
}

std::string EnergyUsageRecorder::optional_double_json(const std::optional<double>& value) {
  if (!value.has_value()) {
    return "null";
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(3) << *value;
  return oss.str();
}

std::string EnergyUsageRecorder::optional_uint_json(const std::optional<uint32_t>& value) {
  if (!value.has_value()) {
    return "null";
  }
  return std::to_string(*value);
}

void EnergyUsageRecorder::append_json_line_locked(const std::string& output_path,
                                                  const std::string& json_line) {
  std::filesystem::path path(output_path);
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream out(output_path, std::ios::app);
  out << json_line << "\n";
}

void EnergyUsageRecorder::write_active_checkpoint_locked(
    bool active, RouteStateEnum route_state, int battery_percent,
    std::chrono::system_clock::time_point timestamp) {
  if (active_checkpoint_path_.empty()) {
    return;
  }

  std::filesystem::path path(active_checkpoint_path_);
  if (path.has_parent_path()) {
    std::filesystem::create_directories(path.parent_path());
  }
  std::ofstream out(active_checkpoint_path_, std::ios::trunc);
  out << "{"
      << "\"schema_version\":1,"
      << "\"record_type\":\"route_active_checkpoint\","
      << "\"active\":" << (active ? "true" : "false") << ","
      << "\"session_id\":\"" << json_escape(session_id_) << "\","
      << "\"frame_id\":\"" << json_escape(route_frame_id_) << "\","
      << "\"route_name\":\"" << json_escape(route_name_) << "\","
      << "\"started_at\":" << timestamp_ms(route_start_time_) << ","
      << "\"updated_at\":" << timestamp_ms(timestamp) << ","
      << "\"battery_percent\":" << battery_percent << ","
      << "\"route_state\":\"" << route_state_to_string(route_state) << "\""
      << "}";
}

std::optional<geometry_msgs::msg::Pose> EnergyUsageRecorder::first_waypoint_pose(
    const RouteDef& route) const {
  if (route.waypoints.empty()) {
    return std::nullopt;
  }
  geometry_msgs::msg::Pose pose;
  pose.position.x = route.waypoints.front().x;
  pose.position.y = route.waypoints.front().y;
  pose.position.z = route.waypoints.front().z;
  pose.orientation.x = route.waypoints.front().qx;
  pose.orientation.y = route.waypoints.front().qy;
  pose.orientation.z = route.waypoints.front().qz;
  pose.orientation.w = route.waypoints.front().qw;
  return pose;
}

}  // namespace inspection_task_hub
