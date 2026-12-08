#include <charconv>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <inspection_interfaces/action/capture_media.hpp>
#include <json/json.h>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
using namespace inspection_task_hub;

class ObstacleSnapshotPlugin final : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& context) override {
    auto& node = context.node();
    logger_ = node.get_logger();
    report_ = context.inspection_report_hooks();
    navigation_ = context.navigation_status_callback();
    obstacle_snapshot_enabled_ = node.get_parameter("obstacle_snapshot_enabled").as_bool();
    obstacle_photo_enabled_ = node.get_parameter("obstacle_photo_enabled").as_bool();
    obstacle_snapshot_timeout_seconds_ = std::max(0.1,
        node.get_parameter("obstacle_snapshot_timeout_seconds").as_double());

    if (!obstacle_snapshot_enabled_) return;
    if (obstacle_photo_enabled_) {
      capture_ = rclcpp_action::create_client<inspection_interfaces::action::CaptureMedia>(
          &node, node.get_parameter("capture_action_name").as_string());
    }
    // Keep obstacle callbacks, the timeout and capture callbacks in the default mutually exclusive group.
    obstacle_event_sub_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/local_planner/obstacle_event", 10,
        [this](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr event) { on_obstacle_event(*event); });
    obstacle_snapshot_timer_ = node.create_wall_timer(
        std::chrono::milliseconds(100), [this]() { poll_obstacle_snapshot(); });

  }

 private:
  rclcpp::Logger logger_ = rclcpp::get_logger("ObstacleSnapshotPlugin");
  TaskPluginContext::InspectionReportHooks report_;
  TaskPluginContext::NavigationStatus navigation_;
  rclcpp_action::Client<inspection_interfaces::action::CaptureMedia>::SharedPtr capture_;
  bool obstacle_snapshot_enabled_{false};
  bool obstacle_photo_enabled_{false};
  double obstacle_snapshot_timeout_seconds_{5.0};
  struct ObstacleObservation {
    std_msgs::msg::Header header;
    std::string event_id;
    uint64_t navigation_task_id{0};
    uint64_t segment_id{0};
    std::string state;
    geometry_msgs::msg::Point obstacle_position;
    double path_distance{0.0};
  };
  struct ObstacleSnapshot {
    ObstacleObservation event;
    std::string report_directory;
    uint32_t waypoint_id;
    std::chrono::steady_clock::time_point deadline;
    rclcpp_action::ClientGoalHandle<inspection_interfaces::action::CaptureMedia>::SharedPtr handle;
    bool expired{false};
  };
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr obstacle_event_sub_;
  rclcpp::TimerBase::SharedPtr obstacle_snapshot_timer_;
  std::shared_ptr<ObstacleSnapshot> obstacle_snapshot_;
  std::string obstacle_report_directory_;
  std::unordered_map<std::string, ObstacleSnapshot> obstacle_received_events_;

  void on_obstacle_event(const diagnostic_msgs::msg::DiagnosticArray& message);
  void poll_obstacle_snapshot();
  void record_obstacle_event(const ObstacleSnapshot& snapshot, const std::string& identifier,
                             const std::string& name, const std::string& detail,
                             const std::vector<std::string>& media = {});
};

void ObstacleSnapshotPlugin::record_obstacle_event(
    const ObstacleSnapshot& snapshot, const std::string& identifier,
    const std::string& name, const std::string& detail,
    const std::vector<std::string>& media) {
  const auto& event = snapshot.event;
  Json::Value uris(Json::arrayValue);
  for (const auto& uri : media) uris.append(uri);
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  report_.record(
      identifier, name, "info",
      {{"event_id", event.event_id},
       {"navigation_task_id", std::to_string(event.navigation_task_id)},
       {"segment_id", std::to_string(event.segment_id)},
       {"waypoint_id", std::to_string(snapshot.waypoint_id)},
       {"obstacle_frame_id", event.header.frame_id},
       {"obstacle_x", std::to_string(event.obstacle_position.x)},
       {"obstacle_y", std::to_string(event.obstacle_position.y)},
       {"obstacle_z", std::to_string(event.obstacle_position.z)},
       {"observation_stamp_ns", std::to_string(
           static_cast<int64_t>(event.header.stamp.sec) * 1000000000LL + event.header.stamp.nanosec)},
       {"path_distance", std::to_string(event.path_distance)},
       {"message", detail + "; event=" + event.event_id + "; obstacle=(" +
           std::to_string(event.obstacle_position.x) + "," +
           std::to_string(event.obstacle_position.y) + "," +
           std::to_string(event.obstacle_position.z) + ")@" + event.header.frame_id},
       {"media_urls", Json::writeString(writer, uris)}},
      snapshot.report_directory);
  RCLCPP_INFO(logger_, "[障碍记录] event=%s %s: %s", event.event_id.c_str(),
              name.c_str(), detail.c_str());
}

void ObstacleSnapshotPlugin::on_obstacle_event(const diagnostic_msgs::msg::DiagnosticArray& message) {
  if (!obstacle_snapshot_enabled_ ||
      !report_.active()) return;
  if (message.status.size() != 1 || message.header.frame_id.empty() ||
      message.header.stamp.nanosec >= 1000000000U ||
      message.status.front().name != "local_planner/obstacle_event" ||
      message.status.front().level != diagnostic_msgs::msg::DiagnosticStatus::OK) return;
  std::map<std::string, std::string> fields;
  for (const auto& field : message.status.front().values) {
    if (!fields.emplace(field.key, field.value).second) return;
  }
  const auto parse_number = [](const std::string& text, auto& value) {
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
  };
  ObstacleObservation event;
  event.header = message.header;
  try {
    event.event_id = fields.at("event_id");
    event.state = fields.at("state");
    if (event.event_id.empty() ||
        (event.state != "started" && event.state != "cleared" && event.state != "interrupted") ||
        !parse_number(fields.at("navigation_task_id"), event.navigation_task_id) ||
        !parse_number(fields.at("segment_id"), event.segment_id) ||
        !parse_number(fields.at("obstacle_x"), event.obstacle_position.x) ||
        !parse_number(fields.at("obstacle_y"), event.obstacle_position.y) ||
        !parse_number(fields.at("obstacle_z"), event.obstacle_position.z) ||
        !parse_number(fields.at("path_distance"), event.path_distance) ||
        !std::isfinite(event.obstacle_position.x) || !std::isfinite(event.obstacle_position.y) ||
        !std::isfinite(event.obstacle_position.z) || !std::isfinite(event.path_distance) ||
        event.path_distance < 0.0) return;
  } catch (const std::out_of_range&) {
    return;  // Missing required fields are ignored without affecting the inspection.
  }
  const auto status = navigation_();
  // Only start an event while this route owns navigation; known events may end after arrival/pause.
  if (event.state == "started" &&
      (status.route_state != RouteStateEnum::RUNNING ||
       status.waypoint_id == 0)) return;
  const auto directory = report_.directory();
  if (directory != obstacle_report_directory_) {
    obstacle_report_directory_ = directory;
    obstacle_received_events_.clear();
  }
  auto snapshot = std::make_shared<ObstacleSnapshot>();
  snapshot->event = event;
  snapshot->report_directory = directory;
  snapshot->waypoint_id = status.waypoint_id;
  if (event.state != "started") {
    const auto previous = obstacle_received_events_.find(event.event_id);
    if (previous == obstacle_received_events_.end() ||
        previous->second.event.state != "started") return;
    snapshot->waypoint_id = previous->second.waypoint_id;
    previous->second.event.state = event.state;
    record_obstacle_event(*snapshot,
        event.state == "cleared" ? "obstacle.clear" : "obstacle.interrupted",
        event.state == "cleared" ? "前方路径恢复畅通" : "避障中断",
        event.state == "cleared" ? "名义路径恢复畅通" : "导航状态或有效观测发生变化");
    return;
  }
  if (!obstacle_received_events_.emplace(event.event_id, *snapshot).second) return;

  record_obstacle_event(*snapshot, "obstacle.start", "开始避障", "名义路径受阻，已发布绕行路径");
  if (!obstacle_photo_enabled_) return;
  if (obstacle_snapshot_ || status.camera_busy) {
    record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "busy: 跳过，不排队");
    return;
  }
  if (!capture_->action_server_is_ready()) {
    record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "server_unavailable");
    return;
  }

  snapshot->deadline = std::chrono::steady_clock::now() +
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(obstacle_snapshot_timeout_seconds_));
  obstacle_snapshot_ = snapshot;
  using Capture = inspection_interfaces::action::CaptureMedia;
  Capture::Goal goal;
  goal.task_id = snapshot->waypoint_id;
  goal.mode = "photo";
  // Reuse the existing context tag: preserve pose, do not zoom or home after capture.
  goal.camera_type = "alarm_snapshot:visible";
  goal.photo_count = 1;
  goal.zoom_level = 0.0F;
  goal.focal_length = 0.0F;
  auto options = rclcpp_action::Client<Capture>::SendGoalOptions();
  options.goal_response_callback = [this, snapshot](const auto& handle) {
    if (obstacle_snapshot_ != snapshot) {
      if (handle) capture_->async_cancel_goal(handle);
      return;
    }
    if (!handle) {
      if (!snapshot->expired)
        record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "rejected");
      obstacle_snapshot_.reset();
      return;
    }
    snapshot->handle = handle;
    if (snapshot->expired) capture_->async_cancel_goal(handle);
  };
  options.result_callback = [this, snapshot](const auto& result) {
    if (obstacle_snapshot_ != snapshot) return;
    obstacle_snapshot_.reset();
    if (snapshot->expired) return;
    if (!report_.active() ||
        report_.directory() != snapshot->report_directory ||
        navigation_().route_state != RouteStateEnum::RUNNING) {
      record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "route_ended_or_paused");
    } else if (std::chrono::steady_clock::now() > snapshot->deadline) {
      record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "timeout");
    } else if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
               result.result->success && !result.result->media_uris.empty()) {
      record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", "success",
                            result.result->media_uris);
    } else {
      record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照",
          "failed: " + (result.result ? result.result->error_message : "no result"));
    }
  };
  try {
    capture_->async_send_goal(goal, options);
  } catch (const std::exception& error) {
    obstacle_snapshot_.reset();
    record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照", error.what());
  }
}

void ObstacleSnapshotPlugin::poll_obstacle_snapshot() {
  const auto snapshot = obstacle_snapshot_;
  if (!snapshot || snapshot->expired) return;
  const bool route_active = report_.active() &&
      report_.directory() == snapshot->report_directory &&
      navigation_().route_state == RouteStateEnum::RUNNING;
  if (route_active && std::chrono::steady_clock::now() < snapshot->deadline) return;
  // Keep the slot occupied until the action settles, so a timed-out camera cannot accumulate work.
  snapshot->expired = true;
  if (snapshot->handle) capture_->async_cancel_goal(snapshot->handle);
  record_obstacle_event(*snapshot, "obstacle.snapshot", "障碍快照",
                        route_active ? "timeout" : "route_ended_or_paused");
}

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::ObstacleSnapshotPlugin, inspection_task_hub::ITaskPlugin)
