#include "executors/capture_task_executor.hpp"

#include <algorithm>
#include <filesystem>

#include "monitoring/alarm_event.hpp"
#include "app/action_goal_utils.hpp"

using namespace std::chrono_literals;


namespace inspection_task_hub {

namespace {
using SteadyClock = std::chrono::steady_clock;

std::vector<std::string> merge_media_uris(
    const std::vector<std::string>& first, const std::vector<std::string>& second) {
  std::vector<std::string> merged = first;
  for (const auto& uri : second) {
    if (!uri.empty() && std::find(merged.begin(), merged.end(), uri) == merged.end()) {
      merged.push_back(uri);
    }
  }
  return merged;
}

}  // namespace

std::vector<TaskExecutorRoute> CaptureTaskExecutor::routes() const {
  return {{"capture", "execute_capture_task"},
          {"capture", "execute_multi_waypoint_capture"}};
}

void CaptureTaskExecutor::execute(const Event& event, ExecutorContext&) {
  if (event.event_type == "execute_capture_task") on_execute_capture_task(event);
  else if (event.event_type == "execute_multi_waypoint_capture") on_execute_multi_waypoint_capture(event);
}

CaptureTaskExecutor::CaptureTaskExecutor(TaskPluginContext& context)
    : node_(context.node()), hooks_(context.media_task_hooks()), events_(context.media_event_hooks()),
      result_(context.task_result_callback()), error_(context.error_event_callback()),
      log_(context.log_event_callback()) {}

void CaptureTaskExecutor::log_action_tx(const std::string& name, const std::string& detail) const {
  log_("ACTION_TX", name + " goal: " + detail);
}

void CaptureTaskExecutor::log_action_rx(const std::string& name, const std::string& detail) const {
  log_("ACTION_RX", name + " event: " + detail);
}

void CaptureTaskExecutor::load_alarm_snapshot_parameters() {
  alarm_snapshot_enabled_ = node_.get_parameter("alarm_snapshot_enabled").as_bool();
  alarm_snapshot_camera_type_ = node_.get_parameter("alarm_snapshot_camera_type").as_string();
  alarm_snapshot_photo_count_ = static_cast<uint32_t>(
      std::max<int64_t>(1, node_.get_parameter("alarm_snapshot_photo_count").as_int()));
  alarm_snapshot_photo_interval_seconds_ =
      std::max(0.0, node_.get_parameter("alarm_snapshot_photo_interval_seconds").as_double());
  alarm_snapshot_min_interval_seconds_ =
      std::max(0.0, node_.get_parameter("alarm_snapshot_min_interval_seconds").as_double());
}

void CaptureTaskExecutor::initialize(
    const std::string& capture_action_name, const rclcpp::CallbackGroup::SharedPtr& group) {
  capture_action_name_ = capture_action_name;
  capture_action_client_ =
      rclcpp_action::create_client<inspection_interfaces::action::CaptureMedia>(&node_, capture_action_name_);
  camera_settings_capture_client_ =
      rclcpp_action::create_client<inspection_interfaces::action::CaptureMedia>(
          &node_, capture_action_name_ + "_with_camera_settings", group);
}

void CaptureTaskExecutor::on_execute_capture_task(const Event& event) {
  if (!rclcpp::ok()) {
    return;
  }

  const bool background = event.task_command_phase == TaskCommandPhase::Start;
  const auto& client = event.use_camera_settings ? camera_settings_capture_client_ : capture_action_client_;
  if (!client->wait_for_action_server(1s)) {
    const std::string reason = capture_action_name_ +
        (event.use_camera_settings ? "_with_camera_settings" : "") + " action server unavailable";
    log_action_rx("CaptureMedia", "server_unavailable task_id=" + std::to_string(event.task_id));
    error_(event,
                                 event.capture_mode == "video" ? "video.error" : "photo.error",
                                 event.capture_mode == "video" ? "录像失败" : "拍照失败",
                                 reason);
    if (background) {
      hooks_.multi_waypoint.stopped(event.task_id, event.execution_id);
      hooks_.multi_waypoint.failed(event.task_id, reason, event.execution_id);
    } else {
      result_(event, false, reason);
    }
    return;
  }

  CaptureMedia::Goal goal;
  goal.task_id = event.task_id;
  goal.mode = event.capture_mode;
  goal.camera_type = event.camera_type;
  goal.recording_seconds = event.recording_seconds;
  goal.photo_count = event.photo_count;
  goal.photo_interval_seconds = static_cast<float>(event.photo_interval_seconds);
  goal.focal_length = static_cast<float>(event.focal_length);
  goal.zoom_level = static_cast<float>(event.zoom_level);

  // 多路径点录像：recording_seconds=0 且 mode=video 表示持续录像，需要设置 start_recording=true
  if (goal.mode == "video" && goal.recording_seconds == 0) {
    goal.start_recording = true;
  }

  log_action_tx(
      "CaptureMedia",
      "task_id=" + std::to_string(event.task_id) + ", mode=" + event.capture_mode +
          ", camera_type=" + event.camera_type +
          ", recording_seconds=" + std::to_string(goal.recording_seconds) +
          ", photo_count=" + std::to_string(goal.photo_count) +
          ", photo_interval_seconds=" + std::to_string(goal.photo_interval_seconds));
  events_.capture_start(event);

  auto send_goal_options = rclcpp_action::Client<CaptureMedia>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this, task_id = event.task_id, event, background](const GoalHandleCaptureMedia::SharedPtr& goal_handle) {
        const auto& client = event.use_camera_settings ?
            camera_settings_capture_client_ : capture_action_client_;
        if (background &&
            !hooks_.multi_waypoint.is_current(task_id, event.execution_id)) {
          if (goal_handle) client->async_cancel_goal(goal_handle);
          return;
        }
        if (!goal_handle) {
          log_action_rx("CaptureMedia", "goal_response task_id=" + std::to_string(task_id) + ", accepted=false");
          error_(event,
                                       event.capture_mode == "video" ? "video.error" : "photo.error",
                                       event.capture_mode == "video" ? "录像失败" : "拍照失败",
                                       "Capture goal rejected");
          if (background) {
            hooks_.multi_waypoint.stopped(task_id, event.execution_id);
            hooks_.multi_waypoint.failed(task_id, "Capture goal rejected", event.execution_id);
          } else {
            result_(event, false, "Capture goal rejected");
          }
          hooks_.record_progress("capture_goal_rejected");
          return;
        }
        log_action_rx("CaptureMedia", "goal_response task_id=" + std::to_string(task_id) + ", accepted=true");
        hooks_.capture_goals.set(task_id, goal_handle);
        const auto task = hooks_.task_definition(task_id);
        if (task.has_value() && task->multi_waypoint) {
          hooks_.capture_goals.mark_multi_waypoint(task_id);
          // The end waypoint may be reached before the server accepts the start goal.
          if (hooks_.multi_waypoint.stop_requested(task_id, event.execution_id)) {
            client->async_cancel_goal(goal_handle);
          }
        }
        hooks_.record_progress("capture_goal_sent");
      };

  send_goal_options.result_callback =
      [this, task_id = event.task_id, event, background](const GoalHandleCaptureMedia::WrappedResult& result) {
        if (background)
          hooks_.capture_goals.erase_if(task_id, result.goal_id);
        if (background &&
            !hooks_.multi_waypoint.is_current(task_id, event.execution_id)) return;
        const bool multi_waypoint_capture = hooks_.capture_goals.is_multi_waypoint(task_id);
        hooks_.capture_goals.erase(task_id);
        log_action_rx(
            "CaptureMedia",
            "result task_id=" + std::to_string(task_id) +
                ", code=" + std::string(result_code_to_cstr(result.code)) +
                ", success=" +
                std::string((result.result && result.result->success) ? "true" : "false") +
                ", error_message=" + std::string(result.result ? result.result->error_message : ""));

        if (result.code == rclcpp_action::ResultCode::CANCELED && hooks_.capture_goals.consume_pause(task_id)) {
          hooks_.paused(task_id);
          hooks_.record_progress("capture_goal_cancelled_for_pause");
          return;
        }

        if (background) {
          if (result.code == rclcpp_action::ResultCode::CANCELED ||
              (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success)) {
            Event complete_event = event;
            if (result.result) complete_event.media_uris = result.result->media_uris;
            events_.capture_complete(complete_event);
            hooks_.multi_waypoint.stopped(task_id, event.execution_id);
          } else {
            const auto error = result.result ? result.result->error_message : "Capture action failed";
            if (hooks_.multi_waypoint.stop_requested(task_id, event.execution_id)) {
              hooks_.multi_waypoint.stop_failed(task_id, event.execution_id, error);
            } else {
              // A terminal result means the server no longer owns a recording goal.
              hooks_.multi_waypoint.stopped(task_id, event.execution_id);
              hooks_.multi_waypoint.failed(task_id, error, event.execution_id);
            }
          }
          hooks_.record_progress("multi_waypoint_capture_result");
          return;
        }

        // 多路径点任务的取消结果由 on_execute_multi_waypoint_capture 处理
        if (result.code == rclcpp_action::ResultCode::CANCELED && multi_waypoint_capture) {
          log_action_rx("CaptureMedia",
              "result task_id=" + std::to_string(task_id) + ", CANCELED (multi-waypoint stop)");
          hooks_.multi_waypoint.stopped(task_id, 0);
          hooks_.record_progress("video_record_stopped");
          return;
        }

        // CANCELED 结果视为正常结束（如录像任务到达 end_waypoint 后的停止）
        if (result.code == rclcpp_action::ResultCode::CANCELED) {
          log_action_rx("CaptureMedia",
              "result task_id=" + std::to_string(task_id) + ", CANCELED (normal stop at end_waypoint)");
          Event complete_event = event;
          if (result.result) {
            complete_event.media_uris = result.result->media_uris;
          }
          events_.capture_complete(complete_event);
          result_(event, true, "");
          hooks_.record_progress("capture_task_completed");
          return;
        }

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success) {
          Event complete_event = event;
          complete_event.media_uris = result.result->media_uris;
          events_.capture_complete(complete_event);
          result_(event, true, "");
          hooks_.record_progress("capture_task_success");
          return;
        }

        std::string error = "Capture action failed";
        if (result.result && !result.result->error_message.empty()) {
          error += ": " + result.result->error_message;
        }
        error_(event,
                                     event.capture_mode == "video" ? "video.error" : "photo.error",
                                     event.capture_mode == "video" ? "录像失败" : "拍照失败",
                                     error);
        result_(event, false, error);
        hooks_.record_progress("capture_task_failed");
      };

  send_goal_options.feedback_callback =
      [this](GoalHandleCaptureMedia::SharedPtr,
             const std::shared_ptr<const CaptureMedia::Feedback> feedback) {
        RCLCPP_DEBUG(node_.get_logger(), "Capture feedback: %s %.2f", feedback->state.c_str(), feedback->progress);
      };

  {
    std::lock_guard<std::mutex> lk(action_future_mutex_);
    prune_ready_futures(capture_goal_futures_);
    capture_goal_futures_.push_back(client->async_send_goal(goal, send_goal_options));
  }
  RCLCPP_INFO(
      node_.get_logger(),
      "Sent capture goal for task %u mode=%s camera=%s",
      event.task_id,
      event.capture_mode.c_str(),
      event.camera_type.c_str());
  hooks_.record_progress("capture_goal_dispatch_requested");
}

void CaptureTaskExecutor::request_alarm_snapshot(const AlarmEvent& alarm, uint32_t task_id) {
  if (!rclcpp::ok() || !alarm_snapshot_enabled_) {
    release_alarm_snapshot_request(alarm, task_id);
    return;
  }

  Event snapshot_event;
  const bool thermal_alarm =
      alarm.category == AlarmCategory::THERMAL_CAMERA ||
      alarm.category == AlarmCategory::INFRARED ||
      alarm.alarm_category_str == "thermal_camera" ||
      alarm.alarm_category_str == "infrared" ||
      alarm.alarm_task_type == "thermal_alarm" ||
      alarm.alarm_task_type == "infrared_alarm";
  const bool visible_alarm =
      alarm.category == AlarmCategory::GAS ||
      alarm.category == AlarmCategory::ACOUSTIC ||
      alarm.category == AlarmCategory::SMOKE ||
      alarm.category == AlarmCategory::ATMOSPHERIC ||
      alarm.category == AlarmCategory::ULTRAHIGH ||
      alarm.alarm_task_type == "gas_alarm" ||
      alarm.alarm_task_type == "acoustic_alarm" ||
      alarm.alarm_task_type == "smoke_alarm" ||
      alarm.alarm_task_type == "atmospheric_alarm" ||
      alarm.alarm_task_type == "ultrahigh_alarm";
  snapshot_event.camera_type = thermal_alarm
      ? "thermal"
      : (visible_alarm
             ? "visible"
             : (alarm_snapshot_camera_type_.empty() ? "visible"
                                                     : alarm_snapshot_camera_type_));
  snapshot_event.photo_count = alarm_snapshot_photo_count_ == 0 ? 1 : alarm_snapshot_photo_count_;
  snapshot_event.photo_interval_seconds = alarm_snapshot_photo_interval_seconds_;
  snapshot_event.alarm_type = alarm.alarm_task_type.empty() ? alarm.alarm_category_str : alarm.alarm_task_type;

  if (!capture_action_client_->wait_for_action_server(200ms)) {
    log_action_rx("CaptureMedia", "alarm_snapshot server_unavailable task_id=" + std::to_string(task_id));
    release_alarm_snapshot_request(alarm, task_id);
    events_.alarm_triggered(alarm, task_id, alarm.media_uris);
    return;
  }

  CaptureMedia::Goal goal;
  goal.task_id = task_id;
  goal.mode = "photo";
  // CaptureMedia currently has no dedicated source/context field. Tag alarm snapshots in
  // camera_type so the camera executor can preserve the current gimbal pose after capture.
  // The executor strips this internal prefix before selecting the physical camera channel.
  goal.camera_type = "alarm_snapshot:" + snapshot_event.camera_type;
  goal.recording_seconds = 0;
  goal.photo_count = snapshot_event.photo_count;
  goal.photo_interval_seconds = static_cast<float>(snapshot_event.photo_interval_seconds);
  goal.focal_length = 0.0F;
  goal.zoom_level = 0.0F;
  goal.start_recording = false;

  log_action_tx(
      "CaptureMedia",
      "alarm_snapshot task_id=" + std::to_string(task_id) +
          ", alarm_type=" + snapshot_event.alarm_type +
          ", camera_type=" + snapshot_event.camera_type +
          ", photo_count=" + std::to_string(goal.photo_count));

  auto send_goal_options = rclcpp_action::Client<CaptureMedia>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this, alarm, task_id](const GoalHandleCaptureMedia::SharedPtr& goal_handle) {
        if (!goal_handle) {
          log_action_rx("CaptureMedia", "alarm_snapshot goal_response accepted=false");
          if (alarm.monitor_request_id == 0 ||
              alarm.monitor_request_id == hooks_.detection_request()) {
            events_.alarm_triggered(alarm, task_id, alarm.media_uris);
          }
          release_alarm_snapshot_request(alarm, task_id);
          return;
        }
        log_action_rx("CaptureMedia", "alarm_snapshot goal_response accepted=true");
      };

  send_goal_options.result_callback =
      [this, alarm, task_id](const GoalHandleCaptureMedia::WrappedResult& result) {
        // The active key only prevents concurrent snapshots for the same alarm.
        // Release it for every terminal result so later rearmed alarms can take
        // another snapshot (subject to alarm_snapshot_min_interval_seconds).
        if (alarm.monitor_request_id != 0 &&
            alarm.monitor_request_id != hooks_.detection_request()) {
          release_alarm_snapshot_request(alarm, task_id);
          return;
        }
        log_action_rx(
            "CaptureMedia",
            "alarm_snapshot result code=" + std::string(result_code_to_cstr(result.code)) +
                ", success=" +
                std::string((result.result && result.result->success) ? "true" : "false") +
                ", error_message=" + std::string(result.result ? result.result->error_message : ""));

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result && result.result->success) {
          events_.alarm_triggered(
              alarm, task_id, merge_media_uris(alarm.media_uris, result.result->media_uris));
        } else {
          events_.alarm_triggered(alarm, task_id, alarm.media_uris);
        }
        release_alarm_snapshot_request(alarm, task_id);
      };

  send_goal_options.feedback_callback =
      [this](GoalHandleCaptureMedia::SharedPtr,
             const std::shared_ptr<const CaptureMedia::Feedback> feedback) {
        RCLCPP_DEBUG(node_.get_logger(), "Alarm snapshot feedback: %s %.2f",
                     feedback->state.c_str(), feedback->progress);
      };

  {
    std::lock_guard<std::mutex> lk(action_future_mutex_);
    prune_ready_futures(capture_goal_futures_);
    capture_goal_futures_.push_back(capture_action_client_->async_send_goal(goal, send_goal_options));
  }
}

void CaptureTaskExecutor::on_execute_multi_waypoint_capture(const Event& event) {
  if (!rclcpp::ok()) {
    return;
  }

  // 从事件中解析是开始还是停止
  std::string message = event.message;
  bool start_command = true;  // 默认开始

  size_t cmd_pos = message.find("command=");
  if (cmd_pos != std::string::npos) {
    size_t start = cmd_pos + 8;
    size_t end = message.find(' ', start);
    if (end == std::string::npos) end = message.length();
    std::string command = message.substr(start, end - start);
    start_command = (command == "start");
  }

  if (!capture_action_client_->wait_for_action_server(1s)) {
    log_action_rx("CaptureMedia", "server_unavailable task_id=" + std::to_string(event.task_id));
    return;
  }

  CaptureMedia::Goal goal;
  goal.task_id = event.task_id;
  goal.mode = "video";
  goal.camera_type = event.camera_type;

  if (start_command) {
    // 开始持续录像
    goal.recording_seconds = 0;  // 0 表示持续录像
    goal.start_recording = true;
    goal.photo_count = 0;
    goal.photo_interval_seconds = 0.0;
    goal.focal_length = 0.0;
    goal.zoom_level = 0.0;

    log_action_tx("CaptureMedia",
        "task_id=" + std::to_string(event.task_id) +
        ", mode=video, start_recording=true" +
        ", waypoint_id=" + std::to_string(event.waypoint_id));

    auto send_goal_options = rclcpp_action::Client<CaptureMedia>::SendGoalOptions();

    send_goal_options.goal_response_callback =
        [this, task_id = event.task_id](
            const GoalHandleCaptureMedia::SharedPtr& goal_handle) {
          if (!goal_handle) {
            log_action_rx("CaptureMedia",
                "goal_response task_id=" + std::to_string(task_id) + ", accepted=false");
            hooks_.record_progress("video_record_goal_rejected");
            return;
          }
          log_action_rx("CaptureMedia",
              "goal_response task_id=" + std::to_string(task_id) + ", accepted=true");
          hooks_.capture_goals.set(task_id, goal_handle);
          hooks_.capture_goals.mark_multi_waypoint(task_id);
          hooks_.record_progress("video_record_goal_sent");
        };

    send_goal_options.result_callback =
        [this, task_id = event.task_id](
            const GoalHandleCaptureMedia::WrappedResult& result) {
          hooks_.capture_goals.erase(task_id);
          log_action_rx("CaptureMedia",
              "result task_id=" + std::to_string(task_id) +
              ", code=" + std::string(result_code_to_cstr(result.code)) +
              ", success=" + std::string((result.result && result.result->success) ? "true" : "false"));

          if (result.code == rclcpp_action::ResultCode::CANCELED) {
            log_action_rx("CaptureMedia",
                "result task_id=" + std::to_string(task_id) + ", CANCELED");
            // 通知 coordinator 录像已停止
            hooks_.multi_waypoint.stopped(task_id, 0);
            hooks_.record_progress("video_record_stopped");
            return;
          }

          if (result.result && result.result->success) {
            hooks_.record_progress("video_record_success");
          } else {
            std::string error = "CaptureMedia action failed";
            if (result.result && !result.result->error_message.empty()) {
              error += ": " + result.result->error_message;
            }
            log_action_rx("CaptureMedia", "result task_id=" + std::to_string(task_id) +
                ", error=" + error);
            hooks_.multi_waypoint.failed(task_id, error, 0);
          }
        };

    send_goal_options.feedback_callback =
        [this](GoalHandleCaptureMedia::SharedPtr,
               const std::shared_ptr<const CaptureMedia::Feedback> feedback) {
          RCLCPP_DEBUG(node_.get_logger(), "CaptureMedia feedback: state=%s, progress=%.1f",
              feedback->state.c_str(), feedback->progress);
        };

    {
      std::lock_guard<std::mutex> lk(action_future_mutex_);
      prune_ready_futures(capture_goal_futures_);
      capture_goal_futures_.push_back(capture_action_client_->async_send_goal(goal, send_goal_options));
  }

  } else {
    // 停止录像：取消正在进行的录像 goal
    auto goal_handle = hooks_.capture_goals.get(event.task_id);
    if (goal_handle) {
      log_action_tx("CaptureMedia",
          "task_id=" + std::to_string(event.task_id) + ", CANCEL (stop)");
      capture_action_client_->async_cancel_goal(goal_handle);
    } else {
      log_action_rx("CaptureMedia", "task_id=" + std::to_string(event.task_id) +
          ", no active goal to cancel");
    }
    return;
  }

  RCLCPP_INFO(node_.get_logger(), "Sent CaptureMedia goal: task_id=%u, mode=video, start_recording=%s",
              event.task_id, start_command ? "true" : "false");
  hooks_.record_progress("video_record_goal_dispatch_requested");
}

std::vector<std::string> CaptureTaskExecutor::capture_single_detection_image(
    const Event& task, const AlarmEvent& result, bool abnormal) {
  const bool thermal = task.alarm_type == "thermal_alarm" || task.alarm_type == "infrared_alarm";
  if (abnormal && thermal) return result.media_uris;
  if (abnormal && task.alarm_type == "smoke_alarm") {
    for (const auto& uri : result.media_uris) {
      if (std::filesystem::path(uri).filename() == "smoke_visible.jpg") return {uri};
    }
  }

  const auto current = [this, request = task.monitor_request_id]() {
    return rclcpp::ok() && !hooks_.route_cancel_requested() &&
        hooks_.detection_request() == request;
  };
  const auto client = capture_action_client_;
  if (!current() || !client->wait_for_action_server(200ms)) return {};
  const auto deadline = SteadyClock::now() + 12s;
  CaptureMedia::Goal goal;
  goal.task_id = task.task_id;
  goal.mode = "photo";
  goal.camera_type = thermal ? "alarm_snapshot:thermal" : "alarm_snapshot:visible";
  goal.photo_count = 1;

  rclcpp_action::Client<CaptureMedia>::SendGoalOptions options;
  options.goal_response_callback =
      [current, deadline, client](const GoalHandleCaptureMedia::SharedPtr& handle) {
        if (handle && (!current() || SteadyClock::now() >= deadline)) {
          client->async_cancel_goal(handle);
        }
      };
  const auto wait = [&](auto& future) {
    while (current() && SteadyClock::now() < deadline) {
      if (future.wait_until(std::min(deadline, SteadyClock::now() + 50ms)) ==
          std::future_status::ready) return true;
    }
    return false;
  };
  auto accepted = client->async_send_goal(goal, options);
  if (!wait(accepted)) return {};
  const auto handle = accepted.get();
  if (!handle) return {};
  auto completed = client->async_get_result(handle);
  if (!wait(completed)) {
    client->async_cancel_goal(handle);
    return {};
  }
  const auto response = completed.get();
  if (response.code != rclcpp_action::ResultCode::SUCCEEDED || !response.result ||
      !response.result->success || response.result->media_uris.empty() ||
      response.result->media_uris.front().empty()) return {};
  return {response.result->media_uris.front()};
}

bool CaptureTaskExecutor::alarm_snapshots_pending(uint32_t task_id) {
  std::lock_guard<std::mutex> lock(alarm_snapshot_mutex_);
  const auto prefix = std::to_string(task_id) + "|";
  return std::any_of(alarm_snapshot_active_keys_.begin(), alarm_snapshot_active_keys_.end(),
      [&prefix](const std::string& key) { return key.rfind(prefix, 0) == 0; });
}

std::string CaptureTaskExecutor::alarm_snapshot_key(const AlarmEvent& event, uint32_t task_id) {
  std::ostringstream key;
  key << task_id << "|"
      << event.alarm_task_type << "|"
      << event.alarm_category_str << "|"
      << event.sensor_name;
  if (event.monitor_request_id != 0) key << "|" << event.monitor_request_id;
  return key.str();
}

bool CaptureTaskExecutor::mark_alarm_snapshot_requested(const AlarmEvent& event, uint32_t task_id) {
  if (!alarm_snapshot_enabled_) {
    return false;
  }
  const std::string key = alarm_snapshot_key(event, task_id);
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(alarm_snapshot_mutex_);
  if (alarm_snapshot_active_keys_.find(key) != alarm_snapshot_active_keys_.end()) {
    return false;
  }
  const auto last_it = alarm_snapshot_last_request_.find(key);
  if (last_it != alarm_snapshot_last_request_.end() && alarm_snapshot_min_interval_seconds_ > 0.0) {
    const auto elapsed = std::chrono::duration<double>(now - last_it->second).count();
    if (elapsed < alarm_snapshot_min_interval_seconds_) {
      return false;
    }
  }
  alarm_snapshot_active_keys_.insert(key);
  alarm_snapshot_last_request_[key] = now;
  return true;
}

void CaptureTaskExecutor::release_alarm_snapshot_request(const AlarmEvent& event, uint32_t task_id) {
  const std::string key = alarm_snapshot_key(event, task_id);
  std::lock_guard<std::mutex> lock(alarm_snapshot_mutex_);
  alarm_snapshot_active_keys_.erase(key);
}

void CaptureTaskExecutor::clear_alarm_snapshot_requests() {
  std::lock_guard<std::mutex> lock(alarm_snapshot_mutex_);
  alarm_snapshot_active_keys_.clear();
}

}  // namespace inspection_task_hub
