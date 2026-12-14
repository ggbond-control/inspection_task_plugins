#include "executors/media_task_config.hpp"
#include "executors/algorithm_task_executor.hpp"

#include <json/json.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <optional>
#include <sstream>
#include <utility>

#include "executors/capture_task_executor.hpp"

namespace inspection_task_hub {

namespace {

std::string trim_copy(const std::string& value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1);
}


std::string mqtt_request_id(uint32_t task_id) {
  static std::atomic<uint64_t> counter{0};
  const auto now = std::chrono::steady_clock::now().time_since_epoch().count();
  std::ostringstream out;
  out << std::hex << now << "-" << task_id << "-" << counter.fetch_add(1);
  return out.str();
}

std::string compact_json(const Json::Value& value) {
  Json::StreamWriterBuilder builder;
  builder["indentation"] = "";
  return Json::writeString(builder, value);
}

bool parse_json_object(const std::string& text, Json::Value* output, std::string* error) {
  Json::CharReaderBuilder builder;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  const char* begin = text.data();
  const char* end = begin + text.size();
  if (!reader->parse(begin, end, output, error)) return false;
  return output->isObject();
}

double callback_interval(const TaskDef& task) {
  for (const char* key : {"callbackIntervalSeconds", "callback_interval_seconds"}) {
    const auto it = task.parameters.find(key);
    if (it != task.parameters.end() && !it->second.empty()) {
      try {
        return std::stod(it->second);
      } catch (const std::exception&) {
        return 12.0;
      }
    }
  }
  return 12.0;
}

Json::Value request_params(const TaskDef& task) {
  Json::Value params(Json::objectValue);
  for (const auto& [key, value] : task.parameters) {
    if (key == "algo_name" || key == "callbackIntervalSeconds" ||
        key == "callback_interval_seconds" || key == "camera_type" ||
        key == "photo_count" || key == "photo_interval_seconds" ||
        key == "zoom_level" || key == "capture_timeout_seconds" ||
        key == "upload_timeout_seconds" || key == "use_camera_settings") {
      continue;
    }
    if (key == "conf") {
      try {
        params[key] = std::stod(value);
      } catch (const std::exception&) {
        params[key] = value;
      }
    } else {
      params[key] = value;
    }
  }
  return params;
}

double positive_task_parameter(const TaskDef& task, const char* key, double fallback) {
  const auto it = task.parameters.find(key);
  if (it == task.parameters.end() || it->second.empty()) return fallback;
  try {
    const double value = std::stod(it->second);
    return std::isfinite(value) && value > 0.0 ? value : fallback;
  } catch (const std::exception&) {
    return fallback;
  }
}

uint32_t positive_uint_task_parameter(const TaskDef& task, const char* key, uint32_t fallback) {
  const auto it = task.parameters.find(key);
  if (it == task.parameters.end() || it->second.empty()) return fallback;
  try {
    const long value = std::stol(it->second);
    return value > 0 ? static_cast<uint32_t>(value) : fallback;
  } catch (const std::exception&) {
    return fallback;
  }
}

std::string task_parameter(const TaskDef& task, const char* key, const std::string& fallback) {
  const auto it = task.parameters.find(key);
  return it == task.parameters.end() || it->second.empty() ? fallback : it->second;
}

bool algorithm_deadline_expired(std::chrono::steady_clock::time_point deadline) {
  return deadline != std::chrono::steady_clock::time_point{} &&
      std::chrono::steady_clock::now() >= deadline;
}

}  // namespace

AlgorithmTaskExecutor::AlgorithmTaskExecutor(TaskPluginContext& context, CaptureTaskExecutor& capture)
    : node_(context.node()), hooks_(context.media_task_hooks()), events_(context.media_event_hooks()),
      active_route_execution_id_(context.health_hooks().active_route_execution_id),
      log_(context.log_event_callback()),
      result_(context.task_result_callback()), capture_(capture) {}

void AlgorithmTaskExecutor::finish_task(
    Event event, bool success, const std::string& error, bool retry_allowed) {
  event.event_type = "execute_call_algorithm";
  event.task_retry_allowed = retry_allowed;
  result_(event, success, error);
}

std::vector<TaskExecutorRoute> AlgorithmTaskExecutor::routes() const {
  return {{"call_algorithm", "execute_call_algorithm"},
          {"call_algorithm", "execute_algorithm_stream_start"},
          {"call_algorithm", "execute_algorithm_stream_stop"},
          {"call_algorithm", "execute_algorithm_stop"}};
}

void AlgorithmTaskExecutor::load_parameters() {
  algorithm_visible_stream_url_ = node_.get_parameter("algorithm_visible_stream_url").as_string();
  algorithm_visible_stream_url_topic_ =
      node_.get_parameter("algorithm_visible_stream_url_topic").as_string();
  algorithm_stream_url_wait_timeout_seconds_ = std::max(
      0.0, node_.get_parameter("algorithm_stream_url_wait_timeout_seconds").as_double());
  algorithm_dynamic_stream_url_enabled_ =
      node_.get_parameter("algorithm_dynamic_stream_url_enabled").as_bool();
  algorithm_media_upload_service_name_ =
      node_.get_parameter("algorithm_media_upload_service").as_string();
  algorithm_capture_timeout_seconds_ = std::max(
      1.0, node_.get_parameter("algorithm_capture_timeout_seconds").as_double());
  algorithm_media_upload_timeout_seconds_ = std::max(
      1.0, node_.get_parameter("algorithm_media_upload_timeout_seconds").as_double());
  AlgorithmResultMediaManager::Config algorithm_result_media_config;
  algorithm_result_media_config.enabled =
      node_.get_parameter("algorithm_result_image_save_enabled").as_bool();
  algorithm_result_media_config.output_directory =
      node_.get_parameter("algorithm_result_image_directory").as_string();
  algorithm_result_media_config.connect_timeout_seconds = node_.get_parameter(
      "algorithm_result_image_connect_timeout_seconds").as_double();
  algorithm_result_media_config.request_timeout_seconds =
      node_.get_parameter("algorithm_result_image_timeout_seconds").as_double();
  algorithm_result_media_config.max_response_bytes = static_cast<size_t>(std::max<int64_t>(
      1024, node_.get_parameter("algorithm_result_image_max_bytes").as_int()));
  algorithm_result_media_config.max_attempts = static_cast<int>(std::max<int64_t>(
      1, node_.get_parameter("algorithm_result_image_max_attempts").as_int()));
  algorithm_result_media_manager_.configure(algorithm_result_media_config);
  algorithm_input_image_report_enabled_ =
      node_.get_parameter("algorithm_input_image_report_enabled").as_bool();
}

void AlgorithmTaskExecutor::initialize_transport(const rclcpp::CallbackGroup::SharedPtr& group) {
  algorithm_command_pub_ = node_.create_publisher<inspection_interfaces::msg::AlgorithmCommand>(
      node_.get_parameter("algorithm_command_topic").as_string(), 10);
  algorithm_visible_stream_url_sub_ = node_.create_subscription<std_msgs::msg::String>(
      algorithm_visible_stream_url_topic_,
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const std_msgs::msg::String::SharedPtr msg) {
        if (!algorithm_dynamic_stream_url_enabled_) {
          return;
        }
        const std::string url = trim_copy(msg ? msg->data : "");
        {
          std::lock_guard<std::mutex> lock(algorithm_visible_stream_url_mutex_);
          algorithm_visible_stream_url_ = url;
        }
        if (!url.empty()) {
          std::vector<std::shared_ptr<Preparation>> ready;
          {
            std::lock_guard<std::mutex> lock(preparations_mutex_);
            for (const auto& [key, pending] : preparations_) {
              (void)key;
              if (pending->streaming && pending->active) ready.push_back(pending);
            }
          }
          for (const auto& pending : ready) finish_preparation(pending, url, "");
        }
        RCLCPP_INFO(node_.get_logger(), "Algorithm visible stream URL %s from %s",
                    url.empty() ? "cleared" : "updated",
                    algorithm_visible_stream_url_topic_.c_str());
      });
  algorithm_session_event_sub_ = node_.create_subscription<inspection_interfaces::msg::AlgorithmSessionEvent>(
      node_.get_parameter("algorithm_session_event_topic").as_string(), 10,
      [this](inspection_interfaces::msg::AlgorithmSessionEvent::SharedPtr message) {
        on_algorithm_session_event(message);
      });
  algorithm_result_sub_ = node_.create_subscription<inspection_interfaces::msg::AlgorithmResult>(
      node_.get_parameter("algorithm_result_topic").as_string(), 10,
      [this](inspection_interfaces::msg::AlgorithmResult::SharedPtr message) { on_algorithm_mqtt_result(message); });
  algorithm_result_ack_client_ = node_.create_client<inspection_interfaces::srv::AckAlgorithmResult>(
      node_.get_parameter("algorithm_ack_service").as_string());
  algorithm_media_upload_client_ = node_.create_client<inspection_interfaces::srv::UploadMedia>(
      algorithm_media_upload_service_name_, rclcpp::ServicesQoS(), group);
  platform_bid_sub_ = node_.create_subscription<std_msgs::msg::String>(
      node_.get_parameter("platform_current_bid_topic").as_string(),
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        std::lock_guard<std::mutex> lock(current_platform_bid_mutex_);
        current_platform_bid_ = message->data;
      });
}

void AlgorithmTaskExecutor::initialize_capture(
    const std::string& capture_action_name, const rclcpp::CallbackGroup::SharedPtr& group) {
  capture_action_name_ = capture_action_name;
  algorithm_capture_action_client_ =
      rclcpp_action::create_client<inspection_interfaces::action::CaptureMedia>(
          &node_, capture_action_name_, group);
}

std::string AlgorithmTaskExecutor::current_platform_bid() const {
  std::lock_guard<std::mutex> lock(current_platform_bid_mutex_);
  return current_platform_bid_;
}

void AlgorithmTaskExecutor::execute(const Event& event, ExecutorContext&) {
  if (event.event_type == "execute_algorithm_stream_stop") {
    stop_algorithm_mqtt_request(event, "end_waypoint_reached");
  } else if (event.event_type == "execute_algorithm_stop") {
    auto error = event;
    error.algorithm_request_id = stop_algorithm_mqtt_request(event, "result_timeout");
    events_.algorithm_error(error);
  } else {
    start_algorithm_mqtt_request(event, event.event_type == "execute_algorithm_stream_start");
  }
}

void AlgorithmTaskExecutor::start_algorithm_mqtt_request(const Event& event, bool streaming) {
  const auto task = hooks_.task_definition(event.task_id);
  if (!task) return;
  const auto algo_it = task->parameters.find("algo_name");
  if (algo_it == task->parameters.end() || algo_it->second.empty()) {
    Event error = event;
    error.algorithm_error_code = "ALGO_NAME_MISSING";
    error.algorithm_error_message = "call_algorithm requires data.algo_name";
    events_.algorithm_error(error);
    if (streaming) hooks_.multi_waypoint.failed(event.task_id, error.algorithm_error_message, event.execution_id);
    else finish_task(event, false, error.algorithm_error_message, true);
    return;
  }
  if (!algorithm_command_pub_ ||
      (!streaming && algorithm_command_pub_->get_subscription_count() == 0)) {
    Event error = event;
    error.algorithm_name = algo_it->second;
    error.algorithm_error_code = "ALGORITHM_MQTT_CONFIG_INVALID";
    error.algorithm_error_message = "algorithm MQTT transport is unavailable";
    events_.algorithm_error(error);
    if (streaming) hooks_.multi_waypoint.failed(event.task_id, error.algorithm_error_message, event.execution_id);
    else finish_task(event, false, error.algorithm_error_message, true);
    return;
  }

  if (algorithm_deadline_expired(event.task_deadline)) return;
  const auto send_start = [this, event, task, algo_name = algo_it->second, streaming](
                              const std::string& image_url, const std::string& video_url) {
    if (algorithm_deadline_expired(event.task_deadline)) return;
    AlgorithmSession session;
    session.task_id = event.task_id;
    session.execution_id = event.execution_id;
    session.streaming = streaming;
    session.request_id = mqtt_request_id(event.task_id);
    session.algo_name = algo_name;
    session.waypoint_id = streaming ? 0 : event.waypoint_id;
    session.route_execution_id = event.route_execution_id;
    session.deadline = event.task_deadline;
    inspection_interfaces::msg::AlgorithmCommand command;
    command.command = "start";
    command.request_id = session.request_id;
    command.task_id = session.task_id;
    command.algorithm_code = session.algo_name;
    Json::Value params = request_params(*task);
    if (!streaming) params["imageUrl"] = image_url;
    command.request_params_json = compact_json(params);
    command.video_stream_url = video_url;
    command.callback_interval_seconds = callback_interval(*task);
    command.streaming = streaming;
    command.result_timeout_seconds = event.timeout_seconds;
    if (!streaming) {
      const auto remaining = session.deadline - std::chrono::steady_clock::now();
      if (remaining <= std::chrono::steady_clock::duration::zero()) return;
      command.result_timeout_seconds = static_cast<uint32_t>(
          std::chrono::ceil<std::chrono::seconds>(remaining).count());
    }
    {
      std::lock_guard<std::mutex> lock(current_platform_bid_mutex_);
      command.bid = current_platform_bid_;
    }
    {
      std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
      algorithm_sessions_[session.request_id] = session;
    }
    algorithm_command_pub_->publish(command);
    log_("ALGORITHM", "algorithm MQTT start queued: requestId=" + session.request_id);
  };

  if (streaming) {
    std::string video_url;
    {
      std::lock_guard<std::mutex> lock(algorithm_visible_stream_url_mutex_);
      video_url = algorithm_visible_stream_url_;
    }
    if (!video_url.empty() || algorithm_stream_url_wait_timeout_seconds_ <= 0.0) {
      if (video_url.empty()) {
        Event error = event;
        error.algorithm_name = algo_it->second;
        error.algorithm_error_code = "ALGORITHM_VIDEO_STREAM_URL_MISSING";
        error.algorithm_error_message = "algorithm visible stream URL has not been received from live.config";
        events_.algorithm_error(error);
        hooks_.multi_waypoint.failed(event.task_id, error.algorithm_error_message, event.execution_id);
      } else {
        send_start("", video_url);
      }
      return;
    }
    auto pending = std::make_shared<Preparation>();
    pending->event = event;
    pending->algo_name = algo_it->second;
    pending->streaming = true;
    pending->continuation = [send_start](const std::string&, const std::string& url) {
      send_start("", url);
    };
    pending->key = std::to_string(event.task_id) + "|" + std::to_string(event.execution_id);
    {
      std::lock_guard<std::mutex> lock(preparations_mutex_);
      preparations_[pending->key] = pending;
    }
    const auto wait = std::chrono::duration<double>(algorithm_stream_url_wait_timeout_seconds_);
    auto timer = node_.create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(wait),
        [this, pending]() { finish_preparation(pending, "", "stream URL wait timeout"); });
    bool timer_installed;
    {
      std::lock_guard<std::mutex> lock(preparations_mutex_);
      timer_installed = pending->active;
      if (timer_installed) pending->timer = timer;
    }
    if (!timer_installed) timer->cancel();
    // A URL update completes this wait from the subscription callback.
    return;
  }

  const double capture_timeout = positive_task_parameter(*task, "capture_timeout_seconds",
                                                          algorithm_capture_timeout_seconds_);
  const auto capture_client = task_config::uses_camera_settings(*task)
      ? capture_.client(true) : algorithm_capture_action_client_;
  if (!capture_client || !capture_client->action_server_is_ready()) {
    const std::string error = "ALGORITHM_CAPTURE_FAILED: capture action server unavailable";
    Event failure = event;
    failure.algorithm_name = algo_it->second;
    failure.algorithm_error_code = "ALGORITHM_IMAGE_PREPARE_FAILED";
    failure.algorithm_error_message = error;
    events_.algorithm_error(failure);
    finish_task(event, false, error, true);
    return;
  }
  auto pending = std::make_shared<Preparation>();
  pending->event = event;
  pending->algo_name = algo_it->second;
  pending->key = std::to_string(event.task_id) + "|" + std::to_string(event.execution_id);
  pending->capture_client = capture_client;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    preparations_[pending->key] = pending;
  }
  const auto capture_limit = std::chrono::duration<double>(capture_timeout);
  auto remaining = event.task_deadline - std::chrono::steady_clock::now();
  auto capture_duration = std::min(capture_limit,
      std::chrono::duration<double>(remaining));
  if (event.task_deadline == std::chrono::steady_clock::time_point{}) capture_duration = capture_limit;
  capture_duration = std::max(capture_duration, std::chrono::duration<double>::zero());
  auto capture_timer = node_.create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(capture_duration),
      [this, pending]() {
        GoalHandleCaptureMedia::SharedPtr handle;
        rclcpp_action::Client<CaptureMedia>::SharedPtr client;
        {
          std::lock_guard<std::mutex> lock(preparations_mutex_);
          handle = pending->goal_handle;
          client = pending->capture_client;
        }
        if (client && handle) client->async_cancel_goal(handle);
        finish_preparation(pending, "", "ALGORITHM_CAPTURE_FAILED: capture timeout");
      });
  bool capture_timer_installed;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    capture_timer_installed = pending->active;
    if (capture_timer_installed) pending->timer = capture_timer;
  }
  if (!capture_timer_installed) capture_timer->cancel();

  CaptureMedia::Goal goal;
  goal.task_id = event.task_id;
  goal.mode = "photo";
  goal.camera_type = task_parameter(*task, "camera_type", "visible");
  goal.photo_count = positive_uint_task_parameter(*task, "photo_count", 1U);
  goal.photo_interval_seconds = static_cast<float>(positive_task_parameter(*task, "photo_interval_seconds", 0.0));
  goal.zoom_level = static_cast<float>(positive_task_parameter(*task, "zoom_level", 0.0));
  rclcpp_action::Client<CaptureMedia>::SendGoalOptions options;
  options.goal_response_callback = [this, pending](const GoalHandleCaptureMedia::SharedPtr& handle) {
    bool active;
    { std::lock_guard<std::mutex> lock(preparations_mutex_);
      const auto it = preparations_.find(pending->key);
      active = it != preparations_.end() && it->second == pending && pending->active;
      if (active && handle) pending->goal_handle = handle;
    }
    if (!active) { if (handle) pending->capture_client->async_cancel_goal(handle); return; }
    if (!handle) { finish_preparation(pending, "", "ALGORITHM_CAPTURE_FAILED: capture goal rejected"); return; }
  };
  options.result_callback = [this, pending, task, send_start](const GoalHandleCaptureMedia::WrappedResult& result) {
    {
      std::lock_guard<std::mutex> lock(preparations_mutex_);
      const auto it = preparations_.find(pending->key);
      if (it == preparations_.end() || it->second != pending || !pending->active) return;
    }
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result || !result.result->success ||
        result.result->media_uris.empty() || result.result->media_uris.front().empty()) {
      finish_preparation(pending, "", "ALGORITHM_CAPTURE_FAILED: " +
          std::string(result.result ? result.result->error_message : "capture returned no image"));
      return;
    }
    const auto uri = result.result->media_uris.front();
    if (algorithm_input_image_report_enabled_)
      events_.report_algorithm_input(pending->event.waypoint_id, pending->event.task_id, pending->algo_name, uri);
    if (!algorithm_media_upload_client_ || !algorithm_media_upload_client_->service_is_ready()) {
      finish_preparation(pending, "", "ALGORITHM_IMAGE_UPLOAD_FAILED: media upload service unavailable");
      return;
    }
    auto request = std::make_shared<inspection_interfaces::srv::UploadMedia::Request>();
    request->local_uri = uri;
    request->task_id = std::to_string(pending->event.task_id);
    request->waypoint_id = pending->event.waypoint_id;
    const double timeout = positive_task_parameter(*task, "upload_timeout_seconds", algorithm_media_upload_timeout_seconds_);
    auto upload_duration = std::chrono::duration<double>(timeout);
    if (pending->event.task_deadline != std::chrono::steady_clock::time_point{})
      upload_duration = std::min(upload_duration, std::chrono::duration<double>(pending->event.task_deadline - std::chrono::steady_clock::now()));
    if (upload_duration <= std::chrono::duration<double>::zero()) {
      finish_preparation(pending, "", "ALGORITHM_IMAGE_UPLOAD_FAILED: task deadline expired"); return;
    }
    auto upload_timer = node_.create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(upload_duration), [this, pending]() {
      int64_t request_id;
      { std::lock_guard<std::mutex> lock(preparations_mutex_); request_id = pending->upload_request_id; }
      if (request_id >= 0 && algorithm_media_upload_client_)
        algorithm_media_upload_client_->remove_pending_request(request_id);
      finish_preparation(pending, "", "ALGORITHM_IMAGE_UPLOAD_FAILED: upload timeout");
    });
    rclcpp::TimerBase::SharedPtr previous_timer;
    bool upload_timer_installed;
    {
      std::lock_guard<std::mutex> lock(preparations_mutex_);
      const auto it = preparations_.find(pending->key);
      upload_timer_installed = it != preparations_.end() && it->second == pending && pending->active;
      if (upload_timer_installed) {
        previous_timer = pending->timer;
        pending->timer = upload_timer;
      }
    }
    if (!upload_timer_installed) { upload_timer->cancel(); return; }
    if (previous_timer) previous_timer->cancel();
    auto future = algorithm_media_upload_client_->async_send_request(request,
        [this, pending, send_start](rclcpp::Client<inspection_interfaces::srv::UploadMedia>::SharedFuture response) {
          {
            std::lock_guard<std::mutex> lock(preparations_mutex_);
            const auto it = preparations_.find(pending->key);
            if (it == preparations_.end() || it->second != pending || !pending->active) return;
          }
          const auto uploaded = response.get();
          if (!uploaded || !uploaded->success || uploaded->public_url.empty()) {
            finish_preparation(pending, "", "ALGORITHM_IMAGE_UPLOAD_FAILED: " +
                std::string(uploaded ? uploaded->message : "empty response")); return;
          }
          if (uploaded->public_url.rfind("http://", 0) != 0 && uploaded->public_url.rfind("https://", 0) != 0) {
            finish_preparation(pending, "", "ALGORITHM_IMAGE_URL_INVALID: upload returned non-HTTP URL"); return;
          }
          finish_preparation(pending, uploaded->public_url, "");
          send_start(uploaded->public_url, "");
        });
    bool still_active;
    {
      std::lock_guard<std::mutex> lock(preparations_mutex_);
      const auto it = preparations_.find(pending->key);
      still_active = it != preparations_.end() && it->second == pending && pending->active;
      if (still_active) pending->upload_request_id = future.request_id;
    }
    if (!still_active) algorithm_media_upload_client_->remove_pending_request(future.request_id);
  };
  capture_client->async_send_goal(goal, options);
}

void AlgorithmTaskExecutor::finish_preparation(
    const std::shared_ptr<Preparation>& preparation, const std::string& image_url, const std::string& error) {
  rclcpp::TimerBase::SharedPtr timer;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    const auto it = preparations_.find(preparation->key);
    if (it == preparations_.end() || it->second != preparation || !preparation->active) return;
    preparation->active = false;
    timer = preparation->timer;
    preparations_.erase(it);
  }
  if (timer) timer->cancel();
  if (preparation->streaming) {
    if (error.empty()) { if (preparation->continuation) preparation->continuation("", image_url); return; }
    Event failure = preparation->event;
    failure.algorithm_name = preparation->algo_name;
    failure.algorithm_error_code = "ALGORITHM_VIDEO_STREAM_URL_MISSING";
    failure.algorithm_error_message = error;
    events_.algorithm_error(failure);
    hooks_.multi_waypoint.failed(failure.task_id, failure.algorithm_error_message, failure.execution_id);
    return;
  }
  if (error.empty()) return;
  if (algorithm_deadline_expired(preparation->event.task_deadline)) return;
  Event failure = preparation->event;
  failure.algorithm_name = preparation->algo_name;
  failure.algorithm_error_code = "ALGORITHM_IMAGE_PREPARE_FAILED";
  failure.algorithm_error_message = error;
  events_.algorithm_error(failure);
  finish_task(preparation->event, false, error, true);
}

void AlgorithmTaskExecutor::cancel_preparation(const std::shared_ptr<Preparation>& preparation) {
  rclcpp::TimerBase::SharedPtr timer;
  GoalHandleCaptureMedia::SharedPtr goal_handle;
  rclcpp_action::Client<CaptureMedia>::SharedPtr capture_client;
  int64_t upload_request_id = -1;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    const auto it = preparations_.find(preparation->key);
    if (it == preparations_.end() || it->second != preparation) return;
    preparation->active = false;
    timer = preparation->timer;
    goal_handle = preparation->goal_handle;
    capture_client = preparation->capture_client;
    upload_request_id = preparation->upload_request_id;
    preparations_.erase(it);
  }
  if (timer) timer->cancel();
  if (goal_handle && capture_client) capture_client->async_cancel_goal(goal_handle);
  if (upload_request_id >= 0 && algorithm_media_upload_client_)
    algorithm_media_upload_client_->remove_pending_request(upload_request_id);
}

std::string AlgorithmTaskExecutor::stop_algorithm_mqtt_request(const Event& event, const std::string& reason) {
  std::vector<std::shared_ptr<Preparation>> pending;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    for (const auto& [key, preparation] : preparations_) {
      (void)key;
      if (preparation->event.task_id == event.task_id &&
          (event.execution_id == 0 || preparation->event.execution_id == event.execution_id))
        pending.push_back(preparation);
    }
  }
  for (const auto& preparation : pending) cancel_preparation(preparation);
  AlgorithmSession session;
  bool found = false;
  {
    std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
    for (auto& [id, candidate] : algorithm_sessions_) {
      if ((event.algorithm_request_id.empty() || id == event.algorithm_request_id) &&
          candidate.task_id == event.task_id &&
          (event.execution_id == 0 || candidate.execution_id == event.execution_id)) {
        if (candidate.stop_requested) return id;
        candidate.stop_requested = true;
        session = candidate;
        found = true;
        break;
      }
    }
  }
  if (!found) {
    if (event.event_type == "execute_algorithm_stream_stop" && event.execution_id != 0)
      hooks_.multi_waypoint.stopped(event.task_id, event.execution_id);
    return {};
  }
  publish_algorithm_stop(session.request_id, session.task_id, session.algo_name,
                         session.streaming, reason);
  return session.request_id;
}

void AlgorithmTaskExecutor::publish_algorithm_stop(
    const std::string& request_id, uint32_t task_id, const std::string& algorithm_code,
    bool streaming, const std::string& reason) {
  if (!algorithm_command_pub_) return;
  inspection_interfaces::msg::AlgorithmCommand command;
  command.command = "stop";
  command.request_id = request_id;
  command.task_id = task_id;
  command.algorithm_code = algorithm_code;
  command.streaming = streaming;
  command.reason = reason;
  algorithm_command_pub_->publish(command);
  log_("ALGORITHM", "algorithm MQTT stop queued: requestId=" +
                                         request_id + ", reason=" + reason);
}

void AlgorithmTaskExecutor::on_algorithm_session_event(
    const inspection_interfaces::msg::AlgorithmSessionEvent::SharedPtr msg) {
  // Look up the route before locking sessions. Route cleanup may stop sessions under the coordinator lock.
  if (msg->event_type == "RECOVERED") {
    const auto route_id = active_route_execution_id_();
    const auto task = route_id && !route_id->empty() ?
        hooks_.task_definition(msg->task_id) : std::nullopt;
    if (!task || task->task_type != "call_algorithm" || active_route_execution_id_() != route_id) {
      if (msg->state == "STOP_PENDING" || msg->state == "DRAINING" ||
          msg->state == "COMPLETED" || msg->state == "FAILED") return;

      constexpr auto cooldown = std::chrono::seconds(8);
      {
        std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
        if (algorithm_sessions_.find(msg->request_id) != algorithm_sessions_.end()) return;
        const auto now = std::chrono::steady_clock::now();
        for (auto it = orphan_stop_times_.begin(); it != orphan_stop_times_.end();) {
          if (now - it->second >= cooldown) it = orphan_stop_times_.erase(it);
          else ++it;
        }
        if (orphan_stop_times_.find(msg->request_id) != orphan_stop_times_.end()) return;
        publish_algorithm_stop(msg->request_id, msg->task_id, msg->algorithm_code,
                               msg->streaming, "recovered_outside_active_route");
        orphan_stop_times_.emplace(msg->request_id, now);
      }
      RCLCPP_WARN(node_.get_logger(),
                  "Stopping recovered algorithm request %s outside the active route",
                  msg->request_id.c_str());
      return;
    }
  }
  AlgorithmSession session;
  {
    std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
    auto it = algorithm_sessions_.find(msg->request_id);
    if (it == algorithm_sessions_.end() && msg->event_type == "RECOVERED") {
      AlgorithmSession recovered;
      recovered.task_id = msg->task_id;
      recovered.streaming = msg->streaming;
      recovered.recovered = true;
      recovered.request_id = msg->request_id;
      recovered.algo_name = msg->algorithm_code;
      recovered.last_sequence = msg->last_sequence;
      recovered.stop_requested = msg->state == "STOP_PENDING" || msg->state == "DRAINING";
      it = algorithm_sessions_.emplace(msg->request_id, recovered).first;
    }
    if (it == algorithm_sessions_.end() || it->second.task_id != msg->task_id ||
        it->second.algo_name != msg->algorithm_code) {
      RCLCPP_WARN(node_.get_logger(), "Ignoring event for inactive algorithm request %s",
                  msg->request_id.c_str());
      return;
    }
    it->second.last_sequence = msg->last_sequence;
    session = it->second;
    if (msg->event_type == "COMPLETED" || msg->event_type == "OUTBOX_DRAINED" ||
        msg->event_type == "ERROR") {
      algorithm_sessions_.erase(it);
    }
  }

  if (!session.streaming && algorithm_deadline_expired(session.deadline)) return;
  if (msg->event_type == "RECOVERED") {
    log_("ALGORITHM", "recovered algorithm MQTT session: requestId=" +
                                         msg->request_id + ", state=" + msg->state);
    return;
  }
  if (msg->event_type == "OUTBOX_DRAINED") return;

  Event event;
  event.task_id = session.task_id;
  event.execution_id = session.execution_id;
  event.task_deadline = session.deadline;
  event.route_execution_id = session.route_execution_id;
  event.algorithm_name = session.algo_name;
  event.algorithm_request_id = session.request_id;
  event.algorithm_last_sequence = msg->last_sequence;
  event.algorithm_result_message = msg->reason;
  if (msg->event_type == "STARTED") {
    events_.algorithm_start(event);
    return;
  }
  if (msg->event_type == "STOP_CONFIRMED") return;
  if (msg->event_type == "COMPLETED") {
    if (!session.streaming && msg->reason != "single_result_received") {
      const bool timed_out = msg->reason == "result_timeout" || msg->reason == "start_timeout";
      const bool retry_allowed = timed_out || msg->reason == "execute_failed";
      event.algorithm_error_code = timed_out ? "ALGORITHM_TIMEOUT" : "ALGORITHM_STOPPED";
      if (msg->reason == "algorithm_busy") event.algorithm_error_code = "ALGORITHM_BUSY";
      event.algorithm_error_message = "Algorithm stopped: " + msg->reason;
      if (session.execution_id != 0 || session.recovered) {
        events_.algorithm_error(event);
        finish_task(event, false, event.algorithm_error_message, retry_allowed);
      }
      return;
    }
    event.algorithm_status = "success";
    event.algorithm_final = true;
    events_.algorithm_complete(event);
    if (session.streaming) {
      hooks_.multi_waypoint.stopped(session.task_id, session.execution_id);
    } else {
      finish_task(event, true, "", true);
    }
    return;
  }
  if (msg->event_type == "ERROR") {
    event.algorithm_error_code = msg->error_code;
    event.algorithm_error_message = msg->error_message;
    events_.algorithm_error(event);
    if (session.streaming) {
      if (session.stop_requested) {
        hooks_.multi_waypoint.stop_failed(session.task_id, session.execution_id, msg->error_message);
      } else {
        hooks_.multi_waypoint.failed(session.task_id, msg->error_message, session.execution_id);
      }
    } else {
      const bool retry_allowed = msg->error_code != "ALGORITHM_BUSY" &&
          msg->error_code != "STOP_UNCONFIRMED" && msg->error_code != "RESULT_DELIVERY_TIMEOUT";
      finish_task(event, false, msg->error_message, retry_allowed);
    }
  }
}

void AlgorithmTaskExecutor::on_algorithm_mqtt_result(
    const inspection_interfaces::msg::AlgorithmResult::SharedPtr msg) {
  std::optional<bool> early_ack_success;
  AlgorithmSession session;
  {
    std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
    const auto it = algorithm_sessions_.find(msg->request_id);
    if (it == algorithm_sessions_.end() || it->second.task_id != msg->task_id ||
        it->second.algo_name != msg->algorithm_code) {
      early_ack_success = false;
    } else if (!it->second.streaming && (it->second.stop_requested ||
                                        algorithm_deadline_expired(it->second.deadline))) {
      early_ack_success = true;
    } else {
      session = it->second;
    }
  }
  if (early_ack_success.has_value()) {
    acknowledge_algorithm_result(msg->request_id, msg->sequence, *early_ack_success,
                                 *early_ack_success ? "" : "request_not_active");
    return;
  }

  Json::Value result;
  std::string parse_error;
  if (!parse_json_object(msg->algorithm_result_json, &result, &parse_error)) {
    acknowledge_algorithm_result(msg->request_id, msg->sequence, false, parse_error);
    return;
  }
  const int exception = result["existException"].isInt()
      ? result["existException"].asInt() : -1;
  bool announce = false;
  {
    std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
    const auto it = algorithm_sessions_.find(msg->request_id);
    if (it == algorithm_sessions_.end()) {
      early_ack_success = false;
    } else if (!it->second.streaming && (it->second.stop_requested ||
                                        algorithm_deadline_expired(it->second.deadline))) {
      early_ack_success = true;
    } else {
      announce = it->second.voice_alarm.accept(msg->sequence, it->second.streaming, exception);
    }
  }
  if (early_ack_success.has_value()) {
    acknowledge_algorithm_result(msg->request_id, msg->sequence, *early_ack_success,
                                 *early_ack_success ? "" : "request_not_active");
    return;
  }
  // Voice is independent of image retrieval, report generation and result ACK.
  if (announce) {
    const char* category = "visual_algorithm";
    if (session.algo_name == "helmet_detection" || session.algo_name == "object_detection") {
      category = "helmet_detection";
    } else if (session.algo_name == "leak_client") {
      category = "leak_detection";
    }
    if (!hooks_.play_alarm(category)) {
      RCLCPP_WARN(node_.get_logger(), "Visual algorithm voice unavailable: category=%s request_id=%s sequence=%u",
                  category, msg->request_id.c_str(), msg->sequence);
    }
  }

  Event event;
  event.task_id = session.task_id;
  event.route_execution_id = session.route_execution_id;
  event.algorithm_name = session.algo_name;
  event.algorithm_request_id = session.request_id;
  event.algorithm_sequence = msg->sequence;
  event.platform_case_id = msg->source_tid;
  event.waypoint_id = session.waypoint_id != 0 ? session.waypoint_id :
      hooks_.current_waypoint();
  event.algorithm_exist_exception = result["existException"].isInt()
      ? result["existException"].asInt() : 0;
  event.algorithm_image_url = result["imageUrl"].isString() ? result["imageUrl"].asString() : "";
  event.algorithm_data_json = compact_json(result);
  if (result["detail"].isArray()) event.algorithm_boxes_json = compact_json(result["detail"]);
  auto finish_result =
      [this, event, session, request_id = msg->request_id,
       sequence = msg->sequence](AlgorithmResultMediaManager::Result media_result) mutable {
        if (!session.streaming && algorithm_deadline_expired(session.deadline)) {
          acknowledge_algorithm_result(request_id, sequence, true);
          return;
        }
        event.algorithm_local_image_path = media_result.local_path;
        event.algorithm_image_download_error = media_result.error;
        if (media_result.success && !media_result.local_path.empty()) {
          RCLCPP_INFO(
              node_.get_logger(),
              "Algorithm result image saved: request_id=%s sequence=%u path=%s",
              request_id.c_str(), sequence, media_result.local_path.c_str());
        } else if (!event.algorithm_image_url.empty() && !media_result.error.empty()) {
          RCLCPP_WARN(
              node_.get_logger(),
              "Algorithm result image download failed: request_id=%s sequence=%u error=%s",
              request_id.c_str(), sequence, media_result.error.c_str());
        }
        events_.algorithm_result(event, session.streaming);
        acknowledge_algorithm_result(request_id, sequence, true);
      };

  if (event.algorithm_image_url.empty()) {
    AlgorithmResultMediaManager::Result no_image;
    no_image.success = true;
    finish_result(std::move(no_image));
    return;
  }
  AlgorithmResultMediaManager::Request media_request;
  media_request.algorithm_code = event.algorithm_name;
  media_request.request_id = event.algorithm_request_id;
  media_request.sequence = event.algorithm_sequence;
  media_request.image_url = event.algorithm_image_url;
  const auto submit_status =
      algorithm_result_media_manager_.submit(media_request, finish_result);
  if (submit_status == AlgorithmResultMediaManager::SubmitStatus::COMPLETED) {
    acknowledge_algorithm_result(msg->request_id, msg->sequence, true);
  } else if (submit_status == AlgorithmResultMediaManager::SubmitStatus::DISABLED ||
             submit_status == AlgorithmResultMediaManager::SubmitStatus::STOPPED) {
    AlgorithmResultMediaManager::Result unavailable;
    unavailable.source_url = event.algorithm_image_url;
    if (submit_status == AlgorithmResultMediaManager::SubmitStatus::STOPPED) {
      unavailable.error = "algorithm result image downloader stopped";
    }
    finish_result(std::move(unavailable));
  }
}

void AlgorithmTaskExecutor::acknowledge_algorithm_result(
    const std::string& request_id_value, uint32_t sequence, bool success,
    const std::string& error) {
  if (!algorithm_result_ack_client_) return;
  auto request = std::make_shared<inspection_interfaces::srv::AckAlgorithmResult::Request>();
  request->request_id = request_id_value;
  request->sequence = sequence;
  request->success = success;
  request->error = error;
  algorithm_result_ack_client_->async_send_request(request);
}

void AlgorithmTaskExecutor::stop_all_algorithm_requests(const std::string& reason) {
  std::vector<std::shared_ptr<Preparation>> pending;
  {
    std::lock_guard<std::mutex> lock(preparations_mutex_);
    for (const auto& [key, preparation] : preparations_) {
      (void)key;
      pending.push_back(preparation);
    }
  }
  for (const auto& preparation : pending) cancel_preparation(preparation);
  std::vector<AlgorithmSession> sessions;
  {
    std::lock_guard<std::mutex> lock(algorithm_sessions_mutex_);
    for (const auto& [id, session] : algorithm_sessions_) {
      (void)id;
      sessions.push_back(session);
    }
  }
  for (const auto& session : sessions) {
    Event event;
    event.task_id = session.task_id;
    event.algorithm_request_id = session.request_id;
    stop_algorithm_mqtt_request(event, reason);
  }
}

void AlgorithmTaskExecutor::shutdown() {
  stop_all_algorithm_requests("shutdown");
  algorithm_result_media_manager_.shutdown();
}

}  // namespace inspection_task_hub
