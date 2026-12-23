#include "platform/platform_event_adapter.hpp"
#include "plugins/navigation_error.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <string_view>
#include <iomanip>
#include <sstream>
#include <utility>

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

std::string lowercase(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

std::string action_error_message(std::string_view identifier, const std::string& name,
                                 const std::string& reason) {
  const auto detail = lowercase(reason);
  const auto has = [&detail](std::string_view keyword) {
    return detail.find(keyword) != std::string::npos;
  };
  const bool timeout = has("timeout") || has("timed out");
  if (identifier == "wait.error") {
    if (timeout) return "等待任务超时";
    if (has("cancel")) return "等待任务已取消";
    if (has("interrupt")) return "等待任务被中断";
    return "等待执行失败";
  }
  if (identifier == "charge.error") {
    if (has("undock")) return timeout ? "退出充电桩超时" : "退出充电桩失败";
    if (has("dock")) return timeout ? "对接充电桩超时" : "对接充电桩失败";
    if (timeout) return "充电执行超时";
    if (has("unavailable")) return "充电服务不可用";
    return name == "充电失败" ? "充电执行失败" : name;
  }
  if (identifier == "video.error" || identifier == "photo.error") {
    if (has("upload failed")) return identifier == "video.error" ? "录像上传失败" : "照片上传失败";
    if (has("unavailable")) return "摄像设备或媒体采集服务不可用";
    if (timeout) return identifier == "video.error" ? "录像执行超时" : "拍照执行超时";
    if (has("rejected")) return "媒体采集请求被拒绝";
    if (has("ffmpeg")) return "录像编码或处理失败";
  }
  return name;
}

std::string algorithm_error_message(const std::string& code, const std::string& reason) {
  if (code == "ALGO_NAME_MISSING") return "缺少算法名称";
  if (code == "ALGORITHM_MQTT_CONFIG_INVALID") return "算法通信配置无效";
  if (code == "ALGORITHM_VIDEO_STREAM_URL_MISSING") return "缺少算法所需的视频流地址";
  if (code == "ALGORITHM_IMAGE_PREPARE_FAILED") return "算法输入图片准备失败";
  if (code == "ALGORITHM_STOPPED") return "算法已停止";
  if (code == "HTTP_COMMAND_INVALID") return "算法调用请求无效";
  if (code == "HTTP_START_FAILED") return "算法启动请求失败";
  const auto detail = lowercase(code + " " + reason);
  if (detail.find("busy") != std::string::npos) return "算法服务繁忙";
  if (detail.find("timeout") != std::string::npos ||
      detail.find("timed out") != std::string::npos) return "算法调用超时";
  if (detail.find("reject") != std::string::npos) return "算法请求被拒绝";
  return "算法调用失败";
}

double normalize_degrees(double degrees) {
  double normalized = std::fmod(degrees, 360.0);
  if (normalized < 0.0) {
    normalized += 360.0;
  }
  return normalized == 0.0 ? 0.0 : normalized;
}

std::string escape_json(const std::string& value) {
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

}  // namespace

namespace inspection_task_hub {

void PlatformEventAdapter::initialize(const PlatformSinkContext& context, ReportOutput report) {
  context_ = context;
  report_ = std::move(report);
}

void PlatformEventAdapter::initialize_publisher(rclcpp::Node& node, const std::string& topic) {
  platform_action_event_publisher_ = std::make_unique<PlatformActionEventPublisher>(&node, topic);
}

std::string PlatformEventAdapter::tid_for_platform_event(const Event& event) {
  if (!event.platform_case_id.empty()) {
    return event.platform_case_id;
  }
  if (event.task_id != 0) {
    return std::to_string(event.task_id);
  }
  if (event.waypoint_id != 0) {
    return "waypoint_" + std::to_string(event.waypoint_id);
  }
  return "";
}

std::string PlatformEventAdapter::current_frame_id() const {
  const auto odometry = context_.odometry_pose();
  return odometry ? odometry->frame_id : "";
}

bool PlatformEventAdapter::platform_output_has_field(
    const std::vector<PlatformActionEventPublisher::Field>& output_data,
    const std::string& identifier) {
  return std::any_of(output_data.begin(), output_data.end(),
                     [&identifier](const auto& field) {
                       return field.identifier == identifier;
                     });
}

std::vector<PlatformActionEventPublisher::Field> PlatformEventAdapter::with_platform_frame_id(
    const std::vector<PlatformActionEventPublisher::Field>& output_data) const {
  auto enriched = output_data;
  if (!platform_output_has_field(enriched, "frame_id")) {
    const std::string frame_id = current_frame_id();
    enriched.push_back(PlatformActionEventPublisher::field(
        "frame_id", "地图坐标系", "text", frame_id));
  }
  return enriched;
}

std::vector<PlatformActionEventPublisher::Field> PlatformEventAdapter::with_waypoint_identity(
    const std::vector<PlatformActionEventPublisher::Field>& output_data, uint32_t waypoint_id) const {
  auto enriched = output_data;
  if (waypoint_id == 0) {
    for (const auto& field : output_data) {
      if (field.identifier != "waypoint_id") continue;
      const auto parsed = std::from_chars(
          field.value.data(), field.value.data() + field.value.size(), waypoint_id);
      if (parsed.ec != std::errc{} || parsed.ptr != field.value.data() + field.value.size()) waypoint_id = 0;
      break;
    }
  }
  if (waypoint_id != 0 && context_.waypoint) {
    if (const auto waypoint = context_.waypoint(waypoint_id)) {
      for (const auto& item : {std::pair{"waypoint_uid", waypoint->waypoint_uid},
                               std::pair{"name", waypoint->waypoint_name}}) {
        if (!item.second.empty() && !platform_output_has_field(enriched, item.first)) {
          enriched.push_back(PlatformActionEventPublisher::field(
              item.first, std::string_view(item.first) == "waypoint_uid" ? "业务航点ID" : "航点名称",
              "text", item.second));
        }
      }
    }
  }
  if ((waypoint_id != 0 || platform_output_has_field(enriched, "waypoint_id")) &&
      !platform_output_has_field(enriched, "waypoint_uid")) {
    enriched.push_back(PlatformActionEventPublisher::field("waypoint_uid", "业务航点ID", "text", ""));
  }
  return enriched;
}

void PlatformEventAdapter::publish_action_event(
    const std::string& tid,
    const std::string& identifier,
    const std::string& name,
    const std::string& type,
    const std::vector<PlatformActionEventPublisher::Field>& output_data) {
  const auto enriched = with_waypoint_identity(output_data);
  if (report_) report_(identifier, name, type, enriched);
  if (platform_action_event_publisher_) {
    auto correlated_data = enriched;
    if (!platform_output_has_field(correlated_data, "route_name")) {
      correlated_data.push_back(PlatformActionEventPublisher::field(
          "route_name", "路线名称", "text", context_.route_name()));
    }
    platform_action_event_publisher_->publish(tid, identifier, name, type, correlated_data);
  }
}

void PlatformEventAdapter::publish_action_event(
    const std::string& identifier,
    const std::string& name,
    const std::string& type,
    const std::vector<PlatformActionEventPublisher::Field>& output_data) {
  publish_action_event("", identifier, name, type, output_data);
}

void PlatformEventAdapter::publish_action_event(
    const Event& event,
    const std::string& identifier,
    const std::string& name,
    const std::string& type,
    const std::vector<PlatformActionEventPublisher::Field>& output_data) {
  publish_action_event(
      tid_for_platform_event(event), identifier, name, type,
      with_waypoint_identity(with_platform_frame_id(output_data), event.waypoint_id));
}

void PlatformEventAdapter::publish_error_event(const Event& event,
                                               const std::string& identifier,
                                               const std::string& name,
                                               const std::string& error) {
  const auto& reason = event.reason ? *event.reason : error;
  const auto message = !event.reason ? action_error_message(identifier, name, reason) :
      identifier == "charge.error" ? action_error_message(identifier, event.message, reason) :
      event.message;
  std::vector<PlatformActionEventPublisher::Field> output_data{
      PlatformActionEventPublisher::field("message", "中文说明", "text", message),
      PlatformActionEventPublisher::field("reason", "失败原因", "text", reason)};
  if (!event.alarm_type.empty()) {
    output_data.push_back(PlatformActionEventPublisher::field(
        "alarm_type", "报警类型", "text", event.alarm_type));
  }
  if (!event.alert_method.empty()) {
    output_data.push_back(PlatformActionEventPublisher::field(
        "alert_method", "告警事件", "text", event.alert_method));
  }
  if (event.waypoint_id != 0) {
    output_data.push_back(PlatformActionEventPublisher::field(
        "waypoint_id", "航点ID", "integer", std::to_string(event.waypoint_id)));
  }
  publish_action_event(event, identifier, name, "error", output_data);
}

void PlatformEventAdapter::publish_navigation_start(const Event& event) {
  {
    std::lock_guard<std::mutex> lock(navigation_target_mutex_);
    navigation_target_ = event;
  }
  const auto pose = context_.navigation_pose();
  const double current_x = pose ? pose->position.x : 0.0;
  const double current_y = pose ? pose->position.y : 0.0;
  publish_action_event(
      event,
      "move.start",
      "导航开始",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "目标航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("pos_x", "当前X坐标", "float",
                                           std::to_string(current_x),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_y", "当前Y坐标", "float",
                                           std::to_string(current_y),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("target_pos_x", "目标X坐标", "float",
                                           std::to_string(event.x),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("target_pos_y", "目标Y坐标", "float",
                                           std::to_string(event.y),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}")});
}

void PlatformEventAdapter::publish_navigation_complete(const Event& event) {
  const double yaw_rad = std::atan2(
      2.0 * (event.qw * event.qz + event.qx * event.qy),
      1.0 - 2.0 * (event.qy * event.qy + event.qz * event.qz));
  const double yaw_deg = normalize_degrees(yaw_rad * kRadToDeg);
  publish_action_event(
      event,
      "move.complete",
      "导航完成",
      "info",
      {PlatformActionEventPublisher::field("frame_id", "子地图", "text",
                                           event.frame_id.empty() ? current_frame_id() : event.frame_id),
       PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("pos_x", "当前位置X坐标", "float",
                                           std::to_string(event.x),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_y", "当前位置Y坐标", "float",
                                           std::to_string(event.y),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_z", "当前位置Z坐标", "float",
                                           std::to_string(event.z),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("yaw", "当前Yaw", "float",
                                           std::to_string(yaw_deg),
                                           "{\"unit\":\"deg\",\"unit_name\":\"度\"}")});
}

void PlatformEventAdapter::publish_capture_start(const Event& event) {
  const bool video = event.capture_mode == "video";
  publish_action_event(
      event,
      video ? "video.start" : "photo.start",
      video ? "录像开始" : "拍照开始",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("camera", "相机类型", "enum", event.camera_type,
                                           "{\"visible\":\"可见光\",\"vis\":\"可见光\","
                                           "\"thermal\":\"红外\",\"ir\":\"红外\","
                                           "\"both\":\"可见光+红外\"}")});
}

void PlatformEventAdapter::publish_capture_complete(const Event& event) {
  const bool video = event.capture_mode == "video";
  const bool alarm_snapshot = !event.alarm_type.empty();
  std::vector<PlatformActionEventPublisher::Field> output_data{
      PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                          std::to_string(event.waypoint_id))};

  if (alarm_snapshot) {
    output_data.push_back(PlatformActionEventPublisher::field(
        "alarm_type", "报警类型", "text", event.alarm_type));
    if (!event.alert_method.empty()) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "alert_method", "告警事件", "text", event.alert_method));
    }
  }

  if (!event.media_uris.empty()) {
    output_data.push_back(PlatformActionEventPublisher::field(
        "media_url", video ? "录像地址" : "图片地址", "text", event.media_uris.front()));
    if (event.media_uris.size() > 1) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "media_urls", video ? "录像地址列表" : "图片地址列表", "json",
          media_uris_json(event.media_uris)));
    }
  } else {
    output_data.push_back(PlatformActionEventPublisher::field(
        "media_url", video ? "录像地址" : "图片地址", "text", ""));
  }

  publish_action_event(
      event,
      video ? "video.complete" : "photo.complete",
      video ? "录像完成" : (alarm_snapshot ? "报警拍照完成" : "拍照完成"),
      "info",
      output_data);
}

std::string PlatformEventAdapter::media_uris_json(const std::vector<std::string>& media_uris) {
  std::ostringstream oss;
  oss << "[";
  for (size_t i = 0; i < media_uris.size(); ++i) {
    if (i != 0) {
      oss << ",";
    }
    oss << std::quoted(media_uris[i]);
  }
  oss << "]";
  return oss.str();
}

void PlatformEventAdapter::publish_call_num_algo_complete(const Event& event) {
  std::string meter_id;
  if (const auto task = context_.task(event.task_id)) {
    const auto explicit_meter_id = task->parameters.find("meter_id");
    if (explicit_meter_id != task->parameters.end()) {
      meter_id = explicit_meter_id->second;
    }
  }

  if (meter_id.empty()) {
    uint32_t algo_index = 0;
    if (const auto waypoint = context_.waypoint(event.waypoint_id)) {
      for (const auto& task : waypoint->tasks) {
        if (task.task_type != "call_num_algo") continue;
        ++algo_index;
        if (task.task_id == event.task_id) break;
      }
    }
    if (algo_index == 0) {
      algo_index = 1;
    }
    meter_id = std::to_string(event.waypoint_id) + "-" + std::to_string(algo_index);
  }

  publish_action_event(
      event,
      "call_num_algo.complete",
      "读数算法调用完成",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("meter_id", "仪表编号", "text", meter_id)});
}

void PlatformEventAdapter::publish_algorithm_start(const Event& event) {
  publish_action_event(
      event, "algorithm.start", "算法调用开始", "info",
      {PlatformActionEventPublisher::field("task_id", "任务ID", "integer",
                                           std::to_string(event.task_id)),
       PlatformActionEventPublisher::field("algorithm_code", "算法名称", "text",
                                           event.algorithm_name),
       PlatformActionEventPublisher::field("execution_id", "路线执行实例", "text",
                                           event.route_execution_id),
       PlatformActionEventPublisher::field("request_id", "请求ID", "text", event.algorithm_request_id)});
}

void PlatformEventAdapter::publish_algorithm_complete(const Event& event) {
  publish_action_event(
      event, "algorithm.complete", "算法调用完成", "info",
      {PlatformActionEventPublisher::field("task_id", "任务ID", "integer",
                                           std::to_string(event.task_id)),
       PlatformActionEventPublisher::field("algorithm_code", "算法名称", "text",
                                           event.algorithm_name),
       PlatformActionEventPublisher::field("request_id", "请求ID", "text",
                                           event.algorithm_request_id),
       PlatformActionEventPublisher::field("last_sequence", "最终结果序号", "integer",
                                           std::to_string(event.algorithm_last_sequence)),
       PlatformActionEventPublisher::field("reason", "结束原因", "text",
                                           event.algorithm_result_message)});
}

void PlatformEventAdapter::publish_algorithm_result(const Event& event, bool streaming) {
  auto fields = alarm_location_fields(event.waypoint_id);
  fields.push_back(PlatformActionEventPublisher::field(
      "task_id", "任务ID", "integer", std::to_string(event.task_id)));
  fields.push_back(PlatformActionEventPublisher::field(
      "request_id", "请求ID", "text", event.algorithm_request_id));
  fields.push_back(PlatformActionEventPublisher::field(
      "algorithm_code", "算法名称", "text", event.algorithm_name));
  fields.push_back(PlatformActionEventPublisher::field(
      "sequence", "结果序号", "integer", std::to_string(event.algorithm_sequence)));
  fields.push_back(PlatformActionEventPublisher::field(
      "exist_exception", "是否存在异常", "integer",
      std::to_string(event.algorithm_exist_exception)));
  const std::string media_urls = event.algorithm_image_url.empty()
      ? "[]" : "[\"" + escape_json(event.algorithm_image_url) + "\"]";
  fields.push_back(PlatformActionEventPublisher::field(
      "media_urls", "检测图片地址列表", "json", media_urls));
  fields.push_back(PlatformActionEventPublisher::field(
      "algorithm_result", "算法检测结果", "json", event.algorithm_data_json));
  auto platform_fields = with_waypoint_identity(with_platform_frame_id(fields), event.waypoint_id);
  // The platform bridge uploads this file to the task's photo storage. The NX
  // URL remains in the original result/report, never a platform display URL.
  platform_fields.push_back(PlatformActionEventPublisher::field(
      "algorithm_local_image_path", "算法结果本地图片", "text",
      event.algorithm_local_image_path));
  if (!event.algorithm_image_download_error.empty()) {
    platform_fields.push_back(PlatformActionEventPublisher::field(
        "image_download_error", "算法结果图片下载错误", "text",
        event.algorithm_image_download_error));
  }

  const bool has_exception = event.algorithm_exist_exception == 1;
  const char* identifier = has_exception ? "alert.algorithm.results" : "algorithm.result";
  const char* type = has_exception ? "alert" : "info";
  if (report_) {
    auto report_fields = platform_fields;
    for (auto& field : report_fields) {
      if (field.identifier == "media_urls") {
        field.value = event.algorithm_local_image_path.empty()
                          ? "[]"
                          : media_uris_json({event.algorithm_local_image_path});
      }
    }
    report_fields.push_back(PlatformActionEventPublisher::field(
        "source_image_url", "算法结果原始图片地址", "text", event.algorithm_image_url));
    report_(identifier, "算法结果", type, report_fields);
  }
  if ((!streaming || has_exception) && platform_action_event_publisher_) {
    platform_fields.push_back(PlatformActionEventPublisher::field(
        "execution_id", "路线执行实例", "text", event.route_execution_id));
    platform_action_event_publisher_->publish(
        tid_for_platform_event(event), identifier, "算法结果", type, platform_fields);
  }
}

void PlatformEventAdapter::publish_algorithm_error(const Event& event) {
  publish_action_event(
      event, "algorithm.error", "算法调用失败", "error",
      {PlatformActionEventPublisher::field("task_id", "任务ID", "integer",
                                           std::to_string(event.task_id)),
       PlatformActionEventPublisher::field("algorithm_code", "算法名称", "text",
                                           event.algorithm_name),
       PlatformActionEventPublisher::field("request_id", "请求ID", "text", event.algorithm_request_id),
       PlatformActionEventPublisher::field("error_code", "错误码", "text", event.algorithm_error_code),
       PlatformActionEventPublisher::field("message", "中文说明", "text",
           algorithm_error_message(event.algorithm_error_code, event.algorithm_error_message)),
       PlatformActionEventPublisher::field("reason", "失败原因", "text", event.algorithm_error_message)});
}

void PlatformEventAdapter::publish_wait_start(const Event& event) {
  uint32_t duration = 0;
  if (const auto task = context_.task(event.task_id)) {
    duration = task->wait_duration_seconds;
  }
  publish_action_event(
      event,
      "wait.start",
      "等待开始",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("duration", "等待时长", "integer",
                                           std::to_string(duration),
                                           "{\"unit\":\"s\",\"unit_name\":\"秒\"}")});
}

void PlatformEventAdapter::publish_wait_complete(const Event& event) {
  publish_action_event(
      event,
      "wait.complete",
      "等待完成",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id))});
}

void PlatformEventAdapter::publish_alarm_detection_start(const Event& event) {
  std::string identifier = "thermal_alarm.start";
  std::string name = "热成像检测开始";
  if (event.task_capabilities.is_alarm_task &&
      !event.task_capabilities.uses_standard_alarm_events) {
    identifier = event.alarm_type + ".start";
    name = event.alarm_type;
  } else if (event.alarm_type == "gas_alarm") {
    identifier = "gas_alarm.start";
    name = "气体检测开始";
  } else if (event.alarm_type == "atmospheric_alarm") {
    identifier = "atmospheric_alarm.start";
    name = "大气环境检测开始";
  } else if (event.alarm_type == "ultrahigh_alarm") {
    identifier = "ultrahigh_alarm.start";
    name = "超高频局放检测开始";
  } else if (event.alarm_type == "smoke_alarm") {
    identifier = "smoke_alarm.start";
    name = "烟雾检测开始";
  } else if (event.alarm_type == "acoustic_alarm") {
    identifier = "acoustic_alarm.start";
    name = "声纹检测开始";
  }
  publish_action_event(
      event,
      identifier,
      name,
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id))});
}

void PlatformEventAdapter::publish_alarm_detection_complete(const Event& event) {
  std::string identifier = "thermal_alarm.complete";
  std::string name = "热成像检测完成";
  if (event.task_capabilities.is_alarm_task &&
      !event.task_capabilities.uses_standard_alarm_events) {
    identifier = event.alarm_type + ".complete";
    name = event.alarm_type;
  } else if (event.alarm_type == "gas_alarm") {
    identifier = "gas_alarm.complete";
    name = "气体检测完成";
  } else if (event.alarm_type == "atmospheric_alarm") {
    identifier = "atmospheric_alarm.complete";
    name = "大气环境检测完成";
  } else if (event.alarm_type == "ultrahigh_alarm") {
    identifier = "ultrahigh_alarm.complete";
    name = "超高频局放检测完成";
  } else if (event.alarm_type == "smoke_alarm") {
    identifier = "smoke_alarm.complete";
    name = "烟雾检测完成";
  } else if (event.alarm_type == "acoustic_alarm") {
    identifier = "acoustic_alarm.complete";
    name = "声纹检测完成";
  }
  publish_action_event(
      event,
      identifier,
      name,
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "航点ID", "text",
                                           std::to_string(event.waypoint_id)),
       PlatformActionEventPublisher::field("triggered", "是否触发告警", "bool",
                                           event.alarm_triggered ? "true" : "false")});
}

std::vector<PlatformActionEventPublisher::Field> PlatformEventAdapter::alarm_location_fields(
    uint32_t alarm_waypoint_id) {
  std::string frame_id;
  uint32_t waypoint_id = alarm_waypoint_id;
  double pos_x = 0.0;
  double pos_y = 0.0;
  double pos_z = 0.0;

  if (const auto odometry = context_.odometry_pose()) {
    frame_id = odometry->frame_id;
    pos_x = odometry->pose.position.x;
    pos_y = odometry->pose.position.y;
    pos_z = odometry->pose.position.z;
  }

  if (waypoint_id == 0) waypoint_id = context_.occupied_waypoint_id();

  return {
      PlatformActionEventPublisher::field("frame_id", "地图坐标系", "text", frame_id),
      PlatformActionEventPublisher::field("waypoint_id", "路径点ID", "integer",
                                          std::to_string(waypoint_id)),
      PlatformActionEventPublisher::field("pos_x", "X坐标", "float", std::to_string(pos_x),
                                          "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
      PlatformActionEventPublisher::field("pos_y", "Y坐标", "float", std::to_string(pos_y),
                                          "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
      PlatformActionEventPublisher::field("pos_z", "Z坐标", "float", std::to_string(pos_z),
                                          "{\"unit\":\"m\",\"unit_name\":\"米\"}")};
}

void PlatformEventAdapter::publish_alarm_triggered(const AlarmEvent& event,
                                                   uint32_t task_id,
                                                   const std::vector<std::string>& media_uris,
                                                   std::optional<bool> detection_abnormal) {
  const bool gas = event.category == AlarmCategory::GAS ||
                   event.alarm_category_str == "gas" ||
                   event.alarm_task_type == "gas_alarm";
  const bool acoustic = event.category == AlarmCategory::ACOUSTIC ||
                        event.alarm_category_str == "acoustic" ||
                        event.alarm_task_type == "acoustic_alarm";
  const bool atmospheric = event.category == AlarmCategory::ATMOSPHERIC ||
                           event.alarm_category_str == "atmospheric" ||
                           event.alarm_task_type == "atmospheric_alarm";
  const bool ultrahigh = event.category == AlarmCategory::ULTRAHIGH ||
                         event.alarm_category_str == "ultrahigh" ||
                         event.alarm_task_type == "ultrahigh_alarm";
  const bool smoke = event.category == AlarmCategory::SMOKE ||
                     event.alarm_category_str == "smoke" ||
                     event.alarm_task_type == "smoke_alarm";
  Event platform_event{};
  platform_event.task_id = task_id;
  platform_event.waypoint_id = event.waypoint_id;

  const auto publish = [&](const std::string& method, const std::string& name,
                           std::vector<PlatformActionEventPublisher::Field> fields) {
    fields.push_back(PlatformActionEventPublisher::field(
        "media_urls", "检测图片", "json", media_uris_json(media_uris)));
    const char* type = detection_abnormal.value_or(true) ? "alert" : "info";
    if (detection_abnormal.has_value()) {
      fields.push_back(PlatformActionEventPublisher::field(
          "task_id", "任务ID", "integer", std::to_string(task_id)));
      fields.push_back(PlatformActionEventPublisher::field(
          "algorithm_result", "检测结果", "json",
          *detection_abnormal ? R"({"detail":[],"imageUrl":"","existException":1})"
                              : R"({"detail":[],"imageUrl":"","existException":0})"));
      fields.push_back(PlatformActionEventPublisher::field(
          "image_status", "图片状态", "text", media_uris.empty() ? "failed" : "captured"));
    }
    publish_action_event(platform_event, method, name, type, fields);
  };

  if (detection_abnormal == false) {
    publish(alert_method_for_alarm(event), "单点检测正常", alarm_location_fields(event.waypoint_id));
    return;
  }

  if (!event.plugin_alert_method.empty()) {
    auto fields = alarm_location_fields(event.waypoint_id);
    fields.push_back(PlatformActionEventPublisher::field("message", "告警信息", "text", event.message));
    fields.push_back(PlatformActionEventPublisher::field("sensor_name", "传感器", "text", event.sensor_name));
    publish(event.plugin_alert_method, event.alarm_task_type, std::move(fields));
    return;
  }

  if (acoustic) {
    auto output_data = alarm_location_fields(event.waypoint_id);
    output_data.push_back(
        PlatformActionEventPublisher::field("message", "告警信息", "text", "声压级超限"));
    output_data.push_back(PlatformActionEventPublisher::field(
        "source_spl_max_db", "声压级", "float", std::to_string(event.source_spl_max_db),
        "{\"unit\":\"dB\",\"unit_name\":\"分贝\"}"));
    output_data.push_back(PlatformActionEventPublisher::field(
        "spl_alarm_threshold_db", "声压级阈值", "float", std::to_string(event.spl_alarm_threshold_db),
        "{\"unit\":\"dB\",\"unit_name\":\"分贝\"}"));
    publish("alert.acoustic", "声纹异常告警", std::move(output_data));
    return;
  }

  if (gas) {
    const std::string unit = event.unit.empty() ? "ppm" : event.unit;
    auto output_data = alarm_location_fields(event.waypoint_id);
    output_data.push_back(
        PlatformActionEventPublisher::field("message", "告警信息", "text", "气体浓度过高"));
    output_data.push_back(PlatformActionEventPublisher::field("gas", "气体类型", "text", event.gas));
    output_data.push_back(PlatformActionEventPublisher::field("concentration", "气体浓度", "float",
                                                              std::to_string(event.concentration),
                                                              "{\"unit\":\"" + unit + "\",\"unit_name\":\"" + unit + "\"}"));
    output_data.push_back(PlatformActionEventPublisher::field("alert_threshold", "报警阈值", "float",
                                                              std::to_string(event.alarm_threshold),
                                                              "{\"unit\":\"" + unit + "\",\"unit_name\":\"" + unit + "\"}"));
    publish("alert.gas", "气体浓度异常告警", std::move(output_data));
    return;
  }

  if (atmospheric) {
    auto output_data = alarm_location_fields(event.waypoint_id);
    output_data.push_back(PlatformActionEventPublisher::field(
        "message", "告警信息", "text", event.message));
    if (!event.atmospheric_violations.empty()) {
      const auto violation_json = [](const AtmosphericViolation& violation) {
        std::ostringstream json;
        json << "{\"metric\":\"" << escape_json(violation.metric)
             << "\",\"value\":" << violation.value
             << ",\"unit\":\"" << escape_json(violation.unit)
             << "\",\"low_threshold\":" << violation.low_threshold
             << ",\"high_threshold\":" << violation.high_threshold
             << ",\"alarm_direction\":\""
             << escape_json(violation.alarm_direction) << "\"}";
        return json.str();
      };
      std::ostringstream violations_json;
      violations_json << "[";
      for (size_t index = 0; index < event.atmospheric_violations.size(); ++index) {
        if (index != 0) {
          violations_json << ",";
        }
        violations_json << violation_json(event.atmospheric_violations[index]);
      }
      violations_json << "]";
      output_data.push_back(PlatformActionEventPublisher::field(
          "primary_violation", "主要超限指标", "json",
          violation_json(event.atmospheric_violations.front())));
      output_data.push_back(PlatformActionEventPublisher::field(
          "violations", "超限指标列表", "json", violations_json.str()));
    }
    publish("alert.atmospheric", "大气环境异常告警", std::move(output_data));
    return;
  }

  if (ultrahigh) {
    auto output_data = alarm_location_fields(event.waypoint_id);
    output_data.push_back(PlatformActionEventPublisher::field(
        "message", "告警信息", "text", event.message));
    output_data.push_back(PlatformActionEventPublisher::field(
        "alarm_level", "报警等级", "integer",
        std::to_string(event.ultrahigh_alarm_level)));
    output_data.push_back(PlatformActionEventPublisher::field(
        "alarm_level_text", "报警等级说明", "text",
        event.ultrahigh_alarm_level_text));
    output_data.push_back(PlatformActionEventPublisher::field(
        "discharge_type", "放电类型", "integer",
        std::to_string(event.ultrahigh_discharge_type)));
    output_data.push_back(PlatformActionEventPublisher::field(
        "discharge_type_text", "放电类型说明", "text",
        event.ultrahigh_discharge_type_text));
    if (event.has_ultrahigh_signal_peak) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "signal_peak_dbm", "信号峰值", "float",
          std::to_string(event.ultrahigh_signal_peak_dbm),
          "{\"unit\":\"dBm\",\"unit_name\":\"分贝毫瓦\"}"));
    }
    if (event.has_ultrahigh_signal_mean) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "signal_mean_dbm", "信号均值", "float",
          std::to_string(event.ultrahigh_signal_mean_dbm),
          "{\"unit\":\"dBm\",\"unit_name\":\"分贝毫瓦\"}"));
    }
    if (event.has_ultrahigh_discharge_frequency) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "discharge_frequency_hz", "放电频次", "float",
          std::to_string(event.ultrahigh_discharge_frequency_hz),
          "{\"unit\":\"Hz\",\"unit_name\":\"赫兹\"}"));
    }
    if (event.has_ultrahigh_correlation_50hz) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "correlation_50hz_percent", "50Hz相关性", "float",
          std::to_string(event.ultrahigh_correlation_50hz_percent),
          "{\"unit\":\"%\",\"unit_name\":\"百分比\"}"));
    }
    if (event.has_ultrahigh_correlation_100hz) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "correlation_100hz_percent", "100Hz相关性", "float",
          std::to_string(event.ultrahigh_correlation_100hz_percent),
          "{\"unit\":\"%\",\"unit_name\":\"百分比\"}"));
    }
    publish("alert.ultrahigh", "超高频局放异常告警", std::move(output_data));
    return;
  }

  if (smoke) {
    auto output_data = alarm_location_fields(event.waypoint_id);
    output_data.push_back(
        PlatformActionEventPublisher::field("message", "告警信息", "text", event.message));
    if (!event.smoke_alarm_type.empty()) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "alarm_type", "告警类型", "text", event.smoke_alarm_type));
    }
    if (event.smoke_alarm_subtype_code >= 0) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "alarm_subtype_code", "告警子类型编码", "integer",
          std::to_string(event.smoke_alarm_subtype_code)));
    }
    if (event.smoke_visible_channel >= 0) {
      output_data.push_back(PlatformActionEventPublisher::field(
          "visible_channel", "可见光通道", "integer",
          std::to_string(event.smoke_visible_channel)));
    }
    if (event.has_smoke_rect) {
      std::ostringstream bbox_json;
      bbox_json << "{\"coordinate_system\":\"normalized_xywh\""
                << ",\"x\":" << event.smoke_rect_x
                << ",\"y\":" << event.smoke_rect_y
                << ",\"width\":" << event.smoke_rect_width
                << ",\"height\":" << event.smoke_rect_height << "}";
      output_data.push_back(PlatformActionEventPublisher::field(
          "detection_bbox", "烟雾检测框", "json", bbox_json.str()));
    }
    publish("alert.smoke", "烟雾告警", std::move(output_data));
    return;
  }

  auto output_data = alarm_location_fields(event.waypoint_id);
  const std::string alarm_message = event.thermal_measurement ?
      thermal_alarm_message(*event.thermal_measurement) : event.message;
  output_data.push_back(
      PlatformActionEventPublisher::field("message", "告警信息", "text", alarm_message));
  // A manual test alarm has no measured value. Do not invent a 0 C sample for it.
  if (event.thermal_measurement) {
    const auto& measurement = *event.thermal_measurement;
    if (measurement.region_id) output_data.push_back(PlatformActionEventPublisher::field(
        "region_id", "检测区域编号", "int", std::to_string(*measurement.region_id)));
    output_data.push_back(PlatformActionEventPublisher::field("temperature", "温度", "float",
                                                            std::to_string(measurement.value_c),
                                                            "{\"unit\":\".C\",\"unit_name\":\"摄氏度\"}"));
    output_data.push_back(PlatformActionEventPublisher::field("alert_threshold", "报警阈值", "float",
                                                            std::to_string(measurement.threshold_c),
                                                            "{\"unit\":\".C\",\"unit_name\":\"摄氏度\"}"));
    output_data.push_back(PlatformActionEventPublisher::field("alarm_direction", "告警方向", "enum",
                                                            measurement.direction,
                                                            "{\"high\":\"过高\",\"low\":\"过低\"}"));
    output_data.push_back(PlatformActionEventPublisher::field(
        "temperature_metric", "温度指标", "text", measurement.metric));
  }
  publish("alert.temperature", "温度异常告警", std::move(output_data));
}

std::string PlatformEventAdapter::alert_method_for_alarm(const AlarmEvent& event) {
  if (!event.plugin_alert_method.empty()) return event.plugin_alert_method;
  const bool gas = event.category == AlarmCategory::GAS ||
                   event.alarm_category_str == "gas" ||
                   event.alarm_task_type == "gas_alarm";
  const bool acoustic = event.category == AlarmCategory::ACOUSTIC ||
                        event.alarm_category_str == "acoustic" ||
                        event.alarm_task_type == "acoustic_alarm";
  const bool atmospheric = event.category == AlarmCategory::ATMOSPHERIC ||
                           event.alarm_category_str == "atmospheric" ||
                           event.alarm_task_type == "atmospheric_alarm";
  const bool ultrahigh = event.category == AlarmCategory::ULTRAHIGH ||
                         event.alarm_category_str == "ultrahigh" ||
                         event.alarm_task_type == "ultrahigh_alarm";
  const bool smoke = event.category == AlarmCategory::SMOKE ||
                     event.alarm_category_str == "smoke" ||
                     event.alarm_task_type == "smoke_alarm";
  if (acoustic) {
    return "alert.acoustic";
  }
  if (gas) {
    return "alert.gas";
  }
  if (atmospheric) {
    return "alert.atmospheric";
  }
  if (ultrahigh) {
    return "alert.ultrahigh";
  }
  if (smoke) {
    return "alert.smoke";
  }
  return "alert.temperature";
}

void PlatformEventAdapter::publish_task_paused() {
  uint32_t waypoint_id = context_.current_waypoint_id();
  std::string frame_id = current_frame_id();
  double pos_x = 0.0;
  double pos_y = 0.0;
  double pos_z = 0.0;

  if (const auto odometry = context_.odometry_pose()) {
    pos_x = odometry->pose.position.x;
    pos_y = odometry->pose.position.y;
    pos_z = odometry->pose.position.z;
  }

  publish_action_event(
      "task.paused",
      "暂停成功",
      "info",
      {PlatformActionEventPublisher::field("waypoint_id", "当前航点ID", "integer",
                                           std::to_string(waypoint_id)),
       PlatformActionEventPublisher::field("frame_id", "地图坐标系", "text", frame_id),
       PlatformActionEventPublisher::field("pos_x", "当前位置X坐标", "float",
                                           std::to_string(pos_x),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_y", "当前位置Y坐标", "float",
                                           std::to_string(pos_y),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_z", "当前位置Z坐标", "float",
                                           std::to_string(pos_z),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}")});
}

void PlatformEventAdapter::publish_task_cancelled() {
  const uint32_t waypoint_id = context_.current_waypoint_id();
  const std::string frame_id = current_frame_id();
  double pos_x = 0.0;
  double pos_y = 0.0;
  double pos_z = 0.0;

  if (const auto odometry = context_.odometry_pose()) {
    pos_x = odometry->pose.position.x;
    pos_y = odometry->pose.position.y;
    pos_z = odometry->pose.position.z;
  }

  publish_action_event(
      "task.cancelled",
      "任务已取消",
      "info",
      {PlatformActionEventPublisher::field("source", "取消来源", "text", "ros2_service"),
       PlatformActionEventPublisher::field("reason", "取消原因", "text", "operator_cancel"),
       PlatformActionEventPublisher::field("waypoint_id", "当前航点ID", "integer",
                                           std::to_string(waypoint_id)),
       PlatformActionEventPublisher::field("frame_id", "地图坐标系", "text", frame_id),
       PlatformActionEventPublisher::field("pos_x", "当前位置X坐标", "float",
                                           std::to_string(pos_x),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_y", "当前位置Y坐标", "float",
                                           std::to_string(pos_y),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}"),
       PlatformActionEventPublisher::field("pos_z", "当前位置Z坐标", "float",
                                           std::to_string(pos_z),
                                           "{\"unit\":\"m\",\"unit_name\":\"米\"}")});
}

void PlatformEventAdapter::publish_task_complete(const Event& event) {
  const uint32_t waypoint_count = static_cast<uint32_t>(
      context_.waypoint_count());
  publish_action_event(
      event,
      "task.complete",
      "路线巡检完成",
      "info",
      {PlatformActionEventPublisher::field("waypoint_count", "航点总数", "integer",
                                           std::to_string(waypoint_count))});
}

void PlatformEventAdapter::publish_route_failure(const Event& event, const std::string& message,
                                                 bool navigation_stop_confirmed) {
  publish_action_event(event, "task.error", "巡检失败", "error", {
      PlatformActionEventPublisher::field("waypoint_id", "航点ID", "integer",
                                          std::to_string(event.waypoint_id)),
      PlatformActionEventPublisher::field("execution_id", "路线执行实例", "text",
                                          event.route_execution_id),
      PlatformActionEventPublisher::field("message", "中文说明", "text",
                                          message),
      PlatformActionEventPublisher::field("reason_code", "失败码", "text", event.reason_code),
      PlatformActionEventPublisher::field("reason", "失败原因", "text", event.reason.value_or(event.message)),
      PlatformActionEventPublisher::field("source_event", "失败来源", "text", event.source_event),
      PlatformActionEventPublisher::field("navigation_stop_confirmed", "导航停车已确认", "boolean",
                                          navigation_stop_confirmed ? "true" : "false")});
}

void PlatformEventAdapter::publish_charge_start(const Event& event, const std::string& mode) {
  publish_action_event(event, "charge.start", "充电开始", "info",
      {PlatformActionEventPublisher::field("mode", "充电模式", "enum", mode,
                                           "{\"auto\":\"自动充电\",\"task\":\"任务充电\"}"),
       PlatformActionEventPublisher::field("saved_waypoint_id", "保存航点ID", "text",
                                           std::to_string(event.waypoint_id))});
}

void PlatformEventAdapter::record_algorithm_input(uint32_t waypoint, uint32_t id,
                                                  const std::string& algorithm,
                                                  const std::string& uri) {
  if (!report_) return;
  auto fields = alarm_location_fields(waypoint);
  fields.push_back({"task_id", {}, {}, std::to_string(id), {}});
  fields.push_back({"algorithm_code", {}, {}, algorithm, {}});
  fields.push_back({"capture_purpose", {}, {}, "algorithm_input", {}});
  fields.push_back({"media_urls", {}, {}, media_uris_json({uri}), {}});
  report_("photo.complete", "算法输入拍照", "info", fields);
}

void PlatformEventAdapter::emit(OutputEventKind kind, const Event& event) {
  switch (kind) {
    case OutputEventKind::NavigationReached: {
      Event arrival = event;
      std::optional<Event> target;
      {
        std::lock_guard<std::mutex> lock(navigation_target_mutex_);
        target = navigation_target_;
      }
      if (const auto waypoint = context_.waypoint(event.waypoint_id)) {
        arrival.frame_id = waypoint->frame_id;
        arrival.x = waypoint->x;
        arrival.y = waypoint->y;
        arrival.z = waypoint->z;
        arrival.qx = waypoint->qx;
        arrival.qy = waypoint->qy;
        arrival.qz = waypoint->qz;
        arrival.qw = waypoint->qw;
      } else if (target && target->waypoint_id == event.waypoint_id &&
                 (event.route_execution_id.empty() ||
                  event.route_execution_id == target->route_execution_id)) {
        // Runtime traffic points are absent from the immutable business route.
        // Use the goal actually sent, preserving the existing target-coordinate semantics.
        arrival.frame_id = target->frame_id;
        arrival.x = target->x;
        arrival.y = target->y;
        arrival.z = target->z;
        arrival.qx = target->qx;
        arrival.qy = target->qy;
        arrival.qz = target->qz;
        arrival.qw = target->qw;
      }
      publish_navigation_complete(arrival);
      break;
    }
    case OutputEventKind::NavigationFailed: {
      if (event.reason) {
        publish_error_event(event, "move.error", "导航失败", *event.reason);
      } else {
        Event localized = event;
        const auto error = describe_navigation_error(event.message);
        localized.message = error.message;
        localized.reason = error.reason;
        publish_error_event(localized, "move.error", "导航失败", error.reason);
      }
      break;
    }
    case OutputEventKind::NumericAlgorithmCompleted: publish_call_num_algo_complete(event); break;
    case OutputEventKind::WaitStarted: publish_wait_start(event); break;
    case OutputEventKind::WaitCompleted: publish_wait_complete(event); break;
    case OutputEventKind::WaitFailed:
      publish_error_event(event, "wait.error", "等待失败", event.message);
      break;
    case OutputEventKind::ChargeStarted: publish_charge_start(event, "auto"); break;
    case OutputEventKind::ChargeTaskStarted: publish_charge_start(event, "task"); break;
    case OutputEventKind::ChargeCompleted:
      publish_action_event(event, "charge.complete", "充电完成", "info", {});
      break;
    case OutputEventKind::ChargeFailed:
      publish_error_event(event, "charge.error", "充电失败", event.message);
      break;
    case OutputEventKind::ChargeRestoreStarted:
      publish_action_event(event, "charge.restore.started", "充电后任务恢复开始", "info", {});
      break;
    case OutputEventKind::ChargeRestoreCompleted:
      publish_action_event(event, "charge.restore.completed", "充电后任务恢复完成", "info", {});
      break;
    case OutputEventKind::CaptureStarted: publish_capture_start(event); break;
    case OutputEventKind::CaptureCompleted: publish_capture_complete(event); break;
    case OutputEventKind::AlgorithmStarted: publish_algorithm_start(event); break;
    case OutputEventKind::AlgorithmCompleted: publish_algorithm_complete(event); break;
    case OutputEventKind::AlgorithmFailed: publish_algorithm_error(event); break;
    case OutputEventKind::AlgorithmResult: publish_algorithm_result(event, false); break;
    case OutputEventKind::AlgorithmStreamingResult: publish_algorithm_result(event, true); break;
    case OutputEventKind::AlarmDetectionStarted: publish_alarm_detection_start(event); break;
    case OutputEventKind::AlarmDetectionCompleted: publish_alarm_detection_complete(event); break;
    case OutputEventKind::MultiWaypointCompleted: {
      const auto task = context_.task(event.task_id);
      if (task && task->task_type == "capture") {
        Event capture_event = event;
        capture_event.capture_mode = "video";
        publish_capture_complete(capture_event);
      }
      break;
    }
    case OutputEventKind::MultiWaypointFailed: {
      const bool stop_failed = event.reason_code == "MULTI_WAYPOINT_STOP_FAILED";
      const bool stop_timed_out = event.reason_code == "MULTI_WAYPOINT_STOP_TIMEOUT";
      if (!stop_failed && !stop_timed_out) {
        if (event.task_type == "capture") {
          Event capture_event = event;
          capture_event.reason.reset();
          publish_error_event(capture_event, "video.error", "录像失败",
                              event.reason.value_or(event.message));
          break;
        }
        if (event.task_type == "call_algorithm") break;
      }
      const auto* message = stop_timed_out ? "跨航点任务停止超时，巡检继续执行" :
                            stop_failed ? "跨航点任务停止失败，巡检继续执行" : "跨航点任务执行失败";
      OutputFields fields{
          PlatformActionEventPublisher::field("message", "中文说明", "text", message),
          PlatformActionEventPublisher::field("reason", "失败原因", "text",
                                              event.reason.value_or(event.message)),
          PlatformActionEventPublisher::field("task_id", "子任务ID", "integer",
                                              std::to_string(event.task_id)),
          PlatformActionEventPublisher::field("waypoint_id", "航点ID", "integer",
                                              std::to_string(event.waypoint_id))};
      if (!event.reason_code.empty()) {
        fields.push_back(PlatformActionEventPublisher::field(
            "reason_code", "失败码", "text", event.reason_code));
      }
      publish_action_event(event, "multi_waypoint_failed",
                           stop_failed || stop_timed_out ? "跨航点任务停止告警" : "跨航点任务告警",
                           "warning", fields);
      break;
    }
    case OutputEventKind::RoutePaused: publish_task_paused(); break;
    case OutputEventKind::RouteCancelledByOperator: publish_task_cancelled(); break;
    case OutputEventKind::RouteCompleted: publish_task_complete(event); break;
    case OutputEventKind::RouteValidationFailed:
      publish_action_event(event, "task.error", "巡检启动失败", "error",
          {PlatformActionEventPublisher::field("message", "中文说明", "text",
                                               "航点可达性校验失败，巡检启动失败"),
           PlatformActionEventPublisher::field("reason_code", "失败码", "text", "ROUTE_VALIDATION_FAILED"),
           PlatformActionEventPublisher::field("reason", "失败原因", "text", event.reason.value_or(""))});
      break;
  }
}

}  // namespace inspection_task_hub
