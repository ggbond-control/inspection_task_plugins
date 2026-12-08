#include "platform/inspection_report_manager.hpp"

#include <json/json.h>

#include <algorithm>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace inspection_task_hub {
namespace {

std::string field_value(const std::map<std::string, std::string>& fields,
                        const std::string& key, const std::string& fallback = "") {
  const auto it = fields.find(key);
  return it == fields.end() ? fallback : it->second;
}

uint32_t uint_field(const std::map<std::string, std::string>& fields,
                    const std::string& key) {
  try {
    return static_cast<uint32_t>(std::stoul(field_value(fields, key, "0")));
  } catch (...) {
    return 0;
  }
}

bool is_alert(const std::string& identifier, const std::string& type) {
  return type == "alert" ||
         (type == "error" && identifier.rfind("alert.", 0) == 0);
}

std::string alert_display_name(const std::string& identifier, const std::string& fallback) {
  if (identifier == "alert.temperature") return "温度异常";
  if (identifier == "alert.gas") return "气体异常";
  if (identifier == "alert.acoustic") return "声纹异常";
  if (identifier == "alert.atmospheric") return "大气环境异常";
  if (identifier == "alert.ultrahigh") return "超高频局放异常";
  if (identifier == "alert.smoke") return "烟雾异常";
  return fallback.empty() ? identifier : fallback;
}

std::string algorithm_display_name(const std::string& algorithm_code) {
  if (algorithm_code == "cableDamageDetect") return "电缆破损";
  if (algorithm_code == "helmet_detection") return "安全帽检测";
  if (algorithm_code == "meter_reading" || algorithm_code == "meter_pointer_gauge") {
    return "仪表读数";
  }
  return algorithm_code.empty() ? "算法检测" : algorithm_code + " 检测";
}

std::string event_display_name(const std::string& identifier, const std::string& name,
                               const std::map<std::string, std::string>& fields) {
  if (identifier == "alert.algorithm.results" || identifier == "algorithm.result") {
    return algorithm_display_name(field_value(fields, "algorithm_code"));
  }
  return alert_display_name(identifier, name);
}

bool is_image_media(const std::string& value) {
  std::string path = value;
  const auto suffix = path.find_first_of("?#");
  if (suffix != std::string::npos) path.resize(suffix);
  std::string extension = std::filesystem::path(path).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  return extension == ".jpg" || extension == ".jpeg" || extension == ".png" ||
         extension == ".gif" || extension == ".bmp" || extension == ".webp";
}

std::string html_escape(const std::string& value) {
  std::string result;
  result.reserve(value.size());
  for (const char ch : value) {
    switch (ch) {
      case '&': result += "&amp;"; break;
      case '"': result += "&quot;"; break;
      case '<': result += "&lt;"; break;
      case '>': result += "&gt;"; break;
      default: result += ch; break;
    }
  }
  return result;
}

std::string markdown_media(const std::string& value, const std::string& label) {
  return "[" + label + "](" + value + ")";
}

std::string media_display_name(const std::string& value) {
  std::string path = value;
  const auto suffix = path.find_first_of("?#");
  if (suffix != std::string::npos) path.resize(suffix);
  const auto filename = std::filesystem::path(path).filename().string();
  return filename.empty() ? value : filename;
}

}  // namespace

void InspectionReportManager::configure(
    bool enabled, const std::string& output_directory,
    const std::string& inspection_name, const std::string& device_sn,
    double battery_capacity, const std::string& battery_capacity_unit,
    bool copy_local_media) {
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_ = enabled;
  output_directory_ = output_directory;
  inspection_name_ = inspection_name.empty() ? "常规巡检" : inspection_name;
  device_sn_ = device_sn.empty() ? "unknown" : device_sn;
  battery_capacity_ = battery_capacity > 0.0 ? battery_capacity : 0.0;
  battery_capacity_unit_ = battery_capacity_unit;
  copy_local_media_ = copy_local_media;
}

bool InspectionReportManager::begin_route(
    const std::string& route_config_path, const RouteDef& route,
    const std::string& inspection_id, int battery_percent) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_ || output_directory_.empty()) return false;

  start_time_ = std::chrono::system_clock::now();
  end_time_ = {};
  inspection_id_ = inspection_id.empty() ? timestamp_filename(start_time_) : inspection_id;
  report_id_ = timestamp_filename(start_time_) + "-" + sanitize_component(inspection_id_);
  route_name_ = route.route_name.empty()
                    ? std::filesystem::path(route_config_path).stem().string()
                    : route.route_name;
  route_config_path_ = route_config_path;
  map_name_ = route.waypoints.empty() ? "unknown" : route.waypoints.front().frame_id;
  start_battery_percent_ = battery_percent;
  total_waypoints_ = route.waypoints.size();
  reached_waypoints_.clear();
  events_.clear();
  media_sequence_ = 0;

  report_directory_ =
      (std::filesystem::path(output_directory_) / ("inspection_" + report_id_)).string();
  std::filesystem::create_directories(report_directory_);
  events_path_ = (std::filesystem::path(report_directory_) / "events.jsonl").string();
  markdown_path_ =
      (std::filesystem::path(report_directory_) / ("inspection_" + report_id_ + ".md")).string();
  std::ofstream(events_path_, std::ios::trunc);
  active_ = true;
  return true;
}

void InspectionReportManager::record_event(
    const std::string& identifier, const std::string& name,
    const std::string& type, const std::vector<InspectionReportField>& fields,
    std::chrono::system_clock::time_point timestamp,
    const std::string& expected_report_directory) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_ || (!expected_report_directory.empty() &&
                   expected_report_directory != report_directory_)) return;

  EventRecord record;
  record.timestamp = timestamp;
  record.identifier = identifier;
  record.name = name;
  record.type = type;
  for (const auto& field : fields) record.fields[field.identifier] = field.value;
  if (identifier == "move.complete") {
    const uint32_t waypoint_id = uint_field(record.fields, "waypoint_id");
    if (waypoint_id != 0) reached_waypoints_.insert(waypoint_id);
  }
  attach_media_locked(record);
  append_jsonl_locked(record);
  events_.push_back(std::move(record));
}

void InspectionReportManager::finish_route(RouteStateEnum state, int battery_percent) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!active_) return;
  end_time_ = std::chrono::system_clock::now();
  write_summary_locked(state, battery_percent);
  write_markdown_locked(state, battery_percent);
  active_ = false;
}

bool InspectionReportManager::active() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return active_;
}

std::string InspectionReportManager::report_directory() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return report_directory_;
}

std::string InspectionReportManager::timestamp_string(
    std::chrono::system_clock::time_point value) {
  const std::time_t raw = std::chrono::system_clock::to_time_t(value);
  std::tm tm{};
  localtime_r(&raw, &tm);
  std::ostringstream out;
  out << std::put_time(&tm, "%Y-%m-%d %H:%M:%S");
  return out.str();
}

std::string InspectionReportManager::timestamp_filename(
    std::chrono::system_clock::time_point value) {
  const std::time_t raw = std::chrono::system_clock::to_time_t(value);
  std::tm tm{};
  localtime_r(&raw, &tm);
  std::ostringstream out;
  out << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return out.str();
}

std::string InspectionReportManager::json_escape(const std::string& value) {
  Json::Value root(value);
  Json::StreamWriterBuilder builder;
  builder["indentation"] = "";
  return Json::writeString(builder, root);
}

std::string InspectionReportManager::markdown_escape(const std::string& value) {
  std::string result = value;
  std::replace(result.begin(), result.end(), '|', '/');
  std::replace(result.begin(), result.end(), '\n', ' ');
  return result;
}

std::string InspectionReportManager::sanitize_component(const std::string& value) {
  std::string result;
  for (const char ch : value) {
    if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '-' || ch == '_') result += ch;
  }
  return result.empty() ? "route" : result;
}

std::string InspectionReportManager::state_string(RouteStateEnum state) {
  switch (state) {
    case RouteStateEnum::COMPLETED: return "COMPLETED";
    case RouteStateEnum::CANCELLED: return "CANCELLED";
    case RouteStateEnum::FAILED: return "FAILED";
    case RouteStateEnum::PAUSED: return "PAUSED";
    case RouteStateEnum::RUNNING: return "RUNNING";
    default: return "IDLE";
  }
}

std::string InspectionReportManager::state_display(RouteStateEnum state) {
  switch (state) {
    case RouteStateEnum::COMPLETED: return "已完成";
    case RouteStateEnum::CANCELLED: return "已取消";
    case RouteStateEnum::FAILED: return "失败";
    case RouteStateEnum::PAUSED: return "已暂停";
    case RouteStateEnum::RUNNING: return "执行中";
    default: return "空闲";
  }
}

std::vector<std::string> InspectionReportManager::media_values(
    const std::map<std::string, std::string>& fields) {
  std::vector<std::string> values;
  const auto one = fields.find("media_url");
  if (one != fields.end() && !one->second.empty()) values.push_back(one->second);
  const auto many = fields.find("media_urls");
  if (many != fields.end() && !many->second.empty()) {
    Json::Value root;
    Json::CharReaderBuilder builder;
    std::string error;
    std::istringstream input(many->second);
    if (Json::parseFromStream(builder, input, &root, &error) && root.isArray()) {
      for (const auto& item : root) {
        if (item.isString() && !item.asString().empty()) values.push_back(item.asString());
      }
    }
  }
  std::sort(values.begin(), values.end());
  values.erase(std::unique(values.begin(), values.end()), values.end());
  return values;
}

void InspectionReportManager::attach_media_locked(EventRecord& event) {
  for (const auto& value : media_values(event.fields)) {
    if (value.rfind("http://", 0) == 0 || value.rfind("https://", 0) == 0) {
      event.report_media.push_back(value);
      continue;
    }
    std::filesystem::path source = value;
    if (value.rfind("file://", 0) == 0) source = value.substr(7);
    if (!copy_local_media_ || !std::filesystem::is_regular_file(source)) {
      event.report_media.push_back(value);
      continue;
    }
    ++media_sequence_;
    std::ostringstream filename;
    filename << "event_" << std::setw(4) << std::setfill('0') << media_sequence_;
    if (!event.identifier.empty()) filename << "_" << sanitize_component(event.identifier);
    filename << source.extension().string();
    const auto relative = std::filesystem::path(filename.str());
    std::error_code error;
    std::filesystem::copy_file(
        source, std::filesystem::path(report_directory_) / relative,
        std::filesystem::copy_options::overwrite_existing, error);
    event.report_media.push_back(error ? value : relative.generic_string());
  }
}

void InspectionReportManager::append_jsonl_locked(const EventRecord& event) {
  std::ofstream out(events_path_, std::ios::app);
  out << "{\"timestamp\":" << json_escape(timestamp_string(event.timestamp))
      << ",\"identifier\":" << json_escape(event.identifier)
      << ",\"name\":" << json_escape(event.name)
      << ",\"type\":" << json_escape(event.type) << ",\"fields\":{";
  bool first = true;
  for (const auto& [key, value] : event.fields) {
    if (!first) out << ',';
    first = false;
    out << json_escape(key) << ':' << json_escape(value);
  }
  out << "},\"report_media\":[";
  for (size_t i = 0; i < event.report_media.size(); ++i) {
    if (i) out << ',';
    out << json_escape(event.report_media[i]);
  }
  out << "]}\n";
}

void InspectionReportManager::write_summary_locked(
    RouteStateEnum state, int battery_percent) {
  size_t alarm_count = 0;
  for (const auto& event : events_) {
    if (is_alert(event.identifier, event.type)) ++alarm_count;
  }
  const int drop = start_battery_percent_ >= 0 && battery_percent >= 0
                       ? std::max(0, start_battery_percent_ - battery_percent)
                       : -1;
  std::ofstream out(std::filesystem::path(report_directory_) / "summary.json");
  out << "{\n"
      << "  \"report_id\": " << json_escape(report_id_) << ",\n"
      << "  \"inspection_id\": " << json_escape(inspection_id_) << ",\n"
      << "  \"route_name\": " << json_escape(route_name_) << ",\n"
      << "  \"map_name\": " << json_escape(map_name_) << ",\n"
      << "  \"state\": " << json_escape(state_string(state)) << ",\n"
      << "  \"battery_start_percent\": " << start_battery_percent_ << ",\n"
      << "  \"battery_end_percent\": " << battery_percent << ",\n"
      << "  \"battery_drop_percent\": " << drop << ",\n"
      << "  \"battery_capacity\": " << battery_capacity_ << ",\n"
      << "  \"battery_capacity_unit\": " << json_escape(battery_capacity_unit_) << ",\n"
      << "  \"waypoint_total\": " << total_waypoints_ << ",\n"
      << "  \"waypoint_reached\": " << reached_waypoints_.size() << ",\n"
      << "  \"alarm_count\": " << alarm_count << "\n}\n";
}

void InspectionReportManager::write_markdown_locked(
    RouteStateEnum state, int battery_percent) {
  const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(end_time_ - start_time_).count();
  const int drop = start_battery_percent_ >= 0 && battery_percent >= 0
                       ? std::max(0, start_battery_percent_ - battery_percent)
                       : -1;
  const bool consumption_available =
      drop >= 0 && battery_capacity_ > 0.0 && !battery_capacity_unit_.empty();
  const double consumed_capacity =
      consumption_available ? battery_capacity_ * drop / 100.0 : 0.0;

  std::vector<const EventRecord*> alarms;
  std::map<std::string, size_t> alarm_counts;
  for (const auto& event : events_) {
    if (is_alert(event.identifier, event.type)) {
      alarms.push_back(&event);
      ++alarm_counts[event_display_name(event.identifier, event.name, event.fields)];
    }
  }

  std::ofstream out(markdown_path_);
  out << "# 巡检报告\n\n## 1. 巡检基础信息\n\n"
      << "| 项目 | 内容 |\n|---|---|\n"
      << "| 报告编号 | " << markdown_escape(report_id_) << " |\n"
      << "| 巡检ID | " << markdown_escape(inspection_id_) << " |\n"
      << "| 巡检名称 | " << markdown_escape(inspection_name_) << " |\n"
      << "| 路线名称 | " << markdown_escape(route_name_) << " |\n"
      << "| 执行设备 | " << markdown_escape(device_sn_) << " |\n"
      << "| 执行地图 | " << markdown_escape(map_name_) << " |\n"
      << "| 巡检状态 | " << state_display(state) << " |\n"
      << "| 起始时间 | " << timestamp_string(start_time_) << " |\n"
      << "| 结束时间 | " << timestamp_string(end_time_) << " |\n"
      << "| 执行时长 | " << elapsed / 3600 << "小时" << elapsed % 3600 / 60
      << "分" << elapsed % 60 << "秒 |\n"
      << "| 起始电量 | " << start_battery_percent_ << "% |\n"
      << "| 结束电量 | " << battery_percent << "% |\n"
      << "| 电量变化 | " << (drop < 0 ? std::string("不可用") : std::to_string(drop) + "%") << " |\n"
      << "| 电池额定容量 | ";
  if (battery_capacity_ > 0.0 && !battery_capacity_unit_.empty()) {
    out << std::fixed << std::setprecision(2) << battery_capacity_ << " "
        << markdown_escape(battery_capacity_unit_);
  } else {
    out << "不可用";
  }
  out << " |\n| 估算耗电量 | ";
  if (consumption_available) {
    out << std::fixed << std::setprecision(2) << consumed_capacity << " "
        << markdown_escape(battery_capacity_unit_);
  } else {
    out << "不可用";
  }
  out << " |\n\n";

  out << "## 2. 巡检点位情况\n\n| 项目 | 数量 |\n|---|---:|\n"
      << "| 航点总数 | " << total_waypoints_ << " |\n"
      << "| 已到达航点 | " << reached_waypoints_.size() << " |\n"
      << "| 未到达航点 | " << total_waypoints_ - std::min(total_waypoints_, reached_waypoints_.size()) << " |\n\n";

  out << "## 3. 异常事件汇总\n\n| 异常类型 | 触发次数 | 占比 |\n|---|---:|---:|\n";
  for (const auto& [display_name, count] : alarm_counts) {
    const double ratio = alarms.empty() ? 0.0 : 100.0 * count / alarms.size();
    out << "| " << markdown_escape(display_name) << " | " << count << " | "
        << std::fixed << std::setprecision(1) << ratio << "% |\n";
  }
  if (alarms.empty()) out << "| 无异常 | 0 | 0.0% |\n";
  out << "\n异常事件总数：" << alarms.size() << "\n\n";

  out << "## 4. 任务执行记录\n\n| 时间 | 事件 | 类型 | 说明 |\n|---|---|---|---|\n";
  for (const auto& event : events_) {
    out << "| " << timestamp_string(event.timestamp) << " | " << markdown_escape(event.name)
        << " | " << markdown_escape(event.type) << " | "
        << markdown_escape(field_value(event.fields, "message", event.identifier)) << " |\n";
  }

  struct MediaEventView {
    const EventRecord* event;
    std::string frame_id;
    std::string waypoint_id;
    std::string pos_x;
    std::string pos_y;
    std::string pos_z;
  };
  std::vector<MediaEventView> media_events;
  std::string latest_frame_id = map_name_;
  std::string latest_waypoint_id = "0";
  std::string latest_pos_x = "0";
  std::string latest_pos_y = "0";
  std::string latest_pos_z = "0";
  for (const auto& event : events_) {
    latest_frame_id = field_value(event.fields, "frame_id", latest_frame_id);
    latest_waypoint_id = field_value(event.fields, "waypoint_id", latest_waypoint_id);
    latest_pos_x = field_value(event.fields, "pos_x", latest_pos_x);
    latest_pos_y = field_value(event.fields, "pos_y", latest_pos_y);
    latest_pos_z = field_value(event.fields, "pos_z", latest_pos_z);
    if (!event.report_media.empty()) {
      media_events.push_back({&event, latest_frame_id, latest_waypoint_id,
                              latest_pos_x, latest_pos_y, latest_pos_z});
    }
  }

  out << "\n## 5. 事件明细\n\n"
      << "| 序号 | 时间 | 事件信息 | 识别结果 | 描述 |\n"
      << "|---:|---|---|---|---|\n";
  for (size_t i = 0; i < media_events.size(); ++i) {
    const auto& view = media_events[i];
    const auto& event = *view.event;
    const std::string event_type =
        event_display_name(event.identifier, event.name, event.fields);
    const std::string event_info =
        "地图/子地图：" + view.frame_id + "；点位：" + view.waypoint_id +
        "；坐标：(" + view.pos_x + ", " + view.pos_y + ", " + view.pos_z +
        ")；事件类型：" + event_type;
    std::ostringstream description;
    for (size_t media_index = 0; media_index < event.report_media.size(); ++media_index) {
      if (media_index != 0) description << "<br>";
      const auto& media = event.report_media[media_index];
      const std::string label = event.name + " " + std::to_string(media_index + 1);
      description << html_escape(media_display_name(media)) << "<br>";
      if (is_image_media(media)) {
        description << "<img src=\"" << html_escape(media) << "\" alt=\""
                    << html_escape(label) << "\" width=\"240\" />";
      } else {
        description << markdown_media(media, markdown_escape(label));
      }
    }
    out << "| " << i + 1 << " | " << timestamp_string(event.timestamp) << " | "
        << markdown_escape(event_info) << " | "
        << (is_alert(event.identifier, event.type) ? "异常" : "正常") << " | "
        << markdown_escape(description.str()) << " |\n";
  }
  if (media_events.empty()) out << "| - | - | 本次巡检没有图片事件 | - | - |\n";
  out << "\n## 6. 说明\n\n"
      << "- 报告由设备端任务中枢自动生成。\n"
      << "- 耗电量按设备静态信息 `Battery_RC` 中的电池额定容量估算。\n"
      << "- 坐标与航点为事件发生时任务中枢记录的数据。\n"
      << "- 原始结构化事件保存在 `events.jsonl`。\n";
}

}  // namespace inspection_task_hub
