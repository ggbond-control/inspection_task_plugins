#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include "core/model/definitions.hpp"

namespace inspection_task_hub {

struct InspectionReportField {
  std::string identifier;
  std::string value;
};

class InspectionReportManager {
 public:
  void configure(bool enabled, const std::string& output_directory,
                 const std::string& inspection_name, const std::string& device_sn,
                 double battery_capacity, const std::string& battery_capacity_unit,
                 bool copy_local_media);

  bool begin_route(const std::string& route_config_path, const RouteDef& route,
                   const std::string& inspection_id, int battery_percent);
  void record_event(const std::string& identifier, const std::string& name,
                    const std::string& type,
                    const std::vector<InspectionReportField>& fields,
                    std::chrono::system_clock::time_point timestamp =
                        std::chrono::system_clock::now(),
                    const std::string& expected_report_directory = {});
  void finish_route(RouteStateEnum state, int battery_percent);

  bool active() const;
  std::string report_directory() const;

 private:
  struct EventRecord {
    std::chrono::system_clock::time_point timestamp;
    std::string identifier;
    std::string name;
    std::string type;
    std::map<std::string, std::string> fields;
    std::vector<std::string> report_media;
  };

  static std::string timestamp_string(std::chrono::system_clock::time_point value);
  static std::string timestamp_filename(std::chrono::system_clock::time_point value);
  static std::string json_escape(const std::string& value);
  static std::string markdown_escape(const std::string& value);
  static std::string sanitize_component(const std::string& value);
  static std::string state_string(RouteStateEnum state);
  static std::string state_display(RouteStateEnum state);
  static std::vector<std::string> media_values(const std::map<std::string, std::string>& fields);

  void append_jsonl_locked(const EventRecord& event);
  void attach_media_locked(EventRecord& event);
  void write_summary_locked(RouteStateEnum state, int battery_percent);
  void write_markdown_locked(RouteStateEnum state, int battery_percent);

  mutable std::mutex mutex_;
  bool enabled_{true};
  bool active_{false};
  bool copy_local_media_{true};
  double battery_capacity_{0.0};
  std::string battery_capacity_unit_;
  std::string output_directory_;
  std::string inspection_name_{"常规巡检"};
  std::string device_sn_{"unknown"};
  std::string report_id_;
  std::string inspection_id_;
  std::string route_name_;
  std::string route_config_path_;
  std::string map_name_;
  std::string report_directory_;
  std::string events_path_;
  std::string markdown_path_;
  std::chrono::system_clock::time_point start_time_;
  std::chrono::system_clock::time_point end_time_;
  int start_battery_percent_{-1};
  size_t total_waypoints_{0};
  std::set<uint32_t> reached_waypoints_;
  std::vector<EventRecord> events_;
  size_t media_sequence_{0};
};

}  // namespace inspection_task_hub
