#pragma once

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <cstdint>
#include <exception>
#include <map>
#include <optional>
#include <set>
#include <string>

namespace inspection_task_plugins {

// Same loss policy as platform_mqtt/device_status.py: unavailable is a confirmed
// localization loss only after 2s of fresh, uninterrupted matching reports.
// Called serially by the health subscription. Times are supplied for deterministic
// tests; ROS time validates publication age, steady time measures confirmation.
class LocalizationLossMonitor {
 public:
  explicit LocalizationLossMonitor(double timeout_seconds = 0.5)
      : timeout_seconds_(timeout_seconds) {}

  std::optional<std::string> observe(
      const diagnostic_msgs::msg::DiagnosticArray& message, int64_t ros_now_ns,
      double steady_now, const std::string& execution_id) {
    if (execution_id != execution_id_) {
      execution_id_ = execution_id;
      loss_since_.reset();
    }
    const diagnostic_msgs::msg::DiagnosticStatus* main = nullptr;
    for (const auto& status : message.status) {
      if (status.name != "localization/navigation_health") continue;
      if (main) return std::nullopt;
      main = &status;
    }
    if (!main) return std::nullopt;
    std::map<std::string, std::string> values;
    for (const auto& item : main->values) {
      if (!values.emplace(item.key, item.value).second) return std::nullopt;
    }
    uint64_t sequence = 0, state_id = 0;
    if (values["schema_version"] != "1" || values["source_instance"].empty() ||
        values["reason"].empty() || !parse_uint(values["sequence"], sequence) ||
        sequence == 0 || !parse_uint(values["state_id"], state_id) ||
        (values["mode"] != "0" && values["mode"] != "1" &&
         values["mode"] != "2" && values["mode"] != "3")) return std::nullopt;
    const auto& stamp = message.header.stamp;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u ||
        (stamp.sec == 0 && stamp.nanosec == 0)) return std::nullopt;
    const int64_t stamp_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
    const double age = static_cast<double>(ros_now_ns - stamp_ns) / 1e9;
    if (age < -0.05 || age > timeout_seconds_) return std::nullopt;
    const auto& source = values["source_instance"];
    if (retired_sources_.count(source) || (source == source_ && sequence <= sequence_))
      return std::nullopt;
    const bool source_changed = source != source_;
    if (source_changed && !source_.empty()) retired_sources_.insert(source_);
    source_ = source;
    sequence_ = sequence;
    if (source_changed || !last_received_ || steady_now - *last_received_ > timeout_seconds_ ||
        steady_now < *last_received_) loss_since_.reset();
    last_received_ = steady_now;
    if (execution_id.empty() || values["mode"] != "3" || !is_loss(values)) {
      loss_since_.reset();
      return std::nullopt;
    }
    if (!loss_since_) loss_since_ = steady_now;
    if (steady_now - *loss_since_ < 2.0) return std::nullopt;
    return values["reason"];
  }

 private:
  static bool parse_uint(const std::string& text, uint64_t& value) {
    if (text.empty() || text.size() > 20 || text.find_first_not_of("0123456789") != std::string::npos)
      return false;
    try { value = std::stoull(text); return true; }
    catch (const std::exception&) { return false; }
  }
  static bool starts_with(const std::string& text, const std::string& prefix) {
    return text.rfind(prefix, 0) == 0;
  }
  static bool is_loss(std::map<std::string, std::string>& values) {
    const auto& reason = values["reason"];
    if (!values["watchdog_reasons"].empty() || values["localization_reset"] == "true" ||
        starts_with(reason, "scan_stamp_") || reason == "processing_timeout" ||
        reason == "localization_reset") return false;
    return values["finite_state"] == "false" || starts_with(reason, "tracking_") ||
        starts_with(reason, "recovery_") || reason == "state_nonfinite" ||
        reason == "downsampled_points_insufficient" || reason == "no_effective_correspondences" ||
        reason == "position_correction_exceeded" || reason == "rotation_correction_exceeded" ||
        reason == "lidar_recovering";
  }
  double timeout_seconds_;
  std::string execution_id_;
  std::string source_;
  uint64_t sequence_ = 0;
  std::set<std::string> retired_sources_;
  std::optional<double> last_received_;
  std::optional<double> loss_since_;
};

}  // namespace inspection_task_plugins
