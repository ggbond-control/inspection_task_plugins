#pragma once

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>

namespace inspection_task_hub {

struct ThermalAlarmConfig {
  std::string mode;
  std::optional<double> global_threshold_c;
  std::optional<double> regional_threshold_c;
  std::optional<int> selected_region_id;
  std::optional<double> selected_region_threshold_c;
  bool restore_defaults = true;
};

inline ThermalAlarmConfig parse_thermal_alarm_config(
    const std::map<std::string, std::string>& parameters) {
  ThermalAlarmConfig config;
  const auto get = [&](const char* name) -> std::optional<std::string> {
    const auto it = parameters.find(name);
    if (it == parameters.end()) return std::nullopt;
    if (it->second.empty()) throw std::invalid_argument(std::string(name) + " cannot be empty");
    return it->second;
  };
  const auto mode = get("thermal_alarm_mode");
  auto global = get("alarm_threshold_c");
  const auto legacy_global = get("global_threshold_c");
  if (global && legacy_global && *global != *legacy_global) {
    throw std::invalid_argument("conflicting alarm_threshold_c and global_threshold_c");
  }
  if (!global) global = legacy_global;
  const auto regional = get("regional_threshold_c");
  const auto selected = get("selected_region_threshold_c");
  const auto region_id = get("selected_region_id");
  if (!mode && !global && !regional && !selected && !region_id) return config;
  config.restore_defaults = false;
  config.mode = mode.value_or("global_threshold");
  const auto number = [](const std::optional<std::string>& text, const char* name) -> std::optional<double> {
    if (!text) return std::nullopt;
    try {
      size_t end = 0;
      double value = std::stod(*text, &end);
      if (end != text->size() || !std::isfinite(value) || value < -100.0 || value > 1000.0) {
        throw std::invalid_argument("range");
      }
      return value;
    } catch (const std::exception&) {
      throw std::invalid_argument(std::string(name) + " must be finite and between -100 and 1000 C");
    }
  };
  config.global_threshold_c = number(global, "alarm_threshold_c");
  config.regional_threshold_c = number(regional, "regional_threshold_c");
  config.selected_region_threshold_c = number(selected, "selected_region_threshold_c");
  if (region_id) {
    try {
      size_t end = 0;
      const auto value = std::stoll(*region_id, &end);
      if (end != region_id->size() || value < 1 || value > std::numeric_limits<int>::max()) {
        throw std::invalid_argument("range");
      }
      config.selected_region_id = static_cast<int>(value);
    } catch (const std::exception&) {
      throw std::invalid_argument("selected_region_id must be a positive integer (IDs start at 1)");
    }
  }
  if (config.mode == "selected_region_threshold") {
    if (!config.selected_region_id || !config.selected_region_threshold_c || global || regional) {
      throw std::invalid_argument("selected_region_threshold requires only selected_region_id and selected_region_threshold_c");
    }
  } else if (config.mode == "global_threshold" || config.mode == "regional_threshold") {
    if (region_id || selected || (config.mode == "global_threshold" && !global) ||
        (config.mode == "regional_threshold" && !regional)) {
      throw std::invalid_argument("thermal mode has missing or incompatible threshold parameters");
    }
  } else {
    throw std::invalid_argument("unsupported thermal_alarm_mode: " + config.mode);
  }
  return config;
}

}  // namespace inspection_task_hub
