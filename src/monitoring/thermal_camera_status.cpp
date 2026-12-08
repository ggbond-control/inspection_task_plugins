#include "monitoring/thermal_camera_status.hpp"

#include <cmath>

namespace inspection_task_hub {

static bool parse_key_value(const std::vector<diagnostic_msgs::msg::KeyValue>& values,
                            const std::string& key,
                            std::string* out_value) {
  // Legacy drivers appended alarm fields after realtime fields with the same key.
  // The last occurrence is authoritative, including an explicitly invalid value.
  for (auto it = values.rbegin(); it != values.rend(); ++it) {
    if (it->key == key) {
      *out_value = it->value;
      return true;
    }
  }
  return false;
}

static bool parse_key_value_bool(const std::vector<diagnostic_msgs::msg::KeyValue>& values,
                                  const std::string& key,
                                  bool* out_value) {
  std::string str_val;
  if (parse_key_value(values, key, &str_val)) {
    *out_value = (str_val == "true" || str_val == "1" || str_val == "TRUE");
    return true;
  }
  return false;
}

static bool parse_key_value_int(const std::vector<diagnostic_msgs::msg::KeyValue>& values,
                                 const std::string& key,
                                 int* out_value) {
  std::string str_val;
  if (parse_key_value(values, key, &str_val)) {
    try {
      size_t consumed = 0;
      const int parsed = std::stoi(str_val, &consumed);
      if (consumed != str_val.size()) return false;
      *out_value = parsed;
      return true;
    } catch (...) {
    }
  }
  return false;
}

static bool parse_key_value_double(const std::vector<diagnostic_msgs::msg::KeyValue>& values,
                                    const std::string& key,
                                    double* out_value) {
  std::string str_val;
  if (parse_key_value(values, key, &str_val)) {
    try {
      size_t consumed = 0;
      const double parsed = std::stod(str_val, &consumed);
      if (consumed != str_val.size() || !std::isfinite(parsed)) return false;
      *out_value = parsed;
      return true;
    } catch (...) {
    }
  }
  return false;
}

static std::optional<ThermalAlarmMeasurement> parse_alarm_measurement(
    const diagnostic_msgs::msg::DiagnosticStatus& diag,
    const ThermalCameraStatus& status, std::string* error) {
  const auto fail = [&](const std::string& reason) -> std::optional<ThermalAlarmMeasurement> {
    *error = reason;
    return std::nullopt;
  };
  ThermalAlarmMeasurement measurement{};
  std::string value_key;
  std::string threshold_key;
  std::string explicit_value_key;
  if (status.alarm_type == "thermal_alarm") {
    value_key = "temperature_c";
    explicit_value_key = "alarm_temperature_c";
    measurement.metric = "temperature";
    if (status.alarm_level == 0) threshold_key = "rule_temperature_c";
    else if (status.alarm_level == 1) threshold_key = "alarm_rule_temperature_c";
    else return fail("missing or unsupported alarm_level");
  } else if (status.alarm_type == "thermal_diff_alarm") {
    value_key = "temperature_diff_c";
    explicit_value_key = "alarm_temperature_diff_c";
    threshold_key = "rule_temperature_diff_c";
    measurement.metric = "temperature_diff";
  } else if (status.alarm_type == "thermal_selected_region_alarm") {
    if (!status.selected_region_valid || !status.selected_region_id ||
        status.mode != "selected_region_threshold") return fail("invalid selected region sample");
    value_key = "selected_region_max_temperature_c";
    threshold_key = "selected_region_threshold_c";
    measurement.metric = "temperature";
    measurement.direction = "high";
    measurement.region_id = status.selected_region_id;
  } else if (status.alarm_type == "thermal_regional_alarm") {
    value_key = "regional_delta_c";
    threshold_key = "regional_threshold_c";
    measurement.metric = "temperature_diff";
    // This mode is explicitly defined as target - background >= regional threshold.
    measurement.direction = "high";
  } else {
    return fail("unsupported temperature alarm_type: " + status.alarm_type);
  }
  std::string unused;
  if (!explicit_value_key.empty() && parse_key_value(diag.values, explicit_value_key, &unused)) {
    value_key = explicit_value_key;
  }
  if (!parse_key_value_double(diag.values, value_key, &measurement.value_c)) {
    return fail("missing or invalid " + value_key);
  }
  if (!parse_key_value_double(diag.values, threshold_key, &measurement.threshold_c)) {
    return fail("missing or invalid " + threshold_key);
  }
  if (measurement.direction.empty()) {
    int rule = -1;
    if (!parse_key_value_int(diag.values, "alarm_rule_code", &rule) || (rule != 0 && rule != 1)) {
      return fail("missing or unsupported alarm_rule_code");
    }
    measurement.direction = rule == 0 ? "high" : "low";
  }
  return measurement;
}

bool parse_thermal_camera_status(const diagnostic_msgs::msg::DiagnosticStatus& diag,
                                ThermalCameraStatus* output,
                                std::string* error_msg) {
  if (!output) {
    if (error_msg) {
      *error_msg = "output is null";
    }
    return false;
  }

  // Reusing an output object must not retain an earlier sample's valid numbers.
  *output = ThermalCameraStatus{};
  if (error_msg) error_msg->clear();
  output->level = diag.level;
  output->name = diag.name;
  output->message = diag.message;
  output->hardware_id = diag.hardware_id;

  output->values.clear();
  for (const auto& kv : diag.values) {
    ThermalCameraStatus::KeyValue item;
    item.key = kv.key;
    item.value = kv.value;
    output->values.push_back(item);
  }

  parse_key_value(diag.values, "thermal_alarm_mode", &output->mode);
  parse_key_value(diag.values, "thermal_config_token", &output->config_token);
  int region = 0;
  if (parse_key_value_int(diag.values, "selected_region_id", &region) && region > 0)
    output->selected_region_id = region;
  parse_key_value_bool(diag.values, "selected_region_valid", &output->selected_region_valid);
  parse_key_value_double(diag.values, "selected_region_threshold_c", &output->selected_region_threshold_c);
  if (output->mode == "selected_region_threshold") {
    if (output->selected_region_valid) {
      parse_key_value_double(diag.values, "selected_region_max_temperature_c", &output->temperature_c);
    }
  }
  parse_key_value_bool(diag.values, "alarm_active", &output->alarm_active);
  parse_key_value(diag.values, "alarm_type", &output->alarm_type);
  parse_key_value(diag.values, "alarm_detail", &output->alarm_detail);
  if (output->mode != "selected_region_threshold")
    parse_key_value_double(diag.values, "temperature_c", &output->temperature_c);
  parse_key_value_int(diag.values, "alarm_level", &output->alarm_level);
  parse_key_value(diag.values, "alarm_rule_name", &output->alarm_rule_name);
  parse_key_value_double(diag.values, "rule_temperature_c", &output->rule_temperature_c);
  parse_key_value(diag.values, "artifact_path", &output->artifact_path);
  if (output->alarm_active && output->alarm_type != "thermal_camera_test_alarm" &&
      output->alarm_type.rfind("thermal_", 0) == 0) {
    output->alarm_measurement = parse_alarm_measurement(diag, *output, &output->alarm_measurement_error);
  }

  return true;
}

}  // namespace inspection_task_hub
