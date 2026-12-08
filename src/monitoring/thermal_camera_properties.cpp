#include "monitoring/thermal_camera_status.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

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

std::optional<double> parse_double_field(const std::string& value) {
  const auto trimmed = trim_copy(value);
  if (trimmed.empty() || trimmed == "disabled" || trimmed == "nan" || trimmed == "NaN") {
    return std::nullopt;
  }
  try {
    size_t parsed = 0;
    const double output = std::stod(trimmed, &parsed);
    if (parsed != trimmed.size() || !std::isfinite(output)) {
      return std::nullopt;
    }
    return output;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<int> parse_int_field(const std::string& value) {
  const auto trimmed = trim_copy(value);
  if (trimmed.empty()) {
    return std::nullopt;
  }
  try {
    size_t parsed = 0;
    const int output = std::stoi(trimmed, &parsed);
    if (parsed != trimmed.size()) {
      return std::nullopt;
    }
    return output;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::vector<double> parse_csv_double_field(const std::string& value, bool preserve_invalid = false) {
  std::vector<double> output;
  std::istringstream stream(value);
  std::string item;
  while (std::getline(stream, item, ',')) {
    if (const auto parsed = parse_double_field(item)) {
      output.push_back(*parsed);
    } else if (preserve_invalid) {
      output.push_back(std::numeric_limits<double>::quiet_NaN());
    }
  }
  return output;
}

void write_double_array_json(std::ostringstream& json, const std::vector<double>& values) {
  json << "[";
  for (size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      json << ",";
    }
    if (std::isfinite(values[i])) json << values[i];
    else json << "null";
  }
  json << "]";
}

void write_double_matrix_json(std::ostringstream& json,
                              const std::vector<double>& values,
                              int rows,
                              int cols) {
  if (rows <= 0 || cols <= 0 || values.size() != static_cast<size_t>(rows * cols)) {
    write_double_array_json(json, values);
    return;
  }

  json << "[";
  for (int row = 0; row < rows; ++row) {
    if (row > 0) {
      json << ",";
    }
    json << "[";
    for (int col = 0; col < cols; ++col) {
      if (col > 0) {
        json << ",";
      }
      const double value = values[static_cast<size_t>(row * cols + col)];
      if (std::isfinite(value)) json << value;
      else json << "null";
    }
    json << "]";
  }
  json << "]";
}

struct ThermalCameraProperties {
  std::string mode;
  std::optional<int> selected_region_id;
  bool selected_region_valid = false;
  double selected_region_threshold_c = std::numeric_limits<double>::quiet_NaN();
  double selected_region_max_temperature_c = std::numeric_limits<double>::quiet_NaN();
  bool has_max_temperature_c = false;
  bool has_min_temperature_c = false;
  bool has_avg_temperature_c = false;
  bool has_region_avg_temperature_c = false;
  bool has_region_max_temperature_c = false;
  bool has_region_min_temperature_c = false;
  double max_temperature_c = 0.0;
  double min_temperature_c = 0.0;
  double avg_temperature_c = 0.0;
  int region_temperature_rows = 2;
  int region_temperature_cols = 3;
  std::vector<double> region_avg_temperature_c;
  std::vector<double> region_max_temperature_c;
  std::vector<double> region_min_temperature_c;
};

std::string escape_json(const std::string& value) {
  std::ostringstream escaped;
  for (const char character : value) {
    switch (character) {
      case '"': escaped << "\\\""; break;
      case '\\': escaped << "\\\\"; break;
      case '\b': escaped << "\\b"; break;
      case '\f': escaped << "\\f"; break;
      case '\n': escaped << "\\n"; break;
      case '\r': escaped << "\\r"; break;
      case '\t': escaped << "\\t"; break;
      default: escaped << character; break;
    }
  }
  return escaped.str();
}

}  // namespace

std::string thermal_camera_properties(const diagnostic_msgs::msg::DiagnosticStatus& msg) {
  ThermalCameraProperties thermal;
  const auto parsed_status = [&]() {
    ThermalCameraStatus status;
    parse_thermal_camera_status(msg, &status);
    return status;
  }();
  thermal.mode = parsed_status.mode;
  thermal.selected_region_id = parsed_status.selected_region_id;
  thermal.selected_region_valid = parsed_status.selected_region_valid;
  thermal.selected_region_threshold_c = parsed_status.selected_region_threshold_c;
  thermal.selected_region_max_temperature_c = parsed_status.temperature_c;
  for (const auto& kv : msg.values) {
    if (kv.key == "max_temperature_c") {
      if (const auto parsed = parse_double_field(kv.value)) {
        thermal.max_temperature_c = *parsed;
        thermal.has_max_temperature_c = true;
      }
    } else if (kv.key == "min_temperature_c") {
      if (const auto parsed = parse_double_field(kv.value)) {
        thermal.min_temperature_c = *parsed;
        thermal.has_min_temperature_c = true;
      }
    } else if (kv.key == "avg_temperature_c") {
      if (const auto parsed = parse_double_field(kv.value)) {
        thermal.avg_temperature_c = *parsed;
        thermal.has_avg_temperature_c = true;
      }
    } else if (kv.key == "region_temperature_rows") {
      if (const auto parsed = parse_int_field(kv.value)) {
        thermal.region_temperature_rows = std::max(1, *parsed);
      }
    } else if (kv.key == "region_temperature_cols") {
      if (const auto parsed = parse_int_field(kv.value)) {
        thermal.region_temperature_cols = std::max(1, *parsed);
      }
    } else if (kv.key == "region_avg_temperature_c") {
      thermal.region_avg_temperature_c = parse_csv_double_field(kv.value, true);
      thermal.has_region_avg_temperature_c = !thermal.region_avg_temperature_c.empty();
    } else if (kv.key == "region_max_temperature_c") {
      thermal.region_max_temperature_c = parse_csv_double_field(kv.value, true);
      thermal.has_region_max_temperature_c = !thermal.region_max_temperature_c.empty();
    } else if (kv.key == "region_min_temperature_c") {
      thermal.region_min_temperature_c = parse_csv_double_field(kv.value, true);
      thermal.has_region_min_temperature_c = !thermal.region_min_temperature_c.empty();
    }
  }

  std::ostringstream json;
  json << "{";
  json << "\"thermal_alarm_mode\":\"" << escape_json(thermal.mode) << "\"";
  if (thermal.selected_region_id) {
    json << ",\"selected_region_id\":" << *thermal.selected_region_id
         << ",\"selected_region_valid\":" << (thermal.selected_region_valid ? "true" : "false");
  }
  const auto write_number = [&](const char* key, double value) {
    json << ",\"" << key << "\":" << value;
  };
  const auto write_matrix = [&](const char* key, const std::vector<double>& values) {
    json << ",\"" << key << "\":";
    write_double_matrix_json(
        json, values, thermal.region_temperature_rows, thermal.region_temperature_cols);
  };
  if (std::isfinite(thermal.selected_region_threshold_c))
    write_number("selected_region_threshold_c", thermal.selected_region_threshold_c);
  if (thermal.selected_region_valid && std::isfinite(thermal.selected_region_max_temperature_c))
    write_number("selected_region_max_temperature_c", thermal.selected_region_max_temperature_c);
  if (thermal.has_max_temperature_c) write_number("max_temperature_c", thermal.max_temperature_c);
  if (thermal.has_min_temperature_c) write_number("min_temperature_c", thermal.min_temperature_c);
  if (thermal.has_avg_temperature_c) write_number("avg_temperature_c", thermal.avg_temperature_c);
  if (thermal.has_region_avg_temperature_c) write_matrix("region_avg_temperature_c", thermal.region_avg_temperature_c);
  if (thermal.has_region_max_temperature_c) write_matrix("region_max_temperature_c", thermal.region_max_temperature_c);
  if (thermal.has_region_min_temperature_c) write_matrix("region_min_temperature_c", thermal.region_min_temperature_c);
  json << "}";
  return json.str();
}

}  // namespace inspection_task_hub
