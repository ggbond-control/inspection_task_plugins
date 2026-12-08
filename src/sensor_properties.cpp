#include "monitoring/sensor_properties.hpp"

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <vector>

namespace inspection_task_plugins {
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

struct AcousticProperties {
  bool has_source_spl_max_db = false;
  bool has_spl_alarm_threshold_db = false;
  bool has_freq_lower_hz = false;
  bool has_freq_upper_hz = false;
  bool has_fft_sample_count = false;
  bool has_fft_sample_freq_hz = false;
  bool has_fft_sample_amp_db = false;
  double source_spl_max_db = 0.0;
  double spl_alarm_threshold_db = 0.0;
  double freq_lower_hz = 0.0;
  double freq_upper_hz = 0.0;
  int fft_sample_count = 0;
  std::vector<double> fft_sample_freq_hz;
  std::vector<double> fft_sample_amp_db;
};
struct DefaultGasSensor {
  const char* id;
  const char* gas;
  const char* unit;
  const char* low_alarm;
};

const DefaultGasSensor* default_sensor_for_id(const std::string& sensor_id) {
  static const DefaultGasSensor defaults[] = {
      {"1", "HF", "ppm", "1.0"},
      {"2", "SO2", "ppm", "2.0"},
      {"3", "CH4", "%LEL", "20.0"},
      {"4", "H2S", "ppm", "15.0"},
  };
  for (const auto& sensor : defaults) {
    if (sensor_id == sensor.id) {
      return &sensor;
    }
  }
  return nullptr;
}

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

std::string gas_properties(
    const diagnostic_msgs::msg::DiagnosticStatus& status) {
  std::map<std::string, std::map<std::string, std::string>> grouped;
  for (const auto& value : status.values) {
    if (value.key == "sensors" && !value.value.empty()) {
      std::string normalized = value.value;
      const std::string low_alarm_key = "\"low_alarm\"";
      const std::string threshold_key = "\"threshold\"";
      std::size_t key_pos = 0;
      while ((key_pos = normalized.find(low_alarm_key, key_pos)) != std::string::npos) {
        normalized.replace(key_pos, low_alarm_key.size(), threshold_key);
        key_pos += threshold_key.size();
      }
      return normalized;
    }

    std::string sensor_id;
    std::string field;
    const auto dot1 = value.key.find('.');
    const auto dot2 = dot1 == std::string::npos
                          ? std::string::npos
                          : value.key.find('.', dot1 + 1);
    if (dot1 != std::string::npos && dot2 != std::string::npos &&
        value.key.rfind("sensor.", 0) == 0) {
      sensor_id = value.key.substr(dot1 + 1, dot2 - dot1 - 1);
      field = value.key.substr(dot2 + 1);
    } else if (dot1 != std::string::npos && value.key.rfind("sensor_", 0) == 0) {
      sensor_id = value.key.substr(7, dot1 - 7);
      field = value.key.substr(dot1 + 1);
    }
    if (!sensor_id.empty() && !field.empty()) {
      grouped[sensor_id][field] = value.value;
    }
  }

  std::ostringstream json;
  json << "[";
  bool first_sensor = true;
  for (const auto& [sensor_id, fields] : grouped) {
    if (!first_sensor) {
      json << ",";
    }
    first_sensor = false;
    json << "{";
    bool first_field = true;
    const auto write_field = [&json, &first_field](
        const char* key, const std::string& value, bool numeric) {
      if (!first_field) {
        json << ",";
      }
      first_field = false;
      json << "\"" << key << "\":";
      if (numeric) {
        json << (value.empty() ? "0" : value);
      } else {
        json << "\"" << escape_json(value) << "\"";
      }
    };

    const auto* defaults = default_sensor_for_id(sensor_id);
    const auto field_or = [&fields](const char* key, const char* fallback) {
      const auto it = fields.find(key);
      return it == fields.end() ? std::string(fallback) : it->second;
    };
    write_field("id", sensor_id, false);
    write_field("gas", field_or("gas", defaults ? defaults->gas : ""), false);
    write_field("concentration", field_or("concentration", "0"), true);
    write_field("unit", field_or("unit", defaults ? defaults->unit : ""), false);
    write_field("threshold", field_or("low_alarm", defaults ? defaults->low_alarm : "0"), true);
    write_field("high_alarm", field_or("high_alarm", "0"), true);
    write_field("full_scale", field_or("full_scale", "0"), true);
    write_field("status", field_or("status", ""), false);
    write_field("temp", field_or("temp", "0"), true);
    write_field("humidity", field_or("humidity", "0"), true);
    json << "}";
  }
  json << "]";
  return json.str();
}

std::string atmospheric_properties(
    const diagnostic_msgs::msg::DiagnosticStatus& msg) {
  std::map<std::string, std::string> values;
  for (const auto& item : msg.values) {
    values[item.key] = item.value;
  }
  const auto has = [&values](const char* key) { return values.find(key) != values.end(); };
  const auto number = [&values](const char* key) {
    const auto it = values.find(key);
    return it == values.end() ? std::string("0") : it->second;
  };
  const auto boolean = [&values](const char* key) {
    const auto it = values.find(key);
    return it != values.end() && it->second == "true" ? "true" : "false";
  };
  const auto is_true = [&values](const char* key) {
    const auto it = values.find(key);
    return it != values.end() && it->second == "true";
  };
  const bool has_reading = has("temperature_c") || has("humidity_percent") ||
      has("pm1_ug_m3") || has("pm25_ug_m3") || has("pm10_ug_m3") || has("smoke_ppm");
  const bool alarm_active = is_true("temperature_alarm") || is_true("humidity_alarm") ||
      is_true("pm1_alarm") || is_true("pm25_alarm") || is_true("pm10_alarm") ||
      is_true("smoke_alarm");
  const std::string status = !has_reading ? "offline" :
      (alarm_active ? "alarm" :
       (msg.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ? "error" : "normal"));

  std::ostringstream json;
  json << "{\"online\":" << (has_reading ? "true" : "false")
       << ",\"status\":\"" << status << "\""
       << ",\"hardware_id\":\"" << escape_json(msg.hardware_id) << "\""
       << ",\"message\":\"" << escape_json(msg.message) << "\""
       << ",\"sensors\":[";
  const auto write_sensor = [&json, &number, &boolean](
      const char* id, const char* name, const char* unit,
      const char* value_key, const char* low_threshold_key,
      const char* high_threshold_key, const char* alarm_key, bool first) {
    if (!first) {
      json << ",";
    }
    json << "{\"id\":\"" << id << "\",\"name\":\"" << name
         << "\",\"value\":" << number(value_key)
         << ",\"unit\":\"" << unit << "\""
         << ",\"low_threshold\":" << number(low_threshold_key)
         << ",\"high_threshold\":" << number(high_threshold_key)
         << ",\"alarm\":" << boolean(alarm_key) << "}";
  };
  write_sensor("temperature_c", "temperature", "C", "temperature_c", "temperature_min",
               "temperature_max", "temperature_alarm", true);
  write_sensor("humidity_percent", "humidity", "%RH", "humidity_percent", "humidity_min",
               "humidity_max", "humidity_alarm", false);
  write_sensor("pm1_ug_m3", "pm1", "ug/m3", "pm1_ug_m3", "pm1_min", "pm1_max",
               "pm1_alarm", false);
  write_sensor("pm25_ug_m3", "pm25", "ug/m3", "pm25_ug_m3", "pm25_min", "pm25_max",
               "pm25_alarm", false);
  write_sensor("pm10_ug_m3", "pm10", "ug/m3", "pm10_ug_m3", "pm10_min", "pm10_max",
               "pm10_alarm", false);
  write_sensor("smoke_ppm", "smoke", "ppm", "smoke_ppm", "smoke_min", "smoke_max",
               "smoke_alarm", false);
  json << "]}";

  return json.str();
}

std::string acoustic_properties(const diagnostic_msgs::msg::DiagnosticStatus& msg) {
  AcousticProperties acoustic;
  for (const auto& kv : msg.values) {
    if (kv.key == "source_spl_max_db") {
      if (const auto parsed = parse_double_field(kv.value)) {
        acoustic.source_spl_max_db = *parsed;
        acoustic.has_source_spl_max_db = true;
      }
    } else if (kv.key == "spl_alarm_threshold_db") {
      if (const auto parsed = parse_double_field(kv.value)) {
        acoustic.spl_alarm_threshold_db = *parsed;
        acoustic.has_spl_alarm_threshold_db = true;
      }
    } else if (kv.key == "freq_lower_hz") {
      if (const auto parsed = parse_double_field(kv.value)) {
        acoustic.freq_lower_hz = *parsed;
        acoustic.has_freq_lower_hz = true;
      }
    } else if (kv.key == "freq_upper_hz") {
      if (const auto parsed = parse_double_field(kv.value)) {
        acoustic.freq_upper_hz = *parsed;
        acoustic.has_freq_upper_hz = true;
      }
    } else if (kv.key == "fft_sample_count") {
      if (const auto parsed = parse_int_field(kv.value)) {
        acoustic.fft_sample_count = *parsed;
        acoustic.has_fft_sample_count = true;
      }
    } else if (kv.key == "fft_sample_freq_hz") {
      acoustic.fft_sample_freq_hz = parse_csv_double_field(kv.value);
      acoustic.has_fft_sample_freq_hz = !acoustic.fft_sample_freq_hz.empty();
    } else if (kv.key == "fft_sample_amp_db") {
      acoustic.fft_sample_amp_db = parse_csv_double_field(kv.value);
      acoustic.has_fft_sample_amp_db = !acoustic.fft_sample_amp_db.empty();
    }
  }

  std::ostringstream json;
  json << "{";
  bool first = true;
  const auto write_number = [&](const char* key, double value) {
    if (!first) {
      json << ",";
    }
    first = false;
    json << "\"" << key << "\":" << value;
  };
  const auto write_int = [&](const char* key, int value) {
    if (!first) {
      json << ",";
    }
    first = false;
    json << "\"" << key << "\":" << value;
  };
  const auto write_array = [&](const char* key, const std::vector<double>& values) {
    if (!first) {
      json << ",";
    }
    first = false;
    json << "\"" << key << "\":";
    write_double_array_json(json, values);
  };
  if (acoustic.has_source_spl_max_db) {
    write_number("source_spl_max_db", acoustic.source_spl_max_db);
  }
  if (acoustic.has_spl_alarm_threshold_db) {
    write_number("spl_alarm_threshold_db", acoustic.spl_alarm_threshold_db);
  }
  if (acoustic.has_freq_lower_hz) {
    write_number("freq_lower_hz", acoustic.freq_lower_hz);
  }
  if (acoustic.has_freq_upper_hz) {
    write_number("freq_upper_hz", acoustic.freq_upper_hz);
  }
  if (acoustic.has_fft_sample_count) {
    write_int("fft_sample_count", acoustic.fft_sample_count);
  }
  if (acoustic.has_fft_sample_freq_hz) {
    write_array("fft_sample_freq_hz", acoustic.fft_sample_freq_hz);
  }
  if (acoustic.has_fft_sample_amp_db) {
    write_array("fft_sample_amp_db", acoustic.fft_sample_amp_db);
  }
  json << "}";
  return json.str();
}

}  // namespace inspection_task_plugins
