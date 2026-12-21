#include <algorithm>
#include <charconv>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include "executors/media_task_config.hpp"
#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"
#include "plugins/task_plugin.hpp"
#include "plugins/trigger_service.hpp"

namespace inspection_task_plugins {
namespace {
using namespace inspection_task_hub;

class SensorMonitor final : public IMonitor {
 public:
  using Start = std::function<bool(const Event&)>;
  using Stop = std::function<bool()>;

  SensorMonitor(Start start, Stop stop)
      : start_(std::move(start)), stop_(std::move(stop)) {}

  bool start(const Event& command, ReportSample) override { return start_(command); }
  bool stop() override { return stop_(); }

 private:
  Start start_;
  Stop stop_;
};

std::optional<uint32_t> smoke_detection_duration(const rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr& smoke_parameters_client_) {
  if (!smoke_parameters_client_ ||
      !smoke_parameters_client_->wait_for_service(std::chrono::seconds(1))) return std::nullopt;
  auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  request->names = {"detection_duration_seconds"};
  auto future = smoke_parameters_client_->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    smoke_parameters_client_->remove_pending_request(future);
    return std::nullopt;
  }
  const auto response = future.get();
  if (!response || response->values.size() != 1) return std::nullopt;
  const auto& value = response->values.front();
  if (value.type != rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER ||
      value.integer_value <= 0 ||
      value.integer_value > std::numeric_limits<uint32_t>::max()) return std::nullopt;
  return static_cast<uint32_t>(value.integer_value);
}


double threshold_number(const std::string& text, const std::string& field) {
  try {
    size_t end = 0;
    const auto value = std::stod(text, &end);
    if (end == text.size() && std::isfinite(value)) return value;
  } catch (const std::logic_error&) {}
  throw std::invalid_argument(field + " must be a finite number");
}

std::optional<double> acoustic_task_threshold(const std::map<std::string, std::string>& params) {
  const auto it = params.find("thresholds");
  const auto flat = params.find("spl_alarm_threshold_db");
  if (it != params.end() && flat != params.end()) {
    throw std::invalid_argument("Specify thresholds or spl_alarm_threshold_db, not both");
  }
  if (it == params.end() && flat == params.end()) return std::nullopt;
  double value;
  if (flat != params.end()) {
    value = threshold_number(flat->second, flat->first);
  } else {
    const auto entries = YAML::Load(it->second);
    if (!entries.IsSequence() || entries.size() != 1) {
      throw std::invalid_argument("Acoustic thresholds requires exactly one sound pressure rule");
    }
    const auto entry = entries[0];
    const auto rule = entry["rule"];
    if (entry["metric"].as<std::string>() != "sound_pressure_level" ||
        entry["unit"].as<std::string>() != "dB" || !rule.IsMap() || rule.size() != 1) {
      throw std::invalid_argument("Acoustic threshold requires sound_pressure_level, dB and rule.max");
    }
    value = rule["max"].as<double>();
  }
  if (!std::isfinite(value) || value <= 0.0 || value > 200.0) {
    throw std::invalid_argument("spl_alarm_threshold_db must be greater than 0 and at most 200 dB");
  }
  return value;
}

class AcousticMonitor final : public IMonitor {
 public:
  AcousticMonitor(TaskPluginContext& context, TaskPluginContext::SensorAlarmHooks hooks)
      : logger_(context.node().get_logger()), log_(context.log_event_callback()),
        activate_(std::move(hooks.activate)) {
    auto& node = context.node();
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    acoustic_timeout_ = std::chrono::milliseconds(static_cast<int64_t>(
        std::max(0.1, node.get_parameter("trigger_service_timeout_seconds").as_double()) * 1000.0));
    const auto service = [&node](const char* parameter) {
      auto name = node.get_parameter(parameter).as_string();
      if (name.rfind("~/", 0) == 0) name = std::string("/") + node.get_name() + "/" + name.substr(2);
      return name;
    };
    const auto start = service("acoustic_start_service_name");
    const auto stop = service("acoustic_stop_service_name");
    const auto parameters = service("acoustic_set_parameters_service_name");
    if (!start.empty()) {
      start_ = node.create_client<std_srvs::srv::Trigger>(start, rmw_qos_profile_services_default, group_);
    }
    if (!stop.empty()) {
      stop_ = node.create_client<std_srvs::srv::Trigger>(stop, rmw_qos_profile_services_default, group_);
    }
    if (!parameters.empty()) {
      acoustic_set_parameters_client_ = node.create_client<rcl_interfaces::srv::SetParameters>(
          parameters.substr(0, parameters.find_last_of('/') + 1) + "set_task_thresholds",
          rmw_qos_profile_services_default, group_);
    }
    subscription_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        node.get_parameter("acoustic_status_topic").as_string(),
        rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(), std::move(hooks.acoustic_sample));
  }

  bool start(const Event& event, ReportSample) override {
    const bool started = call_trigger_service(logger_, log_, start_, "acoustic_start", acoustic_timeout_);
    if (started && !configure_acoustic_monitor(event)) {
      stop();
      return false;
    }
    activate_(event, started);
    if (started) RCLCPP_INFO(logger_, "声纹监控已激活: task_type=%s", event.alarm_type.c_str());
    else RCLCPP_ERROR(logger_, "声纹传感器启动失败，声纹监控保持未激活");
    return started;
  }

  bool stop() override {
    Event event{};
    event.alarm_type = "acoustic_alarm";
    activate_(event, false);
    const bool stopped = call_trigger_service(logger_, log_, stop_, "acoustic_stop", acoustic_timeout_);
    if (!stopped) RCLCPP_WARN(logger_, "声纹传感器停止服务调用失败");
    RCLCPP_INFO(logger_, "声纹监控已停用");
    return stopped;
  }

  bool configure_acoustic_monitor(const Event& event) {
    std::optional<double> task_threshold;
    try {
      task_threshold = acoustic_task_threshold(event.task_parameters);
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger_, "声纹任务阈值无效: %s", error.what());
      return false;
    }
    auto get_number = [this, &event](const char* key, double* value) {
      const auto it = event.task_parameters.find(key);
      if (it == event.task_parameters.end() || it->second.empty()) return true;
      try {
        size_t parsed = 0;
        *value = std::stod(it->second, &parsed);
        if (parsed != it->second.size() || !std::isfinite(*value)) {
          RCLCPP_WARN(logger_, "声纹参数 %s 必须为有限数字", key);
          return false;
        }
      } catch (const std::exception&) {
        RCLCPP_WARN(logger_, "声纹参数 %s 必须为数字", key);
        return false;
      }
      return true;
    };

    double freq_lower = 0.0;
    double freq_upper = 0.0;
    const bool has_lower = event.task_parameters.count("freq_lower") != 0;
    const bool has_upper = event.task_parameters.count("freq_upper") != 0;
    if (!get_number("freq_lower", &freq_lower) || !get_number("freq_upper", &freq_upper)) {
      return false;
    }
    if (has_lower && freq_lower <= 0.0) {
      RCLCPP_WARN(logger_, "声纹参数 freq_lower 必须大于 0");
      return false;
    }
    if (has_upper && freq_upper <= 0.0) {
      RCLCPP_WARN(logger_, "声纹参数 freq_upper 必须大于 0");
      return false;
    }
    if (has_lower && has_upper && freq_upper <= freq_lower) {
      RCLCPP_WARN(logger_, "声纹参数 freq_upper 必须大于 freq_lower");
      return false;
    }
    if (!has_lower && !has_upper && !task_threshold) return true;

    if (!acoustic_set_parameters_client_ ||
        !acoustic_set_parameters_client_->wait_for_service(acoustic_timeout_)) {
      RCLCPP_WARN(logger_, "声纹参数服务不可用");
      return false;
    }
    auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    auto add_double = [&request](const char* name, double value) {
      rcl_interfaces::msg::Parameter parameter;
      parameter.name = name;
      parameter.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
      parameter.value.double_value = value;
      request->parameters.push_back(parameter);
    };
    auto add_bool = [&request](const char* name, bool value) {
      rcl_interfaces::msg::Parameter parameter;
      parameter.name = name;
      parameter.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
      parameter.value.bool_value = value;
      request->parameters.push_back(parameter);
    };
    add_bool("spl_alarm_enable", true);
    if (has_lower) add_double("freq_lower", freq_lower);
    if (has_upper) add_double("freq_upper", freq_upper);
    if (task_threshold) add_double("spl_alarm_threshold_db", *task_threshold);

    auto future = acoustic_set_parameters_client_->async_send_request(request);
    if (future.wait_for(acoustic_timeout_) != std::future_status::ready) {
      acoustic_set_parameters_client_->remove_pending_request(future);
      RCLCPP_WARN(logger_, "声纹参数服务响应超时");
      return false;
    }
    const auto response = future.get();
    if (!response || response->results.size() != request->parameters.size()) {
      RCLCPP_WARN(logger_, "声纹参数服务返回空结果");
      return false;
    }
    for (const auto& result : response->results) {
      if (!result.successful) {
        RCLCPP_WARN(logger_, "声纹参数设置失败: %s", result.reason.c_str());
        return false;
      }
    }
    RCLCPP_INFO(logger_, "声纹任务参数已应用: freq_lower=%s, freq_upper=%s, threshold=%s",
                has_lower ? std::to_string(freq_lower).c_str() : "default",
                has_upper ? std::to_string(freq_upper).c_str() : "default",
                task_threshold ? std::to_string(*task_threshold).c_str() : "default");
    return true;
  }


 private:
  rclcpp::Logger logger_;
  TaskPluginContext::LogEvent log_;
  std::function<void(const Event&, bool)> activate_;
  std::chrono::milliseconds acoustic_timeout_{};
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr acoustic_set_parameters_client_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr subscription_;
};

using ThresholdRequest = rcl_interfaces::srv::SetParameters;
using TaskParameters = std::map<std::string, std::string>;

void add_threshold(ThresholdRequest::Request& request, const std::string& name,
                   double low, double high, bool gas) {
  if (!std::isfinite(low) || !std::isfinite(high) || low > high ||
      (gas && (low < 0 || low == high))) {
    throw std::invalid_argument("Invalid task threshold range: " + name);
  }
  auto& parameter = request.parameters.emplace_back();
  parameter.name = name;
  parameter.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE_ARRAY;
  parameter.value.double_array_value = {low, high};
}

std::string gas_threshold_name(int station, const std::string& unit, const std::string& metric) {
  if (station < 1 || station > 247 || unit.find_first_not_of(" \t\r\n") == std::string::npos ||
      unit.find(':') != std::string::npos) {
    throw std::invalid_argument("Gas threshold requires a valid sensor_id and unit");
  }
  if (metric != "co_concentration" && metric != "concentration") {
    throw std::invalid_argument("Gas threshold metric must be concentration or co_concentration");
  }
  return std::to_string(station) + ":" + unit + ":" + metric;
}

void add_flat_gas_thresholds(ThresholdRequest::Request& request, const TaskParameters& parameters) {
  std::map<int, TaskParameters> stations;
  for (const auto& [key, value] : parameters) {
    if (key.rfind("sensor_", 0) != 0) continue;
    const auto separator = key.find('_', 7);
    int station = 0;
    const auto number_end = separator == std::string::npos ? key.size() : separator;
    const auto result = std::from_chars(key.data() + 7, key.data() + number_end, station);
    if (separator == std::string::npos || result.ec != std::errc{} ||
        result.ptr != key.data() + number_end || station < 1 || station > 247 ||
        key.substr(7, number_end - 7) != std::to_string(station)) {
      throw std::invalid_argument("Invalid gas threshold field: " + key);
    }
    const auto field = key.substr(separator + 1);
    if (field != "unit" && field != "low_alarm" && field != "high_alarm" && field != "metric") {
      throw std::invalid_argument("Unknown gas threshold field: " + key);
    }
    stations[station].emplace(field, value);
  }
  for (const auto& [station, fields] : stations) {
    const auto prefix = "sensor_" + std::to_string(station) + "_";
    if (!fields.count("unit") || !fields.count("low_alarm") || !fields.count("high_alarm")) {
      throw std::invalid_argument(prefix + " requires unit, low_alarm and high_alarm");
    }
    const auto name = gas_threshold_name(station, fields.at("unit"),
                                        fields.count("metric") ? fields.at("metric") : "concentration");
    add_threshold(request, name, threshold_number(fields.at("low_alarm"), prefix + "low_alarm"),
                  threshold_number(fields.at("high_alarm"), prefix + "high_alarm"), true);
  }
}

struct AtmosphericThresholdFields {
  const char* metric;
  const char* legacy_unit;
  const char* min_key;
  const char* max_key;
};

constexpr AtmosphericThresholdFields atmospheric_threshold_fields[] = {
    {"temperature", "C", "temperature_min_c", "temperature_max_c"},
    {"humidity", "%RH", "humidity_min_percent", "humidity_max_percent"},
    {"pm1", "ug/m3", "pm1_min_ug_m3", "pm1_max_ug_m3"},
    {"pm25", "ug/m3", "pm25_min_ug_m3", "pm25_max_ug_m3"},
    {"pm10", "ug/m3", "pm10_min_ug_m3", "pm10_max_ug_m3"},
    {"smoke", "ppm", "smoke_min_ppm", "smoke_max_ppm"},
};

void add_flat_atmospheric_thresholds(ThresholdRequest::Request& request, const TaskParameters& parameters) {
  for (const auto& fields : atmospheric_threshold_fields) {
    const auto low = parameters.find(fields.min_key);
    const auto high = parameters.find(fields.max_key);
    if (low == parameters.end() && high == parameters.end()) continue;
    if (low == parameters.end() || high == parameters.end()) {
      throw std::invalid_argument(std::string("Specify both ") + fields.min_key + " and " + fields.max_key);
    }
    add_threshold(request, fields.metric, threshold_number(low->second, fields.min_key),
                  threshold_number(high->second, fields.max_key), false);
  }
}

ThresholdRequest::Request::SharedPtr task_threshold_request(
    const std::string& type, const TaskParameters& parameters) {
  auto request = std::make_shared<ThresholdRequest::Request>();
  const bool gas = type == "gas_alarm";
  if (gas) add_flat_gas_thresholds(*request, parameters);
  else add_flat_atmospheric_thresholds(*request, parameters);

  const auto it = parameters.find("thresholds");
  if (it == parameters.end()) return request->parameters.empty() ? nullptr : request;
  if (!request->parameters.empty()) {
    throw std::invalid_argument("Specify flat threshold fields or thresholds, not both");
  }
  const auto thresholds = YAML::Load(it->second);
  if (!thresholds.IsSequence() || thresholds.size() == 0) {
    throw std::invalid_argument("data.thresholds must be a nonempty list");
  }
  std::set<std::string> keys;
  for (const auto& entry : thresholds) {
    const auto metric = entry["metric"].as<std::string>();
    const auto unit = entry["unit"].as<std::string>();
    const auto rule = entry["rule"];
    std::string key = metric;
    std::string name = metric;
    if (gas) {
      const int station = entry["sensor_id"].as<int>();
      key = std::to_string(station);
      name = gas_threshold_name(station, unit, metric);
    } else if (std::none_of(std::begin(atmospheric_threshold_fields), std::end(atmospheric_threshold_fields),
                           [&](const auto& fields) {
                             return metric == fields.metric && unit == fields.legacy_unit;
                           })) {
      throw std::invalid_argument("Unknown atmospheric metric or unit: " + metric);
    }
    const double low = rule[gas ? "low_alarm" : "min"].as<double>();
    const double high = rule[gas ? "high_alarm" : "max"].as<double>();
    if (!keys.insert(key).second) {
      throw std::invalid_argument("Duplicate task threshold: " + key);
    }
    add_threshold(*request, name, low, high, gas);
  }
  return request;
}

bool apply_task_thresholds(const rclcpp::Client<ThresholdRequest>::SharedPtr& client,
                           const ThresholdRequest::Request::SharedPtr& request,
                           const rclcpp::Logger& logger) {
  using namespace std::chrono_literals;
  if (!client || !client->wait_for_service(1s)) {
    RCLCPP_ERROR(logger, "Task threshold service is unavailable");
    return false;
  }
  auto future = client->async_send_request(request);
  if (future.wait_for(3s) != std::future_status::ready) {
    client->remove_pending_request(future);
    RCLCPP_ERROR(logger, "Task threshold request timed out");
    return false;
  }
  const auto response = future.get();
  if (!response || response->results.size() != request->parameters.size()) return false;
  for (const auto& result : response->results) {
    if (!result.successful) {
      RCLCPP_ERROR(logger, "Task threshold rejected: %s", result.reason.c_str());
      return false;
    }
  }
  return true;
}

void register_gas_monitor(TaskPluginContext& context, const std::string& type,
                          const std::string& prefix, const std::string& name,
                          const std::string& error_name, const std::string& start_failure,
                          bool stop_if_idle) {
  auto device = std::make_shared<GasMonitor>(&context.node(), prefix, 15.0);
  const auto hooks = context.sensor_alarm_hooks();
  device->set_status_callback([sample = hooks.gas_sample, type](const GasStatus& status) {
    sample(type, status);
  });
  const auto logger = context.node().get_logger();
  const auto stop = [device, activate = hooks.activate, type, name, logger]() {
    Event event{};
    event.alarm_type = type;
    activate(event, false);
    const bool stopped = device->stop();
    RCLCPP_INFO(logger, "%s已停用", name.c_str());
    return stopped;
  };
  const bool supports_thresholds = type == "gas_alarm" || type == "atmospheric_alarm";
  auto group = supports_thresholds ?
      context.node().create_callback_group(rclcpp::CallbackGroupType::Reentrant) : nullptr;
  auto thresholds_client = group ? context.node().create_client<ThresholdRequest>(
      prefix + "/set_task_thresholds", rmw_qos_profile_services_default, group) : nullptr;
  auto monitor = std::make_shared<SensorMonitor>(
      [device, activate = hooks.activate, logger, name, start_failure,
       type, thresholds_client, group, stop](const Event& event) {
        ThresholdRequest::Request::SharedPtr request;
        try {
          if (thresholds_client) request = task_threshold_request(type, event.task_parameters);
        } catch (const std::exception& error) {
          RCLCPP_ERROR(logger, "Invalid task thresholds: %s", error.what());
          return false;
        }
        if (!request) activate(event, true);
        if (!device->start_with_retry()) {
          activate(event, false);
          RCLCPP_ERROR(logger, "%s", start_failure.c_str());
          return false;
        }
        if (request && !apply_task_thresholds(thresholds_client, request, logger)) {
          stop();
          return false;
        }
        if (request) activate(event, true);
        RCLCPP_INFO(logger, "%s已激活: task_id=%u, alarm_handling=%s",
                    name.c_str(), event.task_id, event.pause_route ? "pause" : "skip");
        return true;
      },
      stop);
  MonitorOptions options;
  options.uses_hub_alarm_output = true;
  options.error_name = error_name;
  options.stop_on_route_cleanup = [device, stop, stop_if_idle]() {
    return (!stop_if_idle && !device->is_started()) || stop();
  };
  context.register_sensor_monitor(type, std::move(monitor), std::move(options));
}

void register_smoke_monitor(TaskPluginContext& context) {
  auto& node = context.node();
  auto device = std::make_shared<ThermalCameraMonitor>(
      &node, node.get_parameter("smoke_monitor_prefix").as_string(), 30.0);
  auto parameters = node.create_client<rcl_interfaces::srv::GetParameters>(
      "/hik_smoke_alarm_node/get_parameters");
  const auto hooks = context.sensor_alarm_hooks();
  device->set_status_callback([sample = hooks.thermal_sample](const ThermalCameraStatus& status) {
    sample("smoke_alarm", status);
  });
  const auto logger = node.get_logger();
  auto monitor = std::make_shared<SensorMonitor>(
      [device, activate = hooks.activate, logger](const Event& event) {
        const bool already_started = device->is_started();
        activate(event, true);
        if (!device->start_with_retry(1)) {
          activate(event, already_started);
          RCLCPP_ERROR(logger, "烟雾检测启动失败，当前任务启动未确认");
          return false;
        }
        RCLCPP_INFO(logger, "烟雾检测已激活");
        return true;
      },
      [device, activate = hooks.activate, logger]() {
        Event event{};
        event.alarm_type = "smoke_alarm";
        activate(event, false);
        const bool stopped = device->stop();
        if (stopped) RCLCPP_INFO(logger, "设备烟火检测已关闭并确认");
        else RCLCPP_ERROR(logger, "设备烟火检测关闭未确认");
        return stopped;
      });
  MonitorOptions options;
  options.shared = true;
  options.uses_hub_alarm_output = true;
  options.error_name = "烟雾检测失败";
  options.detection_duration = [parameters]() { return smoke_detection_duration(parameters); };
  context.register_sensor_monitor("smoke_alarm", std::move(monitor), std::move(options));
}

void register_thermal_monitor(TaskPluginContext& context) {
  auto device = std::make_shared<ThermalCameraMonitor>(&context.node(), "/monitor/thermal_camera");
  const auto hooks = context.sensor_alarm_hooks();
  device->set_status_callback([sample = hooks.thermal_sample](const ThermalCameraStatus& status) {
    sample("thermal_alarm", status);
  });
  const auto logger = context.node().get_logger();
  auto stop = [device, activate = hooks.activate, logger]() {
    Event event{};
    event.alarm_type = "thermal_alarm";
    activate(event, false);
    const bool stopped = device->stop();
    RCLCPP_INFO(logger, "热成像相机监控已停用");
    return stopped;
  };
  auto monitor = std::make_shared<SensorMonitor>(
      [device, activate = hooks.activate, logger, stop](const Event& event) {
        activate(event, false);
        if (!device->start_with_retry()) {
          RCLCPP_ERROR(logger, "热成像相机启动失败，取消后续任务执行");
          return false;
        }
        RCLCPP_INFO(logger, "热成像相机监控已激活: task_type=%s", event.alarm_type.c_str());
        try {
          const auto config = parse_thermal_alarm_config(event.task_parameters);
          std::string detail;
          if (!device->configure(config, &detail)) {
            RCLCPP_WARN(logger, "热成像报警配置失败: %s", detail.c_str());
            stop();
            return false;
          }
          RCLCPP_INFO(logger, "热成像任务配置生效: mode=%s region=%d",
                      config.restore_defaults ? "node_defaults" : config.mode.c_str(),
                      config.selected_region_id.value_or(0));
        } catch (const std::exception& error) {
          RCLCPP_WARN(logger, "热成像任务参数无效: %s", error.what());
          stop();
          return false;
        }
        activate(event, true);
        return true;
      }, stop);
  MonitorOptions options;
  options.uses_hub_alarm_output = true;
  options.error_id = "thermal_alarm.error";
  options.error_name = "热成像检测失败";
  context.register_sensor_monitor("thermal_alarm", monitor, options);
  context.register_sensor_monitor("infrared_alarm", monitor, options);

  context.register_thermal_detection_control(
      [device, activate = hooks.activate](const auto& request, auto& response) {
        Event event{};
        event.alarm_type = "thermal_alarm";
        if (!request.enable) {
          activate(event, false);
          response.success = device->stop();
          response.enabled = false;
          response.threshold_applied = false;
          response.message = response.success ? "thermal detection disabled" : "failed to stop thermal camera monitor";
          return;
        }
        if (!request.infrared_measurement) {
          response.message = "infrared_measurement must be true when enabling";
          return;
        }
        if (!std::isfinite(request.alarm_threshold_c) ||
            request.alarm_threshold_c < -100.0 || request.alarm_threshold_c > 1000.0) {
          response.message = "alarm_threshold_c must be between -100 and 1000";
          return;
        }
        activate(event, false);
        if (!device->start_with_retry()) {
          response.message = "failed to start thermal camera monitor";
          return;
        }
        if (!device->set_alarm_threshold(request.alarm_threshold_c, &response.message)) {
          device->stop();
          return;
        }
        activate(event, true);
        response.success = true;
        response.enabled = true;
        response.threshold_applied = true;
        response.message = "thermal detection enabled";
      });
}
}  // namespace

class SensorMonitorPlugin final : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& context) override {
    auto& node = context.node();
    register_smoke_monitor(context);
    register_gas_monitor(context, "gas_alarm", "/monitor/gas", "气体监控", "气体检测失败",
                         "气体传感器启动失败，气体监控保持未激活", true);
    register_thermal_monitor(context);
    register_gas_monitor(context, "atmospheric_alarm",
                         node.get_parameter("atmospheric_monitor_prefix").as_string(),
                         "大气传感器监控", "大气环境检测失败",
                         "大气传感器启动失败，监控保持未激活", false);
    register_gas_monitor(context, "ultrahigh_alarm",
                         node.get_parameter("ultrahigh_monitor_prefix").as_string(),
                         "超高频局放传感器监控", "超高频局放检测失败",
                         "超高频局放传感器启动失败，监控保持未激活", false);
    for (const auto* type : {"thermal_alarm", "infrared_alarm"}) {
      context.register_config(type, task_config::parse_thermal, task_config::thermal_config_options());
    }
    context.register_route_validator([](const RouteDef& route) {
      struct MonitorInterval {
        const TaskDef* task;
        size_t end;
        bool has_thresholds;
      };
      std::vector<MonitorInterval> intervals;
      for (size_t index = 0; index < route.waypoints.size(); ++index) {
        for (const auto& task : route.waypoints[index].tasks) {
          if (task.task_type == "acoustic_alarm") {
            try {
              acoustic_task_threshold(task.parameters);
            } catch (const std::exception& error) {
              throw std::invalid_argument("Task " + std::to_string(task.task_id) +
                                          " acoustic thresholds: " + error.what());
            }
          }
          if (task.task_type == "gas_alarm" || task.task_type == "atmospheric_alarm") {
            bool has_thresholds;
            try {
              has_thresholds = static_cast<bool>(task_threshold_request(task.task_type, task.parameters));
            } catch (const std::exception& error) {
              throw std::invalid_argument("Task " + std::to_string(task.task_id) +
                                          " sensor thresholds: " + error.what());
            }
            for (const auto& previous : intervals) {
              if (previous.task->task_type == task.task_type && index <= previous.end &&
                  (task.multi_waypoint || previous.task->multi_waypoint) &&
                  (has_thresholds || previous.has_thresholds)) {
                throw std::invalid_argument("Overlapping tasks share task thresholds: " +
                    std::to_string(previous.task->task_id) + ", " + std::to_string(task.task_id));
              }
            }
            size_t end = index;
            if (task.multi_waypoint) {
              const auto target = std::find_if(route.waypoints.begin(), route.waypoints.end(),
                  [&](const auto& waypoint) { return waypoint.waypoint_id == task.end_waypoint_id; });
              end = target == route.waypoints.end() ? route.waypoints.size() - 1 :
                  static_cast<size_t>(target - route.waypoints.begin());
            }
            intervals.push_back({&task, end, has_thresholds});
          }
          if (task.task_capabilities().uses_standard_alarm_events) {
            RCLCPP_INFO(rclcpp::get_logger("RouteManager"),
                        "解析报警检测任务: type=%s", task.task_type.c_str());
          }
        }
      }
      task_config::validate_thermal_task_overlaps(route);
    });

    auto acoustic = std::make_shared<AcousticMonitor>(context, context.sensor_alarm_hooks());
    MonitorOptions options;
    options.uses_hub_alarm_output = true;
    options.stop_on_charge = true;
    options.error_name = "声纹检测失败";
    context.register_sensor_monitor("acoustic_alarm", std::move(acoustic), std::move(options));
  }
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::SensorMonitorPlugin, inspection_task_hub::ITaskPlugin)
