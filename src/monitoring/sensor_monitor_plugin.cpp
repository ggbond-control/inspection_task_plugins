#include <algorithm>
#include <cmath>
#include <limits>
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
          parameters, rmw_qos_profile_services_default, group_);
    }
    subscription_ = node.create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
        node.get_parameter("acoustic_status_topic").as_string(),
        rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(), std::move(hooks.acoustic_sample));
  }

  bool start(const Event& event, ReportSample) override {
    const bool started = call_trigger_service(logger_, log_, start_, "acoustic_start", acoustic_timeout_);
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
    if (!acoustic_set_parameters_client_) {
      RCLCPP_WARN(logger_, "声纹参数服务客户端未配置，使用节点默认参数");
      return true;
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
    double spl_threshold = 0.0;
    const bool has_lower = event.task_parameters.count("freq_lower") != 0;
    const bool has_upper = event.task_parameters.count("freq_upper") != 0;
    const bool has_threshold = event.task_parameters.count("spl_alarm_threshold_db") != 0;
    if (!get_number("freq_lower", &freq_lower) || !get_number("freq_upper", &freq_upper) ||
        !get_number("spl_alarm_threshold_db", &spl_threshold)) {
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
    if (has_threshold && (spl_threshold < 0.0 || spl_threshold > 200.0)) {
      RCLCPP_WARN(logger_, "声纹参数 spl_alarm_threshold_db 必须在 0 到 200 之间");
      return false;
    }
    if (!has_lower && !has_upper && !has_threshold) return true;

    if (!acoustic_set_parameters_client_->wait_for_service(acoustic_timeout_)) {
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
    if (has_threshold) add_double("spl_alarm_threshold_db", spl_threshold);

    auto future = acoustic_set_parameters_client_->async_send_request(request);
    if (future.wait_for(acoustic_timeout_) != std::future_status::ready) {
      acoustic_set_parameters_client_->remove_pending_request(future);
      RCLCPP_WARN(logger_, "声纹参数服务响应超时");
      return false;
    }
    const auto response = future.get();
    if (!response || response->results.empty()) {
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
                has_threshold ? std::to_string(spl_threshold).c_str() : "default");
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
  auto monitor = std::make_shared<SensorMonitor>(
      [device, activate = hooks.activate, logger, name, start_failure](const Event& event) {
        activate(event, true);
        if (!device->start_with_retry()) {
          activate(event, false);
          RCLCPP_ERROR(logger, "%s", start_failure.c_str());
          return false;
        }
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
      for (const auto& waypoint : route.waypoints) {
        for (const auto& task : waypoint.tasks) {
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
    options.configure = [acoustic, error = context.error_event_callback(),
                         logger = node.get_logger()](const Event& event) {
      if (acoustic->configure_acoustic_monitor(event)) return true;
      RCLCPP_ERROR(logger, "acoustic parameter configuration failed: task_id=%u", event.task_id);
      error(event, "acoustic_alarm.error", "声纹检测失败", "acoustic parameter configuration failed");
      return false;
    };
    context.register_sensor_monitor("acoustic_alarm", std::move(acoustic), std::move(options));
  }
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::SensorMonitorPlugin, inspection_task_hub::ITaskPlugin)
