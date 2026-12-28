#include "monitoring/generic_sensor_plugin.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <future>
#include <set>
#include <stdexcept>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>

#include "plugins/trigger_service.hpp"

namespace inspection_task_plugins {
namespace {

namespace hub = inspection_task_hub;
using Status = diagnostic_msgs::msg::DiagnosticStatus;

std::string require_non_empty_string(const nlohmann::json& obj, const char* key,
                                     const std::string& ctx) {
  const auto it = obj.find(key);
  if (it == obj.end() || !it->is_string()) {
    throw std::invalid_argument(ctx + " requires string field '" + key + "'");
  }
  const auto value = it->get<std::string>();
  if (value.empty()) {
    throw std::invalid_argument(ctx + " field '" + key + "' must be non-empty");
  }
  return value;
}

std::string optional_string(const nlohmann::json& obj, const char* key,
                            const std::string& default_value, const std::string& ctx) {
  const auto it = obj.find(key);
  if (it == obj.end()) return default_value;
  if (!it->is_string()) {
    throw std::invalid_argument(ctx + " field '" + key + "' must be a string");
  }
  return it->get<std::string>();
}

uint8_t parse_alarm_level_json(const nlohmann::json& obj, const char* key,
                               uint8_t default_value, const std::string& ctx) {
  const auto it = obj.find(key);
  if (it == obj.end()) return default_value;
  if (!it->is_number_integer() || it->is_boolean()) {
    throw std::invalid_argument(ctx + " field '" + key + "' must be integer 1 or 2");
  }
  const int64_t raw = it->get<int64_t>();
  if (raw != Status::WARN && raw != Status::ERROR) {
    throw std::invalid_argument(ctx + " field '" + key + "' must be 1 or 2");
  }
  return static_cast<uint8_t>(raw);
}

uint8_t parse_alarm_level_yaml(const YAML::Node& data, uint8_t default_value,
                               const std::string& ctx) {
  const auto node = data["alarm_level"];
  if (!node || node.IsNull()) return default_value;
  if (!node.IsScalar()) {
    throw std::invalid_argument(ctx + " data.alarm_level must be 1 or 2");
  }
  const auto text = node.Scalar();
  int value = 0;
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value);
  if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
      (value != Status::WARN && value != Status::ERROR)) {
    throw std::invalid_argument(ctx + " data.alarm_level must be 1 or 2");
  }
  return static_cast<uint8_t>(value);
}

void validate_generic_config(const YAML::Node& data, bool require_target,
                             const std::string& ctx) {
  if (!data || data.IsNull()) {
    if (require_target) {
      throw std::invalid_argument(ctx + " requires data.sensor_id or data.prefix");
    }
    return;
  }
  if (!data.IsMap()) {
    throw std::invalid_argument(ctx + " data must be a YAML map");
  }
  if (require_target) {
    std::string sensor_id;
    std::string prefix;
    if (const auto node = data["sensor_id"]; node && !node.IsNull()) {
      if (!node.IsScalar()) {
        throw std::invalid_argument(ctx + " data.sensor_id must be a string");
      }
      sensor_id = node.as<std::string>();
    }
    if (const auto node = data["prefix"]; node && !node.IsNull()) {
      if (!node.IsScalar()) {
        throw std::invalid_argument(ctx + " data.prefix must be a string");
      }
      prefix = normalize_sensor_prefix(node.as<std::string>());
    }
    if (sensor_id.empty() && prefix.empty()) {
      throw std::invalid_argument(ctx + " requires non-empty data.sensor_id or data.prefix");
    }
  }
  (void)parse_alarm_level_yaml(data, Status::ERROR, ctx);
  // data.config (map/sequence/scalar) and data.thresholds are accepted as-is.
}

nlohmann::json scalar_to_json(const YAML::Node& node) {
  const auto& text = node.Scalar();
  const auto& tag = node.Tag();
  if (tag == "!" || tag == "tag:yaml.org,2002:str") {
    return text;
  }
  if (tag == "tag:yaml.org,2002:null" || text == "null" || text == "~" || text == "Null" ||
      text == "NULL") {
    return nullptr;
  }
  if (text == "true" || text == "True" || text == "TRUE") return true;
  if (text == "false" || text == "False" || text == "FALSE") return false;
  if (!text.empty()) {
    int64_t signed_val = 0;
    const auto sres = std::from_chars(text.data(), text.data() + text.size(), signed_val);
    if (sres.ec == std::errc{} && sres.ptr == text.data() + text.size()) {
      return signed_val;
    }
    uint64_t unsigned_val = 0;
    const auto ures = std::from_chars(text.data(), text.data() + text.size(), unsigned_val);
    if (ures.ec == std::errc{} && ures.ptr == text.data() + text.size()) {
      return unsigned_val;
    }
    char* end = nullptr;
    const double dval = std::strtod(text.c_str(), &end);
    if (end == text.c_str() + text.size() && std::isfinite(dval)) {
      return dval;
    }
  }
  return text;
}

std::string derive_sensor_name(const std::string& prefix) {
  const auto slash = prefix.find_last_of('/');
  if (slash == std::string::npos || slash + 1 >= prefix.size()) return prefix;
  return prefix.substr(slash + 1);
}

bool evaluate_alarm(const Status& status, uint8_t alarm_level) {
  for (const auto& kv : status.values) {
    if (kv.key == "alarm_active") {
      if (kv.value == "true") return true;
      if (kv.value == "false") return false;
    }
  }
  return status.level >= alarm_level;
}

}  // namespace

std::string normalize_sensor_prefix(const std::string& prefix) {
  std::string out = prefix;
  while (!out.empty() && out.back() == '/') {
    out.pop_back();
  }
  return out;
}

nlohmann::json yaml_to_json(const YAML::Node& node) {
  if (!node || node.IsNull()) return nullptr;
  switch (node.Type()) {
    case YAML::NodeType::Scalar:
      return scalar_to_json(node);
    case YAML::NodeType::Sequence: {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& item : node) {
        arr.push_back(yaml_to_json(item));
      }
      return arr;
    }
    case YAML::NodeType::Map: {
      nlohmann::json obj = nlohmann::json::object();
      for (const auto& entry : node) {
        obj[entry.first.as<std::string>()] = yaml_to_json(entry.second);
      }
      return obj;
    }
    case YAML::NodeType::Undefined:
    case YAML::NodeType::Null:
      return nullptr;
  }
  return nullptr;
}

std::vector<GenericSensorSpec> parse_generic_sensors_json(const std::string& json_text) {
  nlohmann::json parsed;
  try {
    parsed = nlohmann::json::parse(json_text);
  } catch (const nlohmann::json::exception& error) {
    throw std::invalid_argument(std::string("generic_sensors_json is invalid JSON: ") +
                                error.what());
  }
  if (!parsed.is_array()) {
    throw std::invalid_argument("generic_sensors_json must be a JSON array");
  }

  std::vector<GenericSensorSpec> specs;
  std::set<std::string> seen_ids;
  std::set<std::string> seen_task_types;

  for (size_t index = 0; index < parsed.size(); ++index) {
    const auto& entry = parsed[index];
    const auto ctx = "generic_sensors_json[" + std::to_string(index) + "]";
    if (!entry.is_object()) {
      throw std::invalid_argument(ctx + " must be a JSON object");
    }

    GenericSensorSpec spec;
    spec.id = require_non_empty_string(entry, "id", ctx);
    if (!seen_ids.insert(spec.id).second) {
      throw std::invalid_argument(ctx + " duplicate sensor id: " + spec.id);
    }

    spec.name = optional_string(entry, "name", spec.id, ctx);
    if (spec.name.empty()) spec.name = spec.id;

    spec.prefix = normalize_sensor_prefix(
        optional_string(entry, "prefix", "/monitor/" + spec.id, ctx));
    if (spec.prefix.empty()) {
      throw std::invalid_argument(ctx + " field 'prefix' must be non-empty");
    }

    spec.property_key = optional_string(entry, "property_key", spec.id, ctx);
    spec.task_type = optional_string(entry, "task_type", "", ctx);
    if (!spec.task_type.empty() && spec.task_type != "sensor_monitor") {
      if (!seen_task_types.insert(spec.task_type).second) {
        throw std::invalid_argument(ctx + " duplicate task_type: " + spec.task_type);
      }
    }

    spec.alarm_level = parse_alarm_level_json(entry, "alarm_level", Status::ERROR, ctx);

    if (const auto it = entry.find("property_timeout_sec"); it != entry.end()) {
      if (!it->is_number() || it->is_boolean()) {
        throw std::invalid_argument(ctx + " field 'property_timeout_sec' must be a number");
      }
      spec.property_timeout_sec = it->get<double>();
      if (!std::isfinite(spec.property_timeout_sec) || spec.property_timeout_sec <= 0.0) {
        throw std::invalid_argument(ctx + " field 'property_timeout_sec' must be > 0");
      }
    }

    spec.offline_property_json = optional_string(entry, "offline_property_json", "", ctx);
    if (!spec.offline_property_json.empty() &&
        !nlohmann::json::accept(spec.offline_property_json)) {
      throw std::invalid_argument(ctx + " field 'offline_property_json' must be valid JSON");
    }

    if (const auto it = entry.find("register_health"); it != entry.end()) {
      if (!it->is_boolean()) {
        throw std::invalid_argument(ctx + " field 'register_health' must be a boolean");
      }
      spec.register_health = it->get<bool>();
    }

    if (const auto it = entry.find("requires_rearm"); it != entry.end()) {
      if (!it->is_boolean()) {
        throw std::invalid_argument(ctx + " field 'requires_rearm' must be a boolean");
      }
      spec.requires_rearm = it->get<bool>();
    }

    if (const auto it = entry.find("require_descriptor"); it != entry.end()) {
      if (!it->is_boolean()) {
        throw std::invalid_argument(ctx + " field 'require_descriptor' must be a boolean");
      }
      spec.require_descriptor = it->get<bool>();
    }

    specs.push_back(std::move(spec));
  }
  return specs;
}

GenericSensorMonitor::GenericSensorMonitor(
    rclcpp::Node& node,
    rclcpp::CallbackGroup::SharedPtr callback_group,
    hub::TaskPluginContext::LogEvent log_event,
    std::chrono::milliseconds service_timeout,
    std::map<std::string, GenericSensorSpec> sensors,
    std::optional<GenericSensorSpec> fixed_sensor,
    std::map<std::string, std::shared_ptr<DescriptorState>> descriptors)
    : node_(node),
      logger_(node.get_logger()),
      group_(std::move(callback_group)),
      log_(log_event ? std::move(log_event)
                     : hub::TaskPluginContext::LogEvent([](const std::string&, const std::string&) {})),
      service_timeout_(service_timeout),
      sensors_(std::move(sensors)),
      fixed_sensor_(std::move(fixed_sensor)),
      descriptors_(std::move(descriptors)) {}

rclcpp::Client<GenericSensorMonitor::Trigger>::SharedPtr
GenericSensorMonitor::get_trigger_client(const std::string& service_name) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& client = trigger_clients_[service_name];
  if (!client) {
    client = node_.create_client<Trigger>(service_name, rclcpp::ServicesQoS(), group_);
  }
  return client;
}

rclcpp::Client<GenericSensorMonitor::SetParameters>::SharedPtr
GenericSensorMonitor::get_params_client(const std::string& service_name) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& client = param_clients_[service_name];
  if (!client) {
    client = node_.create_client<SetParameters>(service_name, rclcpp::ServicesQoS(), group_);
  }
  return client;
}

bool GenericSensorMonitor::set_parameter(const std::string& prefix,
                                         const rcl_interfaces::msg::Parameter& parameter,
                                         bool log_as_error) {
  const auto service_name = prefix + "/set_parameters";
  auto client = get_params_client(service_name);
  if (!client || !client->wait_for_service(service_timeout_)) {
    if (log_as_error) {
      RCLCPP_ERROR(logger_, "Generic sensor parameter service unavailable: %s", service_name.c_str());
    } else {
      RCLCPP_WARN(logger_, "Generic sensor parameter service unavailable: %s", service_name.c_str());
    }
    return false;
  }

  auto request = std::make_shared<SetParameters::Request>();
  request->parameters.push_back(parameter);
  auto future = client->async_send_request(request);
  if (future.wait_for(service_timeout_) != std::future_status::ready) {
    client->remove_pending_request(future);
    if (log_as_error) {
      RCLCPP_ERROR(logger_, "Generic sensor parameter call timed out: %s (%s)",
                   service_name.c_str(), parameter.name.c_str());
    } else {
      RCLCPP_WARN(logger_, "Generic sensor parameter call timed out: %s (%s)",
                  service_name.c_str(), parameter.name.c_str());
    }
    return false;
  }

  const auto response = future.get();
  if (!response || response->results.size() != 1 || !response->results[0].successful) {
    const std::string reason =
        (response && !response->results.empty()) ? response->results[0].reason : "empty response";
    if (log_as_error) {
      RCLCPP_ERROR(logger_, "Generic sensor parameter %s rejected on %s: %s",
                   parameter.name.c_str(), service_name.c_str(), reason.c_str());
    } else {
      RCLCPP_WARN(logger_, "Generic sensor parameter %s rejected on %s: %s",
                  parameter.name.c_str(), service_name.c_str(), reason.c_str());
    }
    return false;
  }
  return true;
}

bool GenericSensorMonitor::start(const hub::Event& command, ReportSample report) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_prefix_.empty()) {
      RCLCPP_WARN(logger_, "Generic sensor monitor already active on %s", active_prefix_.c_str());
      return false;
    }
  }

  std::string sensor_id;
  std::string prefix;
  uint8_t alarm_level = Status::ERROR;

  if (fixed_sensor_) {
    sensor_id = fixed_sensor_->id;
    prefix = fixed_sensor_->prefix;
    alarm_level = fixed_sensor_->alarm_level;
  }

  YAML::Node data;
  if (command.raw_config && command.raw_config->IsMap()) {
    data = (*command.raw_config)["data"];
  }

  if (data && data.IsMap()) {
    if (!fixed_sensor_) {
      if (const auto id_node = data["sensor_id"]; id_node && !id_node.IsNull() && id_node.IsScalar()) {
        sensor_id = id_node.as<std::string>();
        const auto it = sensors_.find(sensor_id);
        if (it != sensors_.end()) {
          prefix = it->second.prefix;
          alarm_level = it->second.alarm_level;
        }
      }
      if (const auto prefix_node = data["prefix"];
          prefix_node && !prefix_node.IsNull() && prefix_node.IsScalar()) {
        const auto override_prefix = normalize_sensor_prefix(prefix_node.as<std::string>());
        if (!override_prefix.empty()) {
          prefix = override_prefix;
        }
      }
    }
    try {
      alarm_level = parse_alarm_level_yaml(data, alarm_level, "sensor_monitor");
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger_, "Invalid alarm_level for sensor monitor: %s", error.what());
      return false;
    }
  }

  if (prefix.empty()) {
    RCLCPP_ERROR(logger_, "Cannot resolve prefix for generic sensor monitor (sensor_id='%s')",
                 sensor_id.c_str());
    return false;
  }
  if (sensor_id.empty()) {
    sensor_id = derive_sensor_name(prefix);
  }

  YAML::Node task_cfg;
  if (data && data.IsMap()) {
    if (const auto cfg = data["config"]; cfg && cfg.IsDefined() && !cfg.IsNull()) {
      task_cfg = cfg;
    } else if (const auto thr = data["thresholds"]; thr && thr.IsDefined() && !thr.IsNull()) {
      task_cfg = thr;
    }
  }
  const bool has_task_config = task_cfg && task_cfg.IsDefined() && !task_cfg.IsNull();

  bool require_descriptor = false;
  if (fixed_sensor_) {
    require_descriptor = fixed_sensor_->require_descriptor;
  } else if (const auto spec_it = sensors_.find(sensor_id); spec_it != sensors_.end()) {
    require_descriptor = spec_it->second.require_descriptor;
  }

  if (const auto desc_it = descriptors_.find(sensor_id); desc_it != descriptors_.end() && desc_it->second) {
    const auto& desc_state = desc_it->second;
    bool received = false;
    bool valid = false;
    std::string error;
    inspection_sensor_sdk::DescriptorValidationResult info;

    if (require_descriptor) {
      const auto wait_timeout = std::min(service_timeout_, std::chrono::milliseconds(2000));
      std::unique_lock<std::mutex> lock(desc_state->mutex);
      if (!desc_state->received) {
        desc_state->cv.wait_for(lock, wait_timeout, [&] { return desc_state->received; });
      }
      received = desc_state->received;
      valid = desc_state->valid;
      error = desc_state->error;
      info = desc_state->info;
      lock.unlock();

      if (!received) {
        const std::string reason = "missing descriptor on " + prefix + "/descriptor";
        RCLCPP_ERROR(logger_, "Sensor contract check failed for '%s': %s",
                     sensor_id.c_str(), reason.c_str());
        log_("sensor_contract_error", sensor_id + ": " + reason);
        return false;
      }
      if (!valid) {
        const std::string reason = error.empty() ? "invalid descriptor" : error;
        RCLCPP_ERROR(logger_, "Sensor contract check failed for '%s': %s",
                     sensor_id.c_str(), reason.c_str());
        log_("sensor_contract_error", sensor_id + ": " + reason);
        return false;
      }
      if (has_task_config && !info.capabilities.configure) {
        const std::string reason =
            "task specifies config/thresholds but descriptor does not advertise 'configure' capability";
        RCLCPP_ERROR(logger_, "Sensor contract check failed for '%s': %s",
                     sensor_id.c_str(), reason.c_str());
        log_("sensor_contract_error", sensor_id + ": " + reason);
        return false;
      }
    } else {
      std::lock_guard<std::mutex> lock(desc_state->mutex);
      received = desc_state->received;
      valid = desc_state->valid;
      error = desc_state->error;
      if (!received) {
        RCLCPP_WARN(logger_,
                    "Sensor '%s' has no descriptor on %s/descriptor (require_descriptor=false); proceeding",
                    sensor_id.c_str(), prefix.c_str());
      } else if (!valid) {
        RCLCPP_WARN(logger_,
                    "Sensor '%s' has invalid descriptor on %s/descriptor (%s) (require_descriptor=false); proceeding",
                    sensor_id.c_str(), prefix.c_str(), error.c_str());
      }
    }
  }

  const auto start_client = get_trigger_client(prefix + "/start");
  if (!hub::call_trigger_service(logger_, log_, start_client, prefix + "/start", service_timeout_)) {
    return false;
  }

  bool config_applied = false;
  if (has_task_config) {
    std::string config_json;
    try {
      config_json = yaml_to_json(task_cfg).dump();
    } catch (const std::exception& error) {
      RCLCPP_ERROR(logger_, "Failed to serialize task config for %s: %s",
                   prefix.c_str(), error.what());
      const auto stop_client = get_trigger_client(prefix + "/stop");
      (void)hub::call_trigger_service(logger_, log_, stop_client, prefix + "/stop",
                                      service_timeout_);
      return false;
    }

    rcl_interfaces::msg::Parameter param;
    param.name = "task_config_json";
    param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    param.value.string_value = std::move(config_json);
    if (!set_parameter(prefix, param, true)) {
      const auto stop_client = get_trigger_client(prefix + "/stop");
      (void)hub::call_trigger_service(logger_, log_, stop_client, prefix + "/stop",
                                      service_timeout_);
      return false;
    }
    config_applied = true;
  }

  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group_;
  auto subscription = node_.create_subscription<Status>(
      prefix + "/status",
      rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      [report = std::move(report), sensor_id, alarm_level](Status::ConstSharedPtr status) {
        if (status->level < Status::STALE && report) {
          const bool alarm = evaluate_alarm(*status, alarm_level);
          report({status->name.empty() ? sensor_id : status->name,
                  status->message, status->level, alarm});
        }
      },
      sub_options);

  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_prefix_ = prefix;
    config_applied_ = config_applied;
    subscription_ = std::move(subscription);
  }
  return true;
}

bool GenericSensorMonitor::stop() {
  std::string prefix;
  bool config_applied = false;
  rclcpp::Subscription<Status>::SharedPtr sub;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    sub = std::move(subscription_);
    prefix = std::move(active_prefix_);
    config_applied = config_applied_;
    active_prefix_.clear();
    config_applied_ = false;
  }
  sub.reset();

  if (prefix.empty()) {
    return true;
  }

  if (config_applied) {
    rcl_interfaces::msg::Parameter restore;
    restore.name = "restore_defaults";
    restore.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
    restore.value.bool_value = true;
    (void)set_parameter(prefix, restore, false);
  }

  const auto stop_client = get_trigger_client(prefix + "/stop");
  return hub::call_trigger_service(logger_, log_, stop_client, prefix + "/stop", service_timeout_);
}

void GenericSensorPlugin::initialize(hub::TaskPluginContext& context) {
  auto& node = context.node();
  if (!node.has_parameter("generic_sensors_json")) {
    node.declare_parameter<std::string>("generic_sensors_json", "[]");
  }
  const auto specs_json = node.get_parameter("generic_sensors_json").as_string();
  const auto specs = parse_generic_sensors_json(specs_json);

  double timeout_sec = 5.0;
  if (node.has_parameter("trigger_service_timeout_seconds")) {
    timeout_sec = node.get_parameter("trigger_service_timeout_seconds").as_double();
  }
  const auto service_timeout =
      std::chrono::milliseconds(static_cast<int64_t>(std::max(0.1, timeout_sec) * 1000.0));

  auto group = context.reentrant_callback_group();
  auto log = context.log_event_callback();
  const auto health = context.health_hooks();
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

  const auto descriptor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  rclcpp::SubscriptionOptions desc_sub_options;
  desc_sub_options.callback_group = group;

  std::map<std::string, GenericSensorSpec> sensor_map;
  std::map<std::string, std::shared_ptr<DescriptorState>> descriptor_map;
  for (const auto& spec : specs) {
    sensor_map.emplace(spec.id, spec);

    auto desc_state = std::make_shared<DescriptorState>();
    descriptor_states_.push_back(desc_state);
    descriptor_map.emplace(spec.id, desc_state);

    std::shared_ptr<HealthState> health_state;
    if (spec.register_health) {
      health_state = std::make_shared<HealthState>();
      health_states_.push_back(health_state);
    }

    const auto logger = node.get_logger();
    const auto desc_topic = spec.prefix + "/descriptor";
    descriptor_subscriptions_.push_back(node.create_subscription<std_msgs::msg::String>(
        desc_topic, descriptor_qos,
        [desc_state, health_state, logger, desc_topic,
         id = spec.id, prefix = spec.prefix,
         require_properties = !spec.property_key.empty(),
         register_health = spec.register_health,
         require_descriptor = spec.require_descriptor,
         report = health.report_module_health](const std_msgs::msg::String& msg) {
          const auto result = inspection_sensor_sdk::parse_and_validate_descriptor(
              msg.data, id, prefix, require_properties, false);
          if (!result.ok) {
            RCLCPP_ERROR(logger, "Invalid descriptor for sensor '%s' on %s: %s",
                         id.c_str(), desc_topic.c_str(), result.error.c_str());
          }
          {
            std::lock_guard<std::mutex> lock(desc_state->mutex);
            desc_state->received = true;
            desc_state->valid = result.ok;
            desc_state->error = result.ok ? std::string{} : result.error;
            desc_state->info = result;
          }
          desc_state->cv.notify_all();

          if (register_health && require_descriptor && report) {
            if (!result.ok) {
              report(id, false);
            } else if (health_state) {
              bool has_status = false;
              bool status_healthy = false;
              {
                std::lock_guard<std::mutex> lock(health_state->mutex);
                has_status = health_state->has_status;
                status_healthy = health_state->status_healthy;
              }
              if (has_status) {
                report(id, status_healthy);
              }
            }
          }
        },
        desc_sub_options));

    if (!spec.property_key.empty()) {
      auto entry = std::make_shared<PropertyEntry>();
      entry->timeout = std::chrono::duration<double>(spec.property_timeout_sec);
      entry->offline_json = spec.offline_property_json;
      property_entries_.push_back(entry);

      const auto clock = node.get_clock();
      const auto topic = spec.prefix + "/properties";
      property_subscriptions_.push_back(node.create_subscription<std_msgs::msg::String>(
          topic, qos, [entry, logger, clock, topic](const std_msgs::msg::String& msg) {
            if (!nlohmann::json::accept(msg.data)) {
              RCLCPP_WARN_THROTTLE(logger, *clock, 5000,
                                   "Invalid JSON payload on %s", topic.c_str());
              return;
            }
            std::lock_guard<std::mutex> lock(entry->mutex);
            entry->value = msg.data;
            entry->updated = std::chrono::steady_clock::now();
            entry->has_value = true;
          }));

      context.register_property(spec.property_key, [entry]() {
        std::lock_guard<std::mutex> lock(entry->mutex);
        if (entry->has_value && (std::chrono::steady_clock::now() - entry->updated) < entry->timeout) {
          return entry->value;
        }
        return entry->offline_json;
      });
    }

    if (spec.register_health) {
      const auto topic = spec.prefix + "/status";
      health_subscriptions_.push_back(node.create_subscription<Status>(
          topic, qos,
          [desc_state, health_state, report = health.report_module_health,
           id = spec.id, require_descriptor = spec.require_descriptor](const Status& status) {
            const bool status_healthy = status.level < Status::ERROR;
            if (health_state) {
              std::lock_guard<std::mutex> lock(health_state->mutex);
              health_state->has_status = true;
              health_state->status_healthy = status_healthy;
            }
            if (report) {
              bool descriptor_ok = true;
              if (require_descriptor) {
                std::lock_guard<std::mutex> lock(desc_state->mutex);
                descriptor_ok = desc_state->valid;
              }
              report(id, status_healthy && descriptor_ok);
            }
          }));
      if (health.register_module) {
        health.register_module(spec.id);
      }
    }

    if (!spec.task_type.empty() && spec.task_type != "sensor_monitor") {
      auto alias_monitor = std::make_shared<GenericSensorMonitor>(
          node, group, log, service_timeout, sensor_map, spec, descriptor_map);
      hub::TaskConfigOptions options;
      options.consumes_data = true;
      context.register_config(
          spec.task_type,
          [type = spec.task_type](hub::TaskDef&, const YAML::Node&, const YAML::Node& data) {
            validate_generic_config(data, false, type);
          },
          std::move(options));
      context.register_monitor(spec.task_type, std::move(alias_monitor), spec.requires_rearm);
    }
  }

  auto generic_monitor = std::make_shared<GenericSensorMonitor>(
      node, group, log, service_timeout, std::move(sensor_map), std::nullopt,
      std::move(descriptor_map));
  hub::TaskConfigOptions options;
  options.consumes_data = true;
  context.register_config(
      "sensor_monitor",
      [](hub::TaskDef&, const YAML::Node&, const YAML::Node& data) {
        validate_generic_config(data, true, "sensor_monitor");
      },
      std::move(options));
  context.register_monitor("sensor_monitor", std::move(generic_monitor), true);
}

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::GenericSensorPlugin, inspection_task_hub::ITaskPlugin)
