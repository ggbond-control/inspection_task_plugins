#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <tuple>

#include <inspection_interfaces/msg/sensor_sample.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace {
using namespace std::chrono_literals;
using inspection_interfaces::msg::SensorSample;
using inspection_task_hub::Event;
using inspection_task_hub::IMonitor;
using inspection_task_hub::MonitorSample;
using inspection_task_hub::RouteDef;
using inspection_task_hub::TaskDef;
using Trigger = std_srvs::srv::Trigger;

struct Rule {
  std::string point;
  std::string metric;
  std::string unit;
  std::optional<double> min;
  std::optional<double> max;
};

struct Detection {
  std::string sensor;
  std::vector<Rule> rules;
};

std::optional<double> threshold(const YAML::Node& node) {
  if (!node) return std::nullopt;
  const auto value = node.as<double>();
  if (!std::isfinite(value)) throw std::invalid_argument("sensor_detect threshold must be finite");
  return value;
}

Detection parse_detection(const YAML::Node& data) {
  if (!data || !data.IsMap()) throw std::invalid_argument("sensor_detect requires data");
  Detection result;
  result.sensor = data["sensor_id"].as<std::string>();
  const auto thresholds = data["thresholds"];
  if (!thresholds || !thresholds.IsSequence() || thresholds.size() == 0) {
    throw std::invalid_argument("sensor_detect requires at least one threshold");
  }
  std::set<std::tuple<std::string, std::string, std::string>> seen;
  for (const auto& entry : thresholds) {
    if (!entry.IsMap()) throw std::invalid_argument("sensor_detect threshold must be a mapping");
    for (const auto& field : entry) {
      const auto key = field.first.as<std::string>();
      if (key != "point_id" && key != "metric" && key != "unit" && key != "min" && key != "max") {
        throw std::invalid_argument("Unknown sensor_detect threshold field: " + key);
      }
    }
    Rule rule{entry["point_id"].as<std::string>(""), entry["metric"].as<std::string>(),
              entry["unit"].as<std::string>(), threshold(entry["min"]), threshold(entry["max"])};
    if (rule.metric.empty() || rule.unit.empty() || (!rule.min && !rule.max) ||
        (rule.min && rule.max && *rule.min > *rule.max) ||
        !seen.emplace(rule.point, rule.metric, rule.unit).second) {
      throw std::invalid_argument("Invalid or duplicate sensor_detect threshold: " + rule.metric);
    }
    result.rules.push_back(std::move(rule));
  }
  return result;
}

class SensorDetectMonitor final : public IMonitor {
 public:
  SensorDetectMonitor(rclcpp::Node& node, rclcpp::CallbackGroup::SharedPtr clients,
                      const std::vector<std::string>& ids)
      : node_(node), samples_(node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)) {
    for (const auto& id : ids) {
      if (id.empty() || id.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789_") != std::string::npos) {
        throw std::invalid_argument("Invalid sensor_detect source id: " + id);
      }
      const std::string prefix = "/monitor/" + id;
      endpoints_.try_emplace(id,
          node.create_client<Trigger>(prefix + "/start", rclcpp::ServicesQoS(), clients),
          node.create_client<Trigger>(prefix + "/stop", rclcpp::ServicesQoS(), clients));
    }
  }

  bool has_source(const std::string& sensor) const { return endpoints_.count(sensor) != 0; }

  bool start(const Event& command, ReportSample report) override {
    if (!command.raw_config) return false;
    const auto detection = parse_detection((*command.raw_config)["data"]);
    if (pending_stop_) return false;
    const auto& [start, stop] = endpoints_.at(detection.sensor);
    if (!start->wait_for_service(1s) || !stop->wait_for_service(1s)) return false;
    pending_stop_ = stop;
    if (!call(start)) return false;

    const auto started = node_.now();
    rclcpp::SubscriptionOptions options;
    options.callback_group = samples_;
    auto session = std::make_shared<Session>();
    subscription_ = node_.create_subscription<SensorSample>(
        "/monitor/" + detection.sensor + "/samples", rclcpp::SensorDataQoS(),
        [session, detection, started, report = std::move(report)](const SensorSample& sample) {
          if (sample.sensor_id != detection.sensor ||
              rclcpp::Time(sample.stamp, started.get_clock_type()) <= started) return;
          nlohmann::json measurements = nlohmann::json::array();
          bool alarm = false;
          std::string details;
          for (const auto& rule : detection.rules) {
            const auto matches = [&](const auto& measurement) {
              return measurement.metric == rule.metric && measurement.unit == rule.unit &&
                  (rule.point.empty() || measurement.point_id == rule.point);
            };
            const auto reading = std::find_if(sample.measurements.begin(), sample.measurements.end(), matches);
            if (reading == sample.measurements.end() || !reading->valid || !std::isfinite(reading->value) ||
                std::any_of(std::next(reading), sample.measurements.end(), matches)) return;
            const bool violations = (rule.min && reading->value < *rule.min) ||
                (rule.max && reading->value > *rule.max);
            if (violations) {
              alarm = true;
              if (!details.empty()) details += ", ";
              details += reading->metric + "=" + std::to_string(reading->value) + " " + reading->unit;
            }
            measurements.push_back({{"metric", reading->metric}, {"point_id", reading->point_id},
                                    {"unit", reading->unit}, {"value", reading->value}});
          }
          {
            std::lock_guard<std::mutex> lock(session->mutex);
            if (!session->accepting) return;
            session->property = {{"sensor_id", sample.sensor_id}, {"stamp_sec", sample.stamp.sec},
                                 {"stamp_nanosec", sample.stamp.nanosec}, {"measurements", measurements},
                                 {"sampling", true}};
          }
          report(MonitorSample{sample.sensor_id, alarm ? details : "Sensor sample valid",
                               static_cast<uint8_t>(alarm ? 2 : 0), alarm});
        }, options);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      session_ = std::move(session);
    }
    return true;
  }

  bool stop() override {
    const auto session = current_session();
    if (session) {
      std::lock_guard<std::mutex> lock(session->mutex);
      session->accepting = false;
    }
    subscription_.reset();
    if (!pending_stop_) return true;
    if (!pending_stop_->wait_for_service(1s) || !call(pending_stop_)) return false;
    pending_stop_.reset();
    if (session) {
      std::lock_guard<std::mutex> lock(session->mutex);
      if (!session->property.empty()) session->property["sampling"] = false;
    }
    return true;
  }

  std::string property() const {
    const auto session = current_session();
    if (!session) return {};
    std::lock_guard<std::mutex> lock(session->mutex);
    return session->property.empty() ? std::string{} : session->property.dump();
  }

 private:
  using Client = rclcpp::Client<Trigger>::SharedPtr;
  struct Session {
    std::mutex mutex;
    bool accepting{true};
    nlohmann::json property;
  };

  std::shared_ptr<Session> current_session() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return session_;
  }

  bool call(const Client& client) const {
    auto pending = client->async_send_request(std::make_shared<Trigger::Request>());
    if (pending.wait_for(15s) != std::future_status::ready) {
      client->remove_pending_request(pending);
      RCLCPP_WARN(node_.get_logger(), "Sensor service timed out: %s", client->get_service_name());
      return false;
    }
    const auto response = pending.get();
    if (!response->success) {
      RCLCPP_WARN(node_.get_logger(), "%s: %s", client->get_service_name(), response->message.c_str());
    }
    return response->success;
  }

  rclcpp::Node& node_;
  rclcpp::CallbackGroup::SharedPtr samples_;
  std::map<std::string, std::pair<Client, Client>> endpoints_;
  Client pending_stop_;
  rclcpp::Subscription<SensorSample>::SharedPtr subscription_;
  mutable std::mutex mutex_;
  std::shared_ptr<Session> session_;
};

// The legacy monitor can hold a device across waypoints. Single-point tasks
// already serialize their start and stop in TaskHub.
void validate_owned_intervals(const RouteDef& route) {
  const auto& waypoints = route.waypoints;
  for (std::size_t i = 0; i < waypoints.size(); ++i) {
    for (const auto& legacy : waypoints[i].tasks) {
      if (!legacy.multi_waypoint || (legacy.task_type != "gas_alarm" &&
          legacy.task_type != "atmospheric_alarm" && legacy.task_type != "acoustic_alarm")) continue;
      const auto target = std::find_if(waypoints.begin() + i, waypoints.end(), [&](const auto& waypoint) {
        return waypoint.waypoint_id == legacy.end_waypoint_id;
      });
      for (auto current = waypoints.begin() + i; current != waypoints.end(); ++current) {
        for (const auto& task : current->tasks) {
          if (task.task_type == "sensor_detect" && task.raw_config &&
              parse_detection((*task.raw_config)["data"]).sensor + "_alarm" == legacy.task_type) {
            throw std::invalid_argument("sensor_detect overlaps active " + legacy.task_type);
          }
        }
        if (current == target) break;
      }
    }
  }
}

}  // namespace

class SensorDetectPlugin final : public inspection_task_hub::ITaskPlugin {
 public:
  void initialize(inspection_task_hub::TaskPluginContext& context) override {
    auto& node = context.node();
    const auto ids = node.declare_parameter<std::vector<std::string>>(
        "sensor_detect.source_ids", {"gas", "atmospheric", "acoustic"});
    auto monitor = std::make_shared<SensorDetectMonitor>(node, context.reentrant_callback_group(), ids);
    inspection_task_hub::TaskConfigOptions options;
    options.consumes_data = true;
    options.supports_multi_waypoint = false;
    context.register_config("sensor_detect", [monitor](TaskDef&, const YAML::Node&, const YAML::Node& data) {
      const auto config = parse_detection(data);
      if (!monitor->has_source(config.sensor)) {
        throw std::invalid_argument("Unknown sensor_detect source: " + config.sensor);
      }
    }, std::move(options));
    context.register_route_validator(validate_owned_intervals);
    context.register_sensor_monitor("sensor_detect", monitor, {});
    context.register_property("sensor_detect", [monitor]() { return monitor->property(); });
  }
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::SensorDetectPlugin, inspection_task_hub::ITaskPlugin)
