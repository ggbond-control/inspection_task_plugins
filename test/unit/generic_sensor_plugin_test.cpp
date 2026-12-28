#include "monitoring/generic_sensor_plugin.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace {

namespace hub = inspection_task_hub;
using namespace std::chrono_literals;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Trigger = std_srvs::srv::Trigger;
using SetParameters = rcl_interfaces::srv::SetParameters;

class FakeContext final : public hub::TaskPluginContext {
 public:
  explicit FakeContext(rclcpp::Node& node) : node_(node) {}

  struct MonitorEntry {
    std::shared_ptr<hub::IMonitor> monitor;
    bool requires_rearm = true;
  };

  struct ConfigEntry {
    hub::TaskConfigParserRegistry::Parser parser;
    hub::TaskConfigOptions options;
  };

  std::map<std::string, MonitorEntry> monitors;
  std::map<std::string, ConfigEntry> configs;
  std::map<std::string, PropertyProvider> properties;
  std::vector<std::string> registered_health_modules;
  std::mutex health_mutex;
  std::vector<std::pair<std::string, bool>> health_reports;

  rclcpp::Node& node() override { return node_; }
  TaskResult task_result_callback() override { return {}; }
  LogEvent log_event_callback() override { return [](const std::string&, const std::string&) {}; }
  ActionEvent action_event_callback() override { return {}; }
  ErrorEvent error_event_callback() override { return {}; }
  void register_failure_fallback(hub::TaskConfigParserRegistry::FailureFallback) override {}
  void register_route_config(const std::string&, hub::RouteConfigOptions) override {}
  void register_route_preparer(hub::TaskConfigParserRegistry::RoutePreparer) override {}
  void register_route_validator(std::function<void(const hub::RouteDef&)>) override {}
  void register_config(const std::string& type, hub::TaskConfigParserRegistry::Parser parser,
                       hub::TaskConfigOptions options) override {
    configs.emplace(type, ConfigEntry{std::move(parser), std::move(options)});
  }
  void register_executor(hub::ITaskExecutor&) override {}
  void register_monitor(const std::string& type, std::shared_ptr<hub::IMonitor> monitor,
                        bool requires_rearm) override {
    monitors.emplace(type, MonitorEntry{std::move(monitor), requires_rearm});
  }
  void register_property(std::string field, PropertyProvider provider) override {
    properties.emplace(std::move(field), std::move(provider));
  }
  SensorAlarmHooks sensor_alarm_hooks() override { return {}; }
  void register_sensor_monitor(const std::string&, std::shared_ptr<hub::IMonitor>,
                               hub::MonitorOptions) override {}
  void register_thermal_detection_control(ThermalDetectionControl) override {}
  MediaTaskHooks media_task_hooks() override { return {}; }
  MediaEventHooks media_event_hooks() override { return {}; }
  void register_media_hooks(AlarmSnapshotHooks, MediaLifecycleHooks) override {}
  RouteCommandHooks route_command_hooks() override { return {}; }
  NavigationStatus navigation_status_callback() override { return {}; }
  InspectionReportHooks inspection_report_hooks() override { return {}; }
  void register_alarm_light(hub::AlarmLightOutput) override {}
  ActiveGoalHooks active_goal_hooks() override { return {}; }
  GimbalHooks gimbal_hooks() override { return {}; }
  HealthHooks health_hooks() override {
    HealthHooks hooks;
    hooks.register_module = [this](const std::string& id) {
      registered_health_modules.push_back(id);
    };
    hooks.report_module_health = [this](const std::string& id, bool ok) {
      std::lock_guard<std::mutex> lock(health_mutex);
      health_reports.emplace_back(id, ok);
    };
    return hooks;
  }
  void register_event_log(const std::string&) override {}

 private:
  rclcpp::Node& node_;
};

TEST(GenericSensorSpecParseTest, ParsesValidAndAppliesDefaults) {
  const std::string json = R"([
    {"id": "dust"},
    {
      "id": "noise",
      "name": "Noise Sensor",
      "prefix": "/custom/noise///",
      "property_key": "noise_prop",
      "task_type": "noise_alarm",
      "alarm_level": 1,
      "property_timeout_sec": 3.5,
      "offline_property_json": "{\"online\":false}",
      "register_health": true,
      "requires_rearm": false
    },
    {"id": "silent", "property_key": ""}
  ])";

  const auto specs = parse_generic_sensors_json(json);
  ASSERT_EQ(specs.size(), 3U);

  EXPECT_EQ(specs[0].id, "dust");
  EXPECT_EQ(specs[0].name, "dust");
  EXPECT_EQ(specs[0].prefix, "/monitor/dust");
  EXPECT_EQ(specs[0].property_key, "dust");
  EXPECT_EQ(specs[0].task_type, "");
  EXPECT_EQ(specs[0].alarm_level, Status::ERROR);
  EXPECT_DOUBLE_EQ(specs[0].property_timeout_sec, 15.0);
  EXPECT_EQ(specs[0].offline_property_json, "");
  EXPECT_FALSE(specs[0].register_health);
  EXPECT_TRUE(specs[0].requires_rearm);

  EXPECT_EQ(specs[1].id, "noise");
  EXPECT_EQ(specs[1].name, "Noise Sensor");
  EXPECT_EQ(specs[1].prefix, "/custom/noise");
  EXPECT_EQ(specs[1].property_key, "noise_prop");
  EXPECT_EQ(specs[1].task_type, "noise_alarm");
  EXPECT_EQ(specs[1].alarm_level, Status::WARN);
  EXPECT_DOUBLE_EQ(specs[1].property_timeout_sec, 3.5);
  EXPECT_EQ(specs[1].offline_property_json, R"({"online":false})");
  EXPECT_TRUE(specs[1].register_health);
  EXPECT_FALSE(specs[1].requires_rearm);

  EXPECT_EQ(specs[2].property_key, "");
}

TEST(GenericSensorSpecParseTest, RejectsInvalidSpecs) {
  EXPECT_THROW(parse_generic_sensors_json("{not json"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json("{}"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json("[123]"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":""}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a"},{"id":"a"}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","prefix":"/"}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","alarm_level":0}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","alarm_level":3}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","alarm_level":"2"}])"), std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","property_timeout_sec":0}])"),
               std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(R"([{"id":"a","offline_property_json":"bad"}])"),
               std::invalid_argument);
  EXPECT_THROW(parse_generic_sensors_json(
                   R"([{"id":"a","task_type":"x_alarm"},{"id":"b","task_type":"x_alarm"}])"),
               std::invalid_argument);
}

class GenericSensorPluginRosTest : public testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("generic_sensor_test_node");
    server_node_ = std::make_shared<rclcpp::Node>("generic_sensor_mock_server");
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
        rclcpp::ExecutorOptions(), 2);
    executor_->add_node(node_);
    executor_->add_node(server_node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });
  }

  void TearDown() override {
    if (executor_) executor_->cancel();
    if (spin_thread_.joinable()) spin_thread_.join();
    executor_.reset();
    server_node_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  static bool wait_until(const std::function<bool()>& pred,
                         std::chrono::milliseconds timeout = 2000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (pred()) return true;
      std::this_thread::sleep_for(5ms);
    }
    return pred();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr server_node_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_thread_;
};

TEST_F(GenericSensorPluginRosTest, PropertiesPassthroughHealthAndConfigValidation) {
  node_->declare_parameter<std::string>(
      "generic_sensors_json",
      R"([{
        "id": "dust",
        "prefix": "/monitor/dust_prop_test",
        "property_key": "dust_sensor",
        "task_type": "dust_alarm",
        "property_timeout_sec": 0.25,
        "offline_property_json": "{\"online\":false}",
        "register_health": true,
        "requires_rearm": false
      }])");
  node_->declare_parameter<double>("trigger_service_timeout_seconds", 1.5);

  pluginlib::ClassLoader<hub::ITaskPlugin> loader(
      "inspection_task_hub", "inspection_task_hub::ITaskPlugin");
  auto plugin = loader.createSharedInstance("inspection_task_plugins/GenericSensor");
  FakeContext ctx(*node_);
  plugin->initialize(ctx);

  ASSERT_TRUE(ctx.configs.count("sensor_monitor"));
  EXPECT_TRUE(ctx.configs.at("sensor_monitor").options.consumes_data);
  ASSERT_TRUE(ctx.configs.count("dust_alarm"));
  EXPECT_TRUE(ctx.configs.at("dust_alarm").options.consumes_data);
  ASSERT_TRUE(ctx.monitors.count("sensor_monitor"));
  ASSERT_TRUE(ctx.monitors.count("dust_alarm"));
  EXPECT_FALSE(ctx.monitors.at("dust_alarm").requires_rearm);
  ASSERT_EQ(ctx.registered_health_modules.size(), 1U);
  EXPECT_EQ(ctx.registered_health_modules[0], "dust");

  // Config validation checks.
  hub::TaskDef task;
  EXPECT_THROW(ctx.configs.at("sensor_monitor").parser(task, YAML::Node(), YAML::Node()),
               std::invalid_argument);
  EXPECT_THROW(ctx.configs.at("sensor_monitor").parser(
                   task, YAML::Node(), YAML::Load("alarm_level: 3\nsensor_id: dust")),
               std::invalid_argument);
  EXPECT_NO_THROW(ctx.configs.at("sensor_monitor").parser(
      task, YAML::Node(), YAML::Load("sensor_id: dust\nconfig:\n  max_pm25: 50")));
  EXPECT_NO_THROW(ctx.configs.at("dust_alarm").parser(
      task, YAML::Node(), YAML::Load("alarm_level: 1\nconfig:\n  limit: 20")));

  // Property passthrough checks.
  ASSERT_TRUE(ctx.properties.count("dust_sensor"));
  const auto prop = ctx.properties.at("dust_sensor");
  EXPECT_EQ(prop(), R"({"online":false})");

  auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
  auto prop_pub = server_node_->create_publisher<std_msgs::msg::String>(
      "/monitor/dust_prop_test/properties", qos);
  auto status_pub = server_node_->create_publisher<Status>(
      "/monitor/dust_prop_test/status", qos);
  ASSERT_TRUE(wait_until([&] {
    return prop_pub->get_subscription_count() > 0 && status_pub->get_subscription_count() > 0;
  }));

  std_msgs::msg::String valid_msg;
  valid_msg.data = R"({"online":true,"pm25":12.5})";
  prop_pub->publish(valid_msg);
  ASSERT_TRUE(wait_until([&] { return prop() == valid_msg.data; }));

  // Invalid JSON must be ignored and keep last valid value.
  std_msgs::msg::String bad_msg;
  bad_msg.data = "{invalid";
  prop_pub->publish(bad_msg);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(prop(), valid_msg.data);

  // Timeout falls back to offline_property_json.
  ASSERT_TRUE(wait_until([&] { return prop() == R"({"online":false})"; }, 1000ms));

  // Health reports from <prefix>/status.
  Status ok_status;
  ok_status.level = Status::WARN;
  status_pub->publish(ok_status);
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(ctx.health_mutex);
    return !ctx.health_reports.empty();
  }));
  {
    std::lock_guard<std::mutex> lock(ctx.health_mutex);
    EXPECT_EQ(ctx.health_reports.back().first, "dust");
    EXPECT_TRUE(ctx.health_reports.back().second);
  }
  Status err_status;
  err_status.level = Status::ERROR;
  status_pub->publish(err_status);
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(ctx.health_mutex);
    return ctx.health_reports.size() >= 2U;
  }));
  {
    std::lock_guard<std::mutex> lock(ctx.health_mutex);
    EXPECT_FALSE(ctx.health_reports.back().second);
  }
}

TEST_F(GenericSensorPluginRosTest, MonitorLifecycleConfigStatusAndRestoreDefaults) {
  node_->declare_parameter<std::string>(
      "generic_sensors_json",
      R"([{
        "id": "dust",
        "prefix": "/monitor/dust_life",
        "property_key": "",
        "task_type": "dust_alarm",
        "alarm_level": 2
      }])");
  node_->declare_parameter<double>("trigger_service_timeout_seconds", 1.5);

  std::mutex mock_mutex;
  int start_calls = 0;
  int stop_calls = 0;
  std::vector<std::string> applied_configs;
  int restore_calls = 0;
  bool fail_next_param = false;

  auto start_srv = server_node_->create_service<Trigger>(
      "/monitor/dust_life/start",
      [&](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr resp) {
        std::lock_guard<std::mutex> lock(mock_mutex);
        ++start_calls;
        resp->success = true;
      });
  auto stop_srv = server_node_->create_service<Trigger>(
      "/monitor/dust_life/stop",
      [&](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr resp) {
        std::lock_guard<std::mutex> lock(mock_mutex);
        ++stop_calls;
        resp->success = true;
      });
  auto params_srv = server_node_->create_service<SetParameters>(
      "/monitor/dust_life/set_parameters",
      [&](SetParameters::Request::SharedPtr req, SetParameters::Response::SharedPtr resp) {
        std::lock_guard<std::mutex> lock(mock_mutex);
        for (const auto& param : req->parameters) {
          rcl_interfaces::msg::SetParametersResult result;
          if (param.name == "task_config_json" &&
              param.value.type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING) {
            if (fail_next_param) {
              fail_next_param = false;
              result.successful = false;
              result.reason = "rejected";
            } else {
              applied_configs.push_back(param.value.string_value);
              result.successful = true;
            }
          } else if (param.name == "restore_defaults" &&
                     param.value.type == rcl_interfaces::msg::ParameterType::PARAMETER_BOOL &&
                     param.value.bool_value) {
            ++restore_calls;
            result.successful = true;
          } else {
            result.successful = false;
            result.reason = "unexpected parameter";
          }
          resp->results.push_back(result);
        }
      });
  auto status_pub = server_node_->create_publisher<Status>(
      "/monitor/dust_life/status", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort());

  GenericSensorPlugin plugin;
  FakeContext ctx(*node_);
  plugin.initialize(ctx);

  // 1) Generic sensor_monitor with sensor_id + data.config.
  auto monitor = ctx.monitors.at("sensor_monitor").monitor;
  std::mutex sample_mutex;
  std::vector<hub::MonitorSample> samples;
  hub::Event cmd{};
  cmd.raw_config = std::make_shared<const YAML::Node>(YAML::Load(R"(
    type: sensor_monitor
    data:
      sensor_id: dust
      alarm_level: 1
      config:
        max_pm25: 35.5
        enabled: true
  )"));
  ASSERT_TRUE(monitor->start(cmd, [&](const hub::MonitorSample& sample) {
    std::lock_guard<std::mutex> lock(sample_mutex);
    samples.push_back(sample);
  }));

  {
    std::lock_guard<std::mutex> lock(mock_mutex);
    EXPECT_EQ(start_calls, 1);
    ASSERT_EQ(applied_configs.size(), 1U);
    const auto cfg = nlohmann::json::parse(applied_configs[0]);
    EXPECT_DOUBLE_EQ(cfg.at("max_pm25").get<double>(), 35.5);
    EXPECT_TRUE(cfg.at("enabled").get<bool>());
  }

  ASSERT_TRUE(wait_until([&] { return status_pub->get_subscription_count() > 0; }));

  // Level WARN triggers alarm via overridden alarm_level=1.
  Status s1;
  s1.level = Status::WARN;
  s1.message = "warn fallback";
  status_pub->publish(s1);
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(sample_mutex);
    return samples.size() >= 1U;
  }));

  // Explicit alarm_active="false" overrides ERROR level.
  Status s2;
  s2.name = "DustMain";
  s2.level = Status::ERROR;
  s2.message = "suppressed";
  diagnostic_msgs::msg::KeyValue kv_false;
  kv_false.key = "alarm_active";
  kv_false.value = "false";
  s2.values.push_back(kv_false);
  status_pub->publish(s2);
  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(sample_mutex);
    return samples.size() >= 2U;
  }));

  // Explicit alarm_active="true" overrides OK level.
  Status s3;
  s3.level = Status::OK;
  s3.message = "forced alarm";
  diagnostic_msgs::msg::KeyValue kv_true;
  kv_true.key = "alarm_active";
  kv_true.value = "true";
  s3.values.push_back(kv_true);
  status_pub->publish(s3);

  // STALE must be ignored.
  Status s4;
  s4.level = Status::STALE;
  s4.message = "stale";
  status_pub->publish(s4);

  ASSERT_TRUE(wait_until([&] {
    std::lock_guard<std::mutex> lock(sample_mutex);
    return samples.size() >= 3U;
  }));
  std::this_thread::sleep_for(50ms);
  {
    std::lock_guard<std::mutex> lock(sample_mutex);
    ASSERT_EQ(samples.size(), 3U);
    EXPECT_EQ(samples[0].sensor_name, "dust");
    EXPECT_EQ(samples[0].message, "warn fallback");
    EXPECT_TRUE(samples[0].alarm);

    EXPECT_EQ(samples[1].sensor_name, "DustMain");
    EXPECT_EQ(samples[1].level, Status::ERROR);
    EXPECT_FALSE(samples[1].alarm);

    EXPECT_EQ(samples[2].level, Status::OK);
    EXPECT_TRUE(samples[2].alarm);
  }

  ASSERT_TRUE(monitor->stop());
  {
    std::lock_guard<std::mutex> lock(mock_mutex);
    EXPECT_EQ(restore_calls, 1);
    EXPECT_EQ(stop_calls, 1);
  }

  // 2) Alias task_type fails cleanly when task_config_json is rejected (calls stop).
  {
    std::lock_guard<std::mutex> lock(mock_mutex);
    fail_next_param = true;
  }
  auto alias_monitor = ctx.monitors.at("dust_alarm").monitor;
  hub::Event alias_cmd{};
  alias_cmd.raw_config = std::make_shared<const YAML::Node>(YAML::Load(R"(
    type: dust_alarm
    data:
      config:
        max_pm25: 10
  )"));
  EXPECT_FALSE(alias_monitor->start(alias_cmd, {}));
  {
    std::lock_guard<std::mutex> lock(mock_mutex);
    EXPECT_EQ(start_calls, 2);
    EXPECT_EQ(stop_calls, 2);
    EXPECT_EQ(restore_calls, 1);
  }
}

}  // namespace
}  // namespace inspection_task_plugins
