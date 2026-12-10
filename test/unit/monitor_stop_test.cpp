#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"

#include <algorithm>
#include <gtest/gtest.h>

#include <future>

namespace {

using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;

template<class Monitor>
class MonitorStopTest : public testing::Test {
 protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("monitor_stop_test");
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
  }

  void TearDown() override {
    executor.reset();
    rclcpp::shutdown();
  }

  bool run_service_call(std::function<bool()> call) {
    auto future = std::async(std::launch::async, std::move(call));
    while (future.wait_for(1ms) != std::future_status::ready) {
      executor->spin_some();
    }
    return future.get();
  }

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
};

using Monitors = testing::Types<inspection_task_hub::GasMonitor, inspection_task_hub::ThermalCameraMonitor>;
TYPED_TEST_SUITE(MonitorStopTest, Monitors);

TYPED_TEST(MonitorStopTest, TimeoutPreservesStartedStateAndAllowsRetryAfterLateResponse) {
  TypeParam monitor(this->node.get(), "/monitor_stop_test", .25);
  auto start = this->node->template create_service<Trigger>(
      "/monitor_stop_test/start", [](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = true;
      });
  std::shared_ptr<rmw_request_id_t> first_request;
  rclcpp::Service<Trigger>::SharedPtr stop;
  stop = this->node->template create_service<Trigger>(
      "/monitor_stop_test/stop",
      [&](std::shared_ptr<rmw_request_id_t> header, Trigger::Request::SharedPtr) {
        if (!first_request) {
          first_request = std::move(header);
          return;
        }
        Trigger::Response response;
        response.success = true;
        stop->send_response(*header, response);
      });

  ASSERT_TRUE(this->run_service_call([&] { return monitor.start(); }));
  EXPECT_FALSE(this->run_service_call([&] { return monitor.stop(); }));
  ASSERT_TRUE(first_request);
  EXPECT_TRUE(monitor.is_started());

  Trigger::Response late_response;
  late_response.success = true;
  stop->send_response(*first_request, late_response);
  EXPECT_TRUE(this->run_service_call([&] { return monitor.stop(); }));
  EXPECT_FALSE(monitor.is_started());
}

TYPED_TEST(MonitorStopTest, NullNodeReturnsFailure) {
  TypeParam monitor(nullptr);
  EXPECT_FALSE(monitor.stop());
}

class ThermalMonitorCallbackTest : public testing::Test {
 protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(ThermalMonitorCallbackTest, SelectedRegionConfigurationReturnsFromDefaultCallbackGroup) {
  using Setting = rcl_interfaces::srv::SetParameters;
  using Status = diagnostic_msgs::msg::DiagnosticStatus;
  const auto node = std::make_shared<rclcpp::Node>("thermal_callback_client");
  const auto server_node = std::make_shared<rclcpp::Node>("thermal_callback_server");
  const auto publisher = server_node->create_publisher<Status>("/thermal_callback/status", 10);
  const auto start = server_node->create_service<Trigger>(
      "/thermal_callback/start", [](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
        response->success = true;
      });
  const auto configure = server_node->create_service<Setting>(
      "/thermal_callback/set_parameters",
      [&](Setting::Request::SharedPtr request, Setting::Response::SharedPtr response) {
        const auto token = std::find_if(request->parameters.begin(), request->parameters.end(),
            [](const auto& parameter) { return parameter.name == "thermal_config_token"; });
        ASSERT_NE(token, request->parameters.end());
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        response->results.assign(request->parameters.size(), result);

        Status status;
        const auto add = [&](const std::string& key, const std::string& value) {
          diagnostic_msgs::msg::KeyValue entry;
          entry.key = key;
          entry.value = value;
          status.values.push_back(entry);
        };
        add("thermal_alarm_mode", "selected_region_threshold");
        add("thermal_config_token", token->value.string_value);
        add("selected_region_id", "2");
        add("selected_region_valid", "true");
        add("selected_region_threshold_c", "60");
        add("selected_region_max_temperature_c", "65");
        publisher->publish(status);
      });

  inspection_task_hub::ThermalCameraMonitor monitor(node.get(), "/thermal_callback", 1.0);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.add_node(server_node);
  const auto discovery_deadline = std::chrono::steady_clock::now() + 2s;
  bool started = false;
  bool applied = false;
  std::string message;
  const auto timer = node->create_wall_timer(1ms, [&] {
    if (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < discovery_deadline) {
      return;
    }
    started = monitor.start();
    if (started) {
      inspection_task_hub::ThermalAlarmConfig config;
      config.restore_defaults = false;
      config.mode = "selected_region_threshold";
      config.selected_region_id = 2;
      config.selected_region_threshold_c = 60.0;
      applied = monitor.configure(config, &message);
    }
    executor.cancel();
  });
  executor.spin();

  ASSERT_TRUE(started);
  ASSERT_TRUE(applied) << message;
  const auto status = monitor.get_latest_status();
  ASSERT_TRUE(status);
  EXPECT_EQ(status->selected_region_id, 2);
  EXPECT_DOUBLE_EQ(status->temperature_c, 65.0);
}

}  // namespace
