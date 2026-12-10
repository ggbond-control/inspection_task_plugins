#include "monitoring/gas_monitor.hpp"
#include "monitoring/thermal_camera_monitor.hpp"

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

}  // namespace
