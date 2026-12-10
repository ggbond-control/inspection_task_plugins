#include <algorithm>
#include <chrono>
#include <iterator>
#include <functional>
#include <thread>

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "app/active_goal_registry.hpp"
#include "app/platform_sink_dispatcher.hpp"
#include "core/coordinator/task_coordinator.hpp"
#include "core/model/runtime_log_manager.hpp"
#include "executors/business_task_config.hpp"
#include "executors/capture_task_executor.hpp"
#include "monitoring/alarm_event.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace {
using namespace inspection_task_hub;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Trigger = std_srvs::srv::Trigger;
using Setting = rcl_interfaces::srv::SetParametersAtomically;

class TestContext : public TaskPluginContext {
 public:
  explicit TestContext(rclcpp::Node& node) : node_(node) {}

  struct Result {
    uint64_t attempt;
    bool success;
    std::string reason;
  };
  std::vector<Result> results;
  std::vector<std::string> events;
  ITaskExecutor* executor = nullptr;

  rclcpp::Node& node() override { return node_; }
  TaskResult task_result_callback() override {
    return [this](const Event& event, bool success, const std::string& reason) {
      results.push_back({event.execution_id, success, reason});
    };
  }
  LogEvent log_event_callback() override { return [](const auto&, const auto&) {}; }
  ActionEvent action_event_callback() override {
    return [this](const auto&, const auto& identifier, const auto&, const auto&, const auto&) {
      events.push_back(identifier);
    };
  }
  ErrorEvent error_event_callback() override {
    return [this](const auto&, const auto& identifier, const auto&, const auto&) {
      events.push_back(identifier);
    };
  }
  void register_executor(ITaskExecutor& value) override { executor = &value; }
  void register_failure_fallback(TaskConfigParserRegistry::FailureFallback) override {}
  void register_route_config(const std::string&, RouteConfigOptions) override {}
  void register_route_preparer(TaskConfigParserRegistry::RoutePreparer) override {}
  void register_route_validator(std::function<void(const RouteDef&)>) override {}
  void register_config(const std::string&, TaskConfigParserRegistry::Parser, TaskConfigOptions) override {}
  void register_monitor(const std::string&, std::shared_ptr<IMonitor>, bool) override {}
  void register_property(std::string, PropertyProvider) override {}
  void register_sensor_monitor(const std::string&, std::shared_ptr<IMonitor>, MonitorOptions) override {}
  void register_thermal_detection_control(ThermalDetectionControl) override {}
  void register_media_hooks(AlarmSnapshotHooks, MediaLifecycleHooks) override {}
  void register_alarm_light(AlarmLightOutput) override {}
  void register_event_log(const std::string&) override {}
  SensorAlarmHooks sensor_alarm_hooks() override { return {}; }
  MediaTaskHooks media_task_hooks() override {
    MediaTaskHooks hooks;
    hooks.route_cancel_requested = [] { return false; };
    hooks.detection_request = [] { return 1; };
    return hooks;
  }
  MediaEventHooks media_event_hooks() override {
    MediaEventHooks hooks;
    hooks.alarm_triggered = [](const auto&, auto, const auto&) {};
    return hooks;
  }
  RouteCommandHooks route_command_hooks() override { return {}; }
  NavigationStatus navigation_status_callback() override { return {}; }
  InspectionReportHooks inspection_report_hooks() override { return {}; }
  ActiveGoalHooks active_goal_hooks() override { return {}; }
  GimbalHooks gimbal_hooks() override { return {}; }
  HealthHooks health_hooks() override { return {}; }

 private:
  rclcpp::Node& node_;
};

class AsyncTaskServiceTest : public testing::TestWithParam<const char*> {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    const std::string task_type = GetParam();
    const bool gimbal = task_type == "set_gimbal_fill_light";
    const bool service_topic = task_type == "service_topic";
    client_->declare_parameter("stand_service_name", "/stand");
    client_->declare_parameter("lie_service_name", "/lie");
    client_->declare_parameter("trigger_service_timeout_seconds", 1.0);
    client_->declare_parameter("gimbal_action_name", "/gimbal/trajectory");
    client_->declare_parameter("gimbal_odometry_topic", "/gimbal/odometry");
    client_->declare_parameter("gimbal_odometry_timeout_seconds", 1.0);
    client_->declare_parameter("gimbal_map_relations_file", "");
    std::string plugin_id = "inspection_task_plugins/TriggerTask";
    if (gimbal) plugin_id = "inspection_task_plugins/GimbalTask";
    if (service_topic) plugin_id = "inspection_task_plugins/ServiceTopic";
    plugin_ = loader_.createSharedInstance(plugin_id);
    plugin_->initialize(context_);
    ASSERT_NE(context_.executor, nullptr);
    ros_.add_node(client_);
    ros_.add_node(server_);
    command_.task_type = task_type;
    if (service_topic) {
      command_.task_parameters = {{"endpoint", "/service_topic"}, {"transport", "service"}};
    }
    command_.event_type = gimbal ? "execute_gimbal_setting" : kExecuteRegisteredTask;
    command_.task_id = 101;
    command_.waypoint_id = 1;
    command_.execution_id = 1;
    command_.timeout_seconds = 1;
    GimbalSetting setting;
    setting.enabled = true;
    command_.plugin_payload = setting;
  }

  void MakeService() {
    if (command_.task_type == "set_gimbal_fill_light") {
      settings_ = server_->create_service<Setting>("/gimbal/set_camera_settings",
          [this](std::shared_ptr<rmw_request_id_t> header, Setting::Request::SharedPtr request) {
            EXPECT_EQ(request->parameters.size(), 1U);
            if (!request->parameters.empty()) {
              EXPECT_EQ(request->parameters.front().name, "enabled");
              EXPECT_TRUE(request->parameters.front().value.bool_value);
            }
            requests_.push_back(*header);
          });
    } else {
      trigger_ = server_->create_service<Trigger>("/" + command_.task_type,
          [this](std::shared_ptr<rmw_request_id_t> header, Trigger::Request::SharedPtr) {
            requests_.push_back(*header);
          });
    }
  }

  void Reply(size_t index) {
    if (settings_) {
      Setting::Response response;
      response.result.successful = true;
      settings_->send_response(requests_.at(index), response);
    } else {
      Trigger::Response response;
      response.success = true;
      trigger_->send_response(requests_.at(index), response);
    }
  }

  void Execute() {
    const auto start = Clock::now();
    context_.executor->execute(command_, executor_context_);
    EXPECT_LT(Clock::now() - start, 100ms);
    EXPECT_TRUE(context_.results.empty());
  }

  bool SpinUntil(const std::function<bool()>& done, Clock::duration timeout = 1500ms) {
    const auto deadline = Clock::now() + timeout;
    do {
      ros_.spin_some();
      context_.executor->poll();
      if (done()) return true;
      std::this_thread::sleep_for(2ms);
    } while (Clock::now() < deadline);
    return false;
  }

  const rclcpp::Node::SharedPtr client_ = std::make_shared<rclcpp::Node>("async_task_client");
  const rclcpp::Node::SharedPtr server_ = std::make_shared<rclcpp::Node>("async_task_server");
  TestContext context_{*client_};
  TaskCoordinator coordinator_;
  PlatformSinkDispatcher platform_;
  ActiveGoalRegistry goals_;
  RuntimeLogManager log_;
  ExecutorContext executor_context_{*client_, coordinator_, platform_, goals_, log_};
  pluginlib::ClassLoader<ITaskPlugin> loader_{"inspection_task_hub", "inspection_task_hub::ITaskPlugin"};
  std::shared_ptr<ITaskPlugin> plugin_;
  rclcpp::executors::SingleThreadedExecutor ros_;
  Event command_{};
  std::vector<rmw_request_id_t> requests_;
  rclcpp::Service<Trigger>::SharedPtr trigger_;
  rclcpp::Service<Setting>::SharedPtr settings_;
};

TEST_P(AsyncTaskServiceTest, PollSendsWhenServiceAppearsAndReportsSuccess) {
  Execute();
  MakeService();
  ASSERT_TRUE(SpinUntil([this] { return requests_.size() == 1; }));
  Reply(0);
  ASSERT_TRUE(SpinUntil([this] { return !context_.results.empty(); }));
  ASSERT_EQ(context_.results.size(), 1U);
  EXPECT_TRUE(context_.results.front().success);
  EXPECT_EQ(context_.results.front().attempt, command_.execution_id);
  if (command_.task_type != "service_topic") {
    ASSERT_FALSE(context_.events.empty());
    EXPECT_EQ(context_.events.back(), command_.task_type + ".complete");
  }

  context_.results.clear();
  ++command_.execution_id;
  Execute();
  ASSERT_TRUE(SpinUntil([this] { return requests_.size() == 2; }));
  EXPECT_TRUE(std::equal(std::begin(requests_[0].writer_guid), std::end(requests_[0].writer_guid),
                         std::begin(requests_[1].writer_guid)));
  Reply(1);
  ASSERT_TRUE(SpinUntil([this] { return context_.results.size() == 1; }));
  EXPECT_TRUE(context_.results.front().success);
  EXPECT_EQ(context_.results.front().attempt, command_.execution_id);
}

TEST_P(AsyncTaskServiceTest, NoResponseTimesOutOnce) {
  MakeService();
  Execute();
  ASSERT_TRUE(SpinUntil([this] { return requests_.size() == 1; }));
  ASSERT_TRUE(SpinUntil([this] { return !context_.results.empty(); }));
  ASSERT_EQ(context_.results.size(), 1U);
  EXPECT_FALSE(context_.results.front().success);
  EXPECT_NE(context_.results.front().reason.find("timed out"), std::string::npos);
  if (command_.task_type != "service_topic") {
    ASSERT_FALSE(context_.events.empty());
    EXPECT_EQ(context_.events.back(), command_.task_type + ".error");
  }
  Reply(0);
  EXPECT_FALSE(SpinUntil([this] { return context_.results.size() > 1; }, 100ms));
}

TEST_P(AsyncTaskServiceTest, CancelDropsLateReplyBeforeNextAttempt) {
  MakeService();
  Execute();
  ASSERT_TRUE(SpinUntil([this] { return requests_.size() == 1; }));
  const auto start = Clock::now();
  context_.executor->cancel();
  EXPECT_LT(Clock::now() - start, 100ms);

  ++command_.execution_id;
  Execute();
  ASSERT_TRUE(SpinUntil([this] { return requests_.size() == 2; }));
  Reply(0);
  EXPECT_FALSE(SpinUntil([this] { return !context_.results.empty(); }, 100ms));
  Reply(1);
  ASSERT_TRUE(SpinUntil([this] { return !context_.results.empty(); }));
  ASSERT_EQ(context_.results.size(), 1U);
  EXPECT_TRUE(context_.results.front().success);
  EXPECT_EQ(context_.results.front().attempt, command_.execution_id);
}

INSTANTIATE_TEST_SUITE_P(Services, AsyncTaskServiceTest,
    testing::Values("stand", "lie", "set_gimbal_fill_light", "service_topic"),
    [](const auto& info) { return std::string(info.param); });

class CaptureActionCallbackTest : public testing::Test {
 protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(CaptureActionCallbackTest, RouteCleanupClearsAlarmSnapshotThrottle) {
  const auto node = std::make_shared<rclcpp::Node>("capture_alarm_snapshot_cleanup");
  TestContext context(*node);
  CaptureTaskExecutor capture(context);
  capture.initialize("/unavailable_alarm_snapshot_action", context.reentrant_callback_group());

  AlarmEvent alarm{};
  alarm.monitor_request_id = 1;
  constexpr uint32_t task_id = 17;
  ASSERT_TRUE(capture.mark_alarm_snapshot_requested(alarm, task_id));
  capture.request_alarm_snapshot(alarm, task_id);
  ASSERT_FALSE(capture.alarm_snapshots_pending(task_id));
  EXPECT_FALSE(capture.mark_alarm_snapshot_requested(alarm, task_id));

  capture.clear_alarm_snapshot_requests();
  EXPECT_TRUE(capture.mark_alarm_snapshot_requested(alarm, task_id));
}

TEST_F(CaptureActionCallbackTest, DetectionImageReturnsFromDefaultCallbackGroup) {
  using Capture = inspection_interfaces::action::CaptureMedia;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Capture>;
  const auto node = std::make_shared<rclcpp::Node>("capture_callback_client");
  const auto server_node = std::make_shared<rclcpp::Node>("capture_callback_server");
  const auto server = rclcpp_action::create_server<Capture>(
      server_node, "/capture_callback_test",
      [](const rclcpp_action::GoalUUID&, Capture::Goal::ConstSharedPtr) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>&) { return rclcpp_action::CancelResponse::ACCEPT; },
      [](const std::shared_ptr<GoalHandle>& goal) {
        auto result = std::make_shared<Capture::Result>();
        result->success = true;
        result->media_uris = {"detection.jpg"};
        goal->succeed(result);
      });

  TestContext context(*node);
  CaptureTaskExecutor capture(context);
  const auto group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  capture.initialize("/capture_callback_test", group);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.add_node(server_node);
  ASSERT_TRUE(capture.client()->wait_for_action_server(2s));

  std::vector<std::string> images;
  const auto timer = node->create_wall_timer(1ms, [&] {
    Event task;
    task.task_id = 1;
    task.monitor_request_id = 1;
    images = capture.capture_single_detection_image(task, AlarmEvent{}, false);
    executor.cancel();
  });
  executor.spin();

  EXPECT_EQ(images, std::vector<std::string>{"detection.jpg"});
}

}  // namespace
}  // namespace inspection_task_plugins
