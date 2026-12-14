#include <memory>
#include <set>

#include <pluginlib/class_list_macros.hpp>

#include "executors/algorithm_task_executor.hpp"
#include "executors/capture_task_executor.hpp"
#include "executors/media_task_config.hpp"

namespace inspection_task_plugins {

class MediaTasksPlugin final : public inspection_task_hub::ITaskPlugin {
 public:
  void initialize(inspection_task_hub::TaskPluginContext& context) override {
    auto& node = context.node();
    group_ = node.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    const auto action = node.get_parameter("capture_action_name").as_string();
    capture_ = std::make_unique<inspection_task_hub::CaptureTaskExecutor>(context);
    algorithm_ = std::make_unique<inspection_task_hub::AlgorithmTaskExecutor>(context, *capture_);
    capture_->load_alarm_snapshot_parameters();
    capture_->initialize(action, group_);
    algorithm_->load_parameters();
    algorithm_->initialize_transport(group_);
    algorithm_->initialize_capture(action, group_);

    namespace config = inspection_task_hub::task_config;
    context.register_failure_fallback([](const auto& defaults, const std::string& type) {
      using inspection_task_hub::TaskFailureHandlingEnum;
      // Historical routes used capture as the fallback outside this set.
      static const std::set<std::string> independent{
          "gimbal", "capture", "stand", "lie", "set_perception_mode", "set_obstacle_policy",
          "set_speed_limit", "set_gait", "infrared_alarm", "gas_alarm", "atmospheric_alarm",
          "ultrahigh_alarm", "thermal_alarm", "acoustic_alarm", "call_algorithm", "set_live_stream_policy"};
      const auto capture = defaults.tasks.find("capture");
      return capture != defaults.tasks.end() && independent.count(type) == 0
          ? capture->second : TaskFailureHandlingEnum::SKIP;
    });
    context.register_route_config("gimbal_config", config::camera_route_options());
    context.register_config("capture", config::parse_capture, config::capture_config_options());
    for (const auto* type : {"capture_video", "capture_photo", "photo", "visual_inspection"}) {
      context.register_config(type, [](auto& task, const auto& node, const auto&) {
        config::parse_capture_alias(task, node);
      }, config::capture_alias_options());
    }
    context.register_config("call_algorithm", config::parse_algorithm, config::algorithm_config_options());
    context.register_config("call_num_algo", config::parse_legacy_algorithm, config::algorithm_config_options());
    context.register_executor(*capture_);
    context.register_executor(*algorithm_);
    const auto task_definition = context.media_task_hooks().task_definition;
    context.register_media_hooks(
        {
          [this](const auto& alarm, uint32_t id) { return capture_->mark_alarm_snapshot_requested(alarm, id); },
          [this](const auto& alarm, uint32_t id) { capture_->request_alarm_snapshot(alarm, id); },
          [this]() { capture_->clear_alarm_snapshot_requests(); },
          [this](uint32_t id) { return capture_->alarm_snapshots_pending(id); },
          [this](const auto& task, const auto& alarm, bool abnormal) {
            return capture_->capture_single_detection_image(task, alarm, abnormal);
          }
        },
        {
          [this](const std::string& reason) { algorithm_->stop_all_algorithm_requests(reason); },
          [this]() { algorithm_->shutdown(); },
          [this]() { return algorithm_->current_platform_bid(); },
          [this, task_definition](uint32_t id, const auto& goal, std::chrono::milliseconds timeout) {
            const auto task = task_definition(id);
            auto future = capture_->client(task && inspection_task_hub::task_config::uses_camera_settings(*task))->async_cancel_goal(goal);
            return future.wait_for(timeout) == std::future_status::ready;
          }
        });
  }

 private:
  rclcpp::CallbackGroup::SharedPtr group_;
  std::unique_ptr<inspection_task_hub::CaptureTaskExecutor> capture_;
  std::unique_ptr<inspection_task_hub::AlgorithmTaskExecutor> algorithm_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::MediaTasksPlugin, inspection_task_hub::ITaskPlugin)
