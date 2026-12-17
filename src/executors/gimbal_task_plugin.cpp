#include "executors/business_task_config.hpp"

#include <cmath>
#include <deque>
#include <iomanip>
#include <mutex>
#include <optional>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <json/json.h>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>

#include "executors/manual_focus_calibration.hpp"
#include "executors/gimbal_pose_resolver.hpp"
#include "app/action_goal_utils.hpp"
#include "app/route_service_future.hpp"
#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
using namespace inspection_task_hub;
using namespace std::chrono_literals;

class GimbalTaskExecutor final : public ITaskExecutor, public ITaskPlugin {
 public:
  std::vector<TaskExecutorRoute> routes() const override;
  void execute(const Event& event, ExecutorContext& context) override;
  void poll() override;
  void cancel() override;
  void on_pause() override { cancel(); }
  void initialize(TaskPluginContext& context) override;

 private:
  void load_parameters();
  void initialize(const std::string& gimbal_action_name, const rclcpp::CallbackGroup::SharedPtr& group);
  void subscribe_odometry();
  bool poll_gimbal_pose(const Event& event);
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJointTrajectory = rclcpp_action::ClientGoalHandle<FollowJointTrajectory>;
  rclcpp::Node* node_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  TaskPluginContext::LogEvent log_;
  TaskPluginContext::ActionEvent publish_;
  TaskPluginContext::ErrorEvent error_;
  TaskPluginContext::TaskResult result_;
  TaskPluginContext::ActiveGoalHooks goals_;
  TaskPluginContext::GimbalHooks gimbal_;
  std::function<std::optional<TaskDef>(uint32_t)> task_definition_;
  std::mutex action_future_mutex_;
  std::vector<std::shared_future<GoalHandleFollowJointTrajectory::SharedPtr>> gimbal_goal_futures_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr gimbal_action_client_;
  using SettingService = rcl_interfaces::srv::SetParametersAtomically;
  struct PendingSetting {
    Event event;
    std::chrono::steady_clock::time_point deadline;
    std::string name;
    Json::Value applied;
    SettingService::Request::SharedPtr parameters;
    std::optional<RouteServiceFuture<SettingService>> request;
  };
  rclcpp::Client<SettingService>::SharedPtr gimbal_settings_client_;
  std::mutex pending_setting_mutex_;
  std::optional<PendingSetting> pending_setting_;
  std::string gimbal_odometry_topic_;
  double gimbal_odometry_timeout_seconds_{1.0};
  std::string gimbal_map_relations_file_;
  std::mutex gimbal_odometry_mutex_;
  struct GimbalOdometrySample {
    geometry_msgs::msg::Pose pose;
    rclcpp::Time stamp;
    std::chrono::steady_clock::time_point received_at;
  };
  static constexpr size_t gimbal_pose_window_size_ = 10;
  std::deque<GimbalOdometrySample> gimbal_odometry_samples_;
  std::string gimbal_odometry_error_ = "no gimbal odometry received";
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gimbal_odometry_sub_;

  void on_gimbal_odometry(const nav_msgs::msg::Odometry& odometry);
  void dispatch_gimbal_task(const Event& event, const GimbalOdometrySample* sample);
  void on_execute_gimbal_task(const Event& event);
  void on_execute_gimbal_setting(const Event& event);
  void try_send_setting(PendingSetting& pending);
  void finish_setting(const PendingSetting& pending, bool success, std::string reason);
};

namespace {

PluginEventField event_field(std::string identifier, std::string name, std::string type,
                             std::string value, std::string specs = {}) {
  return {std::move(identifier), std::move(name), std::move(type), std::move(value), std::move(specs)};
}

std::vector<PluginEventField> gimbal_event_fields(const Event& event, bool start) {
  const auto& config = std::any_cast<const GimbalCommand&>(event.plugin_payload).config;
  std::vector<PluginEventField> fields{
      event_field("waypoint_id", "航点ID", "text", std::to_string(event.waypoint_id))};
  if (start) {
    fields.push_back(event_field("command_type", "控制类型", "enum",
        config.command_type.empty() ? "angle" : config.command_type,
        R"({"angle":"角度控制","dual_coordinate":"双坐标控制"})"));
  }
  fields.push_back(event_field("pan", "水平角", "float", std::to_string(config.pan_joint),
                               R"({"unit":"deg","unit_name":"度"})"));
  fields.push_back(event_field("tilt", "俯仰角", "float", std::to_string(config.tilt_joint),
                               R"({"unit":"deg","unit_name":"度"})"));
  return fields;
}

std::string sanitize_frame_value(const std::string& value) {
  std::string out = value;
  std::replace(out.begin(), out.end(), ';', '_');
  return out;
}

}  // namespace

std::vector<TaskExecutorRoute> GimbalTaskExecutor::routes() const {
  return {{"gimbal", "execute_gimbal_task"},
          {"set_gimbal_fill_light", "execute_gimbal_setting"},
          {"set_gimbal_brightness", "execute_gimbal_setting"},
          {"set_gimbal_iris", "execute_gimbal_setting"}};
}

void GimbalTaskExecutor::execute(const Event& event, ExecutorContext&) {
  if (event.event_type == "execute_gimbal_task") on_execute_gimbal_task(event);
  else if (event.event_type == "execute_gimbal_setting") on_execute_gimbal_setting(event);
}

void GimbalTaskExecutor::initialize(TaskPluginContext& context) {
  node_ = &context.node();
  if (!node_->has_parameter("device_calibration_file")) {
    node_->declare_parameter<std::string>(
        "device_calibration_file",
        ament_index_cpp::get_package_share_directory("inspection_task_plugins") +
            "/config/device_calibration/d1m.yaml");
  }
  context.register_event_log("device_calibration_loaded");
  log_ = context.log_event_callback();
  publish_ = context.action_event_callback();
  error_ = context.error_event_callback();
  result_ = context.task_result_callback();
  goals_ = context.active_goal_hooks();
  gimbal_ = context.gimbal_hooks();
  task_definition_ = context.media_task_hooks().task_definition;
  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  load_parameters();
  initialize(node_->get_parameter("gimbal_action_name").as_string(), callback_group_);
  subscribe_odometry();
  register_gimbal_config([this, &context](const auto& type, auto parser, auto options) {
    if (options.execution.wait_for_readiness) {
      options.execution.poll_readiness = [this](const Event& event) { return poll_gimbal_pose(event); };
    }
    context.register_config(type, std::move(parser), std::move(options));
  });
  context.register_route_preparer([this](RouteDef& route, std::vector<Event>& notices) {
    prepare_gimbal_calibration(route, notices, [this]() {
      return node_->get_parameter("device_calibration_file").as_string();
    });
  });
  context.register_executor(*this);
}

void GimbalTaskExecutor::load_parameters() {
  gimbal_odometry_topic_ = node_->get_parameter("gimbal_odometry_topic").as_string();
  gimbal_odometry_timeout_seconds_ = node_->get_parameter("gimbal_odometry_timeout_seconds").as_double();
  gimbal_map_relations_file_ = node_->get_parameter("gimbal_map_relations_file").as_string();
  if (gimbal_odometry_topic_.empty() || !std::isfinite(gimbal_odometry_timeout_seconds_) ||
      gimbal_odometry_timeout_seconds_ <= 0.0) {
    throw std::invalid_argument("gimbal odometry requires a topic and a finite positive timeout");
  }
}

void GimbalTaskExecutor::initialize(
    const std::string& gimbal_action_name, const rclcpp::CallbackGroup::SharedPtr& group) {
  gimbal_action_client_ = rclcpp_action::create_client<control_msgs::action::FollowJointTrajectory>(
      node_, gimbal_action_name, group);
  gimbal_settings_client_ = node_->create_client<rcl_interfaces::srv::SetParametersAtomically>(
      "/gimbal/set_camera_settings", rclcpp::ServicesQoS(), group);

}

void GimbalTaskExecutor::subscribe_odometry() {
  gimbal_odometry_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      gimbal_odometry_topic_, rclcpp::QoS(rclcpp::KeepLast(gimbal_pose_window_size_)).best_effort(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_gimbal_odometry(*msg); });
}

void GimbalTaskExecutor::on_gimbal_odometry(const nav_msgs::msg::Odometry& odometry) {
  const auto received_at = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(gimbal_odometry_mutex_);
  try {
    const auto ros_now = node_->now();
    const rclcpp::Time stamp(odometry.header.stamp, ros_now.get_clock_type());
    const auto pose = validated_gimbal_pose(
        odometry, 0.0, (ros_now - stamp).seconds(), gimbal_odometry_timeout_seconds_);
    if (!gimbal_odometry_samples_.empty()) {
      const auto& previous = gimbal_odometry_samples_.back();
      const double gap = std::chrono::duration<double>(received_at - previous.received_at).count();
      if (gap > gimbal_odometry_timeout_seconds_ ||
          (stamp - previous.stamp).seconds() > gimbal_odometry_timeout_seconds_) {
        gimbal_odometry_samples_.clear();
      } else if (stamp <= previous.stamp) {
        throw std::runtime_error("gimbal odometry timestamps must increase");
      }
    }
    gimbal_odometry_samples_.push_back({pose, stamp, received_at});
    if (gimbal_odometry_samples_.size() > gimbal_pose_window_size_) {
      gimbal_odometry_samples_.pop_front();
    }
    gimbal_odometry_error_.clear();
  } catch (const std::exception& error) {
    gimbal_odometry_samples_.clear();
    gimbal_odometry_error_ = error.what();
  }
}

bool GimbalTaskExecutor::poll_gimbal_pose(const Event& event) {
  if (!gimbal_.dispatch_allowed()) {
    return false;
  }

  constexpr double history_max_age_seconds = 1.5;
  std::vector<GimbalOdometrySample> samples;
  std::string rejection;
  {
    std::lock_guard<std::mutex> lock(gimbal_odometry_mutex_);
    // A receive callback can run just before the route thread takes this lock.
    const auto checked_at = std::chrono::steady_clock::now();
    const auto checked_ros_time = node_->now();
    rejection = gimbal_odometry_error_;
    for (const auto& sample : gimbal_odometry_samples_) {
      const double age = std::chrono::duration<double>(checked_at - sample.received_at).count();
      const double stamp_age = (checked_ros_time - sample.stamp).seconds();
      if (sample.received_at >= event.readiness_wait_started &&
          sample.received_at <= event.readiness_wait_deadline &&
          age <= history_max_age_seconds &&
          stamp_age >= -0.1 && stamp_age <= history_max_age_seconds) {
        samples.push_back(sample);
      } else {
        samples.clear();
      }
    }
    // Older samples establish stability. Only the pose sent to the gimbal must still be fresh.
    if (!samples.empty()) {
      const auto& latest = samples.back();
      const double age = std::chrono::duration<double>(checked_at - latest.received_at).count();
      const double stamp_age = (checked_ros_time - latest.stamp).seconds();
      if (age > gimbal_odometry_timeout_seconds_ || stamp_age > gimbal_odometry_timeout_seconds_) {
        samples.clear();
      }
    }
    if (samples.empty() && !gimbal_odometry_samples_.empty()) {
      rejection = "no fresh gimbal odometry received for this attempt";
    }
  }

  constexpr double pi = 3.14159265358979323846;
  constexpr double angle_limit = 3.0 * pi / 180.0;
  constexpr double position_limit = 0.03;
  constexpr double rounding_tolerance = 1e-12;
  double max_position = 0.0;
  double max_yaw = 0.0;
  double max_pitch = 0.0;
  // These quaternions are normalized by validated_gimbal_pose.
  const auto yaw_pitch = [](const auto& q) {
    return std::pair{
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
        std::asin(std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0))};
  };
  for (size_t i = 0; i < samples.size(); ++i) {
    const auto& first = samples[i].pose;
    const auto [first_yaw, first_pitch] = yaw_pitch(first.orientation);
    for (size_t j = i + 1; j < samples.size(); ++j) {
      const auto& second = samples[j].pose;
      const auto [second_yaw, second_pitch] = yaw_pitch(second.orientation);
      max_position = std::max(max_position, std::hypot(
          first.position.x - second.position.x, first.position.y - second.position.y,
          first.position.z - second.position.z));
      max_yaw = std::max(max_yaw, std::abs(std::remainder(first_yaw - second_yaw, 2.0 * pi)));
      max_pitch = std::max(max_pitch, std::abs(first_pitch - second_pitch));
    }
  }

  const auto now = std::chrono::steady_clock::now();
  if (now < event.readiness_wait_deadline && samples.size() == gimbal_pose_window_size_ &&
      max_position <= position_limit + rounding_tolerance &&
      max_yaw <= angle_limit + rounding_tolerance && max_pitch <= angle_limit + rounding_tolerance) {
    dispatch_gimbal_task(event, &samples.back());
    return true;
  }
  if (now < event.readiness_wait_deadline) {
    return false;
  }

  std::ostringstream message;
  message << "gimbal odometry did not stabilize (" << gimbal_odometry_topic_ << ")"
          << ": valid_frames=" << samples.size() << "/" << gimbal_pose_window_size_
          << ", max_position_m=" << max_position << ", max_yaw_deg=" << max_yaw * 180.0 / pi
          << ", max_pitch_deg=" << max_pitch * 180.0 / pi;
  if (!rejection.empty()) {
    message << ", " << rejection;
  }
  if (!samples.empty() && task_definition_) {
    const auto task = task_definition_(event.task_id);
    if (task && task->retry_count >= task->max_retry) {
      const auto detail = "Using latest valid pose on final gimbal attempt: " + message.str();
      RCLCPP_WARN(node_->get_logger(), "%s", detail.c_str());
      log_("GIMBAL", detail);
      dispatch_gimbal_task(event, &samples.back());
      return true;
    }
  }
  RCLCPP_WARN(node_->get_logger(), "%s", message.str().c_str());
  error_(event, "gimbal.error", "云台控制失败", message.str());
  result_(event, false, message.str());
  return true;
}

void GimbalTaskExecutor::on_execute_gimbal_task(const Event& requested_event) {
  dispatch_gimbal_task(requested_event, nullptr);
}

void GimbalTaskExecutor::dispatch_gimbal_task(
    const Event& requested_event, const GimbalOdometrySample* sample) {
  // Resolve only this attempt. Keep the stored route/event automatic for retries.
  Event event = requested_event;
  auto& command = std::any_cast<GimbalCommand&>(event.plugin_payload);
  auto& config = command.config;
  const auto& pose = command.expected_robot_pose;
  if (!rclcpp::ok()) {
    return;
  }

  const bool server_ready = sample ? gimbal_action_client_->action_server_is_ready() :
      gimbal_action_client_->wait_for_action_server(1s);
  if (!server_ready) {
    log_("ACTION_RX", "FollowJointTrajectory event: server_unavailable task_id=" + std::to_string(event.task_id));
    error_(event, "gimbal.error", "云台控制失败",
                                 "follow_joint_trajectory action server unavailable");
    result_(
        event, false, "follow_joint_trajectory action server unavailable");
    return;
  }

  const std::string command_type = config.command_type.empty() ? "angle" : config.command_type;
  geometry_msgs::msg::Pose robot_pose;
  if (command_type == "dual_coordinate") {
    try {
      if (!sample) {
        throw std::runtime_error("no stable gimbal odometry window");
      }
      const auto stamp = static_cast<builtin_interfaces::msg::Time>(sample->stamp);
      const double stamp_age = (node_->now() - sample->stamp).seconds();
      robot_pose = sample->pose;
      geometry_msgs::msg::Point target;
      target.x = config.target_x; target.y = config.target_y; target.z = config.target_z;
      target = gimbal_target_in_world(target, config.target_frame_id, gimbal_map_relations_file_);
      config.target_x = target.x; config.target_y = target.y; config.target_z = target.z;
      config.target_frame_id = "world";
      const double distance = std::hypot(target.x - robot_pose.position.x,
                                         target.y - robot_pose.position.y);
      const bool automatic_focus = config.focus_mode == "manual" && config.manual_focus_position == 0;
      if (automatic_focus) {
        config.manual_focus_position = calibrated_manual_focus(
            ament_index_cpp::get_package_share_directory("inspection_task_plugins") +
                "/config/manual_focus_calibration.yaml", config.zoom_level, distance);
      }
      std::ostringstream audit;
      audit << std::setprecision(17) << (automatic_focus ? "[FOCUS_RESOLVE] " : "[GIMBAL_POSE] ")
            << "task_id=" << event.task_id << " source=" << gimbal_odometry_topic_
            << " stamp_sec=" << stamp.sec
            << " stamp_nanosec=" << stamp.nanosec
            << " age_seconds=" << stamp_age << " frame=world child_frame=horizon"
            << " robot=(" << robot_pose.position.x << "," << robot_pose.position.y << "," << robot_pose.position.z
            << ") target_source_frame=" << std::any_cast<const GimbalCommand&>(requested_event.plugin_payload).config.target_frame_id
            << " target_world=(" << target.x << "," << target.y << "," << target.z << ")"
            << " distance_xy_m=" << distance << " zoom_level=" << config.zoom_level;
      if (automatic_focus) audit << " focus_position=" << config.manual_focus_position;
      Event resolved = event;
      resolved.message = audit.str();
      gimbal_.record_event(resolved);
    } catch (const std::exception& error) {
      const std::string message = "gimbal pose/focus resolution failed (" +
          gimbal_odometry_topic_ + "): " + error.what();
      RCLCPP_ERROR(node_->get_logger(), "%s", message.c_str());
      log_("ACTION_RX", "FollowJointTrajectory event: " + message);
      error_(event, "gimbal.error", "云台控制失败", message);
      result_(event, false, message);
      return;
    }
  }

  FollowJointTrajectory::Goal goal;
  goal.trajectory.header.stamp = node_->now();
  trajectory_msgs::msg::JointTrajectoryPoint point;

  std::ostringstream frame_id;
  frame_id << std::setprecision(17) << "task_id=" << event.task_id
           << ";command_type=" << sanitize_frame_value(command_type)
           << ";calibration_type=" << sanitize_frame_value(config.calibration_type)
           << ";calibration_hint=" << sanitize_frame_value(config.calibration_hint)
           << ";zoom_level=" << config.zoom_level;
  if (!config.focus_mode.empty()) {
    frame_id << ";focus_mode=" << sanitize_frame_value(config.focus_mode);
    if (config.focus_mode == "manual") {
      frame_id << ";manual_focus_position=" << config.manual_focus_position;
    }
  }
  if (!command.control_source.empty()) {
    frame_id << ";control_source=" << sanitize_frame_value(command.control_source);
  }
  frame_id << ";expected_robot_x=" << pose.x
           << ";expected_robot_y=" << pose.y
           << ";expected_robot_z=" << pose.z
           << ";expected_robot_qx=" << pose.qx
           << ";expected_robot_qy=" << pose.qy
           << ";expected_robot_qz=" << pose.qz
           << ";expected_robot_qw=" << pose.qw;

  if (command_type == "dual_coordinate") {
    const auto stamp = static_cast<builtin_interfaces::msg::Time>(sample->stamp);
    goal.trajectory.joint_names = {"target_map_x", "target_map_y", "target_map_z",
                                   "robot_map_x", "robot_map_y", "robot_map_z",
                                   "robot_qx",    "robot_qy",    "robot_qz", "robot_qw",
                                   "mount_offset_x", "mount_offset_y", "mount_offset_z"};
    point.positions = {config.target_x,
                       config.target_y,
                       config.target_z,
                       robot_pose.position.x,
                       robot_pose.position.y,
                       robot_pose.position.z,
                       robot_pose.orientation.x,
                       robot_pose.orientation.y,
                       robot_pose.orientation.z,
                       robot_pose.orientation.w,
                       command.mount_offset[0],
                       command.mount_offset[1],
                       command.mount_offset[2]};

    frame_id << ";robot_pose_source=" << sanitize_frame_value(gimbal_odometry_topic_)
             << ";robot_pose_frame=world;robot_pose_child_frame=horizon"
             << ";robot_pose_stamp_sec=" << stamp.sec
             << ";robot_pose_stamp_nanosec=" << stamp.nanosec
             << ";target_frame_id=world"
             << ";robot_x=" << robot_pose.position.x << ";robot_y=" << robot_pose.position.y
             << ";robot_z=" << robot_pose.position.z << ";robot_qx=" << robot_pose.orientation.x
             << ";robot_qy=" << robot_pose.orientation.y << ";robot_qz=" << robot_pose.orientation.z
             << ";robot_qw=" << robot_pose.orientation.w
             << ";mount_offset_x=" << command.mount_offset[0]
             << ";mount_offset_y=" << command.mount_offset[1]
             << ";mount_offset_z=" << command.mount_offset[2]
             << ";target_x=" << config.target_x << ";target_y=" << config.target_y
             << ";target_z=" << config.target_z;
  } else {
    goal.trajectory.joint_names = {"pan_joint", "tilt_joint"};
    point.positions = {config.pan_joint, config.tilt_joint};
  }

  goal.trajectory.header.frame_id = frame_id.str();
  point.time_from_start.sec = static_cast<int32_t>(std::max<uint32_t>(1U, event.timeout_seconds));
  goal.trajectory.points.push_back(point);
  log_("ACTION_TX", "FollowJointTrajectory goal: task_id=" + std::to_string(event.task_id) + ", command_type=" + command_type +
          ", frame_id=" + goal.trajectory.header.frame_id +
          ", timeout_sec=" + std::to_string(point.time_from_start.sec));
  publish_(event, "gimbal.start", "云台控制开始", "info",
      gimbal_event_fields(event, true));

  auto send_goal_options = rclcpp_action::Client<FollowJointTrajectory>::SendGoalOptions();
  send_goal_options.goal_response_callback =
      [this, task_id = event.task_id, event](const GoalHandleFollowJointTrajectory::SharedPtr& goal_handle) {
        if (!goal_handle) {
          log_("ACTION_RX", "FollowJointTrajectory event: goal_response task_id=" + std::to_string(task_id) + ", accepted=false");
          error_(event, "gimbal.error", "云台控制失败",
                                       "Gimbal trajectory goal rejected");
          result_(event, false, "Gimbal trajectory goal rejected");
          gimbal_.record_progress("gimbal_goal_rejected");
          return;
        }
        log_("ACTION_RX", "FollowJointTrajectory event: goal_response task_id=" + std::to_string(task_id) + ", accepted=true");
        goals_.started(task_id, "gimbal", [client = gimbal_action_client_, goal_handle](auto timeout) {
          return client->async_cancel_goal(goal_handle).wait_for(timeout) == std::future_status::ready;
        });
        gimbal_.record_progress("gimbal_goal_sent");
      };

  send_goal_options.result_callback =
      [this, task_id = event.task_id, event](const GoalHandleFollowJointTrajectory::WrappedResult& result) {
        log_("ACTION_RX", "FollowJointTrajectory event: result task_id=" + std::to_string(task_id) +
                ", code=" + std::string(result_code_to_cstr(result.code)) +
                ", error_code=" + std::to_string(result.result ? result.result->error_code : -1));

        if (goals_.finished(task_id, result.code == rclcpp_action::ResultCode::CANCELED)) {
          gimbal_.record_progress("gimbal_goal_cancelled_for_pause");
          return;
        }

        if (result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
            result.result->error_code ==
                control_msgs::action::FollowJointTrajectory::Result::SUCCESSFUL) {
          const auto& config = std::any_cast<const GimbalCommand&>(event.plugin_payload).config;
          gimbal_.update_joints(config.pan_joint, config.tilt_joint, config.zoom_level);
          publish_(event, "gimbal.complete", "云台控制完成", "info",
                   gimbal_event_fields(event, false));
          result_(event, true, "");
          gimbal_.record_progress("gimbal_task_success");
          return;
        }

        std::string error = "FollowJointTrajectory failed";
        if (result.result) {
          error += ", error_code=" + std::to_string(result.result->error_code);
          if (!result.result->error_string.empty()) {
            error += ", error_string=" + result.result->error_string;
          }
        }
        error_(event, "gimbal.error", "云台控制失败", error);
        result_(event, false, error);
        gimbal_.record_progress("gimbal_task_failed");
      };

  send_goal_options.feedback_callback =
      [this](GoalHandleFollowJointTrajectory::SharedPtr,
             const std::shared_ptr<const FollowJointTrajectory::Feedback> feedback) {
        RCLCPP_DEBUG(node_->get_logger(), "Gimbal feedback joints=%zu", feedback->desired.positions.size());
      };

  {
    std::lock_guard<std::mutex> lk(action_future_mutex_);
    prune_ready_futures(gimbal_goal_futures_);
    gimbal_goal_futures_.push_back(gimbal_action_client_->async_send_goal(goal, send_goal_options));
  }
  RCLCPP_INFO(
      node_->get_logger(),
      "Sent gimbal goal for task %u (type=%s, camera=%s, calibration_type=%s, calibration_hint=%s, zoom=%.3f)",
      event.task_id,
      command_type.c_str(),
      config.camera_type.c_str(),
      config.calibration_type.c_str(),
      config.calibration_hint.c_str(),
      config.zoom_level);
  gimbal_.record_progress("gimbal_goal_dispatch_requested");
}

void GimbalTaskExecutor::on_execute_gimbal_setting(const Event& event) {
  const auto& type = event.task_type;
  const auto& setting = std::any_cast<const GimbalSetting&>(event.plugin_payload);
  auto request = std::make_shared<SettingService::Request>();
  Json::Value applied(Json::objectValue);
  std::string name;
  if (type == "set_gimbal_fill_light") {
    name = "云台补光灯设置";
    request->parameters.push_back(rclcpp::Parameter("enabled", setting.enabled).to_parameter_msg());
    applied["enabled"] = setting.enabled;
  } else if (type == "set_gimbal_brightness") {
    name = "云台亮度设置";
    request->parameters.push_back(rclcpp::Parameter("level", setting.level).to_parameter_msg());
    applied["level"] = setting.level;
  } else {
    name = "云台光圈设置";
    request->parameters.push_back(rclcpp::Parameter("mode", setting.mode).to_parameter_msg());
    applied["mode"] = setting.mode;
    if (setting.mode == "iris_first") {
      request->parameters.push_back(rclcpp::Parameter("value", setting.value).to_parameter_msg());
      applied["value"] = setting.value;
    }
  }

  PendingSetting pending{event,
      std::chrono::steady_clock::now() + std::chrono::seconds(event.timeout_seconds),
      std::move(name), std::move(applied), std::move(request), {}};
  try {
    std::lock_guard<std::mutex> lock(pending_setting_mutex_);
    try_send_setting(pending);
    pending_setting_.emplace(std::move(pending));
  } catch (const std::exception& error) {
    finish_setting(pending, false, error.what());
  }
}

void GimbalTaskExecutor::try_send_setting(PendingSetting& pending) {
  if (!pending.request && gimbal_settings_client_->service_is_ready()) {
    pending.request.emplace(gimbal_settings_client_, pending.parameters);
  }
}

void GimbalTaskExecutor::poll() {
  std::optional<PendingSetting> finished;
  bool success = false;
  std::string reason;
  {
    std::lock_guard<std::mutex> lock(pending_setting_mutex_);
    if (!pending_setting_) return;
    auto& pending = *pending_setting_;
    try {
      if (pending.request && pending.request->wait_for(0s) == std::future_status::ready) {
        const auto response = pending.request->get();
        success = response && response->result.successful;
        reason = response ? response->result.reason : "gimbal camera settings service returned no response";
      } else if (std::chrono::steady_clock::now() >= pending.deadline) {
        reason = pending.request ? "gimbal camera setting timed out before readback confirmation"
                                 : "gimbal camera settings service unavailable before deadline";
      } else {
        try_send_setting(pending);
        return;
      }
    } catch (const std::exception& error) {
      reason = error.what();
    }
    pending.request.reset();
    finished = std::move(pending_setting_);
    pending_setting_.reset();
  }
  finish_setting(*finished, success, std::move(reason));
}

void GimbalTaskExecutor::cancel() {
  std::lock_guard<std::mutex> lock(pending_setting_mutex_);
  pending_setting_.reset();
}

void GimbalTaskExecutor::finish_setting(
    const PendingSetting& pending, bool success, std::string reason) {
  const auto& event = pending.event;
  const auto& name = pending.name;
  std::vector<PluginEventField> fields{
      event_field("task_id", "动作ID", "integer", std::to_string(event.task_id)),
      event_field("waypoint_id", "航点ID", "integer", std::to_string(event.waypoint_id))};
  if (success) {
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    fields.push_back(event_field("applied", "生效设置", "json", Json::writeString(writer, pending.applied)));
  } else {
    if (reason.empty()) reason = "gimbal rejected the camera setting";
    fields.push_back(event_field("message", "中文说明", "text", name + "失败"));
    fields.push_back(event_field("reason", "失败原因", "text", reason));
  }
  publish_(event, event.task_type + (success ? ".complete" : ".error"),
           name + (success ? "完成" : "失败"), success ? "info" : "error", fields);
  result_(event, success, reason);
}

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::GimbalTaskExecutor, inspection_task_hub::ITaskPlugin)
