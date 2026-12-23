#include <algorithm>
#include <cmath>
#include <map>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "plugins/task_plugin.hpp"
#include "traffic/region_observer.hpp"
#include "traffic/traffic_gate.hpp"

namespace inspection_task_hub {
namespace {

using namespace std::chrono_literals;
using Control = rcl_interfaces::srv::SetParametersAtomically;
constexpr char kField[] = "traffic_control";

YAML::Node traffic_config(const RouteDef& route) {
  const auto field = route.plugin_config.find(kField);
  if (field == route.plugin_config.end()) return YAML::Node(YAML::NodeType::Undefined);
  return std::any_cast<YAML::Node>(field->second);
}

void validate_traffic_config(const YAML::Node& marker) {
  if (!marker.IsDefined()) return;
  if (!marker.IsMap() || !marker["required"].IsDefined() || !marker["required"].IsScalar() ||
      marker["required"].Scalar() != "true" || !marker["config_digest"].IsDefined() ||
      !marker["config_digest"].IsScalar())
    throw std::runtime_error("TRAFFIC_CONTROL_UNAVAILABLE: invalid traffic requirement");
  const auto digest = marker["config_digest"].Scalar();
  if (digest.size() != 64 || !std::all_of(digest.begin(), digest.end(), [](char c) {
        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
      }))
    throw std::runtime_error("TRAFFIC_CONTROL_UNAVAILABLE: invalid traffic configuration digest");
}

class TrafficControlPlugin : public ITaskPlugin, public ITaskExecutor {
 public:
  void initialize(TaskPluginContext& ctx) override;
  std::vector<TaskExecutorRoute> routes() const override { return {{"traffic_wait", "traffic_wait"}}; }
  void execute(const Event& event, ExecutorContext&) override {
    std::lock_guard<std::mutex> lock(wait_mutex_);
    wait_event_ = event;
  }
  void cancel() override {
    std::lock_guard<std::mutex> lock(wait_mutex_);
    wait_event_.reset();
  }
  void on_pause() override { cancel(); }

 private:
  rclcpp::Node* node_ = nullptr;
  TaskPluginContext::ControlPlaneHooks hooks_;
  TrafficGate traffic_gate_;
  RegionObserver regions_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr navigation_health_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  std::chrono::steady_clock::time_point health_received_{};
  bool health_pending_ = false, navigation_active_ = false;
  uint64_t health_generation_ = 0;
  std::chrono::steady_clock::time_point health_requested_{};
  std::string configured_map_;
  void refresh_map();
  TaskPluginContext::TaskResult task_result_;
  std::mutex wait_mutex_;
  std::optional<Event> wait_event_;
  std::set<uint32_t> authorized_waits_;
  std::map<std::string, nlohmann::json> insertions_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr traffic_capabilities_service_;
  rclcpp::Service<Control>::SharedPtr traffic_control_service_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr traffic_state_pub_;
  rclcpp::TimerBase::SharedPtr traffic_state_timer_;

  bool pause_traffic_route();
  void handle_traffic_control(const std::shared_ptr<Control::Request> request,
                              std::shared_ptr<Control::Response> response);
  void publish_traffic_state();
};

    void TrafficControlPlugin::initialize(TaskPluginContext& ctx)
    {
        node_ = &ctx.node();
        if (!node_->declare_parameter<bool>("traffic_control_enabled", true)) return;
        hooks_ = ctx.control_plane_hooks();
        TaskConfigOptions wait_options;
        wait_options.execution.event_type = "traffic_wait";
        wait_options.execution.runtime_timeout = true;
        wait_options.execution.restart_after_pause = true;
        wait_options.execution.result_display_name = "窄路授权等待";
        ctx.register_config(
            "traffic_wait", [](TaskDef&, const YAML::Node&, const YAML::Node&) {}, wait_options);
        ctx.register_executor(*this);
        task_result_ = ctx.task_result_callback();
        hooks_.set_route_completion_guard(
            [this]() { return !traffic_gate_.enabled() || traffic_gate_.completion_authorized.load(); });
        const auto group = ctx.reentrant_callback_group();
        configured_map_ =
            node_->declare_parameter<std::string>("traffic_map_package", "");
        navigation_health_ = node_->create_client<std_srvs::srv::Trigger>(
            "/navigation_supervisor/health", rclcpp::ServicesQoS(), group);
        map_timer_ =
            node_->create_wall_timer(1s, [this]() { refresh_map(); }, group);
        if (!configured_map_.empty()) {
          regions_.configure(configured_map_);
          navigation_active_ = true;
        }
        ctx.register_route_config(kField, {
            [](const YAML::Node& value, RouteDef& route) {
                if (value.IsDefined()) route.plugin_config[kField] = value;
            }, traffic_config});
        ctx.register_route_validator([](const RouteDef& route) {
            validate_traffic_config(traffic_config(route));
        });
        hooks_.on_route_start([this](const RouteDef& route) {
            try {
                traffic_gate_.configure(traffic_config(route), route.route_name);
                cancel();
                insertions_.clear();
                {
                  std::lock_guard<std::mutex> lock(wait_mutex_);
                  authorized_waits_.clear();
                }
            } catch (const std::exception& error) {
                throw std::runtime_error(std::string("TRAFFIC_CONFIGURATION_FAILED: ") + error.what());
            }
        });
        traffic_capabilities_service_ = node_->create_service<std_srvs::srv::Trigger>(
            "/task_hub/traffic/capabilities", [this](
                                                  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                                  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
            {
        response->success = true;
        response->message = traffic_gate_.capabilities().dump(); }, rclcpp::ServicesQoS(), group);
        traffic_control_service_ = node_->create_service<Control>(
            "/task_hub/traffic/control",
            [this](std::shared_ptr<rclcpp::Service<Control>> service,
                   std::shared_ptr<rmw_request_id_t> header,
                   std::shared_ptr<Control::Request> request)
            {
                auto response = std::make_shared<Control::Response>();
                const auto reply = [this, service, header, response]()
                {
                    try
                    {
                        service->send_response(*header, *response);
                    }
                    catch (const std::exception &error)
                    {
                        RCLCPP_WARN(node_->get_logger(), "Traffic control response could not be sent: %s", error.what());
                    }
                };
                // Share dev's bounded worker: never wait for navigation from a
                // ROS service callback or compete with priority route cancel.
                if (!hooks_.submit([this, request, response, reply]()
                                                  {
                        handle_traffic_control(request, response);
                        reply(); }))
                {
                    response->result.successful = false;
                    response->result.reason = "Task control busy; retry later";
                    reply();
                }
            },
            rclcpp::ServicesQoS(), group);
        traffic_state_pub_ = node_->create_publisher<std_msgs::msg::String>("/task_hub/traffic/state", 10);
        traffic_state_timer_ = node_->create_wall_timer(100ms, [this]()
                                                 { publish_traffic_state(); }, group);
    }

    void TrafficControlPlugin::refresh_map() {
      auto lock = hooks_.try_lock();
      if (!lock.owns_lock()) return;
      if (!configured_map_.empty()) {
        try {
          regions_.configure(configured_map_);
          navigation_active_ = true;
        } catch (const std::exception& error) {
          navigation_active_ = false;
          regions_.invalidate();
          RCLCPP_WARN(node_->get_logger(), "区域标注不可用：%s", error.what());
        }
        return;
      }
      const auto now = std::chrono::steady_clock::now();
      if (health_pending_ && now - health_requested_ > 2s) {
        navigation_health_->prune_pending_requests();
        ++health_generation_;
        health_pending_ = false;
      }
      if (health_pending_ || !navigation_health_->service_is_ready()) return;
      health_pending_ = true;
      health_requested_ = now;
      const auto generation = ++health_generation_;
      navigation_health_->async_send_request(
          std::make_shared<std_srvs::srv::Trigger::Request>(),
          [this, generation](
              rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            auto lock = hooks_.lock();
            if (generation != health_generation_) return;
            health_pending_ = false;
            try {
              const auto response = future.get();
              const auto value = nlohmann::json::parse(response->message);
              const auto modules = value.at("modules");
              navigation_active_ =
                  response->success && !value.at("transitioning").get<bool>() &&
                  std::find(modules.begin(), modules.end(), "slam") !=
                      modules.end();
              regions_.configure(value.at("map_package").get<std::string>());
              health_received_ = std::chrono::steady_clock::now();
              if (!navigation_active_) regions_.invalidate();
            } catch (const std::exception& error) {
              navigation_active_ = false;
              regions_.invalidate();
              RCLCPP_WARN(node_->get_logger(), "区域监测等待地图：%s",
                          error.what());
            }
          });
    }

    bool TrafficControlPlugin::pause_traffic_route()
    {
        const auto owner = traffic_gate_.context.at("owner").get<std::string>();
        const auto before = hooks_.owner_pause_state();
        if (before["owner"] != owner || before["route_state"] != static_cast<int>(RouteStateEnum::PAUSED))
            traffic_gate_.pause_confirmed = false;
        if (traffic_gate_.pause_confirmed && hooks_.navigation_stopped()) return true;
        traffic_gate_.pause_confirmed = hooks_.pause_and_confirm_nav_stop(owner);
        return traffic_gate_.pause_confirmed;
    }

    void TrafficControlPlugin::handle_traffic_control(
        const std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Request> request,
        std::shared_ptr<rcl_interfaces::srv::SetParametersAtomically::Response> response)
    {
        auto command_lock = hooks_.lock();
        try
        {
            const std::map<std::string, uint8_t> fields = {
                {"command", 4}, {"route_name", 4}, {"execution_id", 4}, {"instance_id", 4}, {"owner", 4}, {"command_sequence", 2}, {"pause_generation", 2}, {"issued_ns", 2}, {"valid_until_ns", 2}};
            const std::map<std::string, uint8_t> optional_fields = {
                {"waypoints", 4}, {"task_id", 2}, {"operation_id", 4}};
            nlohmann::json value;
            for (const auto &parameter : request->parameters)
            {
                const auto found = fields.find(parameter.name);
                const auto optional = optional_fields.find(parameter.name);
                const auto expected_type = found != fields.end()               ? found->second
                                           : optional != optional_fields.end() ? optional->second
                                                                               : 0;
                if (expected_type == 0 || parameter.value.type != expected_type ||
                    value.contains(parameter.name))
                  throw std::runtime_error("invalid/duplicate traffic control parameter");
                if (parameter.value.type == 4)
                    value[parameter.name] = parameter.value.string_value;
                else
                    value[parameter.name] = parameter.value.integer_value;
            }
            if (!std::all_of(fields.begin(), fields.end(),
                             [&](const auto& field) { return value.contains(field.first); }) ||
                value.size() < fields.size() || !traffic_gate_.enabled())
              throw std::runtime_error("traffic control is not enabled for this route");
            const auto nav = nlohmann::json::parse(hooks_.navigation_results_json());
            if (value["route_name"] != nav.at("route_name") || value["execution_id"] != nav.at("execution_id") ||
                value["instance_id"] != traffic_gate_.instance_id() || value["owner"] != traffic_gate_.context["owner"])
                throw std::runtime_error("traffic control route/execution/owner mismatch");
            const auto issued = value["issued_ns"].get<int64_t>();
            const auto now = node_->now().nanoseconds();
            if (issued < now - 2000000000LL || issued > now + 250000000LL)
                throw std::runtime_error("expired traffic control command");
            const auto sequence = value["command_sequence"].get<int64_t>();
            if (sequence <= 0 || value["pause_generation"].get<int64_t>() < 0)
                throw std::runtime_error("invalid traffic control sequence/generation");
            if (static_cast<uint64_t>(sequence) <= traffic_gate_.sequence)
            {
                if (value != traffic_gate_.last_command)
                    throw std::runtime_error("stale or conflicting traffic control command");
                response->result.successful = traffic_gate_.last_success;
                response->result.reason = traffic_gate_.last_reason;
                return; // Duplicate calls do not repeat cancellation or extend liveness.
            }
            const auto command = value["command"].get<std::string>();
            for (const auto& field : optional_fields) {
              if (value.contains(field.first) && !((command == "insert" && field.first != "task_id") ||
                                                   (command == "authorize_wait" && field.first == "task_id")))
                throw std::runtime_error("交通命令包含不适用的参数");
            }
            const auto owner = value["owner"].get<std::string>();
            const auto state = hooks_.route_state();
            bool success = false;
            std::string reason;
            if (command == "pause" && (state == RouteStateEnum::RUNNING || state == RouteStateEnum::PAUSED))
            {
                success = pause_traffic_route();
                reason = success ? "Traffic pause confirmed; navigation stopped" : "Traffic pause not confirmed or another pause owns the route";
            }
            else if (command == "resume")
            {
                const auto valid_until = value["valid_until_ns"].get<int64_t>();
                if (valid_until <= now || valid_until > now + 1000000000LL)
                    throw std::runtime_error("traffic grant expired before resume");
                if (!hooks_.navigation_mode_allows_resume())
                    throw std::runtime_error("Switch to nav via /switch_robot_mode before traffic resume");
                if (traffic_gate_.pause_confirmed)
                {
                    success = hooks_.resume_with_owner(owner, value["pause_generation"].get<uint64_t>());
                    if (success) traffic_gate_.pause_confirmed = false;
                }
                reason = success ? "Traffic hold resumed original route" : "Resume blocked: alarm, other pause or unconfirmed navigation stop";
            }
            else if (command == "release")
            {
                success = hooks_.release_owner(owner);
                if (success)
                    traffic_gate_.pause_confirmed = false;
                reason = success ? "Traffic hold released without resuming" : "No matching traffic hold";
            }
            else if (command == "keepalive")
            {
                success = true;
                reason = "Traffic observer alive";
            } else if (command == "insert") {
              const auto operation_id = value.value("operation_id", std::string{});
              if (operation_id.empty() || operation_id.size() > 128)
                throw std::runtime_error("插入命令缺少有效 operation_id");
              const auto previous = insertions_.find(operation_id);
              if (previous != insertions_.end()) {
                if (previous->second.at("waypoints") != value.at("waypoints"))
                  throw std::runtime_error("同一插入操作内容不一致");
                response->result.successful = true;
                response->result.reason = previous->second.at("result").dump();
                return;
              }
              if (!value.contains("waypoints") || !value["waypoints"].is_string())
                throw std::runtime_error("交通插入命令缺少 waypoints JSON");
              auto additions_json = nlohmann::json::parse(value["waypoints"].get<std::string>());
              if (!additions_json.is_array() || additions_json.empty() || additions_json.size() > 2)
                throw std::runtime_error("交通插入段必须包含一个或两个航点");
              std::vector<TrafficWaypoint> additions;
              for (const auto& item : additions_json) {
                if (!item.is_object() || !item.contains("map_id") || !item["map_id"].is_string() ||
                    !item.contains("position") || !item["position"].is_array() ||
                    item["position"].size() != 3 || !item.contains("orientation") ||
                    !item["orientation"].is_array() || item["orientation"].size() != 4 ||
                    item.contains("yaw") ||
                    !std::all_of(item["orientation"].begin(), item["orientation"].end(),
                                 [](const auto& component) { return component.is_number(); }) ||
                    (item.contains("wait") && !item["wait"].is_boolean()))
                  throw std::runtime_error("交通插入航点格式无效");
                TrafficWaypoint waypoint;
                waypoint.map_id = item["map_id"].get<std::string>();
                waypoint.x = item["position"][0].get<double>();
                waypoint.y = item["position"][1].get<double>();
                waypoint.z = item["position"][2].get<double>();
                waypoint.orientation = item["orientation"].get<std::array<double, 4>>();
                waypoint.wait_for_authorization = item.value("wait", false);
                additions.push_back(std::move(waypoint));
              }
              for (const auto& waypoint : additions)
                if (waypoint.map_id.empty() || !std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
                    !std::isfinite(waypoint.z))
                  throw std::runtime_error("交通插入航点坐标无效");
              const auto before_insert = hooks_.owner_pause_state();
              if (hooks_.route_state() == RouteStateEnum::PAUSED && !hooks_.navigation_stopped())
                throw std::runtime_error("插入前停车未确认");
              const bool was_running = hooks_.route_state() == RouteStateEnum::RUNNING;
              if (was_running && before_insert.value("waypoint_state", 0) ==
                                     static_cast<int>(WaypointStateEnum::NAVIGATING)) {
                if (!pause_traffic_route()) throw std::runtime_error("插入前无法确认原导航已停止");
              }
              const auto inserted = hooks_.insert_traffic_waypoints(additions);
              traffic_gate_.completion_authorized = false;
              nlohmann::json reply{{"waypoint_ids", inserted.waypoint_ids},
                                   {"wait_task_ids", inserted.wait_task_ids}};
              insertions_[operation_id] = {{"waypoints", value["waypoints"]}, {"result", reply}};
              reason = reply.dump();
              success = true;
              const auto paused = hooks_.owner_pause_state();
              if (was_running && paused.value("route_state", 0) == static_cast<int>(RouteStateEnum::PAUSED) &&
                  paused.value("owner", std::string{}) == owner && !paused.value("other_pause", true)) {
                const auto generation = paused.value("pause_generation", uint64_t{0});
                if (hooks_.resume_with_owner(owner, generation)) traffic_gate_.pause_confirmed = false;
              }
            } else if (command == "authorize_wait") {
              if (!value.contains("task_id") || value["task_id"].get<int64_t>() <= 0 ||
                  value["task_id"].get<int64_t>() > UINT32_MAX)
                throw std::runtime_error("授权等待命令缺少有效 task_id");
              if (value.value("valid_until_ns", int64_t{0}) <= now ||
                  value.value("valid_until_ns", int64_t{0}) > now + 1000000000LL || hooks_.alarm_active() ||
                  hooks_.route_state() != RouteStateEnum::RUNNING)
                throw std::runtime_error("等待授权已过期或路线当前禁止通行");
              std::optional<Event> event;
              {
                std::lock_guard<std::mutex> lock(wait_mutex_);
                const auto task_id = value["task_id"].get<uint32_t>();
                success = authorized_waits_.count(task_id) != 0;
                if (wait_event_ && wait_event_->task_id == task_id) {
                  event = std::move(wait_event_);
                  wait_event_.reset();
                  authorized_waits_.insert(task_id);
                  success = true;
                }
              }
              if (event) task_result_(*event, true, "已获得窄路通行许可");
              reason = success ? "窄路等待已获准" : "TaskHub 未找到匹配的活动交通等待动作";
            } else if (command == "complete") {
              const auto nav_result = nlohmann::json::parse(hooks_.navigation_results_json());
              if (!hooks_.owner_pause_state().value("route_tail", false) ||
                  !nav_result.value("pending_waypoint_ids", nlohmann::json::array()).empty())
                throw std::runtime_error("仍有未完成航点，不能结束交通路线");
              traffic_gate_.completion_authorized = true;
              success = true;
              reason = "交通路线收尾已确认";
            } else {
              reason = "Traffic command unsupported for current route state";
            }
            traffic_gate_.sequence = static_cast<uint64_t>(sequence);
            traffic_gate_.last_command = value;
            traffic_gate_.last_success = success;
            traffic_gate_.last_reason = reason;
            if (success)
                traffic_gate_.deadline = std::chrono::steady_clock::now() + 2s;
            response->result.successful = success;
            response->result.reason = reason;
            if (command != "keepalive")
                RCLCPP_INFO(node_->get_logger(), "交通控制：route=%s，command=%s，success=%s，%s",
                            value["route_name"].get<std::string>().c_str(), command.c_str(), success ? "true" : "false", reason.c_str());
        }
        catch (const std::exception &error)
        {
            response->result.successful = false;
            response->result.reason = error.what();
        }
    }

    void TrafficControlPlugin::publish_traffic_state()
    {
        auto command_lock = hooks_.try_lock();
        if (!command_lock.owns_lock()) return;
        const auto route_state = hooks_.route_state();
        const bool active = route_state == RouteStateEnum::RUNNING || route_state == RouteStateEnum::PAUSED;
        const auto before = hooks_.owner_pause_state();
        const bool pending_traffic_stop = route_state == RouteStateEnum::PAUSED &&
                                          before["owner"] == traffic_gate_.context["owner"] && !traffic_gate_.pause_confirmed;
        if (traffic_gate_.enabled() && active &&
            std::chrono::steady_clock::now() >= traffic_gate_.deadline &&
            (route_state == RouteStateEnum::RUNNING || pending_traffic_stop)) {
          // The timer only schedules work; ROS threads remain available for
          // cancellation results and dev's status/localization callbacks.
          hooks_.submit(
              [this]() {
                auto lock = hooks_.lock();
                if (!traffic_gate_.enabled() || hooks_.route_cancel_requested() ||
                    std::chrono::steady_clock::now() < traffic_gate_.deadline)
                  return;
                const auto state = hooks_.route_state();
                if (state != RouteStateEnum::RUNNING && state != RouteStateEnum::PAUSED)
                  return;
                RCLCPP_WARN(node_->get_logger(), "交通观察者失联，复用路线暂停并确认导航停止");
                (void)pause_traffic_route();
                traffic_gate_.deadline = std::chrono::steady_clock::now() + 2s;
              });
        }
        auto value = hooks_.owner_pause_state();
        value["instance_id"] = traffic_gate_.instance_id();
        value["context"] = traffic_gate_.context;
        value["sequence"] = ++traffic_gate_.observation_sequence;
        value["stamp_ns"] = node_->now().nanoseconds();
        value["pause_confirmed"] = traffic_gate_.pause_confirmed && value["route_state"] == static_cast<int>(RouteStateEnum::PAUSED);
        value["completion_authorized"] = traffic_gate_.completion_authorized.load();
        const auto navigation_json = hooks_.navigation_results_json();
        value["reached_waypoint_ids"] =
            navigation_json.empty()
                ? nlohmann::json::array()
                : nlohmann::json::parse(navigation_json)
                      .value("reached_waypoint_ids", nlohmann::json::array());
        {
          std::lock_guard<std::mutex> lock(wait_mutex_);
          value["waiting_task_id"] = wait_event_ ? wait_event_->task_id : 0;
        }
        value["alarm_active"] = hooks_.alarm_active();
        value["navigation_stopped"] = hooks_.navigation_stopped();
        const auto now = std::chrono::steady_clock::now();
        bool region_pose_valid = false;
        const bool map_available =
            navigation_active_ &&
            (!configured_map_.empty() || now - health_received_ <= 3s);
        if (const auto observation = hooks_.odometry_observation())
        {
            const auto received = observation->received_at;
            const int64_t stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                received.time_since_epoch()).count();
            const auto& pose = observation->pose;
            const auto& point = pose.pose.position;
            if (std::chrono::steady_clock::now() - received <= 500ms &&
                !pose.header.frame_id.empty() && std::isfinite(point.x) && std::isfinite(point.y))
            {
              if (map_available) {
                regions_.observe(pose.header.frame_id, point.x, point.y,
                                 received);
                region_pose_valid = true;
              }
              value["pose"] = {{"map_id", pose.header.frame_id},
                               {"stamp_ns", stamp},
                               {"sequence", stamp},
                               {"position", {point.x, point.y, std::isfinite(point.z) ? point.z : 0.0}}};
            }
        }
        if (!region_pose_valid) regions_.invalidate();
        value["observation"] = regions_.snapshot(region_pose_valid);
        std_msgs::msg::String message;
        message.data = value.dump();
        traffic_state_pub_->publish(message);
    }

}  // namespace
}  // namespace inspection_task_hub

PLUGINLIB_EXPORT_CLASS(inspection_task_hub::TrafficControlPlugin, inspection_task_hub::ITaskPlugin)
