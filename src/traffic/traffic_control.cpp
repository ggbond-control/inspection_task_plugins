#include "traffic/traffic_gate.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/srv/set_parameters_atomically.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "plugins/task_plugin.hpp"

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

class TrafficControlPlugin : public ITaskPlugin {
 public:
  void initialize(TaskPluginContext& ctx) override;

 private:
  rclcpp::Node* node_ = nullptr;
  TaskPluginContext::ControlPlaneHooks hooks_;
  TrafficGate traffic_gate_;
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
        const auto group = ctx.reentrant_callback_group();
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
            nlohmann::json value;
            for (const auto &parameter : request->parameters)
            {
                const auto found = fields.find(parameter.name);
                if (found == fields.end() || parameter.value.type != found->second || value.contains(parameter.name))
                    throw std::runtime_error("invalid/duplicate traffic control parameter");
                if (parameter.value.type == 4)
                    value[parameter.name] = parameter.value.string_value;
                else
                    value[parameter.name] = parameter.value.integer_value;
            }
            if (value.size() != fields.size() || !traffic_gate_.enabled())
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
            }
            else
            {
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
        if (!command_lock.owns_lock() || !traffic_gate_.enabled())
            return;
        const auto route_state = hooks_.route_state();
        const bool active = route_state == RouteStateEnum::RUNNING || route_state == RouteStateEnum::PAUSED;
        const auto before = hooks_.owner_pause_state();
        const bool pending_traffic_stop = route_state == RouteStateEnum::PAUSED &&
                                          before["owner"] == traffic_gate_.context["owner"] && !traffic_gate_.pause_confirmed;
        if (active && std::chrono::steady_clock::now() >= traffic_gate_.deadline &&
            (route_state == RouteStateEnum::RUNNING || pending_traffic_stop))
        {
            // The timer only schedules work; ROS threads remain available for
            // cancellation results and dev's status/localization callbacks.
            hooks_.submit([this]()
                                         {
                auto lock = hooks_.lock();
                if (!traffic_gate_.enabled() || hooks_.route_cancel_requested() ||
                    std::chrono::steady_clock::now() < traffic_gate_.deadline) return;
                const auto state = hooks_.route_state();
                if (state != RouteStateEnum::RUNNING && state != RouteStateEnum::PAUSED) return;
                RCLCPP_WARN(node_->get_logger(), "交通观察者失联，复用路线暂停并确认导航停止");
                (void)pause_traffic_route();
                traffic_gate_.deadline = std::chrono::steady_clock::now() + 2s; });
        }
        auto value = hooks_.owner_pause_state();
        value["instance_id"] = traffic_gate_.instance_id();
        value["context"] = traffic_gate_.context;
        value["sequence"] = ++traffic_gate_.observation_sequence;
        value["stamp_ns"] = node_->now().nanoseconds();
        value["pause_confirmed"] = traffic_gate_.pause_confirmed && value["route_state"] == static_cast<int>(RouteStateEnum::PAUSED);
        value["alarm_active"] = hooks_.alarm_active();
        value["navigation_stopped"] = hooks_.navigation_stopped();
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
                value["pose"] = {{"map_id", pose.header.frame_id}, {"stamp_ns", stamp},
                                 {"sequence", stamp}, {"position", {point.x, point.y}}};
            }
        }
        std_msgs::msg::String message;
        message.data = value.dump();
        traffic_state_pub_->publish(message);
    }

}  // namespace
}  // namespace inspection_task_hub

PLUGINLIB_EXPORT_CLASS(inspection_task_hub::TrafficControlPlugin, inspection_task_hub::ITaskPlugin)
