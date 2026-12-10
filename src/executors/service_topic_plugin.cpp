#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "plugins/task_plugin.hpp"

namespace inspection_task_plugins {
namespace hub = inspection_task_hub;

class ServiceTopicPlugin : public hub::ITaskPlugin, public hub::ITaskExecutor {
 public:
  void initialize(hub::TaskPluginContext& context) override {
    node_ = &context.node();
    callback_group_ = context.reentrant_callback_group();
    result_ = context.task_result_callback();
    hub::TaskConfigOptions options;
    options.consumes_data = true;
    options.supports_multi_waypoint = false;
    context.register_config("service_topic", [this](hub::TaskDef& task, const YAML::Node&,
                                                     const YAML::Node& data) {
      if (!data.IsMap() || static_cast<bool>(data["service"]) == static_cast<bool>(data["topic"])) {
        throw std::invalid_argument("service_topic requires exactly one of data.service and data.topic");
      }
      const bool service = static_cast<bool>(data["service"]);
      const auto endpoint = data[service ? "service" : "topic"].as<std::string>();
      if (endpoint.empty()) throw std::invalid_argument("service_topic endpoint is empty");
      task.parameters["endpoint"] = rclcpp::expand_topic_or_service_name(
          endpoint, node_->get_name(), node_->get_namespace(), service);
      task.parameters["transport"] = service ? "service" : "topic";
      if (!service) task.parameters["message"] = data["message"].as<std::string>();
    }, std::move(options));
    context.register_executor(*this);
  }

  std::vector<hub::TaskExecutorRoute> routes() const override {
    return {{"service_topic", hub::kExecuteRegisteredTask}};
  }

  void execute(const hub::Event& event, hub::ExecutorContext&) override {
    try {
      const auto& endpoint = event.task_parameters.at("endpoint");
      Pending next;
      next.command = event;
      next.deadline = std::chrono::steady_clock::now() + std::chrono::seconds(event.timeout_seconds);
      std::lock_guard<std::mutex> lock(mutex_);
      if (event.task_parameters.at("transport") == "topic") {
        auto& publisher = publishers_[endpoint];
        if (!publisher) {
          publisher = node_->create_publisher<std_msgs::msg::String>(endpoint, rclcpp::QoS(1));
        }
        next.publisher = publisher;
      } else {
        auto& client = clients_[endpoint];
        if (!client) {
          client = node_->create_client<std_srvs::srv::Trigger>(
              endpoint, rclcpp::ServicesQoS(), callback_group_);
        }
        next.client = client;
      }
      clear_pending();
      pending_.emplace(std::move(next));
    } catch (const std::exception& error) {
      result_(event, false, error.what());
    }
  }

  void poll() override {
    std::optional<Pending> finished;
    bool success = false;
    std::string message;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!pending_) return;
      auto& [event, deadline, publisher, client, request] = *pending_;
      try {
        if (request && request->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
          const auto response = request->get();
          success = response->success;
          message = response->message;
        } else if (std::chrono::steady_clock::now() >= deadline) {
          if (request) client->remove_pending_request(request->request_id);
          message = publisher ? "Topic subscriber wait timed out" : "Trigger service timed out";
        } else if (publisher && publisher->get_subscription_count() != 0) {
          std_msgs::msg::String payload;
          payload.data = event.task_parameters.at("message");
          publisher->publish(payload);
          success = true;
        } else {
          if (client && !request && client->service_is_ready()) {
            request.emplace(client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>()));
          }
          return;
        }
      } catch (const std::exception& error) {
        message = error.what();
      }
      finished = std::move(pending_);
      pending_.reset();
    }
    result_(finished->command, success, message);
  }

  void cancel() override {
    std::lock_guard<std::mutex> lock(mutex_);
    clear_pending();
  }

 private:
  void clear_pending() {
    if (pending_ && pending_->request) {
      pending_->client->remove_pending_request(pending_->request->request_id);
    }
    pending_.reset();
  }

  using TriggerClient = rclcpp::Client<std_srvs::srv::Trigger>;
  struct Pending {
    hub::Event command{};
    std::chrono::steady_clock::time_point deadline;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
    TriggerClient::SharedPtr client;
    std::optional<TriggerClient::FutureAndRequestId> request;
  };

  rclcpp::Node* node_ = nullptr;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  hub::TaskPluginContext::TaskResult result_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> publishers_;
  std::map<std::string, TriggerClient::SharedPtr> clients_;
  std::mutex mutex_;
  std::optional<Pending> pending_;
};

}  // namespace inspection_task_plugins

PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::ServiceTopicPlugin, inspection_task_hub::ITaskPlugin)
