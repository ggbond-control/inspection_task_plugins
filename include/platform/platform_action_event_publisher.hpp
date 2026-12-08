#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <inspection_interfaces/msg/platform_event.hpp>

#include "plugins/platform_sink.hpp"

namespace inspection_task_hub {

class PlatformActionEventPublisher {
 public:
  using Field = PluginEventField;

  explicit PlatformActionEventPublisher(rclcpp::Node* node,
                                        const std::string& topic_name = "/platform/action_events");

  void publish(const std::string& tid,
               const std::string& identifier,
               const std::string& name,
               const std::string& type,
               const std::vector<Field>& output_data = {}) const;

  static Field field(const std::string& identifier,
                     const std::string& name,
                     const std::string& type,
                     const std::string& value,
                     const std::string& specs_json = "");

 private:
  rclcpp::Node* node_;
  rclcpp::Publisher<inspection_interfaces::msg::PlatformEvent>::SharedPtr publisher_;
};

}  // namespace inspection_task_hub
