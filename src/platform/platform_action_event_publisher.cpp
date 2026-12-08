#include "platform/platform_action_event_publisher.hpp"

namespace inspection_task_hub {

PlatformActionEventPublisher::PlatformActionEventPublisher(rclcpp::Node* node,
                                                           const std::string& topic_name)
    : node_(node) {
  publisher_ = node_->create_publisher<inspection_interfaces::msg::PlatformEvent>(
      topic_name, rclcpp::QoS(rclcpp::KeepLast(100)).reliable());
}

void PlatformActionEventPublisher::publish(const std::string& tid,
                                           const std::string& identifier,
                                           const std::string& name,
                                           const std::string& type,
                                           const std::vector<Field>& output_data) const {
  auto msg = inspection_interfaces::msg::PlatformEvent();
  msg.tid = tid;
  msg.identifier = identifier;
  msg.name = name;
  msg.type = type;
  msg.timestamp = node_->now();
  msg.output_data.reserve(output_data.size());
  for (const auto& field : output_data) {
    auto output = inspection_interfaces::msg::EventField();
    output.identifier = field.identifier;
    output.name = field.name;
    output.type = field.type;
    output.value = field.value;
    output.specs_json = field.specs_json;
    msg.output_data.push_back(std::move(output));
  }
  publisher_->publish(msg);
}

PlatformActionEventPublisher::Field PlatformActionEventPublisher::field(
    const std::string& identifier,
    const std::string& name,
    const std::string& type,
    const std::string& value,
    const std::string& specs_json) {
  return Field{identifier, name, type, value, specs_json};
}

}  // namespace inspection_task_hub
