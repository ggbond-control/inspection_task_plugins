#pragma once

#include <string>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace inspection_task_plugins {

std::string gas_properties(const diagnostic_msgs::msg::DiagnosticStatus& status);
std::string atmospheric_properties(const diagnostic_msgs::msg::DiagnosticStatus& status);
std::string acoustic_properties(const diagnostic_msgs::msg::DiagnosticStatus& status);

}  // namespace inspection_task_plugins
