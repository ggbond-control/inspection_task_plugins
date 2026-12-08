#pragma once

#include "monitoring/thermal_alarm_sample.hpp"
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace inspection_task_hub {

bool parse_thermal_camera_status(const diagnostic_msgs::msg::DiagnosticStatus& diag,
                                ThermalCameraStatus* output,
                                std::string* error_msg = nullptr);

}  // namespace inspection_task_hub
