#pragma once

#include <array>
#include <string>

namespace inspection_task_plugins {

struct DeviceCalibration {
  int version = 1;
  std::string source_path;
  std::array<double, 3> gimbal_mount_offset{0.0, 0.0, 0.0};
};

// Empty path selects the package's config/device_calibration/d1m.yaml.
DeviceCalibration load_device_calibration(const std::string& path);

}  // namespace inspection_task_plugins
