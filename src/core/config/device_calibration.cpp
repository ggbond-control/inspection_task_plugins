#include "executors/device_calibration.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace inspection_task_plugins {

DeviceCalibration load_device_calibration(const std::string& path) {
  DeviceCalibration calibration;
  calibration.source_path = path.empty()
      ? ament_index_cpp::get_package_share_directory("inspection_task_plugins") +
            "/config/device_calibration/d1m.yaml"
      : path;
  calibration.source_path = std::filesystem::absolute(calibration.source_path).lexically_normal().string();
  try {
    const auto root = YAML::LoadFile(calibration.source_path);
    if (!root.IsMap() || !root["version"] || root["version"].as<int>() != 1) {
      throw std::runtime_error("version must be 1");
    }
    const auto gimbal = root["gimbal"];
    if (!gimbal || !gimbal.IsMap()) {
      throw std::runtime_error("gimbal must be a map");
    }
    const auto offset = gimbal["mount_offset"];
    if (!offset || !offset.IsSequence() || offset.size() != 3) {
      throw std::runtime_error("gimbal.mount_offset must contain exactly 3 finite numbers (meters)");
    }
    for (size_t i = 0; i < 3; ++i) {
      // yaml-cpp also converts quoted numeric strings; reject explicit string scalars.
      if (!offset[i].IsScalar() || offset[i].Tag() == "!" ||
          offset[i].Tag() == "tag:yaml.org,2002:str") {
        throw std::runtime_error("gimbal.mount_offset must contain numeric scalars");
      }
      calibration.gimbal_mount_offset[i] = offset[i].as<double>();
      if (!std::isfinite(calibration.gimbal_mount_offset[i])) {
        throw std::runtime_error("gimbal.mount_offset must contain finite numbers");
      }
    }
  } catch (const std::exception& e) {
    throw std::runtime_error("Invalid device calibration '" + calibration.source_path + "': " + e.what());
  }
  return calibration;
}

}  // namespace inspection_task_plugins
