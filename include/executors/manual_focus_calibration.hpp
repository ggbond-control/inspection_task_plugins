#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

namespace inspection_task_plugins {
// Loading a route validates the selected model without assuming a robot distance.
inline YAML::Node manual_focus_fit(const std::string& path, double zoom) {
  if (!std::isfinite(zoom)) throw std::runtime_error("manual focus requires finite zoom");
  const auto root = YAML::LoadFile(path);
  if (root["version"].as<int>() != 1 || root["distance_metric"].as<std::string>() != "xy") {
    throw std::runtime_error("unsupported manual focus calibration schema");
  }
  for (const auto& entry : root["calibrations"]) {
    if (std::abs(entry["zoom_level"].as<double>() - zoom) > 1e-6) continue;
    const auto fit = entry["fit"];
    const auto model = fit["model"].as<std::string>();
    const size_t count = (model == "linear" || model == "inverse_distance") ? 2 : 3;
    if (model != "linear" && model != "inverse_distance" &&
        model != "power" && model != "shifted_inverse") {
      throw std::runtime_error("unsupported manual focus model");
    }
    const auto coefficients = fit["coefficients"];
    if (!coefficients.IsSequence() || coefficients.size() != count) {
      throw std::runtime_error("invalid manual focus model coefficients");
    }
    for (const auto& coefficient : coefficients) {
      if (!std::isfinite(coefficient.as<double>())) {
        throw std::runtime_error("non-finite manual focus model coefficient");
      }
    }
    return fit;
  }
  throw std::runtime_error("manual focus zoom has no calibration");
}

// Pure evaluator used for each execution attempt, with its current XY distance.
inline int32_t calibrated_manual_focus(const std::string& path, double zoom, double distance) {
  if (!std::isfinite(distance) || distance <= 0) {
    throw std::runtime_error("manual focus requires positive finite XY distance");
  }
  const auto fit = manual_focus_fit(path, zoom);
  const auto c = fit["coefficients"];
  const double a = c[0].as<double>(), b = c[1].as<double>();
  const auto model = fit["model"].as<std::string>();
  double value = 0;
  if (model == "linear") value = a + b * distance;
  else if (model == "inverse_distance") value = a + b / distance;
  else if (model == "power") value = a + b * std::pow(distance, -c[2].as<double>());
  else if (model == "shifted_inverse") {
    const double denominator = distance + c[2].as<double>();
    if (denominator <= 0) throw std::runtime_error("invalid focus model denominator");
    value = a + b / denominator;
  } else throw std::runtime_error("unsupported manual focus model");
  if (!std::isfinite(value) || value < 1 ||
      value > std::numeric_limits<int32_t>::max()) {
    throw std::runtime_error("calculated manual focus position outside integer range");
  }
  return static_cast<int32_t>(std::lround(value));
}
}  // namespace inspection_task_plugins
