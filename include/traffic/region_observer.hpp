#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>
#include <string>

namespace inspection_task_hub {

// The sole owner of measured region membership. No route, permit or MQTT state.
class RegionObserver {
 public:
  using Json = nlohmann::json;
  using Clock = std::chrono::steady_clock;

  void configure(const std::string& package) {
    namespace fs = std::filesystem;
    if (!package.empty() && !fs::is_directory(package))
      throw std::runtime_error("当前地图包目录不存在");
    const fs::path path = fs::path(package) / "map_regions.json";
    const bool exists = !package.empty() && fs::exists(path);
    const auto modified =
        exists ? fs::last_write_time(path) : fs::file_time_type{};
    const auto size = exists ? fs::file_size(path) : 0;
    if (package == package_ && modified == modified_ && size == size_) return;
    if (size > 2000000) throw std::runtime_error("地图标注超出大小限制");
    Json config = {{"maps", Json::object()}, {"corridors", Json::array()}};
    if (!package.empty()) {
      std::ifstream stream(package + "/map_regions.json");
      if (exists) {
        if (!stream) throw std::runtime_error("地图标注无法读取");
        const auto document = Json::parse(stream);
        if (!document.is_object())
          throw std::runtime_error("地图标注必须为对象");
        config["maps"] = document.value("maps", Json::object());
        config["corridors"] = document.value("corridors", Json::array());
        if (!config["corridors"].is_array())
          throw std::runtime_error("corridors必须为数组");
        std::set<std::string> ids;
        if (!config["maps"].is_object())
          throw std::runtime_error("maps必须为对象");
        for (const auto& region : config["corridors"]) {
          const auto id = region.at("id").get<std::string>();
          if (region.at("map_id").get<std::string>().empty() ||
              !ids.insert(id).second)
            throw std::runtime_error("窄路地图或标识无效");
          const auto& polygon = region.at("polygon");
          if (id.empty() || !polygon.is_array() || polygon.size() < 3 ||
              polygon.size() > 512)
            throw std::runtime_error("窄路多边形无效");
          for (const auto& point : polygon)
            if (!point.is_array() || point.size() != 2 ||
                !point[0].is_number() || !point[1].is_number() ||
                !std::isfinite(point[0].get<double>()) ||
                !std::isfinite(point[1].get<double>()))
              throw std::runtime_error("窄路顶点无效");
        }
      }
    }
    modified_ = modified;
    size_ = size;
    package_ = package;
    config_ = std::move(config);
    states_.clear();
    last_ = {};
    ++generation_;
  }

  static int location(const Json& polygon, double x, double y) {
    bool inside = false;
    for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
      const double ax = polygon[j][0], ay = polygon[j][1], bx = polygon[i][0],
                   by = polygon[i][1];
      const double cross = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
      if (std::abs(cross) <= 1e-8 && x >= std::min(ax, bx) - 1e-8 &&
          x <= std::max(ax, bx) + 1e-8 && y >= std::min(ay, by) - 1e-8 &&
          y <= std::max(ay, by) + 1e-8)
        return 0;
      if ((ay > y) != (by > y) && x < (bx - ax) * (y - ay) / (by - ay) + ax)
        inside = !inside;
    }
    return inside ? 1 : -1;
  }

  void invalidate() {
    for (auto& [_, state] : states_) {
      state.candidate = 0;
      state.count = 0;
      state.valid = false;
    }
  }

  void observe(const std::string& map, double x, double y,
               Clock::time_point received) {
    if (received <= last_)
      return;  // Repeated timer publications are not new measurements.
    if (last_ != Clock::time_point{}) {
      if (received - last_ > std::chrono::milliseconds(500)) {
        invalidate();
      } else if (map != map_) {
        // A fresh map change is a new debounce sequence, not lost sensing.
        // Retain confirmed occupancy until three samples establish its change.
        for (auto& [_, state] : states_) {
          state.candidate = 0;
          state.count = 0;
        }
      }
    }
    last_ = received;
    map_ = map;
    for (const auto& region : config_["corridors"]) {
      auto& state = states_[region.at("id").get<std::string>()];
      const int sample =
          region.at("map_id") == map ? location(region["polygon"], x, y) : -1;
      if (sample == 0) {
        state.count = 0;
        state.candidate = 0;
        continue;
      }
      if (sample != state.candidate) {
        state.candidate = sample;
        state.count = 0;
      }
      if (++state.count >= 3) {
        state.inside = sample == 1;
        state.valid = true;
        state.count = 3;
      }
    }
  }

  Json snapshot(bool available) const {
    Json regions = Json::object();
    bool valid = available && !package_.empty() && last_ != Clock::time_point{};
    for (const auto& region : config_["corridors"]) {
      const auto id = region.at("id").get<std::string>();
      const auto found = states_.find(id);
      if (found == states_.end() || !found->second.valid) valid = false;
      regions[id] = found != states_.end() && found->second.inside;
    }
    return {{"map_package", package_},
            {"generation", generation_},
            {"config", config_},
            {"valid", valid},
            {"regions", regions}};
  }

 private:
  struct State {
    int candidate = 0, count = 0;
    bool inside = false, valid = false;
  };
  std::string package_, map_;
  uint64_t generation_ = 0;
  std::filesystem::file_time_type modified_{};
  uintmax_t size_ = 0;
  Json config_ = {{"maps", Json::object()}, {"corridors", Json::array()}};
  std::map<std::string, State> states_;
  Clock::time_point last_{};
};
}  // namespace inspection_task_hub
