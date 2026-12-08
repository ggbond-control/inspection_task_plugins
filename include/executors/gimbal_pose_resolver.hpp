#pragma once

#include <cmath>
#include <deque>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <nav_msgs/msg/odometry.hpp>

namespace inspection_task_hub {

// The publisher expresses the horizon body's pose in world, not in horizon.
inline geometry_msgs::msg::Pose validated_gimbal_pose(
    const nav_msgs::msg::Odometry& odometry, double received_age,
    double stamp_age, double timeout) {
  if (!std::isfinite(received_age) || !std::isfinite(stamp_age) ||
      received_age < 0 || received_age > timeout || stamp_age < -0.1 || stamp_age > timeout) {
    throw std::runtime_error("gimbal odometry is stale or has an invalid timestamp");
  }
  if (odometry.header.frame_id != "world" || odometry.child_frame_id != "horizon") {
    throw std::runtime_error("gimbal odometry must express horizon in world");
  }
  auto pose = odometry.pose.pose;
  const auto& p = pose.position;
  auto& q = pose.orientation;
  for (double value : {p.x, p.y, p.z, q.x, q.y, q.z, q.w}) {
    if (!std::isfinite(value)) throw std::runtime_error("gimbal odometry contains non-finite pose");
  }
  const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(norm) || norm < 1e-9) {
    throw std::runtime_error("gimbal odometry contains invalid quaternion");
  }
  q.x /= norm; q.y /= norm; q.z /= norm; q.w /= norm;
  return pose;
}

// Same translation graph and CSV schema used by multi_map_nav_ros2.
// No inferred offsets or TF aliases: world/ROOT targets need no conversion.
inline geometry_msgs::msg::Point gimbal_target_in_world(
    geometry_msgs::msg::Point target, const std::string& frame, const std::string& relations_file) {
  if (!std::isfinite(target.x) || !std::isfinite(target.y) || !std::isfinite(target.z)) {
    throw std::runtime_error("gimbal target contains non-finite coordinates");
  }
  if (frame == "world" || frame == "ROOT") return target;
  if (frame.empty() || relations_file.empty()) {
    throw std::runtime_error("submap gimbal target requires target_frame_id and gimbal_map_relations_file");
  }
  auto trim = [](const std::string& text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    return first == std::string::npos ? std::string() :
        text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
  };
  std::ifstream input(relations_file);
  std::string line;
  if (!std::getline(input, line) || trim(line) != "from_map,to_map,dx,dy") {
    throw std::runtime_error("cannot read valid map_relations.csv: " + relations_file);
  }
  using Offset = std::pair<double, double>;
  std::map<std::string, std::vector<std::pair<std::string, Offset>>> graph;
  while (std::getline(input, line)) {
    if (trim(line).empty()) continue;
    std::istringstream row(line);
    std::vector<std::string> fields;
    std::string field;
    while (std::getline(row, field, ',')) fields.push_back(trim(field));
    if (fields.size() != 4 || fields[0].empty() || fields[1].empty()) {
      throw std::runtime_error("invalid map relation row: " + line);
    }
    auto number = [](const std::string& text) {
      size_t consumed = 0;
      const double value = std::stod(text, &consumed);
      if (consumed != text.size() || !std::isfinite(value)) {
        throw std::runtime_error("invalid map relation offset");
      }
      return value;
    };
    const double dx = number(fields[2]), dy = number(fields[3]);
    graph[fields[0]].push_back({fields[1], {dx, dy}});
    graph[fields[1]].push_back({fields[0], {-dx, -dy}});
  }
  std::map<std::string, Offset> offsets{{"ROOT", {0, 0}}};
  std::deque<std::string> queue{"ROOT"};
  while (!queue.empty()) {
    const auto current = queue.front();
    queue.pop_front();
    for (const auto& edge : graph[current]) {
      const Offset next{offsets.at(current).first + edge.second.first,
                        offsets.at(current).second + edge.second.second};
      if (!std::isfinite(next.first) || !std::isfinite(next.second)) {
        throw std::runtime_error("map relation offset overflow");
      }
      const auto inserted = offsets.emplace(edge.first, next);
      if (inserted.second) queue.push_back(edge.first);
      else if (std::abs(inserted.first->second.first - next.first) > 1e-6 ||
               std::abs(inserted.first->second.second - next.second) > 1e-6) {
        throw std::runtime_error("conflicting map relations");
      }
    }
  }
  if (offsets.size() != graph.size() || !offsets.count(frame)) {
    throw std::runtime_error("map relations have no ROOT path to target frame: " + frame);
  }
  target.x += offsets.at(frame).first;
  target.y += offsets.at(frame).second;
  if (!std::isfinite(target.x) || !std::isfinite(target.y)) {
    throw std::runtime_error("world target coordinate overflow");
  }
  return target;
}

}  // namespace inspection_task_hub
