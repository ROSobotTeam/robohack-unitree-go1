#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "geometry_msgs/msg/point.hpp"

namespace rosobot_t5_navigation
{

inline std::vector<geometry_msgs::msg::Point> compactTurnFootprint(
  const std::vector<geometry_msgs::msg::Point> & footprint)
{
  if (footprint.empty()) {
    return {};
  }
  const double rear_x = std::min_element(
    footprint.begin(), footprint.end(),
    [](const auto & a, const auto & b) {return a.x < b.x;})->x;
  const auto trim = [](const auto & point, const auto & neighbor) {
      constexpr double length_to_trim = 0.04;
      const double length = std::hypot(neighbor.x - point.x, neighbor.y - point.y);
      const double portion = length > 0.0 ? std::min(0.45, length_to_trim / length) : 0.0;
      auto result = point;
      result.x += portion * (neighbor.x - point.x);
      result.y += portion * (neighbor.y - point.y);
      return result;
    };
  std::vector<geometry_msgs::msg::Point> result;
  const auto size = footprint.size();
  for (std::size_t index = 0; index < size; ++index) {
    const auto & point = footprint[index];
    if (point.x == rear_x) {
      result.push_back(trim(point, footprint[(index + size - 1) % size]));
      result.push_back(trim(point, footprint[(index + 1) % size]));
    } else {
      result.push_back(point);
    }
  }
  return result;
}

}  // namespace rosobot_t5_navigation
