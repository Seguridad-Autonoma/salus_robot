// Copyright 2026 SALUS maintainers
#ifndef SALUS_NAVIGATION_BT__ROLLING_WINDOW_HPP_
#define SALUS_NAVIGATION_BT__ROLLING_WINDOW_HPP_

#include <cmath>
#include <string>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace salus_navigation_bt
{
using WindowGoals = std::vector<geometry_msgs::msg::PoseStamped>;

inline bool nearObstacleReplan(const std::string & reason)
{
  return reason == "clearance_degraded" || reason == "path_collision";
}

// A route is ordered. Never jump over an unreachable point to select a later one.
inline WindowGoals planningWindow(
  const WindowGoals & goals, double x, double y, double age)
{
  WindowGoals window;
  if (!(age >= 0.0 && age <= 0.5) || !std::isfinite(x) || !std::isfinite(y)) {
    return window;
  }
  for (const auto & goal : goals) {
    const auto & p = goal.pose.position;
    if (goal.header.frame_id != "map" || !std::isfinite(p.x) || !std::isfinite(p.y)) {
      return {};
    }
    if (window.size() == 5U || std::hypot(p.x - x, p.y - y) > 120.0) {
      break;
    }
    window.push_back(goal);
  }
  return window;
}

inline bool reachesTerminal(const WindowGoals & path, const WindowGoals & goals)
{
  if (goals.empty() || path.size() < 2 || goals.back().header.frame_id != "map") {
    return false;
  }
  const auto & p = path.back().pose.position;
  const auto & q = goals.back().pose.position;
  return std::hypot(p.x - q.x, p.y - q.y) <= 0.75;
}
}  // namespace salus_navigation_bt
#endif  // SALUS_NAVIGATION_BT__ROLLING_WINDOW_HPP_
