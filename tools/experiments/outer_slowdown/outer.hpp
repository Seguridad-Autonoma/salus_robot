#pragma once

#include <cmath>
#include <cstdint>
#include <vector>
#include "nav2_collision_monitor/types.hpp"

namespace nav2_collision_monitor
{
// A proposal for the existing selector, never a command or a release permit.
// Both subscriptions run in the node's default mutually exclusive group.
class OuterRestart
{
public:
  void observe(int64_t stamp, double speed)
  {
    if (stamp <= stamp_ || !std::isfinite(speed)) {
      *this = OuterRestart{};
      return;
    }
    if (stamp - stamp_ > freshness) {
      drove_ = false;
    }
    stamp_ = stamp;
    speed_ = speed;
    if (std::abs(speed) > stopped) {
      drove_ = speed > stopped;
    }
  }

  bool eligible(int64_t now, const Velocity & input, double ratio,
    const std::vector<Point> & points) const
  {
    if (!drove_ || std::abs(speed_) > stopped || now < stamp_ || now - stamp_ > freshness ||
      ratio != 0.75 || input.y != 0.0 || !(input.x >= floor && input.x * ratio < floor) ||
      !std::isfinite(input.tw) || points.empty())
    {
      return false;
    }
    // Never discount a return in the straight projection of the test vehicle
    // (including wheels), or on the side into which the steering is turning.
    for (const auto & p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
        (p.x >= 0 && p.x <= 5.35 && std::abs(p.y) <= 1.18 &&
        (std::abs(p.y) <= 0.565 || p.y * input.tw > 0)))
      {
        return false;
      }
    }
    return true;
  }

  static constexpr double floor = 1.20;

private:
  static constexpr int64_t freshness = 100000000;  // 100 ms in ROS time
  static constexpr double stopped = 0.05;  // Same threshold as Polo and the arbiter
  int64_t stamp_{0};
  double speed_{0.};
  bool drove_{false};
};
}  // namespace nav2_collision_monitor
