#pragma once

#include <cmath>
#include <cstdint>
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
    // After braking the filtered velocity can briefly go negative. That
    // vetoes the floor during motion but does not erase earlier progress.
    if (speed > stopped) {
      drove_ = true;
    }
  }

  bool eligible(int64_t now, const Velocity & input, double ratio) const
  {
    return drove_ && std::abs(speed_) <= stopped && now >= stamp_ &&
           now - stamp_ <= freshness && ratio == 0.75 && input.y == 0.0 &&
           input.x >= floor && input.x * ratio < floor && std::isfinite(input.tw);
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
