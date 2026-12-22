#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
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

  // Only grant the exception for returns on the outside of a commanded turn.
  // This is a veto on the floor, never an independent motion authorization.
  static bool outsideTurn(
    const Velocity & input, const std::vector<Point> & points, int max_points)
  {
    if (input.tw == 0.0) {
      return false;
    }
    // Polo: wheels at full lock (tools/obstacles/metrics.py), plus 5 cm.
    constexpr double pad = 0.05;
    constexpr double half_width = 0.565 + pad;
    constexpr double front = 1.194 + pad;
    // Assume 2.05 m of straight travel before turning, and no tighter than
    // the 4 m planning radius. Neither is an estimate of actual steering.
    const double k = std::min(std::abs(input.tw) / input.x, 1.0 / 4.0);
    const double outside = input.tw > 0.0 ? -1.0 : 1.0;
    int lateral = 0;
    for (const auto & p : points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
        return false;
      }
      if (p.x < -0.30 || p.x > 5.35 || std::abs(p.y) > 1.18) {
        continue;
      }
      const double y = outside * p.y;
      const double x = std::max(0.0, p.x - 2.05);
      // Compare x²+(R+y)² with front²+(R+half_width)², cancelling R².
      // One return on the centreline, inside the turn or in the swept
      // envelope vetoes the exception, even among many lateral returns.
      if (y <= pad || k * (x*x + y*y - front*front - half_width*half_width) <=
        2.0 * (half_width - y))
      {
        return false;
      }
      if (y > half_width) {
        ++lateral;
      }
    }
    return lateral > max_points;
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
