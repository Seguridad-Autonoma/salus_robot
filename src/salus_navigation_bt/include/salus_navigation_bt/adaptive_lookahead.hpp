// Copyright 2026 SALUS maintainers
#ifndef SALUS_NAVIGATION_BT__ADAPTIVE_LOOKAHEAD_HPP_
#define SALUS_NAVIGATION_BT__ADAPTIVE_LOOKAHEAD_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace salus_navigation_bt
{
class AdaptiveLookahead
{
public:
  static constexpr double base = 2.2;

  double reset()
  {
    last_.reset();
    return seconds_ = base;
  }

  // A routine refresh of a straight path must not restart the ramp.
  double replan(const std::vector<geometry_msgs::msg::PoseStamped> & poses)
  {
    const auto k = curvature(poses);
    return k && *k <= 0.012 ? seconds_ : reset();
  }

  double update(const std::vector<geometry_msgs::msg::PoseStamped> & poses, int64_t now)
  {
    const auto k = curvature(poses);
    if (!k || !last_ || now <= *last_ || now - *last_ >= 400000000) {
      reset();
      if (k) {
        last_ = now;
      }
      return seconds_;
    }
    const double dt = std::min(0.1, (now - *last_) * 1e-9);
    last_ = now;
    // Same curvature band as the Jetson friction selector, in inverse metres.
    const double x = std::clamp((*k - 0.012) / 0.038, 0.0, 1.0);
    const double target = 3.0 - 0.8 * x * x * (3.0 - 2.0 * x);
    seconds_ += std::clamp(target - seconds_, -2.0 * dt, dt);
    return seconds_;
  }

private:
  using Point = geometry_msgs::msg::Point;
  static double distance(const Point & a, const Point & b)
  {
    return std::hypot(b.x - a.x, b.y - a.y);
  }

  // Sample the pruned path at 0.5, 2, 3.5 and 5 m of arc length.
  static std::optional<double> curvature(
    const std::vector<geometry_msgs::msg::PoseStamped> & poses)
  {
    std::array<Point, 4> points;
    size_t count = 0;
    double travelled = 0.;
    for (size_t i = 1; i < poses.size() && i <= 512 && count < points.size(); ++i) {
      const auto & a = poses[i - 1].pose.position;
      const auto & b = poses[i].pose.position;
      const double length = distance(a, b);
      if (!std::isfinite(length)) {
        return std::nullopt;
      }
      if (length == 0.) {
        continue;
      }
      while (count < points.size() && 0.5 + 1.5 * count <= travelled + length) {
        const double t = (0.5 + 1.5 * count - travelled) / length;
        points[count].x = a.x + t * (b.x - a.x);
        points[count].y = a.y + t * (b.y - a.y);
        ++count;
      }
      travelled += length;
    }
    if (count != points.size()) {
      return std::nullopt;
    }
    double peak = 0.;
    for (size_t i = 0; i < 2; ++i) {
      const auto & a = points[i];
      const auto & b = points[i + 1];
      const auto & c = points[i + 2];
      const double denominator = distance(a, b) * distance(b, c) * distance(a, c);
      const double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (!std::isfinite(denominator) || !std::isfinite(cross) || denominator < 1e-6 ||
        (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) <= 0.)
      {
        return std::nullopt;
      }
      peak = std::max(peak, 2. * std::abs(cross) / denominator);
    }
    return peak;
  }

  std::optional<int64_t> last_;
  double seconds_{base};
};
}  // namespace salus_navigation_bt

#endif  // SALUS_NAVIGATION_BT__ADAPTIVE_LOOKAHEAD_HPP_
