// Copyright 2026 SALUS maintainers
#ifndef SALUS_NAVIGATION_BT__TRANSIT_VISIT_HPP_
#define SALUS_NAVIGATION_BT__TRANSIT_VISIT_HPP_

#include <algorithm>
#include <cmath>

namespace salus_navigation_bt
{
// Use the same map radius as TransitVisit. This is a planning preference;
// only odometry can actually credit the checkpoint.
template<typename Poses, typename Point>
bool visitsTransit(const Poses & poses, const Point & point)
{
  constexpr double radius = 2.5;
  for (size_t i = 1; i < poses.size(); ++i) {
    const auto & a = poses[i - 1].pose.position;
    const auto & b = poses[i].pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double x = point.x - a.x, y = point.y - a.y;
    const double squared = dx * dx + dy * dy;
    const double t = squared > 0.0 ?
      std::clamp((x * dx + y * dy) / squared, 0.0, 1.0) : 0.0;
    const double ex = x - t * dx, ey = y - t * dy;
    if (ex * ex + ey * ey <= radius * radius) {
      return true;
    }
  }
  return false;
}
}  // namespace salus_navigation_bt
#endif  // SALUS_NAVIGATION_BT__TRANSIT_VISIT_HPP_
