#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/costmap_2d.hpp"

namespace salus_navigation_costmap
{
// Freeze the route tangent and passing side for one detected obstacle.
struct Detour
{
  static constexpr unsigned char cap = 96;
  double x, y, ux, uy, side, last_seen;
  double route_offset{0.0}, passing_offset{0.0};
  double along(double px, double py) const {return (px - x) * ux + (py - y) * uy;}
  double lateral(double px, double py) const {return (py - y) * ux - (px - x) * uy;}

  void chooseSide(
    const nav2_costmap_2d::Costmap2D & grid,
    const std::vector<std::pair<double, double>> & hits,
    double robot_lateral, double obstacle_lateral)
  {
    const double first = robot_lateral >= obstacle_lateral ? 1.0 : -1.0;
    for (const double candidate : {first, -first}) {
      double edge = 0;
      for (const auto & hit : hits) {
        if (along(hit.first, hit.second) <= 0.8) {
          edge = std::max(edge, candidate * lateral(hit.first, hit.second));
        }
      }
      route_offset = -candidate * obstacle_lateral;
      passing_offset = std::max(route_offset, edge + 0.5 * grid.getResolution() + 1.50);
      if (clearPassage(grid, candidate * passing_offset)) {
        side = candidate;
        return;
      }
    }
    side = 0;  // Neutral cost through the obstacle, without rewarding the original centreline.
  }

  bool clearPassage(const nav2_costmap_2d::Costmap2D & grid, double offset) const
  {
    // Check the parallel portion (blend == 1) against the already inflated master.
    const int steps = static_cast<int>(std::ceil(8.0 / (0.5 * grid.getResolution())));
    for (int k = 0; k <= steps; ++k) {
      const double s = -3.0 + 8.0 * k / steps;
      unsigned int i, j;
      if (!grid.worldToMap(x + s * ux - offset * uy, y + s * uy + offset * ux, i, j) ||
        grid.getCost(i, j) > cap)
      {
        return false;
      }
    }
    return true;
  }

  unsigned char preference(double px, double py, unsigned char original) const
  {
    const double s = along(px, py);
    if (s <= -11 || s >= 13) {return original;}
    // Shift the reference itself, so the lowest-cost cells trace two
    // smooth lane changes joined by a parallel segment along the obstacle.
    const double t = std::clamp((12.0 - std::abs(s - 1.0)) / 8.0, 0.0, 1.0);
    const double blend = t * t * (3 - 2 * t);
    const double target = route_offset + blend * (passing_offset - route_offset);
    const double delta = side * lateral(px, py) - target;
    const double preferred = side == 0 ? cap : std::min<double>(cap, 85 * delta * delta);
    const double fade = std::min(1.0, 4 * t);
    return static_cast<unsigned char>(std::round(original + fade * (preferred - original)));
  }
};
}  // namespace salus_navigation_costmap
