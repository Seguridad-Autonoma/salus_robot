#ifndef SALUS_NAVIGATION_COSTMAP__PLANNER_CLEARANCE_COSTS_HPP_
#define SALUS_NAVIGATION_COSTMAP__PLANNER_CLEARANCE_COSTS_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace salus_navigation_costmap
{

// Derives a planning-only preference grid from a fresh master-grid snapshot.
// This object is not thread-safe; serialize calls and do not pass the same
// vector as input and output. It does not perform collision checking.
class PlannerClearanceCosts
{
public:
  // Zero retains the original all-obstacles experiment. A positive extent
  // limits additional preferences to compact 8-connected components.
  explicit PlannerClearanceCosts(double extent_limit_m = 0.0)
  : extent_limit_m_(extent_limit_m) {}

  void transform(
    const std::vector<std::uint8_t> & source, std::size_t width, std::size_t height,
    double resolution_m, double radius_m, double scaling_per_m, double reference_m,
    std::vector<std::uint8_t> & output);

  // Writes directly to a preallocated, non-overlapping destination grid.
  void transform(
    const std::vector<std::uint8_t> & source, std::size_t width, std::size_t height,
    double resolution_m, double radius_m, double scaling_per_m, double reference_m,
    std::uint8_t * output, std::size_t output_size,
    std::optional<std::size_t> goal = std::nullopt);

  // Remove only the additional preference unavoidable at the destination.
  static void normalize_goal(
    const std::vector<std::uint8_t> & source, std::uint8_t * derived,
    std::size_t size, std::size_t goal);

private:
  void prefer_corner_clearance(
    const std::vector<std::uint8_t> & source, std::uint8_t * output, std::size_t goal);
  std::vector<std::size_t> corner_obstacles_;
  std::vector<std::uint8_t> marked_;
  double extent_limit_m_;
  std::vector<std::size_t> component_;
  std::vector<std::size_t> visited_;
  struct Offset {int x; int y; std::uint8_t cost;};
  std::vector<Offset> kernel_;
  std::size_t width_ = 0;
  std::size_t height_ = 0;
  double resolution_ = 0.0;
  double radius_ = -1.0;
  double scaling_ = 0.0;
  double reference_ = 0.0;
};

}  // namespace salus_navigation_costmap
#endif
