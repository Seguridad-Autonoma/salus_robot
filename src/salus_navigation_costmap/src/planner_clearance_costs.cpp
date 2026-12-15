#include "salus_navigation_costmap/planner_clearance_costs.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace salus_navigation_costmap
{

void PlannerClearanceCosts::transform(
  const std::vector<std::uint8_t> & source, std::size_t width, std::size_t height,
  double resolution_m, double radius_m, double scaling_per_m, double reference_m,
  std::vector<std::uint8_t> & output)
{
  if (&source == &output) {
    throw std::invalid_argument("planner clearance buffers must not overlap");
  }
  output.resize(source.size());
  transform(source, width, height, resolution_m, radius_m, scaling_per_m, reference_m,
    output.data(), output.size());
}

void PlannerClearanceCosts::transform(
  const std::vector<std::uint8_t> & source, std::size_t width, std::size_t height,
  double resolution_m, double radius_m, double scaling_per_m, double reference_m,
  std::uint8_t * output, std::size_t output_size)
{
  constexpr std::uint8_t lethal = 254;
  constexpr double max_preference = 252.0;
  const auto int_limit = static_cast<std::size_t>(std::numeric_limits<int>::max());
  const auto src_address = reinterpret_cast<std::uintptr_t>(source.data());
  const auto dst_address = reinterpret_cast<std::uintptr_t>(output);
  const bool overlap = source.size() > 0 && output_size > 0 &&
    (src_address <= dst_address ? dst_address - src_address < source.size() :
    src_address - dst_address < output_size);
  if (!std::isfinite(extent_limit_m_) || extent_limit_m_ < 0 ||
    output == nullptr || output_size != source.size() || overlap || width == 0 || height == 0 || width >= int_limit ||
    height >= int_limit || width > std::numeric_limits<std::size_t>::max() / height ||
    source.size() != width * height || !std::isfinite(resolution_m) || resolution_m <= 0 ||
    !std::isfinite(radius_m) || radius_m < 0 || !std::isfinite(scaling_per_m) ||
    scaling_per_m <= 0 || !std::isfinite(reference_m) || reference_m < 0)
  {
    throw std::invalid_argument("invalid planner clearance snapshot or parameters");
  }
  if (width_ != width || height_ != height || resolution_ != resolution_m ||
    radius_ != radius_m || scaling_ != scaling_per_m || reference_ != reference_m)
  {
    // Build separately so an allocation failure cannot leave a partially valid cache.
    std::vector<Offset> next;
    const auto limit_x = static_cast<int>(std::min<double>(width - 1, std::ceil(radius_m / resolution_m)));
    const auto limit_y = static_cast<int>(std::min<double>(height - 1, std::ceil(radius_m / resolution_m)));
    for (int y = -limit_y; y <= limit_y; ++y) {
      for (int x = -limit_x; x <= limit_x; ++x) {
        const double distance = std::hypot(static_cast<double>(x), static_cast<double>(y)) * resolution_m;
        if (distance <= radius_m) {
          const auto cost = static_cast<std::uint8_t>(max_preference *
            std::exp(-scaling_per_m * std::max(0.0, distance - reference_m)));
          next.push_back({x, y, cost});
        }
      }
    }
    kernel_.swap(next);
    width_ = width; height_ = height; resolution_ = resolution_m;
    radius_ = radius_m; scaling_ = scaling_per_m; reference_ = reference_m;
  }
  std::copy(source.begin(), source.end(), output);
  const auto inflate = [&](std::size_t i) {
    const auto cx = static_cast<int>(i % width);
    const auto cy = static_cast<int>(i / width);
    for (const auto & offset : kernel_) {
      const auto x = static_cast<long long>(cx) + offset.x;
      const auto y = static_cast<long long>(cy) + offset.y;
      if (x < 0 || y < 0 || x >= static_cast<long long>(width) ||
        y >= static_cast<long long>(height)) {continue;}
      const auto index = static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x);
      output[index] = std::max(output[index], offset.cost);
    }
  };
  visited_.clear();
  for (std::size_t cursor = 0; cursor < source.size();) {
    const auto * hit = static_cast<const std::uint8_t *>(
      std::memchr(source.data() + cursor, lethal, source.size() - cursor));
    if (!hit) {break;}
    const auto seed = static_cast<std::size_t>(hit - source.data());
    cursor = seed + 1;
    if (extent_limit_m_ == 0) {
      inflate(seed);
      continue;
    }
    // The unpublished scratch grid marks visited lethal cells with 253.
    // Preferences are capped at 252. Restore all markers before returning.
    if (output[seed] != lethal) {continue;}
    component_.clear();
    component_.push_back(seed);
    output[seed] = 253;
    auto xmin = seed % width, xmax = xmin, ymin = seed / width, ymax = ymin;
    for (std::size_t j = 0; j < component_.size(); ++j) {
      const auto cell = component_[j];
      const auto x = cell % width, y = cell / width;
      xmin = std::min(xmin, x);
      xmax = std::max(xmax, x);
      ymin = std::min(ymin, y);
      ymax = std::max(ymax, y);
      for (auto row = y == 0 ? 0 : y - 1; row <= std::min(height - 1, y + 1); ++row) {
        for (auto col = x == 0 ? 0 : x - 1; col <= std::min(width - 1, x + 1); ++col) {
          const auto neighbor = row * width + col;
          if (output[neighbor] == lethal) {
            component_.push_back(neighbor);
            output[neighbor] = 253;
          }
        }
      }
    }
    visited_.insert(visited_.end(), component_.begin(), component_.end());
    if (std::max(xmax - xmin, ymax - ymin) * resolution_m < extent_limit_m_) {
      for (auto cell : component_) {inflate(cell);}
    }
  }
  for (auto cell : visited_) {output[cell] = lethal;}
}

void PlannerClearanceCosts::normalize_goal(
  const std::vector<std::uint8_t> & source, std::uint8_t * derived,
  std::size_t size, std::size_t goal)
{
  if (!derived || size != source.size() || goal >= size || derived == source.data()) {
    throw std::invalid_argument("invalid goal or clearance buffers");
  }
  const int floor = derived[goal];
  if (floor == 0 || floor >= 253) {return;}
  for (std::size_t i = 0; i < size; ++i) {
    derived[i] = static_cast<std::uint8_t>(std::max<int>(source[i], derived[i] - floor));
  }
}

}  // namespace salus_navigation_costmap
