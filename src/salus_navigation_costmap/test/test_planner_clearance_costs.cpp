#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

#include "salus_navigation_costmap/planner_clearance_costs.hpp"

using salus_navigation_costmap::PlannerClearanceCosts;

TEST(PlannerClearanceCosts, PreservesReservedCellsAndNeverLowersCosts)
{
  PlannerClearanceCosts policy;
  const std::vector<std::uint8_t> original{254, 0, 100, 253, 255, 254, 220, 0, 0};
  auto source = original;
  std::vector<std::uint8_t> result;
  policy.transform(source, 3, 3, 0.25, 0.5, 1.0, 0.43, result);
  EXPECT_EQ(source, original);
  ASSERT_EQ(result.size(), source.size());
  for (std::size_t i = 0; i < source.size(); ++i) {EXPECT_GE(result[i], source[i]);}
  EXPECT_EQ(result[0], 254);
  EXPECT_EQ(result[3], 253);
  EXPECT_EQ(result[4], 255);
  EXPECT_EQ(result[5], 254);
  EXPECT_EQ(result[1], 252);
}

TEST(PlannerClearanceCosts, DistanceKernelIsBoundedAndUsesOnlyLethalSources)
{
  PlannerClearanceCosts policy;
  std::vector<std::uint8_t> source(9, 0), result;
  source[0] = 254;
  source[8] = 253;
  policy.transform(source, 9, 1, 0.25, 1.0, 1.0, 0.43, result);
  EXPECT_EQ(result[1], 252);
  EXPECT_EQ(result[2], static_cast<int>(252 * std::exp(-0.07)));
  EXPECT_EQ(result[4], static_cast<int>(252 * std::exp(-0.57)));
  EXPECT_EQ(result[5], 0);
  EXPECT_EQ(result[7], 0);
  EXPECT_EQ(result[8], 253);
}

TEST(PlannerClearanceCosts, RebuildsFromEachSnapshotAndInvalidatesKernel)
{
  PlannerClearanceCosts policy;
  std::vector<std::uint8_t> source{254, 0, 0, 0}, result;
  policy.transform(source, 4, 1, .25, .5, 1., .43, result);
  EXPECT_GT(result[2], 0);
  source = {0, 0, 0, 0};
  policy.transform(source, 4, 1, .25, .5, 1., .43, result);
  EXPECT_EQ(result, source);
  source[0] = 254;
  policy.transform(source, 4, 1, .25, .25, 1., .43, result);
  EXPECT_EQ(result[2], 0);
  policy.transform(source, 2, 2, .25, .5, 1., .43, result);
  EXPECT_GT(result[2], 0);
}

TEST(PlannerClearanceCosts, RejectsInvalidOrAliasedInput)
{
  PlannerClearanceCosts policy;
  std::vector<std::uint8_t> source{254}, result;
  EXPECT_THROW(policy.transform(source, 1, 1, .25, 2., 1., .43, source), std::invalid_argument);
  EXPECT_THROW(policy.transform(source, 2, 1, .25, 2., 1., .43, result), std::invalid_argument);
  EXPECT_THROW(policy.transform(source, 1, 1, 0., 2., 1., .43, result), std::invalid_argument);
  EXPECT_THROW(policy.transform(source, 1, 1, .25, -1., 1., .43, result), std::invalid_argument);
  EXPECT_THROW(policy.transform(source, 1, 1, .25, 2., 0., .43, result), std::invalid_argument);
  EXPECT_THROW(policy.transform(source, 1, 1, .25, 2., 1.,
    std::numeric_limits<double>::quiet_NaN(), result), std::invalid_argument);
}

TEST(PlannerClearanceCosts, MatchesBruteForceAcrossBoundariesAndReusedBuffers)
{
  PlannerClearanceCosts policy;
  std::mt19937 random(0x51a5u);
  std::vector<std::uint8_t> output;
  for (int trial = 0; trial < 120; ++trial) {
    const int width = 1 + random() % 16;
    const int height = 1 + random() % 16;
    const double resolution = .25;
    const double radius = (random() % 7) * resolution;
    const double scale = .5 + (random() % 4) * .5;
    const double reference = (random() % 3) * resolution;
    std::vector<std::uint8_t> source(width * height);
    for (auto & cost : source) {
      const unsigned draw = random() % 20;
      cost = draw == 0 ? 254 : draw == 1 ? 253 : draw == 2 ? 255 : random() % 253;
    }
    auto expected = source;
    for (int y = 0; y < height; ++y) {
      for (int x = 0; x < width; ++x) {
        for (int by = 0; by < height; ++by) {
          for (int bx = 0; bx < width; ++bx) {
            if (source[by * width + bx] != 254) {continue;}
            const double distance = std::hypot(x - bx, y - by) * resolution;
            if (distance > radius) {continue;}
            const auto value = static_cast<std::uint8_t>(252 *
              std::exp(-scale * std::max(0., distance - reference)));
            expected[y * width + x] = std::max(expected[y * width + x], value);
          }
        }
      }
    }
    policy.transform(source, width, height, resolution, radius, scale, reference, output);
    ASSERT_EQ(output, expected) << "trial " << trial;
  }
}

TEST(PlannerClearanceCosts, WritesPreallocatedGridAndRejectsOverlappingBuffers)
{
  PlannerClearanceCosts policy;
  std::vector<std::uint8_t> input{254, 0, 0, 0};
  std::vector<std::uint8_t> expected, target(4, 42);
  policy.transform(input, 4, 1, .25, .5, 1., .43, expected);
  policy.transform(input, 4, 1, .25, .5, 1., .43, target.data(), target.size());
  EXPECT_EQ(target, expected);
  EXPECT_THROW(policy.transform(input, 4, 1, .25, .5, 1., .43, input.data(), input.size()),
    std::invalid_argument);
  EXPECT_THROW(policy.transform(input, 4, 1, .25, .5, 1., .43, input.data() + 1, input.size()),
    std::invalid_argument);
  EXPECT_THROW(policy.transform(input, 4, 1, .25, .5, 1., .43, target.data(), target.size() - 1),
    std::invalid_argument);
}

TEST(PlannerClearanceCosts, KeepsExtendedWallsAndAddsMarginAroundSeparateObstacle)
{
  PlannerClearanceCosts policy(6.);
  std::vector<std::uint8_t> grid(32 * 32, 0), derived;
  for (int i = 0; i <= 24; ++i) {grid[33 * i] = 254;}
  grid[31] = 254;
  grid[32] = 253;
  grid[30] = 255;
  policy.transform(grid, 32, 32, .25, 2., .9, .43, derived);
  EXPECT_EQ(derived[1], 0);
  EXPECT_EQ(derived[63], 252);
  for (std::size_t i = 0; i < grid.size(); ++i) {
    if (grid[i] >= 253) {EXPECT_EQ(derived[i], grid[i]);}
  }
  grid[24 * 33] = 0;
  policy.transform(grid, 32, 32, .25, 2., .9, .43, derived);
  EXPECT_EQ(derived[1], 252);
}

TEST(PlannerClearanceCosts, NormalizeOnlyPreferenceAboveDestinationCost)
{
  const std::vector<std::uint8_t> source{0, 75, 0, 253, 254, 255};
  std::vector<std::uint8_t> derived{100, 125, 180, 253, 254, 255};
  PlannerClearanceCosts::normalize_goal(source, derived.data(), derived.size(), 0);
  EXPECT_EQ(derived, (std::vector<std::uint8_t>{0, 75, 80, 253, 254, 255}));
  EXPECT_THROW(PlannerClearanceCosts::normalize_goal(
    source, derived.data(), derived.size(), 6), std::invalid_argument);
}

TEST(PlannerClearanceCosts, CornerPreferenceIsSoftLocalAndResetBetweenSnapshots)
{
  PlannerClearanceCosts policy(6.);
  constexpr size_t width = 60;
  constexpr size_t center = 30 * width + 30;
  std::vector<uint8_t> raw(width * width, 0), output(raw.size());
  raw[center] = 254;
  raw[center + 4] = 105;
  raw[center + 8] = 96;
  raw[center + 8 + width] = 255;
  raw[center + 8 - width] = 253;
  const auto original = raw;
  auto plan = [&](size_t goal) {
      policy.transform(raw, width, width, .25, 2., .9, .43, output.data(), output.size(), goal);
    };
  plan(0);
  EXPECT_EQ(raw, original);
  EXPECT_EQ(output[center], 254);
  EXPECT_EQ(output[center + 8], 105);
  EXPECT_EQ(output[center + 9], 0);
  EXPECT_EQ(output[center + 8 + width], 255);
  EXPECT_EQ(output[center + 8 - width], 253);
  plan(center + 8);
  EXPECT_EQ(output[center + 8], 96);
  raw[center + 4] = 99;
  plan(0);
  EXPECT_EQ(output[center + 8], 96);
  raw[center + 4] = 105;
  for (size_t row = 0; row < width; ++row) {raw[row * width + 30] = 254;}
  plan(0);
  EXPECT_EQ(output, raw);
}
