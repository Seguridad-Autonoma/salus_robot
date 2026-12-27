#include <gtest/gtest.h>
#include "nav2_costmap_2d/cost_values.hpp"
#include "detour.hpp"

using salus_navigation_costmap::Detour;

TEST(Detour, KeepsBiasUnlessTheInflatedPassageIsBlocked)
{
  // Three cells on the leading edge. The rest of the obstacle lies beyond
  // the edge detector, but is already visible in the master grid.
  for (double side : {-1.0, 1.0}) {
    nav2_costmap_2d::Costmap2D grid(100, 100, 0.25, -12.5, -12.5, 0);
    Detour d{0, 0, 1, 0, 0, 0};
    const std::vector<std::pair<double, double>> hits{{0, -0.25}, {0, 0}, {0, 0.25}};
    d.chooseSide(grid, hits, side, 0);
    EXPECT_EQ(d.side, side);
    EXPECT_DOUBLE_EQ(d.passing_offset, 1.875);

    const unsigned int j = side > 0 ? 57 : 42;
    grid.setCost(66, j, nav2_costmap_2d::LETHAL_OBSTACLE);
    d.chooseSide(grid, hits, side, 0);
    EXPECT_EQ(d.side, -side);
    EXPECT_EQ(d.preference(0, -side * 1.875, 96), 0);

    grid.setCost(56, 99 - j, 146);
    d.chooseSide(grid, hits, side, 0);
    EXPECT_EQ(d.side, 0);
    EXPECT_EQ(d.preference(0, 0, 0), 96);
    EXPECT_EQ(d.preference(0, -side * 1.875, 0), 96);
    EXPECT_EQ(d.preference(14, 0, 12), 12);
    EXPECT_EQ(grid.getCost(66, j), nav2_costmap_2d::LETHAL_OBSTACLE);
  }
}

TEST(Detour, ObliqueTruckRejectsLongSideAndInflatedRearCorner)
{
  // WP1 in the failed WP2 re-entry. Retain only the two decisive cells.
  nav2_costmap_2d::Costmap2D grid(120, 120, 0.25, 45, -15, 0);
  const double yaw = -0.5033258;
  Detour d{59.875, -2.875, std::cos(yaw), std::sin(yaw), 0, 0};
  std::vector<std::pair<double, double>> hits;
  for (int i = -6; i <= 3; ++i) {
    hits.emplace_back(d.x, d.y + i * 0.25);
  }
  d.chooseSide(grid, hits, -1.126, 1.639);
  EXPECT_EQ(d.side, -1);
  EXPECT_NEAR(d.passing_offset, 2.94, 0.01);

  grid.setCost(59, 35, nav2_costmap_2d::LETHAL_OBSTACLE);  // (59.875, -6.125)
  d.chooseSide(grid, hits, -1.126, 1.639);
  EXPECT_EQ(d.side, 1);
  EXPECT_NEAR(d.passing_offset, 2.28, 0.01);

  grid.setCost(68, 53, 158);  // (62.125, -1.625)
  d.chooseSide(grid, hits, -1.126, 1.639);
  EXPECT_EQ(d.side, 0);
}
