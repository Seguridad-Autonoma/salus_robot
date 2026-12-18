// Copyright 2026 SALUS maintainers
#include <cmath>
#include <limits>
#include <vector>
#include "gtest/gtest.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "salus_navigation_bt/adaptive_lookahead.hpp"

namespace
{
using salus_navigation_bt::AdaptiveLookahead;
using Path = std::vector<geometry_msgs::msg::PoseStamped>;

Path path(double k)
{
  Path result(71);
  for (size_t i = 0; i < result.size(); ++i) {
    const double distance = i * 0.1;
    auto & point = result[i].pose.position;
    point.x = k == 0 ? distance : std::sin(distance * k) / k;
    point.y = k == 0 ? 0 : (1 - std::cos(distance * k)) / k;
  }
  return result;
}

TEST(AdaptiveLookahead, StraightBendStraight)
{
  for (const double k : {0.08, -0.08}) {
    AdaptiveLookahead model;
    double previous = 2.2;
    for (int i = 0; i <= 80; ++i) {
      const bool bend = i >= 30 && i < 50;
      const double value = model.update(path(bend ? k : 0), i * 50000000LL);
      EXPECT_GE(value, 2.2);
      EXPECT_LE(value, 3.0);
      EXPECT_LE(std::abs(value - previous), bend ? 0.101 : 0.051);
      if (i == 29 || i == 80) {EXPECT_DOUBLE_EQ(value, 3.0);}
      if (i == 49) {EXPECT_DOUBLE_EQ(value, 2.2);}
      previous = value;
    }
  }
}

TEST(AdaptiveLookahead, MovingPreviewWithStraightReplans)
{
  AdaptiveLookahead model;
  auto route = path(0);
  auto arc = path(0.1);
  for (auto pose : arc) {
    pose.pose.position.x += 7.;
    route.push_back(pose);
  }
  for (int i = 0; i <= 70; ++i) {
    Path ahead(route.begin() + i, route.end());
    if (i < 20 && i % 5 == 0) {
      model.replan(ahead);
    }
    const double value = model.update(ahead, i * 50000000LL);
    if (i == 18) {EXPECT_DOUBLE_EQ(value, 3.0);}
    if (i >= 60) {EXPECT_DOUBLE_EQ(value, 2.2);}
  }
  for (int i = 71; i <= 90; ++i) {
    model.update(path(0), i * 50000000LL);
  }
  EXPECT_DOUBLE_EQ(model.replan(path(0)), 3.0);
  EXPECT_DOUBLE_EQ(model.replan(arc), 2.2);
}

TEST(AdaptiveLookahead, BadGeometryOrClockReturnsToBase)
{
  AdaptiveLookahead model;
  auto line = path(0);
  model.update(line, 0);
  EXPECT_GT(model.update(line, 100000000), 2.2);
  EXPECT_EQ(model.update(line, 500000000), 2.2);
  EXPECT_EQ(model.update(line, 100), 2.2);
  model.update(line, 50000100);
  EXPECT_EQ(model.update(Path(2), 100000100), 2.2);
  model.update(line, 150000100);
  line[7].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(model.update(line, 200000100), 2.2);
}
}  // namespace
