// Copyright 2026 SALUS maintainers
#include <functional>
#include <string>
#include "gtest/gtest.h"
#include "behaviortree_cpp_v3/action_node.h"
#include "salus_navigation_bt/guarded_control.hpp"
#include "salus_navigation_bt/rolling_window.hpp"

class Probe : public BT::ActionNodeBase
{
public:
  Probe(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ActionNodeBase(name, config) {}
  BT::NodeStatus answer{BT::NodeStatus::RUNNING};
  std::function<void()> before;
  int stops{0};
  int ticks{0};
  BT::NodeStatus tick() override {return step();}
  void halt() override
  {
    if (status() == BT::NodeStatus::RUNNING) {
      ++stops;
    }
    setStatus(BT::NodeStatus::IDLE);
  }
  BT::NodeStatus step() {++ticks; if (before) {before();} return answer;}
};

TEST(GuardedPipeline, HaltsOldFollowerEvenWhilePlannerIsRunning)
{
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  salus_navigation_bt::GuardedPipeline pipeline("pipeline", config);
  Probe planner("planner", config), follower("follower", config);
  pipeline.addChild(&planner); pipeline.addChild(&follower);
  planner.answer = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(pipeline.executeTick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follower.ticks, 1);
  planner.halt();
  planner.answer = BT::NodeStatus::RUNNING;
  EXPECT_EQ(pipeline.executeTick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follower.ticks, 2);  // Healthy replans retain normal pipelining.
  planner.before = [&]() {config.blackboard->set("salus_stop_path", true);};
  EXPECT_EQ(pipeline.executeTick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follower.stops, 1);
  EXPECT_EQ(follower.ticks, 2);  // No old path tick after rejection.
  planner.before = nullptr;
  planner.answer = BT::NodeStatus::SUCCESS;
  EXPECT_EQ(pipeline.executeTick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(follower.ticks, 3);
  pipeline.halt();
  EXPECT_EQ(follower.stops, 2);
}

TEST(GuardedRecovery, ManeuverWaitDoesNotConsumeNormalBudgetAndTerminalHalts)
{
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  config.blackboard->set("salus_maneuver_wait", true);
  salus_navigation_bt::GuardedRecovery recovery("recovery", config);
  Probe primary("primary", config), retry("retry", config);
  recovery.addChild(&primary); recovery.addChild(&retry);
  primary.answer = BT::NodeStatus::FAILURE;
  retry.answer = BT::NodeStatus::SUCCESS;
  for (int i = 0; i < 20; ++i) {
    EXPECT_EQ(recovery.executeTick(), BT::NodeStatus::RUNNING);
  }
  config.blackboard->set("salus_maneuver_terminal", true);
  EXPECT_EQ(recovery.executeTick(), BT::NodeStatus::FAILURE);
}

TEST(GuardedRecovery, OrdinaryFailuresRetainThreeRetryBudget)
{
  BT::NodeConfiguration config;
  config.blackboard = BT::Blackboard::create();
  salus_navigation_bt::GuardedRecovery recovery("recovery", config);
  Probe primary("primary", config), retry("retry", config);
  recovery.addChild(&primary); recovery.addChild(&retry);
  primary.answer = BT::NodeStatus::FAILURE;
  retry.answer = BT::NodeStatus::SUCCESS;
  for (int i = 0; i < 6; ++i) {
    EXPECT_EQ(recovery.executeTick(), BT::NodeStatus::RUNNING);
  }
  EXPECT_EQ(recovery.executeTick(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(retry.ticks, 3);
}


TEST(RollingWindow, AdvancesOnlyWithFreshPoseAndNeverSkipsHoles)
{
  using salus_navigation_bt::planningWindow;
  using salus_navigation_bt::reachesTerminal;
  salus_navigation_bt::WindowGoals goals;
  for (double x : {34., 69., 99., 134., 152.}) {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    p.pose.position.x = x;
    goals.push_back(p);
  }
  auto initial = planningWindow(goals, 0, 0, .1);
  ASSERT_EQ(initial.size(), 3U);
  EXPECT_TRUE(reachesTerminal(initial, initial));
  EXPECT_FALSE(reachesTerminal(initial, goals));
  EXPECT_EQ(planningWindow(goals, 15, 0, .1).size(), 4U);
  EXPECT_EQ(planningWindow(goals, 33, 0, .1), goals);
  EXPECT_TRUE(planningWindow(goals, 33, 0, .51).empty());
  EXPECT_TRUE(planningWindow(goals, 33, 0, -.1).empty());
  goals[1].pose.position.x = 130;
  EXPECT_EQ(planningWindow(goals, 0, 0, .1).size(), 1U);
  goals[0].header.frame_id = "odom";
  EXPECT_TRUE(planningWindow(goals, 0, 0, .1).empty());
}

TEST(RollingWindow, LimitsDenseCurvesAndSlidesAfterProgress)
{
  salus_navigation_bt::WindowGoals goals(14);
  for (size_t i = 0; i < goals.size(); ++i) {
    goals[i].header.frame_id = "map";
    goals[i].pose.position.x = 15.0 * std::cos(i * .4);
    goals[i].pose.position.y = 15.0 * std::sin(i * .4);
  }
  const auto first = salus_navigation_bt::planningWindow(goals, 16, -5, .1);
  ASSERT_EQ(first.size(), 5U);
  EXPECT_EQ(first.back(), goals[4]);
  goals.erase(goals.begin());
  const auto second = salus_navigation_bt::planningWindow(goals, 15, 0, .1);
  ASSERT_EQ(second.size(), 5U);
  EXPECT_EQ(second.back(), goals[4]);
  EXPECT_FALSE(salus_navigation_bt::reachesTerminal(first, second));
}

TEST(RollingWindow, OnlyNearObstacleReplansRequireFollowerStop)
{
  using salus_navigation_bt::nearObstacleReplan;
  EXPECT_TRUE(nearObstacleReplan("clearance_degraded"));
  EXPECT_TRUE(nearObstacleReplan("path_collision"));
  EXPECT_FALSE(nearObstacleReplan("path_healthy"));
  EXPECT_FALSE(nearObstacleReplan("path_missing"));
  EXPECT_FALSE(nearObstacleReplan("far_obstacle_observed"));
}
