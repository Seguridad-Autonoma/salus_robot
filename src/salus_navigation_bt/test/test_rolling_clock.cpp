// Copyright 2026 SALUS maintainers
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "salus_navigation_bt/rolling_window.hpp"
#include "tf2_ros/buffer.h"

TEST(RollingClock, WallClockPluginRejectsStaleTransformAndAdvancesWindow)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("rolling_clock_test");
  EXPECT_FALSE(node->get_parameter("use_sim_time").as_bool());
  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(ROLLING_PLUGIN);
  auto board = BT::Blackboard::create();
  board->set("node", node);
  board->set("tf_buffer", buffer);
  salus_navigation_bt::WindowGoals goals;
  for (double x : {36.0, 71.0, 106.0, 124.0, 156.0}) {
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = "map";
    goal.pose.position.x = x;
    goals.push_back(goal);
  }
  board->set("goals", goals);
  auto tree = factory.createTreeFromText(
    R"(<root main_tree_to_execute="Test"><BehaviorTree ID="Test">
      <SelectWindow goals="{goals}" window="{window}"/>
      </BehaviorTree></root>)",
    board);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "map";
  tf.child_frame_id = "base_footprint";
  tf.transform.rotation.w = 1.0;
  tf.header.stamp = node->now() - rclcpp::Duration::from_seconds(1.);
  ASSERT_TRUE(buffer->setTransform(tf, "test"));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(board->get<bool>("salus_stop_path"));
  for (double x : {0.0, 15.0, 36.0}) {
    board->set("salus_stop_path", false);
    tf.header.stamp = node->now();
    tf.transform.translation.x = x;
    ASSERT_TRUE(buffer->setTransform(tf, "test"));
    EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
    const auto window = board->get<salus_navigation_bt::WindowGoals>("window");
    ASSERT_EQ(window.size(), x == 0.0 ? 3U : (x == 15.0 ? 4U : 5U));
    EXPECT_DOUBLE_EQ(
      window.back().pose.position.x, x == 0.0 ? 106.0 : (x == 15.0 ? 124.0 : 156.0));
    EXPECT_FALSE(board->get<bool>("salus_stop_path"));
  }
  rclcpp::shutdown();
}

TEST(PlanningRecovery, CountsOnlyTwoCompleteFailuresForTheSameGoals)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("planning_recovery_test");
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(ROLLING_PLUGIN);
  auto board = BT::Blackboard::create();
  board->set("node", node);
  salus_navigation_bt::WindowGoals goals(2);
  board->set("goals", goals);
  bool direct = false;
  factory.registerSimpleAction(
    "ComputeDirect", [&direct](BT::TreeNode &) {
      return direct ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    });
  auto tree = factory.createTreeFromText(
    R"(<root main_tree_to_execute="Test"><BehaviorTree ID="Test">
      <TracePlanning goals="{goals}">
        <Fallback>
          <Sequence>
            <TracePlannerAttempt planner_id="DirectCandidate"><ComputeDirect/></TracePlannerAttempt>
            <AlwaysFailure/>
          </Sequence>
          <TracePlannerAttempt planner_id="GridBased"><AlwaysFailure/></TracePlannerAttempt>
        </Fallback>
      </TracePlanning>
      </BehaviorTree></root>)",
    board);
  auto failed_twice = [&]() {
      EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
      return board->get<bool>("salus_repeat_no_path");
    };
  EXPECT_FALSE(failed_twice());
  EXPECT_TRUE(failed_twice());
  goals.front().pose.position.x = 1.;
  board->set("goals", goals);
  EXPECT_FALSE(failed_twice());
  direct = true;  // A path rejected by the probe is not a compute failure.
  EXPECT_FALSE(failed_twice());
  direct = false;
  EXPECT_FALSE(failed_twice());
  EXPECT_TRUE(failed_twice());
  // An unavailable route executor must not disable ordinary recovery.
  auto retry = factory.createTreeFromText(
    R"(<root main_tree_to_execute="Test"><BehaviorTree ID="Test">
      <ShouldRetryPlanning goals="{goals}"/>
      </BehaviorTree></root>)",
    board);
  EXPECT_EQ(retry.tickRoot(), BT::NodeStatus::SUCCESS);
  rclcpp::shutdown();
}
