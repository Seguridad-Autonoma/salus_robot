// Copyright 2026 SALUS maintainers
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"

TEST(SimRate, UsesSimulatedTimeAndContinuesRunningChildren)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("sim_rate_test");
  auto clock = node->get_clock()->get_clock_handle();
  ASSERT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(clock));
  auto board = BT::Blackboard::create();
  board->set("node", node);
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(SIM_RATE_PLUGIN);
  int calls = 0;
  factory.registerSimpleCondition(
    "Probe", [&calls](BT::TreeNode &) {
      return ++calls == 2 ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
    });
  auto tree = factory.createTreeFromText(
    R"(<root main_tree_to_execute="Test"><BehaviorTree ID="Test">
      <RateController hz="2.0"><Probe/></RateController>
      </BehaviorTree></root>)",
    board);
  auto tick = [&](int64_t ns, int expected) {
      ASSERT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock, ns));
      tree.rootNode()->executeTick();
      EXPECT_EQ(calls, expected);
    };
  tick(0, 1);
  tick(499999999, 1);
  tick(500000000, 2);
  tick(500000000, 3);
  tick(500000000, 3);
  tick(1500000000, 4);
  tick(1500000000, 4);
  tick(0, 5);
  rclcpp::shutdown();
}
