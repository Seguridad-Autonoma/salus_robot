// Copyright 2026 SALUS maintainers
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include "behaviortree_cpp_v3/bt_factory.h"
#include "gtest/gtest.h"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "salus_navigation_bt/transit_visit.hpp"

using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Status = BT::NodeStatus;
using namespace std::chrono_literals;

Pose point(double x, double y)
{
  Pose p;
  p.header.frame_id = "map";
  p.pose.position.x = x;
  p.pose.position.y = y;
  return p;
}

TEST(TransitVisit, MeasuresSegmentsAndEndsWithoutExtendingThem)
{
  Path path;
  path.poses = {point(-4, 0), point(-4, 0), point(4, 0)};
  EXPECT_TRUE(salus_navigation_bt::visitsTransit(path.poses, point(0, 2.5).pose.position));
  EXPECT_FALSE(salus_navigation_bt::visitsTransit(path.poses, point(0, 2.501).pose.position));
  EXPECT_FALSE(salus_navigation_bt::visitsTransit(path.poses, point(7, 0).pose.position));
}

class Trial : public BT::ActionNodeBase
{
public:
  Trial(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ActionNodeBase(name, config) {}
  static BT::PortsList providedPorts() {return {};}
  BT::NodeStatus tick() override
  {
    const auto board = config().blackboard;
    board->set("calls", board->get<int>("calls") + 1);
    return board->get<Status>("reply");
  }
  void halt() override {setStatus(Status::IDLE);}
};

TEST(TransitVisit, ProbesOnceForMatchingGoalAndKeepsVerifiedDirectAsBackup)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_transit_visit");
  auto pub = node->create_publisher<Path>(
    "/route_executor/transit_hint", rclcpp::QoS(1).transient_local());
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(VISIT_PLUGIN);
  factory.registerNodeType<Trial>("Trial");
  auto board = BT::Blackboard::create();
  board->set("node", node);
  board->set("salus_plan_request", int64_t{1});
  auto tree = factory.createTreeFromText(
    R"(<root main_tree_to_execute="Test"><BehaviorTree ID="Test">
      <PreferTransitVisit goal="{goal}" direct="{path}" alternative="{alt}" selected="{path}">
        <Trial/>
      </PreferTransitVisit></BehaviorTree></root>)",
    board);
  const auto limit = std::chrono::steady_clock::now() + 2s;
  while (!pub->get_subscription_count() && std::chrono::steady_clock::now() < limit) {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_GT(pub->get_subscription_count(), 0u);
  Path direct, via, hint;
  direct.header.frame_id = via.header.frame_id = hint.header.frame_id = "map";
  direct.poses = {point(0, 0), point(15, 0)};
  via.poses = {point(0, 0), point(8, 5), point(15, 0)};
  hint.poses = {point(8, 5), point(15, 0)};
  auto start = [&](const Path & original, const Path & alternative, Status reply, double age) {
      auto goal = point(15, 0);
      goal.header.stamp = node->now();
      hint.header.stamp = node->now() - rclcpp::Duration::from_seconds(age);
      board->set("path", original);
      board->set("goal", goal);
      board->set("alt", alternative);
      board->set("calls", 0);
      board->set("reply", reply);
      pub->publish(hint);
      EXPECT_TRUE(pub->wait_for_all_acked(1s));
      return tree.tickRoot();
    };
  EXPECT_EQ(start(via, direct, Status::SUCCESS, 0.1), Status::SUCCESS);
  EXPECT_EQ(board->get<int>("calls"), 0);
  EXPECT_EQ(start(direct, via, Status::SUCCESS, 2.), Status::SUCCESS);
  EXPECT_EQ(board->get<int>("calls"), 0);
  hint.poses.back() = point(17, 0);
  EXPECT_EQ(start(direct, via, Status::SUCCESS, 0.1), Status::SUCCESS);
  EXPECT_EQ(board->get<int>("calls"), 0);
  hint.poses.back() = point(15, 0);
  EXPECT_EQ(start(direct, via, Status::SUCCESS, 0.1), Status::SUCCESS);
  EXPECT_EQ(board->get<Path>("path"), via);
  EXPECT_EQ(tree.tickRoot(), Status::SUCCESS);
  EXPECT_EQ(board->get<int>("calls"), 1);
  EXPECT_EQ(start(direct, via, Status::FAILURE, 0.1), Status::SUCCESS);
  EXPECT_EQ(board->get<Path>("path"), direct);
  Path miss = via;
  miss.poses[1] = point(8, 1);
  EXPECT_EQ(start(direct, miss, Status::SUCCESS, 0.1), Status::SUCCESS);
  EXPECT_EQ(board->get<Path>("path"), direct);
  EXPECT_EQ(start(direct, via, Status::RUNNING, 0.1), Status::RUNNING);
  std::this_thread::sleep_for(510ms);
  EXPECT_EQ(tree.tickRoot(), Status::SUCCESS);
  EXPECT_EQ(board->get<Path>("path"), direct);
  EXPECT_EQ(board->get<int>("calls"), 1);
  EXPECT_EQ(start(direct, via, Status::RUNNING, 0.1), Status::RUNNING);
  board->set("goal", point(25, 0));
  EXPECT_EQ(tree.tickRoot(), Status::FAILURE);
  EXPECT_EQ(board->get<Path>("path"), direct);
  rclcpp::shutdown();
}
