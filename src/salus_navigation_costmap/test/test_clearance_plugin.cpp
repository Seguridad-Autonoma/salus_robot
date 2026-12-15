#include <gtest/gtest.h>
#include <algorithm>
#include <memory>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_ros/buffer.h"

TEST(ClearancePlugin, LifecycleMovingGridAndUnchangedMaster)
{
  using Map = nav2_costmap_2d::Costmap2DROS;
  using State = lifecycle_msgs::msg::State;
  rclcpp::init(0, nullptr);
  {
    auto parent = std::make_shared<rclcpp_lifecycle::LifecycleNode>("planner_test");
    auto map = std::make_shared<Map>("clearance_test_master");
    map->set_parameters({
        rclcpp::Parameter("resolution", .25),
        rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"}),
        rclcpp::Parameter("footprint", "[[1.05,0.38],[1.05,-0.38],[-0.12,-0.38],[-0.12,0.38]]"),
        rclcpp::Parameter("footprint_padding", .05)});
    map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
    map->declare_parameter("inflation_layer.inflation_radius", 1.5);
    map->declare_parameter("inflation_layer.cost_scaling_factor", 1.4);
    ASSERT_EQ(map->configure().id(), State::PRIMARY_STATE_INACTIVE);
    auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
    pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
    auto planner = loader.createSharedInstance("salus_navigation_costmap::ClearanceAwareSmacPlanner");
    parent->declare_parameter("GridBased.angle_quantization_bins", 64);
    parent->declare_parameter("GridBased.minimum_turning_radius", 3.);
    auto grid = map->getCostmap();
    grid->resizeMap(160, 160, .25, 0., 0.);
    planner->configure(parent, "GridBased", tf, map);
    geometry_msgs::msg::PoseStamped start, goal;
    start.header.frame_id = "map";
    start.pose.position.x = 6.125;
    start.pose.position.y = 20.125;
    start.pose.orientation.w = 1.;
    goal = start;
    goal.pose.position.x = 32.125;
    EXPECT_THROW(planner->createPlan(start, goal), std::runtime_error);
    planner->activate();
    for (int i = 0; i < 3; ++i) {
      grid->resizeMap(160 + i, 160, .25, -.25 * i, .25 * i);
      const auto size = grid->getSizeInCellsX() * grid->getSizeInCellsY();
      std::fill_n(grid->getCharMap(), size, 0);
      grid->setCost(80, 80, 254);
      const std::vector<unsigned char> before(grid->getCharMap(), grid->getCharMap() + size);
      EXPECT_FALSE(planner->createPlan(start, goal).poses.empty());
      EXPECT_TRUE(std::equal(before.begin(), before.end(), grid->getCharMap()));
    }
    grid->resizeMap(160, 160, .1, 0., 0.);
    EXPECT_THROW(planner->createPlan(start, goal), std::runtime_error);
    planner->deactivate();
    planner->cleanup();
    EXPECT_EQ(map->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
    planner.reset();
    map.reset();
    tf.reset();
    parent.reset();
  }
  rclcpp::shutdown();
}
