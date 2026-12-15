#include <iostream>
#include <memory>
#include <vector>
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_util/lifecycle_node.hpp"
int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nav2_util::LifecycleNode>("salus_smac_probe");
  nav2_costmap_2d::Costmap2D map(160,160,.25,0.,0.,0);
  nav2_smac_planner::GridCollisionChecker checker(&map, 64, node);
  std::vector<geometry_msgs::msg::Point> shape;
  for (const auto & xy : std::vector<std::pair<double, double>>{{1.10,.43},{1.10,-.43},{-.17,-.43},{-.17,.43}}) {
    geometry_msgs::msg::Point p; p.x=xy.first; p.y=xy.second; shape.push_back(p);
  }
  checker.setFootprint(shape, false, -1.0);
  nav2_smac_planner::SearchInfo settings{};
  settings.minimum_turning_radius=12.; settings.non_straight_penalty=1.15;
  settings.change_penalty=1.8; settings.reverse_penalty=2.8; settings.cost_penalty=3.5;
  settings.retrospective_penalty=.015; settings.analytic_expansion_ratio=3.5;
  settings.analytic_expansion_max_length=12.;
  nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeHybrid> search(
    nav2_smac_planner::MotionModel::DUBIN, settings);
  int iterations_limit=3000000; int approach_limit=1000; double timeout=6.; float lookup=81.; unsigned int bins=64;
  search.initialize(true, iterations_limit, approach_limit, timeout, lookup, bins);
  search.setCollisionChecker(&checker);
  search.setStart(20,80,0); search.setGoal(120,80,0);
  nav2_smac_planner::NodeHybrid::CoordinateVector points;
  int iterations=0; bool ok=search.createPath(points, iterations, 2.0f);
  std::cout << "path_found=" << ok << " points=" << points.size() << " iterations=" << iterations << "\n";
  rclcpp::shutdown(); return ok ? 0 : 1;
}
