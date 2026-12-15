// Isolated feasibility probe. Does not activate either costmap or control a robot.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include "nlohmann/json.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_smac_planner/types.hpp"
#include "nav2_smac_planner/utils.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2_ros/buffer.h"

using Map = nav2_costmap_2d::Costmap2DROS;
static std::size_t threads()
{
  return std::distance(std::filesystem::directory_iterator("/proc/self/task"),
    std::filesystem::directory_iterator{});
}
static std::shared_ptr<Map> setup(const std::string & name)
{
  auto map = std::make_shared<Map>(name);
  map->set_parameters({rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"}),
    rclcpp::Parameter("global_frame", "map"), rclcpp::Parameter("robot_base_frame", "base_footprint"),
    rclcpp::Parameter("footprint", "[[1.05,0.38],[1.05,-0.38],[-0.12,-0.38],[-0.12,0.38]]"),
    rclcpp::Parameter("footprint_padding", 0.05), rclcpp::Parameter("resolution", 0.25)});
  map->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
  map->declare_parameter("inflation_layer.inflation_radius", 1.5);
  map->declare_parameter("inflation_layer.cost_scaling_factor", 1.4);
  if (map->configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    throw std::runtime_error("costmap lifecycle configure failed");
  }
  return map;
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto parent = std::make_shared<nav2_util::LifecycleNode>("private_map_probe");
  const auto initial_threads = threads();
  auto original = setup("probe_master");
  const auto master_threads = threads();
  auto private_map = setup("probe_private");
  const auto private_threads = threads();
  auto source = original->getCostmap();
  auto dest = private_map->getCostmap();
  source->resizeMap(1200, 1200, .25, 0., 0.);
  {std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*source->getMutex());
    std::fill(source->getCharMap(), source->getCharMap() + 1200 * 1200, 0);
    source->setCost(80, 80, 254);
  }
  std::vector<std::uint8_t> snapshot(1200 * 1200);
  double hold_us = 0.0;
  unsigned int width = 0, height = 0;
  double resolution = 0.0, origin_x = 0.0, origin_y = 0.0;
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*source->getMutex());
    const auto locked = std::chrono::steady_clock::now();
    width = source->getSizeInCellsX(); height = source->getSizeInCellsY();
    resolution = source->getResolution(); origin_x = source->getOriginX(); origin_y = source->getOriginY();
    std::copy(source->getCharMap(), source->getCharMap() + snapshot.size(), snapshot.begin());
    hold_us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - locked).count();
  }
  dest->resizeMap(width, height, resolution, origin_x, origin_y);
  std::copy(snapshot.begin(), snapshot.end(), dest->getCharMap());
  private_map->setRobotFootprint(original->getUnpaddedRobotFootprint());
  const auto a = original->getRobotFootprint();
  const auto b = private_map->getRobotFootprint();
  bool footprint_equal = a.size() == b.size();
  for (std::size_t i = 0; footprint_equal && i < a.size(); ++i) {
    footprint_equal = a[i].x == b[i].x && a[i].y == b[i].y;
  }
  const double threshold_master = nav2_smac_planner::findCircumscribedCost(original);
  const double threshold_private = nav2_smac_planner::findCircumscribedCost(private_map);
  parent->declare_parameter("GridBased.minimum_turning_radius", 3.0);
  parent->declare_parameter("GridBased.angle_quantization_bins", 64);
  parent->declare_parameter("GridBased.cost_penalty", 3.5);
  parent->declare_parameter("GridBased.smooth_path", false);
  auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto planner = loader.createSharedInstance("nav2_smac_planner/SmacPlannerHybrid");
  planner->configure(parent, "GridBased", tf, private_map);
  planner->activate();
  geometry_msgs::msg::PoseStamped start, goal;
  start.header.frame_id = goal.header.frame_id = "map";
  start.pose.position.x = 5.; start.pose.position.y = 20.; start.pose.orientation.w = 1.;
  goal.pose.position.x = 35.; goal.pose.position.y = 20.; goal.pose.orientation.w = 1.;
  auto future = std::async(std::launch::async, [&]() {return planner->createPlan(start, goal);});
  std::size_t unlocked_during_search = 0;
  while (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    if (source->getMutex()->try_lock()) {++unlocked_during_search; source->getMutex()->unlock();}
    std::this_thread::yield();
  }
  const auto path = future.get();
  bool unchanged = std::equal(snapshot.begin(), snapshot.end(), source->getCharMap());
  std::size_t observed_private_maps = 0;
  auto subscription = parent->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/probe_private/costmap", 10,
    [&](const nav_msgs::msg::OccupancyGrid::SharedPtr) {++observed_private_maps;});
  rclcpp::executors::SingleThreadedExecutor observer;
  observer.add_node(parent->get_node_base_interface());
  const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
  while (std::chrono::steady_clock::now() < until) {observer.spin_some(); std::this_thread::yield();}
  observer.remove_node(parent->get_node_base_interface());
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> guard(*source->getMutex());
    source->updateOrigin(.25, .50);
    origin_x = source->getOriginX(); origin_y = source->getOriginY();
    std::copy(source->getCharMap(), source->getCharMap() + snapshot.size(), snapshot.begin());
  }
  dest->resizeMap(width, height, resolution, origin_x, origin_y);
  std::copy(snapshot.begin(), snapshot.end(), dest->getCharMap());
  const bool moved_origin_equal = dest->getOriginX() == origin_x && dest->getOriginY() == origin_y &&
    std::equal(snapshot.begin(), snapshot.end(), dest->getCharMap());
  std::cout << "RESULT initial_threads=" << initial_threads << " master_threads=" << master_threads
            << " private_threads=" << private_threads << " capture_lock_held_us=" << hold_us
            << " source_lock_acquired_during_search=" << unlocked_during_search
            << " footprint_equal=" << footprint_equal
            << " master_threshold=" << threshold_master << " private_threshold=" << threshold_private
            << " tf_subscribers=" << parent->count_subscribers("/tf")
            << " tf_publishers=" << parent->count_publishers("/tf")
            << " private_map_publishers=" << parent->count_publishers("/probe_private/costmap")
            << " private_state=" << private_map->get_current_state().label()
            << " observed_private_maps=" << observed_private_maps
            << " moved_origin_equal=" << moved_origin_equal
            << " path_points=" << path.poses.size() << " master_unchanged=" << unchanged << "\n";
  planner->deactivate(); planner->cleanup(); planner.reset();
  const bool cleanup_ok = private_map->cleanup().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED &&
    original->cleanup().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED;
  std::cout << "cleanup_ok=" << cleanup_ok << "\n";
  private_map.reset(); original.reset(); parent.reset();
  rclcpp::shutdown();
  return footprint_equal && unchanged && !path.poses.empty() && threshold_master == threshold_private &&
    unlocked_during_search > 0 && moved_origin_equal && observed_private_maps == 0 && cleanup_ok ? 0 : 1;
}
