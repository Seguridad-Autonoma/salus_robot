// Offline comparison only. Both planners are official Nav2 plugins; neither
// costmap is activated or receives sensor input. No robot commands are sent.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include "nlohmann/json.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "pluginlib/class_loader.hpp"
#include "salus_navigation_costmap/planner_clearance_costs.hpp"
#include "tf2_ros/buffer.h"

using json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Map = nav2_costmap_2d::Costmap2DROS;
static double ms(Clock::time_point a, Clock::time_point b)
{return std::chrono::duration<double, std::milli>(b - a).count();}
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
  if (map->on_configure(rclcpp_lifecycle::State()) != nav2_util::CallbackReturn::SUCCESS) {
    throw std::runtime_error("costmap configuration failed");
  }
  return map;
}
static geometry_msgs::msg::PoseStamped pose(const json & value)
{
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = "map";
  result.pose.position.x = value.at(0); result.pose.position.y = value.at(1);
  const double yaw = value.at(2);
  result.pose.orientation.z = std::sin(yaw / 2.); result.pose.orientation.w = std::cos(yaw / 2.);
  return result;
}
int main(int argc, char ** argv)
{
  const bool integrated = argc == 4 && std::string(argv[3]) == "--integrated";
  if (argc != 3 && !integrated) {std::cerr << "usage: official_benchmark val.json output.json\n"; return 2;}
  std::ifstream file(argv[1]); if (!file) {throw std::runtime_error("cannot read input");}
  json fixture; file >> fixture;
  const auto & input = fixture.at("cases"); const auto & cfg = fixture.at("planner");
  if (input.size() < 72 || cfg.at("cost_penalty") != 3.5 || cfg.at("angle_quantization_bins") != 64 ||
    cfg.at("minimum_turning_radius") != 3.0 || cfg.at("smooth_path") != false) {
    throw std::runtime_error("unexpected historical fixture configuration");
  }
  struct Scenario {json data; std::vector<std::uint8_t> bytes;};
  std::vector<Scenario> scenarios;
  for (int i = 0; i < 24; ++i) {
    const auto & item = input.at(3 * i); auto meta = item.at("map");
    if (meta.at("width") != 1200 || meta.at("height") != 1200 || meta.at("resolution") != .25 ||
      item.at("goals").size() != 1) {throw std::runtime_error("unsupported fixture geometry");}
    std::vector<std::uint8_t> bytes(1200 * 1200);
    std::ifstream stream(item.at("cost_file").get<std::string>(), std::ios::binary);
    if (!stream.read(reinterpret_cast<char *>(bytes.data()), bytes.size())) {
      throw std::runtime_error("invalid costmap bytes");
    }
    scenarios.push_back({item, std::move(bytes)});
  }
  rclcpp::init(argc, argv);
  auto parent = std::make_shared<nav2_util::LifecycleNode>("official_benchmark");
  for (const auto & name : {std::string("Baseline"), std::string("GridBased")}) {
    parent->declare_parameter(name + ".tolerance", .5);
    parent->declare_parameter(name + ".allow_unknown", true);
    parent->declare_parameter(name + ".max_planning_time", 6.0);
    parent->declare_parameter(name + ".max_iterations", 3000000);
    parent->declare_parameter(name + ".motion_model_for_search", "DUBIN");
    parent->declare_parameter(name + ".minimum_turning_radius", 3.0);
    parent->declare_parameter(name + ".angle_quantization_bins", 64);
    parent->declare_parameter(name + ".reverse_penalty", 2.8);
    parent->declare_parameter(name + ".change_penalty", 1.8);
    parent->declare_parameter(name + ".non_straight_penalty", 1.15);
    parent->declare_parameter(name + ".cost_penalty", 3.5);
    parent->declare_parameter(name + ".smooth_path", false);
  }
  auto original = setup("benchmark_master"); auto private_map = setup("benchmark_private");
  auto master = original->getCostmap(); auto destination = private_map->getCostmap();
  const auto initial = scenarios.front().data.at("map");
  master->resizeMap(1200, 1200, .25, initial.at("origin_x"), initial.at("origin_y"));
  destination->resizeMap(1200, 1200, .25, initial.at("origin_x"), initial.at("origin_y"));
  auto tf = std::make_shared<tf2_ros::Buffer>(parent->get_clock());
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> loader("nav2_core", "nav2_core::GlobalPlanner");
  auto baseline = loader.createSharedInstance("nav2_smac_planner/SmacPlannerHybrid");
  auto enhanced = loader.createSharedInstance(integrated ?
    "salus_navigation_costmap::ClearanceAwareSmacPlanner" : "nav2_smac_planner/SmacPlannerHybrid");
  baseline->configure(parent, "Baseline", tf, original);
  enhanced->configure(parent, "GridBased", tf, integrated ? original : private_map);
  baseline->activate(); enhanced->activate();
  salus_navigation_costmap::PlannerClearanceCosts transform(6.0);
  std::vector<std::uint8_t> snapshot(1200 * 1200);
  json output = json::array();
  for (int repetition = 0; repetition < 32; ++repetition) {
    for (int index = 0; index < 24; ++index) {
      const auto & scenario = scenarios[index]; const auto & item = scenario.data; const auto & meta = item.at("map");
      {
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*master->getMutex());
        master->updateOrigin(meta.at("origin_x"), meta.at("origin_y"));
        if (std::abs(master->getOriginX() - meta.at("origin_x").get<double>()) > 1e-9 ||
          std::abs(master->getOriginY() - meta.at("origin_y").get<double>()) > 1e-9) {
          throw std::runtime_error("master origin does not match fixture");
        }
        std::copy(scenario.bytes.begin(), scenario.bytes.end(), master->getCharMap());
      }
      for (int order = 0; order < 2; ++order) {
        bool use_clearance = (repetition + index + order) % 2 != 0;
        auto begin = Clock::now(); auto locked = begin; auto unlocked = begin; auto prepared = begin;
        if (use_clearance && !integrated) {
          {
            std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*master->getMutex());
            locked = Clock::now();
            std::copy(master->getCharMap(), master->getCharMap() + snapshot.size(), snapshot.begin());
            unlocked = Clock::now();
          }
          destination->updateOrigin(meta.at("origin_x"), meta.at("origin_y"));
          if (destination->getOriginX() != master->getOriginX() ||
            destination->getOriginY() != master->getOriginY()) {throw std::runtime_error("origin mismatch");}
          transform.transform(snapshot, 1200, 1200, .25, 2., .9, .43,
            destination->getCharMap(), snapshot.size());
          unsigned int gx, gy;
          const auto & goal = item.at("goals").at(0);
          if (!destination->worldToMap(goal[0], goal[1], gx, gy)) {
            throw std::runtime_error("goal outside fixture");
          }
          transform.normalize_goal(snapshot, destination->getCharMap(), snapshot.size(),
            destination->getIndex(gx, gy));
          prepared = Clock::now();
        }
        auto & planner = use_clearance ? enhanced : baseline;
        const auto search_start = Clock::now();
        const auto path = planner->createPlan(pose(item.at("start")), pose(item.at("goals").at(0)));
        const auto done = Clock::now();
        if (!std::equal(scenario.bytes.begin(), scenario.bytes.end(), master->getCharMap())) {
          throw std::runtime_error("master costs changed");
        }
        json points = json::array();
        for (const auto & p : path.poses) {
          points.push_back({p.pose.position.x, p.pose.position.y,
            2. * std::atan2(p.pose.orientation.z, p.pose.orientation.w)});
        }
        output.push_back({{"name", std::to_string(repetition) + ":" + std::to_string(index) + ":" +
          std::to_string(use_clearance ? 1 : 0)}, {"ok", !path.poses.empty()}, {"points", points},
          {"capture_ms", use_clearance ? ms(begin, unlocked) : 0.0},
          {"lock_hold_ms", use_clearance ? ms(locked, unlocked) : 0.0},
          {"transform_ms", use_clearance ? ms(unlocked, prepared) : 0.0},
          {"search_ms", ms(search_start, done)}, {"total_ms", ms(begin, done)}});
      }
    }
  }
  std::ofstream out(argv[2]); out << output.dump(); out.close();
  if (!out) {throw std::runtime_error("cannot write benchmark output");}
  baseline->deactivate(); enhanced->deactivate(); baseline->cleanup(); enhanced->cleanup();
  baseline.reset(); enhanced.reset();
  private_map->on_cleanup(rclcpp_lifecycle::State()); original->on_cleanup(rclcpp_lifecycle::State());
  private_map.reset(); original.reset(); tf.reset(); parent.reset();
  rclcpp::shutdown();
}
