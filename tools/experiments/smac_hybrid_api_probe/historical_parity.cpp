// Offline experiment only: compare the low-level Humble API with the plugin
// using private incident fixtures. This is not a Nav2 GlobalPlanner plugin.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "nlohmann/json.hpp"
#include "salus_navigation_costmap/planner_clearance_costs.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_smac_planner/a_star.hpp"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/utils.hpp"
#include "nav2_util/lifecycle_node.hpp"

using json = nlohmann::json;

int main(int argc, char ** argv)
{
  if (argc != 3) {std::cerr << "usage: historical_parity fixture.json output.json\n"; return 2;}
  std::ifstream input(argv[1]);
  if (!input) {throw std::runtime_error("cannot open fixture");}
  json fixture; input >> fixture;
  const auto cfg = fixture.at("planner");
  if (cfg.value("motion_model_for_search", "") != "DUBIN" || cfg.value("smooth_path", true) ||
    cfg.value("angle_quantization_bins", 0) != 64 || cfg.value("downsample_costmap", false)) {
    throw std::runtime_error("fixture requires unsupported planner settings");
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nav2_util::LifecycleNode>("salus_parity_probe");
  json results = json::array();
  salus_navigation_costmap::PlannerClearanceCosts clearance;
  std::vector<std::uint8_t> snapshot;
  for (const auto & item : fixture.at("cases")) {
    json row = {{"name", item.at("name")}, {"ok", false}, {"points", json::array()}};
    try {
      const auto m = item.at("map");
      const auto resolution = m.at("resolution").get<double>();
      nav2_costmap_2d::Costmap2D map(m.at("width"), m.at("height"), resolution,
        m.at("origin_x"), m.at("origin_y"), 0);
      std::ifstream bytes(item.at("cost_file").get<std::string>(), std::ios::binary);
      const auto count = static_cast<std::streamsize>(map.getSizeInCellsX()) * map.getSizeInCellsY();
      if (!bytes.read(reinterpret_cast<char *>(map.getCharMap()), count)) {
        throw std::runtime_error("invalid costmap file");
      }
      row["transform_ms"] = 0.0;
      if (item.value("apply_clearance", false)) {
        const auto transform_start = std::chrono::steady_clock::now();
        snapshot.assign(map.getCharMap(), map.getCharMap() + count);
        clearance.transform(snapshot, map.getSizeInCellsX(), map.getSizeInCellsY(),
          resolution, 2.0, 1.0, 0.43, map.getCharMap(), static_cast<std::size_t>(count));
        row["transform_ms"] = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - transform_start).count();
      }
      nav2_smac_planner::GridCollisionChecker checker(&map, 64, node);
      std::vector<geometry_msgs::msg::Point> footprint;
      for (const auto & xy : std::vector<std::pair<double, double>>{
          {1.10, .43}, {1.10, -.43}, {-.17, -.43}, {-.17, .43}}) {
        geometry_msgs::msg::Point p; p.x = xy.first; p.y = xy.second; footprint.push_back(p);
      }
      // The reference offline plugin wrapper has no inflation layer either.
      checker.setFootprint(footprint, false, -1.0);
      nav2_smac_planner::SearchInfo settings{};
      settings.minimum_turning_radius = cfg.value("minimum_turning_radius", .4) / resolution;
      settings.non_straight_penalty = cfg.value("non_straight_penalty", 1.2);
      settings.change_penalty = cfg.value("change_penalty", 0.0);
      settings.reverse_penalty = cfg.value("reverse_penalty", 2.0);
      settings.cost_penalty = item.value("cost_penalty_override", cfg.value("cost_penalty", 2.0));
      settings.retrospective_penalty = cfg.value("retrospective_penalty", .015);
      settings.analytic_expansion_ratio = cfg.value("analytic_expansion_ratio", 3.5);
      settings.analytic_expansion_max_length = cfg.value("analytic_expansion_max_length", 3.0) / resolution;
      settings.cache_obstacle_heuristic = cfg.value("cache_obstacle_heuristic", false);
      int limit = cfg.value("max_iterations", 1000000);
      const int approach = cfg.value("max_on_approach_iterations", 1000);
      const double timeout = cfg.value("max_planning_time", 5.0);
      int lookup_cells = static_cast<int>(cfg.value("lookup_table_size", 20.0) / resolution);
      if (lookup_cells % 2 == 0) {++lookup_cells;}
      const float lookup = lookup_cells;
      const unsigned int bins = 64;
      nav2_smac_planner::AStarAlgorithm<nav2_smac_planner::NodeHybrid> search(
        nav2_smac_planner::MotionModel::DUBIN, settings);
      search.initialize(cfg.value("allow_unknown", true), limit, approach, timeout, lookup, bins);
      search.setCollisionChecker(&checker);
      auto grid_pose = [&](const json & pose) {
          unsigned int x, y;
          if (!map.worldToMap(pose.at(0), pose.at(1), x, y)) {
            throw std::runtime_error("pose outside costmap");
          }
          const auto angle_bin = static_cast<long>(std::lround(pose.at(2).get<double>() / (2.0 * M_PI / bins)));
          return std::vector<unsigned int>{x, y, static_cast<unsigned int>((angle_bin % 64 + 64) % 64)};
        };
      auto start = grid_pose(item.at("start"));
      if (item.at("goals").size() != 1) {throw std::runtime_error("only single-goal cases supported");}
      auto goal = grid_pose(item.at("goals").at(0));
      search.setStart(start[0], start[1], start[2]);
      search.setGoal(goal[0], goal[1], goal[2]);
      nav2_smac_planner::NodeHybrid::CoordinateVector path;
      int iterations = 0;
      const auto search_start = std::chrono::steady_clock::now();
      row["ok"] = search.createPath(path, iterations, cfg.value("tolerance", .25) / resolution);
      row["search_ms"] = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - search_start).count();
      if (row["ok"].get<bool>()) {
        for (auto it = path.rbegin(); it != path.rend(); ++it) {
          const auto pose = nav2_smac_planner::getWorldCoords(it->x, it->y, &map);
          const auto q = nav2_smac_planner::getWorldOrientation(it->theta);
          row["points"].push_back({pose.position.x, pose.position.y, 2.0 * std::atan2(q.z, q.w)});
        }
      }
    } catch (const std::exception & error) {row["error"] = error.what();}
    results.push_back(row);
  }
  std::ofstream output(argv[2]); output << results.dump();
  rclcpp::shutdown();
}
