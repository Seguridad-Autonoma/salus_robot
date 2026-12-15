#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/global_planner.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "salus_navigation_costmap/planner_clearance_costs.hpp"

namespace salus_navigation_costmap
{
class ClearanceAwareSmacPlanner final : public nav2_core::GlobalPlanner
{
  using Map = nav2_costmap_2d::Costmap2DROS;
  using Grid = nav2_costmap_2d::Costmap2D;
  using Pose = geometry_msgs::msg::PoseStamped;
  using State = lifecycle_msgs::msg::State;

public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<Map> master) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    auto node = parent.lock();
    if (!node || !master || private_) {throw std::runtime_error("invalid clearance lifecycle");}
    auto parameter = [&](const std::string & key, double value) {
        const auto full = name + "." + key;
        if (!node->has_parameter(full)) {node->declare_parameter(full, value);}
        return node->get_parameter(full).as_double();
      };
    radius_ = parameter("planner_inflation_radius_m", 2.);
    scale_ = parameter("planner_cost_scaling_factor", .9);
    costs_ = PlannerClearanceCosts(2 * parameter("minimum_turning_radius", 3.));
    master_ = master;
    private_ = std::make_shared<Map>("salus_clearance_private");
    auto map = master_->getCostmap();
    resolution_ = map->getResolution();
    const auto results = private_->set_parameters({
        rclcpp::Parameter("plugins", std::vector<std::string>{"inflation_layer"}),
        rclcpp::Parameter("resolution", resolution_),
        master_->get_parameter("global_frame"), master_->get_parameter("robot_base_frame"),
        master_->get_parameter("footprint"), master_->get_parameter("footprint_padding")});
    for (const auto & result : results) {
      if (!result.successful) {throw std::runtime_error(result.reason);}
    }
    private_->declare_parameter("inflation_layer.plugin", "nav2_costmap_2d::InflationLayer");
    for (const auto key : {"inflation_layer.inflation_radius", "inflation_layer.cost_scaling_factor"}) {
      private_->declare_parameter(key, master_->get_parameter(key).as_double());
    }
    if (private_->configure().id() != State::PRIMARY_STATE_INACTIVE) {
      throw std::runtime_error("private grid configuration failed");
    }
    check_footprint();
    planner_ = std::make_shared<nav2_smac_planner::SmacPlannerHybrid>();
    planner_->configure(parent, name, tf, private_);
  }

  void activate() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    planner_->activate();
    active_ = true;
  }

  void deactivate() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    active_ = false;
    planner_->deactivate();
  }

  void cleanup() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    active_ = false;
    if (planner_) {planner_->cleanup();}
    planner_.reset();
    if (private_ && private_->cleanup().id() != State::PRIMARY_STATE_UNCONFIGURED) {
      throw std::runtime_error("private grid cleanup failed");
    }
    private_.reset();
    master_.reset();
    snapshot_.clear();
  }

  nav_msgs::msg::Path createPlan(const Pose & start, const Pose & goal) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!active_) {throw std::runtime_error("clearance planner is inactive");}
    auto source = master_->getCostmap();
    auto target = private_->getCostmap();
    unsigned int width, height;
    double x, y;
    {
      std::lock_guard<Grid::mutex_t> lock(*source->getMutex());
      check_footprint();
      width = source->getSizeInCellsX();
      height = source->getSizeInCellsY();
      x = source->getOriginX();
      y = source->getOriginY();
      if (!width || !height || !source->getCharMap() || source->getResolution() != resolution_ ||
        !std::isfinite(x) || !std::isfinite(y))
      {
        throw std::runtime_error("invalid geometry or resolution changed, reconfigure planner");
      }
      const auto data = source->getCharMap();
      snapshot_.assign(data, data + static_cast<std::size_t>(width) * height);
    }
    if (width == target->getSizeInCellsX() && height == target->getSizeInCellsY()) {
      target->updateOrigin(x, y);
    }
    if (width != target->getSizeInCellsX() || height != target->getSizeInCellsY() ||
      x != target->getOriginX() || y != target->getOriginY())
    {
      target->resizeMap(width, height, resolution_, x, y);
    }
    unsigned int gx, gy;
    if (!std::isfinite(goal.pose.position.x) || !std::isfinite(goal.pose.position.y) ||
      !target->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy))
    {
      throw std::runtime_error("clearance goal outside snapshot");
    }
    costs_.transform(snapshot_, width, height, resolution_, radius_, scale_, .43,
      target->getCharMap(), snapshot_.size());
    costs_.normalize_goal(snapshot_, target->getCharMap(), snapshot_.size(), target->getIndex(gx, gy));
    return planner_->createPlan(start, goal);
  }

private:
  void check_footprint() const
  {
    if (master_->getRobotFootprint() != private_->getRobotFootprint() ||
      master_->getRobotFootprint().empty())
    {
      throw std::runtime_error("footprint mismatch, reconfigure planner");
    }
  }

  std::mutex mutex_;
  bool active_{false};
  double resolution_{}, radius_{}, scale_{};
  PlannerClearanceCosts costs_;
  std::vector<std::uint8_t> snapshot_;
  std::shared_ptr<Map> master_, private_;
  std::shared_ptr<nav2_core::GlobalPlanner> planner_;
};
}  // namespace salus_navigation_costmap

PLUGINLIB_EXPORT_CLASS(salus_navigation_costmap::ClearanceAwareSmacPlanner, nav2_core::GlobalPlanner)
