#include <algorithm>
#include <cmath>
#include <mutex>
#include <optional>
#include <vector>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace salus_navigation_costmap
{
class RoutePreferenceLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    declareParameter("enabled", rclcpp::ParameterValue(true));
    node->get_parameter(name_ + ".enabled", enabled_);
    subscription_ = node->create_subscription<nav_msgs::msg::Path>(
      "/route_executor/preference_path", 1,
      [this](nav_msgs::msg::Path::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(mutex_);
        path_ = std::move(message);
      });
    applied_ = node->create_publisher<nav_msgs::msg::Path>(
      "/route_executor/preference_applied", rclcpp::QoS(1));
    current_ = true;
  }

  void activate() override {applied_->on_activate();}
  void deactivate() override {applied_->on_deactivate();}

  bool isClearable() override {return false;}
  void reset() override {}

  void updateBounds(
    double x, double y, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    if (!enabled_) {return;}
    const auto include = [&](const Bounds & bounds) {
      *min_x = std::min(*min_x, bounds.left);
      *min_y = std::min(*min_y, bounds.bottom);
      *max_x = std::max(*max_x, bounds.right);
      *max_y = std::max(*max_y, bounds.top);
    };
    if (bounds_) {include(*bounds_);}
    bounds_.reset();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cycle_path_ = path_;
    }
    if (!cycle_path_ || cycle_path_->poses.size() < 2 ||
      cycle_path_->header.frame_id != layered_costmap_->getGlobalFrameID())
    {
      return;
    }
    const auto age = clock_->now() - rclcpp::Time(cycle_path_->header.stamp);
    if (age.seconds() < 0.0 || age.seconds() > 2.0) {return;}
    bounds_ = Bounds{x - 45.0, y - 45.0, x + 45.0, y + 45.0};
    include(*bounds_);
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    if (!bounds_) {return;}
    int left, bottom, right, top;
    master.worldToMapEnforceBounds(bounds_->left, bounds_->bottom, left, bottom);
    master.worldToMapEnforceBounds(bounds_->right, bounds_->top, right, top);
    left = std::max(left, min_i);
    bottom = std::max(bottom, min_j);
    right = std::min(right + 1, max_i);
    top = std::min(top + 1, max_j);
    const int width = right - left;
    if (width <= 0 || top <= bottom) {return;}

    // Match the offline quadratic preference near the route. The cap stays
    // below the path-health obstacle threshold and never replaces higher costs.
    constexpr double weight = 16.0;
    constexpr unsigned char cap = 96;
    const double reach = std::sqrt(cap / weight);
    std::vector<unsigned char> costs(width * (top - bottom), cap);
    const auto & poses = cycle_path_->poses;
    for (std::size_t k = 1; k < poses.size(); ++k) {
      const auto & a = poses[k - 1].pose.position;
      const auto & b = poses[k].pose.position;
      if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(b.x) || !std::isfinite(b.y)) {continue;}
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double length_squared = dx * dx + dy * dy;
      if (length_squared == 0.0) {continue;}
      int i0, j0, i1, j1;
      master.worldToMapEnforceBounds(std::min(a.x, b.x) - reach, std::min(a.y, b.y) - reach, i0, j0);
      master.worldToMapEnforceBounds(std::max(a.x, b.x) + reach, std::max(a.y, b.y) + reach, i1, j1);
      for (int j = std::max(j0, bottom); j < std::min(j1 + 1, top); ++j) {
        for (int i = std::max(i0, left); i < std::min(i1 + 1, right); ++i) {
          double wx, wy;
          master.mapToWorld(i, j, wx, wy);
          const double t = std::clamp(((wx - a.x) * dx + (wy - a.y) * dy) / length_squared, 0.0, 1.0);
          const double ex = wx - a.x - t * dx;
          const double ey = wy - a.y - t * dy;
          auto & cost = costs[(j - bottom) * width + i - left];
          cost = static_cast<unsigned char>(std::min<double>(cost, std::round(weight * (ex * ex + ey * ey))));
        }
      }
    }
    for (int j = bottom; j < top; ++j) {
      for (int i = left; i < right; ++i) {
        const auto cost = costs[(j - bottom) * width + i - left];
        if (master.getCost(i, j) < cost) {master.setCost(i, j, cost);}
      }
    }
    // The master grid has been updated before acknowledging this exact reference.
    if (applied_->is_activated()) {applied_->publish(*cycle_path_);}
  }

private:
  struct Bounds {double left; double bottom; double right; double top;};
  std::mutex mutex_;
  nav_msgs::msg::Path::ConstSharedPtr path_, cycle_path_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subscription_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr applied_;
  std::optional<Bounds> bounds_;
};
}  // namespace salus_navigation_costmap

PLUGINLIB_EXPORT_CLASS(salus_navigation_costmap::RoutePreferenceLayer, nav2_costmap_2d::Layer)
