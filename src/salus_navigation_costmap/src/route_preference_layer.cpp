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
    declareParameter("simulation_continuity", rclcpp::ParameterValue(false));
    node->get_parameter(name_ + ".simulation_continuity", continuity_);
    bool simulated = false;
    node->get_parameter("use_sim_time", simulated);
    declareParameter("detour_continuity", rclcpp::ParameterValue(false));
    bool field_continuity = false;
    node->get_parameter(name_ + ".detour_continuity", field_continuity);
    continuity_ = simulated ? continuity_ : field_continuity;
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
  void reset() override {detour_.reset();}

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
    robot_x_ = x;
    robot_y_ = y;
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
    if (continuity_) {
      updateDetour(master, left, bottom, right, top);
    }
    for (int j = bottom; j < top; ++j) {
      for (int i = left; i < right; ++i) {
        auto cost = costs[(j - bottom) * width + i - left];
        if (continuity_ && detour_) {
          double x, y;
          master.mapToWorld(i, j, x, y);
          cost = detour_->preference(x, y, cost);
        }
        if (master.getCost(i, j) < cost) {master.setCost(i, j, cost);}
      }
    }
    // The master grid has been updated before acknowledging this exact reference.
    if (applied_->is_activated()) {applied_->publish(*cycle_path_);}
  }

private:
  // Freeze the route tangent and passing side for one detected obstacle.
  struct Detour
  {
    double x, y, ux, uy, side, last_seen;
    double route_offset{0.0}, passing_offset{0.0};
    double along(double px, double py) const {return (px - x) * ux + (py - y) * uy;}
    double lateral(double px, double py) const {return (py - y) * ux - (px - x) * uy;}

    unsigned char preference(double px, double py, unsigned char original) const
    {
      const double s = along(px, py);
      if (s <= -11 || s >= 13) {return original;}
      // Shift the reference itself, so the lowest-cost cells trace two
      // smooth lane changes joined by a parallel segment along the obstacle.
      const double t = std::clamp((12.0 - std::abs(s - 1.0)) / 8.0, 0.0, 1.0);
      const double blend = t * t * (3 - 2 * t);
      const double target = route_offset + blend * (passing_offset - route_offset);
      const double delta = side * lateral(px, py) - target;
      const double preferred = std::min(96.0, 85 * delta * delta);
      const double fade = std::min(1.0, 4 * t);
      return static_cast<unsigned char>(std::round(original + fade * (preferred - original)));
    }
  };

  void updateDetour(nav2_costmap_2d::Costmap2D & grid, int l, int b, int r, int t)
  {
    const double now = clock_->now().seconds();
    if (detour_ && (detour_->along(robot_x_, robot_y_) > 10 ||
      now < detour_->last_seen || now - detour_->last_seen > 7))
    {
      detour_.reset();
    }
    const auto & poses = cycle_path_->poses;
    double nearest = 1e9;
    Detour axis{};
    for (size_t k = 1; k < poses.size(); ++k) {
      const auto & a = poses[k - 1].pose.position;
      const auto & end = poses[k].pose.position;
      const double dx = end.x - a.x, dy = end.y - a.y;
      const double length = std::hypot(dx, dy);
      if (length < 0.1) {continue;}
      Detour candidate{a.x, a.y, dx / length, dy / length, 0, now};
      const double s = candidate.along(robot_x_, robot_y_);
      const double distance = std::hypot(candidate.lateral(robot_x_, robot_y_),
        s - std::clamp(s, k == 1 ? -15.0 : 0.0, length));
      if (distance < nearest) {nearest = distance; axis = candidate;}
    }
    if (nearest > 6) {detour_.reset(); return;}
    if (detour_ && detour_->ux * axis.ux + detour_->uy * axis.uy < 0.7) {
      detour_.reset();
    }
    double closest = 16;
    std::vector<std::pair<double, double>> hits;
    for (int j = b; j < t; ++j) {
      for (int i = l; i < r; ++i) {
        if (grid.getCost(i, j) != nav2_costmap_2d::LETHAL_OBSTACLE) {continue;}
        double x, y;
        grid.mapToWorld(i, j, x, y);
        if (detour_) {
          if (std::hypot(x - detour_->x, y - detour_->y) < 2.5) {detour_->last_seen = now;}
          continue;
        }
        const double ahead = axis.along(x, y) - axis.along(robot_x_, robot_y_);
        if (ahead < 3 || ahead > 15 || std::abs(axis.lateral(x, y)) > 2.5) {continue;}
        closest = std::min(closest, ahead);
        hits.emplace_back(x, y);
      }
    }
    if (detour_ || hits.empty()) {return;}
    double sx = 0, sy = 0;
    int count = 0;
    for (const auto & hit : hits) {
      if (axis.along(hit.first, hit.second) - axis.along(robot_x_, robot_y_) > closest + 0.8) {
        continue;
      }
      sx += hit.first;
      sy += hit.second;
      ++count;
    }
    if (count < 3) {return;}
    const double x = sx / count, y = sy / count;
    const double bias = axis.lateral(robot_x_, robot_y_) - axis.lateral(x, y);
    detour_ = Detour{x, y, axis.ux, axis.uy, bias >= 0 ? 1.0 : -1.0, now};
    detour_->route_offset = -detour_->side * axis.lateral(x, y);
    double edge = 0;
    for (const auto & hit : hits) {
      if (detour_->along(hit.first, hit.second) <= 0.8) {
        edge = std::max(edge, detour_->side * detour_->lateral(hit.first, hit.second));
      }
    }
    // Soft preference only. Master inflation and collision checks still apply.
    detour_->passing_offset = std::max(detour_->route_offset,
      edge + 0.5 * grid.getResolution() + 1.50);
    RCLCPP_INFO(node_.lock()->get_logger(), "Passing offset %.2f route %.2f",
      detour_->passing_offset, detour_->route_offset);
    RCLCPP_INFO(node_.lock()->get_logger(), "Continuity detection %.2f %.2f side %.0f cells %d",
      x, y, detour_->side, count);
  }

  bool continuity_{false};
  double robot_x_{0}, robot_y_{0};
  std::optional<Detour> detour_;
  struct Bounds {double left; double bottom; double right; double top;};
  std::mutex mutex_;
  nav_msgs::msg::Path::ConstSharedPtr path_, cycle_path_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr subscription_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr applied_;
  std::optional<Bounds> bounds_;
};
}  // namespace salus_navigation_costmap

PLUGINLIB_EXPORT_CLASS(salus_navigation_costmap::RoutePreferenceLayer, nav2_costmap_2d::Layer)
