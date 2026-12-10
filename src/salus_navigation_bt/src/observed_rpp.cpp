// Copyright 2026 SALUS maintainers

// Expose controller evidence while preserving Nav2's command and recovery behavior.
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_controller/plugins/position_goal_checker.hpp"
#include "rclcpp/create_publisher.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "salus_interfaces/msg/controller_path_event.hpp"
#include "salus_interfaces/msg/waypoint_arrival.hpp"

namespace salus_navigation_bt
{
class WaypointGoalChecker : public nav2_controller::PositionGoalChecker
{
  using Evidence = salus_interfaces::msg::WaypointArrival;
  using Reference = geometry_msgs::msg::PoseStamped;

public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, const std::string & name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    PositionGoalChecker::initialize(parent, name, costmap);
    auto node = parent.lock();
    clock_ = node->get_clock();
    costmap_ = costmap;
    evidence_ = rclcpp::create_publisher<Evidence>(
      *node, "/controller_server/waypoint_arrival", 10);
    references_sub_ = node->create_subscription<Reference>(
      "/path_health/terminal_waypoint", rclcpp::QoS(8).reliable().transient_local(),
      [this](Reference::ConstSharedPtr reference) {
        const auto & point = reference->pose.position;
        if (reference->header.frame_id != "map" ||
        !std::isfinite(point.x) || !std::isfinite(point.y))
        {
          return;
        }
        const std::lock_guard<std::mutex> lock(references_mutex_);
        references_.push_back(*reference);
        if (references_.size() > 8) {
          references_.pop_front();
        }
      });
  }

  void reset() override
  {
    PositionGoalChecker::reset();
    announced_ = false;
    confirmed_ = false;
  }

  void use_plan(const builtin_interfaces::msg::Time & stamp)
  {
    if (plan_stamp_ != stamp) {
      plan_stamp_ = stamp;
      announced_ = false;
      confirmed_ = false;
    }
  }

  bool isGoalReached(
    const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & goal,
    const geometry_msgs::msg::Twist & velocity) override
  {
    Evidence evidence;
    evidence.header.frame_id = "map";
    evidence.header.stamp = plan_stamp_;
    evidence.plan_stamp = plan_stamp_;
    if (!announced_) {
      evidence.kind = Evidence::PLAN_ADOPTED;
      evidence_->publish(evidence);
      announced_ = true;
    }
    const auto costmap = costmap_.lock();
    const auto reference = find_reference();
    if (!costmap || !reference) {
      return PositionGoalChecker::isGoalReached(pose, goal, velocity);
    }
    evidence.waypoint = reference->pose.position;
    try {
      const auto tf = costmap->getTfBuffer()->lookupTransform(
        "map", costmap->getBaseFrameID(), tf2::TimePointZero);
      const auto age = (clock_->now() -
        rclcpp::Time(tf.header.stamp, clock_->get_clock_type())).seconds();
      if (age < 0.0 || age > 0.5) {
        return PositionGoalChecker::isGoalReached(pose, goal, velocity);
      }
      const auto & translation = tf.transform.translation;
      const double distance = std::hypot(
        translation.x - evidence.waypoint.x, translation.y - evidence.waypoint.y);
      if (!std::isfinite(distance) || distance > xy_goal_tolerance_) {
        return false;
      }
      if (!confirmed_) {
        evidence.kind = Evidence::ARRIVAL_CONFIRMED;
        evidence.header = tf.header;
        evidence.position.x = translation.x;
        evidence.position.y = translation.y;
        evidence.position.z = translation.z;
        evidence_->publish(evidence);
        confirmed_ = true;
      }
      return true;
    } catch (const tf2::TransformException &) {
      return PositionGoalChecker::isGoalReached(pose, goal, velocity);
    }
  }

private:
  std::optional<Reference> find_reference()
  {
    const std::lock_guard<std::mutex> lock(references_mutex_);
    for (auto it = references_.rbegin(); it != references_.rend(); ++it) {
      if (it->header.stamp == plan_stamp_) {
        return *it;
      }
    }
    return std::nullopt;
  }

  std::mutex references_mutex_;
  std::deque<Reference> references_;
  builtin_interfaces::msg::Time plan_stamp_;
  std::weak_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Publisher<Evidence>::SharedPtr evidence_;
  rclcpp::Subscription<Reference>::SharedPtr references_sub_;
  bool announced_{false};
  bool confirmed_{false};
};

class ObservedRpp
  : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
  using Event = salus_interfaces::msg::ControllerPathEvent;
  using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;

public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    Base::configure(parent, std::move(name), std::move(tf), std::move(costmap));
    const auto node = parent.lock();
    if (!node) {
      throw std::runtime_error("Controller node expired during evidence configuration");
    }
    clock_ = node->get_clock();
    publisher_ = node->create_publisher<Event>("/controller_server/path_events", rclcpp::QoS(10));
  }

  void activate() override
  {
    Base::activate();
    publisher_->on_activate();
  }

  void deactivate() override
  {
    publisher_->on_deactivate();
    Base::deactivate();
  }

  void cleanup() override
  {
    publisher_.reset();
    Base::cleanup();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    Base::setPlan(path);
    plan_event_.path_header = path.header;
    plan_event_.pose_count = static_cast<uint32_t>(path.poses.size());
    ++plan_event_.plan_sequence;
    last_preview_ns_ = 0;
    plan_event_.curvature = 0.;
    publish(Event::PLAN_RECEIVED);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * goal_checker) override
  {
    if (auto * waypoint_checker = dynamic_cast<WaypointGoalChecker *>(goal_checker)) {
      waypoint_checker->use_plan(plan_event_.path_header.stamp);
    }
    try {
      auto command = Base::computeVelocityCommands(pose, speed, goal_checker);
      const auto now_ns = clock_->now().nanoseconds();
      if (command.twist.linear.x > 0. && now_ns - last_preview_ns_ >= 200000000) {
        last_preview_ns_ = now_ns;
        plan_event_.curvature = command.twist.angular.z / command.twist.linear.x;
        publish(Event::COMMAND_PREVIEW);
      }
      return command;
    } catch (const nav2_core::PlannerException & error) {
      // Humble uses PlannerException for several failures, with no collision subtype.
      if (std::string_view(error.what()) ==
        "RegulatedPurePursuitController detected collision ahead!")
      {
        publish(Event::COLLISION_PREDICTED);
      }
      throw;
    }
  }

private:
  void publish(uint8_t kind)
  {
    plan_event_.stamp = clock_->now();
    plan_event_.kind = kind;
    publisher_->publish(plan_event_);
  }

  Event plan_event_;
  int64_t last_preview_ns_{0};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_lifecycle::LifecyclePublisher<Event>::SharedPtr publisher_;
};
}  // namespace salus_navigation_bt

PLUGINLIB_EXPORT_CLASS(salus_navigation_bt::ObservedRpp, nav2_core::Controller)

PLUGINLIB_EXPORT_CLASS(salus_navigation_bt::WaypointGoalChecker, nav2_core::GoalChecker)
