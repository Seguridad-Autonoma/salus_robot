#include <cmath>
#include <deque>
#include <mutex>
#include <stdexcept>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "nav2_controller/plugins/position_goal_checker.hpp"
#include "rclcpp/create_publisher.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace arrival_probe
{
namespace
{
std::mutex reference_lock;
builtin_interfaces::msg::Time active_path_stamp;
std::deque<geometry_msgs::msg::PoseStamped> references;

bool find_reference(geometry_msgs::msg::PoseStamped & reference)
{
  const std::lock_guard<std::mutex> lock(reference_lock);
  for (auto it = references.rbegin(); it != references.rend(); ++it) {
    if (it->header.stamp == active_path_stamp) {
      reference = *it;
      return true;
    }
  }
  return false;
}
}

class TrackedRpp : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
  void setPlan(const nav_msgs::msg::Path & path) override
  {
    const std::lock_guard<std::mutex> lock(reference_lock);
    active_path_stamp = path.header.stamp;
    RegulatedPurePursuitController::setPlan(path);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & speed,
    nav2_core::GoalChecker * checker) override
  {
    geometry_msgs::msg::PoseStamped reference;
    if (!find_reference(reference)) {
      throw nav2_core::PlannerException("Arrival experiment: no matching waypoint for plan");
    }
    return RegulatedPurePursuitController::computeVelocityCommands(pose, speed, checker);
  }
};

class Checker : public nav2_controller::PositionGoalChecker
{
public:
  void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    PositionGoalChecker::initialize(parent, name, costmap);
    costmap_ = costmap;
    node_ = parent;
    evidence_ = rclcpp::create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      *parent.lock(), "/arrival_experiment/controller_evidence", rclcpp::QoS(10));
    subscription_ = parent.lock()->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/arrival_experiment/waypoint", rclcpp::QoS(8).reliable().transient_local(),
      [](const geometry_msgs::msg::PoseStamped::SharedPtr message) {
        if (message->header.frame_id != "map") {
          return;
        }
        const std::lock_guard<std::mutex> lock(reference_lock);
        references.push_back(*message);
        if (references.size() > 8) {
          references.pop_front();
        }
      });
  }

  void reset() override
  {
    PositionGoalChecker::reset();
    logged_ = false;
    announced_ = false;
  }

  bool isGoalReached(
    const geometry_msgs::msg::Pose & pose, const geometry_msgs::msg::Pose & goal,
    const geometry_msgs::msg::Twist &) override
  {
    auto costmap = costmap_.lock();
    auto node = node_.lock();
    geometry_msgs::msg::PoseStamped reference;
    if (!costmap || !node || !find_reference(reference)) {
      return false;
    }
    if (!announced_) {
      publish_evidence(reference, nullptr);
      announced_ = true;
    }
    try {
      const auto tf = costmap->getTfBuffer()->lookupTransform(
        "map", costmap->getBaseFrameID(), tf2::TimePointZero);
      const auto age = (node->now() - rclcpp::Time(tf.header.stamp, node->get_clock()->get_clock_type())).seconds();
      if (age < 0.0 || age > 0.5) {
        return false;
      }
      const double distance = std::hypot(tf.transform.translation.x - reference.pose.position.x,
        tf.transform.translation.y - reference.pose.position.y);
      if (distance > xy_goal_tolerance_) {
        return false;
      }
      if (!logged_) {
        logged_ = true;
        publish_evidence(reference, &tf);
        RCLCPP_INFO(node->get_logger(),
          "ARRIVAL_BOUND stamp=%.6f waypoint=%.4f endpoint=%.4f pose_age=%.4f",
          rclcpp::Time(reference.header.stamp).seconds(), distance,
          std::hypot(pose.position.x - goal.position.x, pose.position.y - goal.position.y), age);
      }
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

private:
  void publish_evidence(
    const geometry_msgs::msg::PoseStamped & reference,
    const geometry_msgs::msg::TransformStamped * pose)
  {
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header = pose ? pose->header : reference.header;
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = pose ? "arrival_confirmed" : "plan_adopted";
    const auto add = [&status](const char * key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue entry;
      entry.key = key;
      entry.value = value;
      status.values.push_back(entry);
    };
    add("plan_stamp_ns", std::to_string(rclcpp::Time(reference.header.stamp).nanoseconds()));
    if (pose) {
      add("goal_x", std::to_string(reference.pose.position.x));
      add("goal_y", std::to_string(reference.pose.position.y));
      add("robot_x", std::to_string(pose->transform.translation.x));
      add("robot_y", std::to_string(pose->transform.translation.y));
    }
    message.status.push_back(status);
    evidence_->publish(message);
  }

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr evidence_;
  bool announced_{false};
  std::weak_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  bool logged_{false};
};
}

PLUGINLIB_EXPORT_CLASS(arrival_probe::Checker, nav2_core::GoalChecker)
PLUGINLIB_EXPORT_CLASS(arrival_probe::TrackedRpp, nav2_core::Controller)
