// Copyright 2026 SALUS maintainers
#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "rclcpp/rclcpp.hpp"

namespace salus_navigation_bt
{
// Same XML port and completion-based schedule as the Humble decorator.
// A running action must be polled even while the simulation clock is paused.
class SimRate final : public BT::DecoratorNode
{
public:
  SimRate(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    clock_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")->get_clock())
  {
    double hz;
    if (!getInput("hz", hz) || !std::isfinite(hz) || hz <= 0 || hz > 1e9) {
      throw BT::RuntimeError("Expected a positive finite RateController frequency");
    }
    period_ = 1.0 / hz;
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("hz", 1.0, "Ticks per simulated second")};
  }

  BT::NodeStatus tick() override
  {
    const auto now = clock_->now();
    const bool first = status() == BT::NodeStatus::IDLE;
    setStatus(BT::NodeStatus::RUNNING);
    if (!first && child_node_->status() != BT::NodeStatus::RUNNING &&
      now >= completed_ && (now - completed_).seconds() < period_)
    {
      return BT::NodeStatus::RUNNING;
    }
    const auto result = child_node_->executeTick();
    if (result == BT::NodeStatus::SUCCESS) {
      completed_ = clock_->now();
    }
    return result;
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Time completed_{0, 0, RCL_ROS_TIME};
  double period_;
};
}  // namespace salus_navigation_bt

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<salus_navigation_bt::SimRate>("RateController");
}
