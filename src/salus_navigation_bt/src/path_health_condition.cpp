// Copyright 2026 SALUS maintainers

#include <chrono>
#include <cinttypes>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "nav2_behavior_tree/bt_service_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "salus_navigation_bt/guarded_control.hpp"
#include "salus_navigation_bt/transit_visit.hpp"
#include "salus_navigation_bt/rolling_window.hpp"
#include "tf2_ros/buffer.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "salus_interfaces/msg/path_health.hpp"
#include "salus_interfaces/msg/planner_trace.hpp"
#include "salus_interfaces/srv/evaluate_path_health.hpp"
#include "salus_interfaces/srv/check_route_guides.hpp"

namespace salus_navigation_bt
{
// Keep diagnostics separate from the conditions that admit a path.
void logDecision(
  const BT::NodeConfiguration & config, const char * event,
  const std::string & planner, const std::string & reason)
{
  const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
  RCLCPP_INFO(
    node->get_logger(), "SALUS_PLAN request=%" PRId64 " planner=%s event=%s reason=%s",
    config.blackboard->get<int64_t>("salus_plan_request"),
    planner.c_str(), event, reason.c_str());
}

class TracePlannerAttempt : public BT::DecoratorNode
{
public:
  TracePlannerAttempt(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("planner_id")};
  }

  BT::NodeStatus tick() override
  {
    const auto planner = getInput<std::string>("planner_id").value();
    if (child_node_->status() == BT::NodeStatus::IDLE) {
      config().blackboard->set("salus_selected_planner", planner);
      logDecision(config(), "started", planner, "requested");
    }
    const auto status = child_node_->executeTick();
    if (planner == "DirectCandidate" && status != BT::NodeStatus::RUNNING) {
      config().blackboard->set("salus_direct_failed", status == BT::NodeStatus::FAILURE);
    }
    if (status == BT::NodeStatus::FAILURE) {
      logDecision(config(), "failed", planner, "compute_path_failed");
    }
    if (status != BT::NodeStatus::RUNNING) {
      resetChild();
    }
    return status;
  }
};

// Query the mission owner on each new planning request, after passed goals
// have been removed. Never infer checkpoint roles from distance or yaw.
class CheckRouteGuides
  : public nav2_behavior_tree::BtServiceNode<salus_interfaces::srv::CheckRouteGuides>
{
public:
  using Goals = std::vector<geometry_msgs::msg::PoseStamped>;
  CheckRouteGuides(const std::string & name, const BT::NodeConfiguration & config)
  : BtServiceNode(name, config, "/route_executor/check_guides") {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::BidirectionalPort<Goals>("goals")});
  }

  void on_tick() override
  {
    request_->goals.clear();
    should_send_request_ = static_cast<bool>(getInput("goals", request_->goals));
  }

  BT::NodeStatus on_completion(
    std::shared_ptr<salus_interfaces::srv::CheckRouteGuides::Response> response) override
  {
    Goals current;
    if (!getInput("goals", current) || current != request_->goals ||
      response->skip_count >= current.size())
    {
      return BT::NodeStatus::FAILURE;
    }
    if (response->skip_count > 0) {
      current.erase(current.begin(), current.begin() + response->skip_count);
      setOutput("goals", current);
    }
    return BT::NodeStatus::SUCCESS;
  }
};

class PathHealthCondition
  : public nav2_behavior_tree::BtServiceNode<salus_interfaces::srv::EvaluatePathHealth>
{
public:
  PathHealthCondition(const std::string & name, const BT::NodeConfiguration & config)
  : BtServiceNode<salus_interfaces::srv::EvaluatePathHealth>(
      name, config, "/path_health/evaluate") {}

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<nav_msgs::msg::Path>("path"),
        BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
        BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals"),
        BT::InputPort<bool>("wait_on_obstacle", false, "Halt before a near obstacle replan"),
        BT::InputPort<bool>("data_only", false, "Only unavailable data"),
        BT::InputPort<unsigned int>("context"),
        BT::InputPort<unsigned int>("expected_state")});
  }

  BT::NodeStatus tick() override
  {
    const auto status = BtServiceNode::tick();
    if (status == BT::NodeStatus::FAILURE && !response_received_) {
      traceVerdict(false, "missing_path_or_service_response");
    }
    if (status == BT::NodeStatus::FAILURE && !response_received_) {
      config().blackboard->set("salus_stop_path", true);
    }
    return status;
  }

  void on_tick() override
  {
    response_received_ = false;
    nav_msgs::msg::Path path;
    if (!getInput("path", path)) {
      should_send_request_ = false;
      return;
    }
    request_->path = path;
    request_->goals.clear();
    if (!getInput("goals", request_->goals)) {
      geometry_msgs::msg::PoseStamped goal;
      if (getInput("goal", goal)) {request_->goals.push_back(goal);}
    }
    unsigned int context = salus_interfaces::srv::EvaluatePathHealth::Request::ACTIVE;
    unsigned int expected_state = salus_interfaces::msg::PathHealth::KEEP_PATH;
    getInput("context", context);
    getInput("expected_state", expected_state);
    request_->context = static_cast<uint8_t>(context);
    expected_state_ = static_cast<uint8_t>(expected_state);
  }

  BT::NodeStatus on_completion(
    std::shared_ptr<salus_interfaces::srv::EvaluatePathHealth::Response> response)
  override
  {
    response_received_ = true;
    const auto reason = response->health.reason;
    traceVerdict(response->health.state == expected_state_, reason);
    if (reason.rfind("maneuver:", 0) == 0) {
      config().blackboard->set("salus_maneuver_wait", true);
      config().blackboard->set(
        "salus_maneuver_terminal",
        reason.rfind("maneuver:NEEDS_OPERATOR:", 0) == 0);
    } else {
      const bool active = request_->context ==
        salus_interfaces::srv::EvaluatePathHealth::Request::ACTIVE;
      if (active && response->health.state == salus_interfaces::msg::PathHealth::KEEP_PATH) {
        config().blackboard->set("salus_maneuver_wait", false);
        config().blackboard->set("salus_maneuver_terminal", false);
      }
    }
    if (response->health.state == salus_interfaces::msg::PathHealth::STOP_AND_WAIT) {
      config().blackboard->set("salus_stop_path", true);
    }
    bool data_only = false;
    getInput("data_only", data_only);
    bool wait_on_obstacle = false;
    getInput("wait_on_obstacle", wait_on_obstacle);
    if (data_only && wait_on_obstacle &&
      request_->context == salus_interfaces::srv::EvaluatePathHealth::Request::ACTIVE &&
      response->health.state == salus_interfaces::msg::PathHealth::REPLAN &&
      nearObstacleReplan(reason))
    {
      // The rolling tree reuses its guarded Wait branch. Stop the
      // previous follower while perception refreshes, then validate a new path.
      config().blackboard->set("salus_stop_path", true);
      return BT::NodeStatus::SUCCESS;
    }
    if (data_only && response->health.reason.rfind("maneuver:", 0) == 0) {
      return BT::NodeStatus::FAILURE;
    }
    return response->health.state == expected_state_ ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  void traceVerdict(bool ok, const std::string & reason)
  {
    unsigned int context = 0;
    getInput("context", context);
    std::string planner;
    if (!context || !config().blackboard->get("salus_selected_planner", planner)) {
      return;
    }
    const bool probe = context == salus_interfaces::srv::EvaluatePathHealth::Request::PROBE;
    const char * event = probe ? (ok ? "probe_ok" : "probe_rejected") :
      (ok ? "accepted" : "rejected");
    logDecision(config(), event, planner, reason);
  }

  bool response_received_{false};
  uint8_t expected_state_{salus_interfaces::msg::PathHealth::KEEP_PATH};
};

// A healthy direct path stays in its own port until a single optional probe
// succeeds. Both outcomes go through the normal final CANDIDATE validation.
class PreferTransitVisit : public BT::DecoratorNode
{
  using Path = nav_msgs::msg::Path;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Clock = std::chrono::steady_clock;

public:
  PreferTransitVisit(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node"))
  {
    // Read at most the latest sample synchronously on the tree thread.
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    hints_ = node_->create_subscription<Path>(
      "/route_executor/transit_hint", rclcpp::QoS(1).transient_local(),
      [](Path::ConstSharedPtr) {}, options);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<Pose>("goal"), BT::InputPort<Path>("direct"),
      BT::InputPort<Path>("alternative"), BT::OutputPort<Path>("selected")};
  }

  BT::NodeStatus tick() override
  {
    if (child_node_->status() == BT::NodeStatus::IDLE) {
      rclcpp::MessageInfo info;
      Path hint, direct;
      if (!hints_->take(hint, info) || !getInput("goal", goal_) ||
        !getInput("direct", direct) || !matches(hint, direct))
      {
        return BT::NodeStatus::SUCCESS;
      }
      checkpoint_ = hint.poses.front().pose.position;
      if (visitsTransit(direct.poses, checkpoint_)) {
        logDecision(config(), "visit_kept", "DirectCandidate", "inside_radius");
        return BT::NodeStatus::SUCCESS;
      }
      logDecision(config(), "visit_probe", "GridBased", "direct_outside_radius");
      deadline_ = Clock::now() + std::chrono::milliseconds(500);
    }
    Pose current;
    if (!getInput("goal", current) || current != goal_) {
      halt();
      return BT::NodeStatus::FAILURE;
    }
    const auto result = Clock::now() < deadline_ ?
      child_node_->executeTick() : BT::NodeStatus::FAILURE;
    const bool expired = Clock::now() >= deadline_;
    if (!expired && result == BT::NodeStatus::RUNNING) {
      return result;
    }
    resetChild();
    Path alternative;
    if (!expired && result == BT::NodeStatus::SUCCESS &&
      getInput("alternative", alternative) && alternative.header.frame_id == "map" &&
      reachesTerminal(alternative.poses, {goal_}) && visitsTransit(alternative.poses, checkpoint_))
    {
      setOutput("selected", alternative);
      logDecision(config(), "visit_selected", "GridBased", "inside_radius");
    } else {
      config().blackboard->set("salus_selected_planner", std::string("DirectCandidate"));
      logDecision(
        config(), "visit_kept", "DirectCandidate", expired ? "timeout" : "no_valid_improvement");
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  bool matches(const Path & hint, const Path & direct) const
  {
    if (hint.poses.size() != 2 || hint.header.frame_id != "map" ||
      direct.header.frame_id != "map" || !reachesTerminal(direct.poses, {goal_}))
    {
      return false;
    }
    const auto & target = hint.poses.back().pose.position;
    const auto & p = goal_.pose.position;
    const auto stamp = rclcpp::Time(hint.header.stamp);
    const auto age = node_->now().nanoseconds() - stamp.nanoseconds();
    return stamp.nanoseconds() > 0 && age >= 0 && age < 1000000000 &&
           stamp <= rclcpp::Time(goal_.header.stamp) &&
           std::hypot(target.x - p.x, target.y - p.y) < 0.02;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<Path>::SharedPtr hints_;
  Pose goal_;
  geometry_msgs::msg::Point checkpoint_;
  Clock::time_point deadline_;
};

class TracePlanning : public BT::DecoratorNode
{
  using Trace = salus_interfaces::msg::PlannerTrace;

public:
  TracePlanning(const std::string & name, const BT::NodeConfiguration & config)
  : BT::DecoratorNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    publisher_(node_->create_publisher<Trace>("/planner_server/trace", 10))
  {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal"),
      BT::InputPort<std::vector<geometry_msgs::msg::PoseStamped>>("goals"),
      BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    if (!running_) {
      trace_ = Trace();
      if (!getInput("goals", trace_.goals)) {
        geometry_msgs::msg::PoseStamped goal;
        if (getInput("goal", goal)) {
          trace_.goals.push_back(goal);
        }
      }
      const auto now = node_->now();
      trace_.request_stamp = now;
      config().blackboard->set("salus_plan_request", now.nanoseconds());
      config().blackboard->set("salus_direct_failed", false);
      publish(Trace::REQUESTED, false);
      running_ = true;
    }
    const auto status = child_node_->executeTick();
    if (status != BT::NodeStatus::RUNNING) {
      // A computed but rejected candidate is not a double compute failure.
      const bool both_failed = status == BT::NodeStatus::FAILURE &&
        config().blackboard->get<bool>("salus_direct_failed");
      const auto board = config().blackboard;
      WindowGoals previous;
      const bool repeated = both_failed && board->get("salus_failed_goals", previous) &&
        previous == trace_.goals;
      board->set("salus_repeat_no_path", repeated);
      board->set("salus_failed_goals", both_failed ? trace_.goals : WindowGoals{});
      finish(status == BT::NodeStatus::SUCCESS);
      resetChild();
    }
    return status;
  }

  void halt() override
  {
    if (running_) {
      finish(false);
    }
    BT::DecoratorNode::halt();
  }

private:
  void finish(bool succeeded)
  {
    nav_msgs::msg::Path path;
    if (succeeded && getInput("path", path)) {
      trace_.path_header = path.header;
    }
    publish(Trace::FINISHED, succeeded);
    running_ = false;
  }

  void publish(uint8_t phase, bool succeeded)
  {
    trace_.stamp = node_->now();
    trace_.phase = phase;
    trace_.succeeded = succeeded;
    publisher_->publish(trace_);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Trace>::SharedPtr publisher_;
  Trace trace_;
  bool running_{false};
};

// Advisory check only at the outer recovery boundary. A standalone Nav2
// launch without a route executor must still load the tree and retry normally.
class ShouldRetryPlanning : public BT::ConditionNode
{
  using Check = salus_interfaces::srv::CheckRouteGuides;

public:
  ShouldRetryPlanning(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config)
  {
    const auto node = config.blackboard->get<rclcpp::Node::SharedPtr>("node");
    group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor_.add_callback_group(group_, node->get_node_base_interface());
    client_ = node->create_client<Check>(
      "/route_executor/check_guides", rmw_qos_profile_services_default, group_);
  }

  static BT::PortsList providedPorts() {return {BT::InputPort<WindowGoals>("goals")};}

  BT::NodeStatus tick() override
  {
    const auto board = config().blackboard;
    bool repeated = false, waiting = false;
    board->get("salus_maneuver_wait", waiting);
    auto request = std::make_shared<Check::Request>();
    if (waiting || !board->get("salus_repeat_no_path", repeated) || !repeated ||
      !getInput("goals", request->goals) || request->goals.size() < 2 ||
      request->goals != board->get<WindowGoals>("salus_failed_goals") ||
      !client_->service_is_ready())
    {
      return BT::NodeStatus::SUCCESS;
    }
    auto reply = client_->async_send_request(request);
    if (executor_.spin_until_future_complete(reply, std::chrono::milliseconds(50)) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      client_->remove_pending_request(reply);
      return BT::NodeStatus::SUCCESS;
    }
    if (!reply.get()->approach_blocked) {return BT::NodeStatus::SUCCESS;}
    logDecision(config(), "stop_retry", "GridBased", "persistent_approach_blocked");
    return BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Client<Check>::SharedPtr client_;
};

// Only the rolling tree uses these nodes. The action holds the ordered
// itinerary. The planner sees just the reachable prefix of its remaining poses.
class SelectWindow : public BT::SyncActionNode
{
public:
  SelectWindow(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    tf_(config.blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer")) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<WindowGoals>("goals"), BT::OutputPort<WindowGoals>("window")};
  }

  BT::NodeStatus tick() override
  {
    WindowGoals goals;
    if (getInput("goals", goals)) {
      try {
        const auto pose = tf_->lookupTransform("map", "base_footprint", tf2::TimePointZero);
        const auto & p = pose.transform.translation;
        const auto age = (node_->now() - rclcpp::Time(
            pose.header.stamp, node_->get_clock()->get_clock_type())).seconds();
        const auto window = planningWindow(goals, p.x, p.y, age);
        if (!window.empty()) {
          setOutput("window", window);
          return BT::NodeStatus::SUCCESS;
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(node_->get_logger(), "Rolling window unavailable: %s", ex.what());
      }
    }
    config().blackboard->set("salus_stop_path", true);
    return BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
};

class MatchesTerminal : public BT::ConditionNode
{
public:
  MatchesTerminal(const std::string & name, const BT::NodeConfiguration & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<WindowGoals>("goals"), BT::InputPort<nav_msgs::msg::Path>("path")};
  }

  BT::NodeStatus tick() override
  {
    WindowGoals goals;
    nav_msgs::msg::Path path;
    return getInput("goals", goals) && getInput("path", path) &&
           path.header.frame_id == "map" && reachesTerminal(path.poses, goals) ?
           BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class CopyPath : public BT::SyncActionNode
{
public:
  CopyPath(const std::string & name, const BT::NodeConfiguration & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("input_path"),
      BT::OutputPort<nav_msgs::msg::Path>("output_path")};
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("input_path", path)) {
      return BT::NodeStatus::FAILURE;
    }
    setOutput("output_path", path);
    return BT::NodeStatus::SUCCESS;
  }
};
}  // namespace salus_navigation_bt

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<salus_navigation_bt::PathHealthCondition>("IsPathHealthValid");
  factory.registerNodeType<salus_navigation_bt::GuardedRecovery>("GuardedRecovery");
  factory.registerNodeType<salus_navigation_bt::GuardedPipeline>("GuardedPipeline");
  factory.registerNodeType<salus_navigation_bt::TracePlanning>("TracePlanning");
  factory.registerNodeType<salus_navigation_bt::PreferTransitVisit>("PreferTransitVisit");
  factory.registerNodeType<salus_navigation_bt::ShouldRetryPlanning>("ShouldRetryPlanning");
  factory.registerNodeType<salus_navigation_bt::CheckRouteGuides>("CheckRouteGuides");
  factory.registerNodeType<salus_navigation_bt::TracePlannerAttempt>("TracePlannerAttempt");
  factory.registerNodeType<salus_navigation_bt::SelectWindow>("SelectWindow");
  factory.registerNodeType<salus_navigation_bt::MatchesTerminal>("MatchesTerminal");
  factory.registerNodeType<salus_navigation_bt::CopyPath>("CopyPath");
}
