// Isolated test only. Publish the padded footprint, never velocities.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "nav2_collision_monitor/collision_monitor_node.hpp"

namespace nav2_collision_monitor
{
class Probe : public CollisionMonitor
{
public:
  void check()
  {
    if (on_configure(rclcpp_lifecycle::State()) != nav2_util::CallbackReturn::SUCCESS ||
      polygons_.size() != 4)
    {
      throw std::runtime_error("expected the four simulation polygons");
    }
    // Humble APPROACH consumes the published footprint, not stop_zone.points.
    using Footprint = geometry_msgs::msg::PolygonStamped;
    auto pub = create_publisher<Footprint>("local_costmap/published_footprint", 1);
    pub->on_activate();
    Footprint msg;
    msg.header.frame_id = "base_footprint";
    for (const auto p : std::vector<Point>{{1.10, .43}, {1.10, -.43}, {-.17, -.43}, {-.17, .43}}) {
      geometry_msgs::msg::Point32 point;
      point.x = p.x;
      point.y = p.y;
      msg.polygon.points.push_back(point);
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    for (int i = 0; i < 50; ++i) {
      pub->publish(msg);
      executor.spin_once(std::chrono::milliseconds(20));
      polygons_.at(1)->updatePolygon();
      if (polygons_.at(1)->getPointsInside({{.5, 0.}}) == 1) {break;}
    }
    run("clear", 7., 1.4, .35, DO_NOTHING, 1.4);
    run("stopped", 4.9, 0., 0., DO_NOTHING, 0.);
    if (rcl_set_ros_time_override(get_clock()->get_clock_handle(), 1000000000) != RCL_RET_OK) {
      throw std::runtime_error("cannot advance simulated clock");
    }
    run("missing odom", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(900000000, 0.);
    run("first start", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(920000000, .82);
    run("moving", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(940000000, 0.);
    run("restart", 4.9, 1.2, .44, DO_NOTHING, 1.2, 7, -.86);
    run("turn", 4.9, 1.4, -.35, SLOWDOWN, 1.2, 7, .86);
    run("inside turn", 4.9, 1.4, -.35, SLOWDOWN, 1.05, 7, -.86);
    run("frontal stopped outer only", 4.9, 1.2, 0., SLOWDOWN, .9);
    run("straight lateral", 4.9, 1.2, 0., SLOWDOWN, .9, 7, -.86);
    run("front turning left", 4.55, 1.2, .44, SLOWDOWN, .9);
    run("front turning right", 4.55, 1.2, -.44, SLOWDOWN, .9);
    run("narrow frontal offset", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.30);
    run("right outside", 4.9, 1.2, -.44, DO_NOTHING, 1.2, 7, .86);
    run("mixed centre", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86, {{4.7, 0.}});
    run("mixed inside", 4.9, 1.2, -.44, SLOWDOWN, .9, 7, .86, {{4.7, -.8}});
    run("swept corner", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86, {{3.55, -.31}});
    run("trailer edge", 4.9, 1.2, .44, DO_NOTHING, 1.2, 7, -.86, {{5.27, -.14}});
    run("shallow turn", 4.9, 1.2, .005, SLOWDOWN, .9, 7, -.86, {{5.27, -.14}});
    run("edge veto", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86, {{5.35, -.05}});
    run("only three lateral", 4.9, 1.2, .44, SLOWDOWN, .9, 3, -.86, {{5.27, -.14}});
    run("four lateral", 4.9, 1.2, .44, DO_NOTHING, 1.2, 4, -.86);
    run("invalid point", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86, {{NAN, 0.}});
    run("critical veto", 4.9, 1.2, .44, SLOWDOWN, .525, 7, -.86,
      {{3.3, -.86}, {3.3, -.84}, {3.3, -.82}, {3.3, -.80}});
    run("below", 4.9, 1., .2, SLOWDOWN, .75, 7, -.86);
    run("max", 5.1, 1.6, 0., SLOWDOWN, 1.2);
    run("reverse", 4.9, -.8, 0., SLOWDOWN, -.6);
    run("three points", 4.9, 1.4, 0., DO_NOTHING, 1.4, 3);
    run("four points", 4.9, 1.4, 0., SLOWDOWN, 1.05, 4);
    run("critical", 3.4, 1.2, 0., SLOWDOWN, .525, 7, -.86);
    run("frontal outside critical", 3.8, 1.4, 0., SLOWDOWN, 1.05);
    run("approach inside critical", 1.52, 1.2, 0., APPROACH, .18);
    run("stop", .8, 1.4, .35, STOP, 0.);
    restart_.observe(960000000, .051);
    run("moving again", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(980000000, 0.);
    run("second restart", 4.9, 1.2, .44, DO_NOTHING, 1.2, 7, -.86);
    restart_.observe(985000000, -.12);
    run("negative velocity", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(987000000, -.04);
    run("settled after braking", 4.9, 1.2, .44, DO_NOTHING, 1.2, 7, -.86);
    restart_.observe(990000000, NAN);
    run("invalid speed", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(850000000, .82);
    restart_.observe(880000000, 0.);
    run("expired", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(990000000, 0.);
    run("gap resets history", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(950000000, .5);
    restart_.observe(970000000, 0.);
    run("out of order", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
    restart_.observe(980000000, .5);
    restart_.observe(1001000000, 0.);
    run("future", 4.9, 1.2, .44, SLOWDOWN, .9, 7, -.86);
  }

private:
  void run(const char * label, double distance, double v, double w,
    ActionType expected, double speed, int count = 7, double offset = 0.,
    std::vector<Point> points = {})
  {
    const Velocity input{v, 0., w};
    Action result{DO_NOTHING, input};
    for (int i = 0; i < count; ++i) {
      points.push_back({distance, offset + (i - 3) * .02});
    }
    for (const auto & polygon : polygons_) {
      if (result.action_type == STOP) {break;}
      if (polygon->getActionType() == APPROACH) {
        processApproach(polygon, points, input, result);
      } else {
        processStopSlowdown(polygon, points, input, result);
      }
    }
    const auto out = result.req_vel;
    std::cout << label << " action=" << result.action_type << " v=" << out.x
              << " w=" << out.tw << std::endl;
    if (result.action_type != expected || std::abs(out.x - speed) > 1e-9 ||
      (speed == 1.2 && out.x < 1.2) || std::abs(out.tw * v - w * speed) > 1e-9)
    {
      throw std::runtime_error(label);
    }
  }
};
}  // namespace nav2_collision_monitor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto probe = std::make_shared<nav2_collision_monitor::Probe>();
  probe->check();
  probe.reset();
  rclcpp::shutdown();
}
