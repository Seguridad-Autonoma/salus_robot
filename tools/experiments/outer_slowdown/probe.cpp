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
    run("below", 4.9, 1., .2, DO_NOTHING, 1.);
    run("restart", 4.9, 1.2, .44, DO_NOTHING, 1.2);
    run("turn", 4.9, 1.4, -.35, SLOWDOWN, 1.2);
    run("max", 5.1, 1.6, 0., SLOWDOWN, 1.2);
    run("reverse", 4.9, -.8, 0., SLOWDOWN, -.6);
    run("three points", 4.9, 1.4, 0., DO_NOTHING, 1.4, 3);
    run("four points", 4.9, 1.4, 0., SLOWDOWN, 1.2, 4);
    run("critical", 3.4, 1.2, 0., SLOWDOWN, .525);
    run("frontal outside critical", 3.8, 1.4, 0., SLOWDOWN, 1.2);
    run("approach inside critical", 1.52, 1.2, 0., APPROACH, .18);
    run("stop", .8, 1.4, .35, STOP, 0.);
  }

private:
  void run(const char * label, double distance, double v, double w,
    ActionType expected, double speed, int count = 7)
  {
    const Velocity input{v, 0., w};
    Action result{DO_NOTHING, input};
    std::vector<Point> points;
    for (int i = 0; i < count; ++i) {
      points.push_back({distance, (i - 3) * .02});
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
