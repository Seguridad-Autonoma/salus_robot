// Run only inside an isolated container. No command publication or devices.
#include <cmath>
#include <iostream>
#include <stdexcept>
#include "nav2_collision_monitor/collision_monitor_node.hpp"

namespace nav2_collision_monitor
{
class FieldProbe : public CollisionMonitor
{
public:
  void check()
  {
    if (on_configure(rclcpp_lifecycle::State()) != nav2_util::CallbackReturn::SUCCESS ||
      polygons_.size() != 4 || !drive_sub_ || !odom_sub_)
    {
      throw std::runtime_error("field config");
    }
    const auto t = now().nanoseconds();
    auto msg = FieldRestart::Drive{};
    msg.ready = msg.fresh = msg.drive_enabled = msg.speed_valid = msg.steer_valid = true;
    msg.control_source = "PI";
    msg.steer_deg_measured = -16.;
    auto sample = [&](int64_t stamp, double speed) {
        msg.stamp = rclcpp::Time(stamp);
        msg.speed_mps_measured = speed;
        field_.observe(msg);
      };
    const Velocity left{1.2, 0., .4};
    const std::vector<Point> side{{4.9,-.85}, {4.9,-.87}, {4.9,-.89}, {4.9,-.91}};
    auto expect = [&](const char * name, double expected, const Velocity & cmd,
        const std::vector<Point> & points) {
        Action result{DO_NOTHING, cmd};
        for (const auto & p : polygons_) {
          if (p->getActionType() == STOP || p->getActionType() == SLOWDOWN) {
            processStopSlowdown(p, points, cmd, result);
          }
          if (result.action_type == STOP) {break;}
        }
        std::cout << name << " v=" << result.req_vel.x << std::endl;
        if (std::abs(result.req_vel.x - expected) > 1e-8 ||
          std::abs(cmd.x * result.req_vel.tw - cmd.tw * expected) > 1e-8)
        {
          throw std::runtime_error(name);
        }
      };
    restart_.observe(t-90000000, .9);
    restart_.observe(t-60000000, 0.);
    expect("missing", .9, left, side);
    sample(t-100000000, 0.);
    expect("first", .9, left, side);
    sample(t-90000000, .9);
    expect("moving", .9, left, side);
    sample(t-80000000, 0.);
    expect("left", 1.2, left, side);
    expect("partial", 1.2, {1.4,0.,.38}, side);
    expect("straight", .9, {1.2,0.,0.}, side);
    expect("stop", 0., left, {{.7,0.},{.71,0.},{.72,0.},{.73,0.}});
    auto mixed = side;
    mixed.push_back({4.9,0.});
    expect("front", .9, left, mixed);
    mixed = side;
    for (int i=0; i<4; ++i) {mixed.push_back({3.2+i*.01,-.8});}
    expect("critical", .525, left, mixed);
    msg.steer_deg_measured = 16.;
    sample(t-70000000, 0.);
    expect("opposite", .9, left, side);
    expect("right", 1.2, {1.2,0.,-.4}, {{4.9,.85},{4.9,.87},{4.9,.89},{4.9,.91}});
    msg.steer_deg_measured = -1.;
    sample(t-60000000, 0.);
    mixed = side;
    mixed.push_back({5.27,-.14});
    expect("insufficient steering", .9, left, mixed);
    msg.steer_deg_measured = -16.;
    msg.brake_applied_pct = 100;
    sample(t-50000000, 0.);
    expect("braking", .9, left, side);
    msg.brake_applied_pct = 0;
    sample(t-40000000, 0.);
    expect("restart", 1.2, left, side);
    if (field_.allow(t+130000000, left, side, 3)) {throw std::runtime_error("stale");}
    for (int i=0; i<11; ++i) {sample(t+i*100000000, 0.);}
    if (field_.allow(t+1000000000, left, side, 3)) {throw std::runtime_error("stuck");}
    sample(t+1100000000, .8);
    sample(t+1200000000, 0.);
    if (!field_.allow(t+1200000000, left, side, 3)) {throw std::runtime_error("rearm");}
    msg.steer_valid = false;
    sample(t+1250000000, 0.);
    if (field_.allow(t+1250000000, left, side, 3)) {throw std::runtime_error("steering invalid");}
    std::cout << "FIELD_OK" << std::endl;
  }
};
}
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto probe = std::make_shared<nav2_collision_monitor::FieldProbe>();
  probe->check();
  probe.reset();
  rclcpp::shutdown();
}
