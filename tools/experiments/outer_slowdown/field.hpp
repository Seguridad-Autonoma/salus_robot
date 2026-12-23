#pragma once

#include "outer.hpp"
#include "salus_interfaces/msg/drive_telemetry.hpp"

namespace nav2_collision_monitor
{
// Extra vetoes for the supervised field build only. Both clocks use ROS time.
class FieldRestart
{
public:
  using Drive = salus_interfaces::msg::DriveTelemetry;

  void observe(const Drive & msg)
  {
    const int64_t t = msg.stamp.sec * 1000000000LL + msg.stamp.nanosec;
    if (t <= stamp_ || !msg.fresh || !msg.ready || !msg.speed_valid || !msg.steer_valid ||
      !std::isfinite(msg.speed_mps_measured) || !std::isfinite(msg.steer_deg_measured) ||
      std::abs(msg.steer_deg_measured) > 30.0 || msg.reverse_requested ||
      msg.control_source != "PI" || !msg.drive_enabled)
    {
      *this = FieldRestart{};
      return;
    }
    if (t - stamp_ > freshness) {
      *this = FieldRestart{};
    }
    stamp_ = t;
    speed_ = msg.speed_mps_measured;
    // Same calibration as localization_local_real.launch.py.
    angle_deg_ = -msg.steer_deg_measured;
    braking_ = msg.estop || msg.brake_applied_pct != 0;
    if (speed_ > 0.20 && !braking_) {
      advanced_ = true;
      first_ = 0;
    }
  }

  bool allow(int64_t now, const Velocity & input, const std::vector<Point> & points,
    int max_points) const
  {
    // Called only after the normal odometry and requested turn checks.
    if (!advanced_ || braking_ || now < stamp_ || now - stamp_ > freshness ||
      std::abs(speed_) > 0.05 || input.tw * angle_deg_ <= 0.0 ||
      (first_ && (now < first_ || now - first_ >= 800000000)))
    {
      return false;
    }
    // Require clearance for the measured turn too. Never raise the requested twist.
    const double measured = input.x * std::tan(angle_deg_ * 0.017453292519943295) / 0.94;
    if (!OuterRestart::outsideTurn({input.x, 0., measured}, points, max_points)) {
      return false;
    }
    if (!first_) {
      first_ = now;
    }
    return true;
  }

private:
  static constexpr int64_t freshness = 150000000;  // 150 ms, drive telemetry at 10 Hz
  int64_t stamp_{0};
  mutable int64_t first_{0};  // Bound a single attempt, including a stuck zero.
  double speed_{0.};
  double angle_deg_{0.};
  bool advanced_{false};
  bool braking_{true};
};
}  // namespace nav2_collision_monitor
