// Offline robot_localization backend. No ROS node, clock, TF or DDS.
#include <robot_localization/ekf.hpp>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using robot_localization::Ekf;
using robot_localization::Measurement;

int main(int argc, char ** argv)
{
  if (argc != 3 && argc != 4) return 2;
  Ekf filter;
  const std::string mode(argv[1]);
  if (mode != "default" && mode != "dynamic" && mode != "rest") return 2;
  std::deque<std::pair<int64_t, double>> history;
  auto noise = filter.getProcessNoiseCovariance();
  noise(5, 5) = std::stod(argv[2]);
  if (!std::isfinite(noise(5, 5)) || noise(5, 5) < 0) return 2;
  const double rest_noise = noise(5, 5);
  if (mode == "rest") noise(5, 5) = 0.06;
  filter.setProcessNoiseCovariance(noise);
  int64_t last_zero = -1;
  bool stopped = false;
  if (argc == 4) {
    auto prior = filter.getEstimateErrorCovariance();
    prior(5, 5) = std::stod(argv[3]);
    if (!std::isfinite(prior(5, 5)) || prior(5, 5) <= 0) return 2;
    filter.setEstimateErrorCovariance(prior);
  }
  filter.setUseDynamicProcessNoiseCovariance(mode == "dynamic");
  std::cout << std::setprecision(16);
  char type;
  int64_t stamp;
  int64_t last = -1;
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream input(line);
    if (!(input >> stamp >> type) || stamp < 0) return 3;
    if (stamp < last || (last >= 0 && type == 'S')) return 3;
    last = stamp;
    Measurement m;
    m.time_ = rclcpp::Time(stamp, RCL_ROS_TIME);
    m.update_vector_.assign(15, false);
    m.measurement_ = Eigen::VectorXd::Zero(15);
    m.covariance_ = Eigen::MatrixXd::Zero(15, 15);
    // Same constraints as RosFilter::forceTwoD().
    for (int j : {2, 3, 4, 8, 9, 10, 14}) {
      m.update_vector_[j] = true;
      m.covariance_(j, j) = 1e-6;
    }
    std::vector<int> fields;
    switch (type) {
      case 'S': fields = {0, 1, 5, 6, 7, 11}; break;
      case 'V': fields = {6, 7, 11}; break;
      case 'H': fields = {5}; break;
      case 'G':
      case 'P': fields = {0, 1}; break;
      default: return 4;
    }
    for (auto j : fields) {
      m.update_vector_[j] = true;
      input >> m.measurement_(j);
    }
    for (auto i : fields) {
      for (auto j : fields) {
        if (i <= j) {
          input >> m.covariance_(i, j);
          m.covariance_(j, i) = m.covariance_(i, j);
        }
      }
    }
    if (type == 'G') {
      // Recompute the antenna offset with the replayed heading. The source
      // position already includes the recorded offset, so undo that first.
      int64_t orientation_stamp;
      double original, forward, left;
      if (!(input >> orientation_stamp >> original >> forward >> left) ||
        history.empty() || orientation_stamp < history.front().first ||
        orientation_stamp >= stamp) return 8;
      while (history.size() > 1 && history[1].first <= orientation_stamp) {
        history.pop_front();
      }
      double yaw = history.front().second;
      if (history.size() > 1) {
        const auto dt = history[1].first - history[0].first;
        const double fraction = double(orientation_stamp - history[0].first) / dt;
        const double delta = history[1].second - yaw;
        yaw += fraction * std::atan2(std::sin(delta), std::cos(delta));
      }
      const double dc = std::cos(original) - std::cos(yaw);
      const double ds = std::sin(original) - std::sin(yaw);
      m.measurement_[0] += dc * forward - ds * left;
      m.measurement_[1] += ds * forward + dc * left;
    }
    if (!input || !(input >> std::ws).eof() || !m.measurement_.allFinite() || !m.covariance_.allFinite()) return 5;
    // Diagnostic only. Use the previous gated zero twist over the interval,
    // never carry it across a gap or infer stillness from missing samples.
    if (mode == "rest") {
      const bool stationary = last_zero >= 0 && stamp - last_zero <= 500000000;
      if (stationary != stopped) {
        stopped = stationary;
        noise(5, 5) = stopped ? rest_noise : 0.06;
        filter.setProcessNoiseCovariance(noise);
      }
      if (type == 'V') {
        last_zero = m.measurement_.isZero(0.0) ? stamp : -1;
      }
    }
    filter.processMeasurement(m);
    const auto & x = filter.getState();
    const auto & p = filter.getEstimateErrorCovariance();
    if (!x.allFinite() || !p.allFinite()) return 6;
    history.emplace_back(stamp, x[5]);
    std::cout << stamp << ' ' << x[0] << ' ' << x[1] << ' ' << x[5] << ' '
              << p(5, 5) << ' ' << x[11] << ' ' << x[6] << ' ' << p(0, 0)
              << ' ' << p(1, 1) << '\n';
  }
  return last < 0 ? 7 : 0;
}
