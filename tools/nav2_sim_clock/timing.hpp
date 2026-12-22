#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <thread>

namespace salus_sim
{
// Only ROS timestamps advance the schedule. A bounded wall sleep lets the
// owner cancel or deactivate even when Gazebo stops publishing /clock.
class Cadence
{
public:
  Cadence(double hz, int64_t now)
  : previous_(now)
  {
    if (!std::isfinite(hz) || hz <= 0 || hz > 1e9 || 1e9 / hz >= 9e18) {
      throw std::invalid_argument("invalid simulated loop frequency");
    }
    period_ = std::llround(1e9 / hz);
    next_ = now + period_;
  }

  bool due(int64_t now)
  {
    if (now < previous_) {
      next_ = now + period_;
    }
    previous_ = now;
    if (now < next_) {
      return false;
    }
    next_ += (1 + (now - next_) / period_) * period_;
    return true;
  }

  template<typename Now, typename Stop>
  bool wait(Now now, Stop stop)
  {
    bool slept = false;
    while (!stop()) {
      if (due(now())) {
        return slept;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      slept = true;
    }
    return true;
  }

private:
  int64_t previous_;
  int64_t period_;
  int64_t next_;
};
}  // namespace salus_sim
