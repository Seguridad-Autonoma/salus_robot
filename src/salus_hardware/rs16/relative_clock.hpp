#pragma once
#include <cmath>
#include <cstdint>

// Use the SDK's normal host timestamp at the frame boundary. Only offsets
// within this frame come from the RS16, never the date of the sensor.
class Rs16RelativeClock {
 public:
  void packet(uint64_t us, bool valid) {
    if (!valid || (started_ && (us <= previous_ || us - previous_ > 105000)))
      valid_ = false;
    previous_ = us;
    packet_valid_ = valid;
  }

  void start(double host_block, double block_offset) {
    host_ = host_block;
    offset_ = block_offset;
    first_ = previous_;
    started_ = true;
    valid_ = packet_valid_ && std::isfinite(host_) && host_ > 0;
  }

  double block(double offset) {
    if (!valid_) return host_;
    const double dt = double(previous_ - first_) * 1e-6 + (offset - offset_);
    if (dt < 0. || dt > .105) {
      valid_ = false;
      return host_;
    }
    return host_ + dt;
  }

  bool valid() const { return valid_; }
  double host() const { return host_; }

 private:
  uint64_t first_ = 0, previous_ = 0;
  double host_ = 0., offset_ = 0.;
  bool started_ = false, valid_ = false, packet_valid_ = false;
};
