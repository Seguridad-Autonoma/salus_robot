"""Produce a private RS16 include override for the pinned experimental SDK."""
from hashlib import sha256
from pathlib import Path
import shutil
import sys


def overlay(source, output):
    path = Path('rs_driver/driver/decoder/decoder_RS16.hpp')
    raw = (source / path).read_bytes()
    expected = '3f13d5eee479f96bef034a4a0795e1c4ac4e5e926b7eb2d10e06a77c7aea3e93'
    if sha256(raw).hexdigest() != expected:
        raise ValueError('Unexpected RS16 decoder revision')
    code = raw.decode()

    def replace(old, new):
        nonlocal code
        if code.count(old) != 1:
            raise ValueError(old)
        code = code.replace(old, new)

    replace('#pragma once', '#pragma once\n#include "relative_clock.hpp"')
    replace('  void calcParam();', '''  Rs16RelativeClock relative_;
  RSTimestampYMD cached_second_{};
  uint64_t second_us_ = 0;
  void calcParam();''')
    replace('  double pkt_ts = 0;', '''  double pkt_ts = 0;
  const bool relative = !this->param_.use_lidar_clock && this->param_.ts_first_point;
  if (relative)
  {
    const auto& t = pkt.header.timestamp;
    const bool sane = t.month >= 1 && t.month <= 12 && t.day >= 1 && t.day <= 31 &&
        t.hour < 24 && t.minute < 60 && t.second < 60 &&
        ntohs(t.ms) < 1000 && ntohs(t.us) < 1000;
    // parseTimeYMD calls mktime. Reuse the second, never the subsecond offset.
    const auto& last = cached_second_;
    if (sane && (t.year != last.year || t.month != last.month || t.day != last.day ||
                 t.hour != last.hour || t.minute != last.minute || t.second != last.second))
    {
      cached_second_ = t;
      cached_second_.ms = cached_second_.us = 0;
      second_us_ = parseTimeYMD(&cached_second_);
    }
    relative_.packet(second_us_ + ntohs(t.ms) * 1000ULL + ntohs(t.us), sane);
  }''')
    replace('      this->cb_split_frame_(this->const_param_.LASER_NUM, this->cloudTs());',
            '''      // Flat timestamps request the uncompensated path, retaining every point.
      if (relative && !relative_.valid())
        for (auto& p : this->point_cloud_->points) setTimestamp(p, relative_.host());
      this->cb_split_frame_(this->const_param_.LASER_NUM, this->cloudTs());
      if (relative) relative_.start(block_ts, block_ts_off);''')
    replace('    for (uint16_t chan = 0;', '''    if (relative) block_ts = relative_.block(block_ts_off);
    for (uint16_t chan = 0;''')
    target = output / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(code)
    shutil.copyfile(Path(__file__).with_name('relative_clock.hpp'),
                    target.with_name('relative_clock.hpp'))


if __name__ == '__main__':
    overlay(Path(sys.argv[1]), Path(sys.argv[2]))
