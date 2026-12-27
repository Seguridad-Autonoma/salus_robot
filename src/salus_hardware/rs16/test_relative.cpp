#include "relative_clock.hpp"
#include <cassert>
int main() {
  Rs16RelativeClock c;
  assert(!c.valid());
  c.packet(1500000000000000ULL,true);
  c.start(1000.,.0005);
  assert(c.block(.0005)==1000.);
  assert(std::abs(c.block(.0007)-1000.0002)<1e-10);
  c.packet(1500000000001300ULL,true);
  assert(std::abs(c.block(.0001)-1000.0009)<1e-10);
  c.packet(1500000000001300ULL,true);
  assert(!c.valid());
  c.start(1000.1,0.);
  assert(c.valid());
  c.packet(100,true);
  assert(!c.valid());
  c.start(1000.2,0.);
  c.packet(105101,true);
  assert(!c.valid());
  c.packet(0,false);
  c.start(1000.3,0.);
  assert(!c.valid());
  c.packet(110000,true);
  c.start(1000.4,0.);
  c.packet(214999,true);
  c.block(.0002);
  assert(!c.valid());
}
