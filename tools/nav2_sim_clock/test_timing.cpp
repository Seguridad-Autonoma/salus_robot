#include "timing.hpp"
#include <cassert>

int main()
{
  using salus_sim::Cadence;
  Cadence control(20, 0);
  assert(!control.due(49000000));
  assert(control.due(51000000));
  assert(!control.due(51000000));  // paused
  assert(control.due(100000000));  // quantization does not accumulate
  assert(control.due(900000000));
  assert(!control.due(900000000));  // no catch-up burst
  assert(!control.due(0));  // rewind
  assert(control.due(50000000));
  for (int hz : {3, 5, 20}) {
    Cadence tick(hz, 0);
    int count = 0;
    for (long long t = 0; t <= 12000000000LL; t += 3000000) {
      count += tick.due(t);
    }
    assert(count == hz * 12);
  }
  int polls = 0;
  assert(control.wait([] {return 50000000;}, [&] {return ++polls == 3;}));
  assert(polls == 3);
}
