#pragma once
#include "../os/clock.h"
#include "../types/types.h"

namespace styx {
  namespace timer {
    // Elapsed time in seconds, over the OS's monotonic clock (styx::os::ticks). tick() returns
    // the seconds since construction or since the previous tick().
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };
  } // namespace timer
} // namespace styx


#include "timer.inl"
