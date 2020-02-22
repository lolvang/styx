#pragma once

#include "types.h"


namespace styx {
  namespace timer {
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };

    fp64 global_tick();

    int64 cpu_ticker();
  } // namespace timer
} // namespace styx
