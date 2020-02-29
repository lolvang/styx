#pragma once

namespace styx {
  namespace timer {
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };
  } // namespace timer
} // namespace styx


#include "timer.inl"
