#include "../vecmath/vecmath.h"

#include "./timer.h"
#include <windows.h>


namespace styx {
  namespace timer {

    Timer::Timer() {
      LARGE_INTEGER c;
      QueryPerformanceFrequency( &c );
      s_freq = 1.0 / double( c.QuadPart );
      QueryPerformanceCounter( &c );
      last = c.QuadPart;
    }

    fp64 Timer::tick() {
      LARGE_INTEGER now;
      QueryPerformanceCounter( &now );
      const auto elapsed = now.QuadPart - last;
      last               = now.QuadPart;
      return elapsed * s_freq;
    }

    fp64 global_tick() {
      auto init = []() {
        LARGE_INTEGER c;
        QueryPerformanceFrequency( &c );
        return 1.0 / fp64( c.QuadPart );
      };
      auto systime = []() {
        LARGE_INTEGER c;
        QueryPerformanceCounter( &c );
        return c;
      };
      static fp64 s_freq  = init();
      static auto last    = systime();
      auto        now     = systime();
      auto        elapsed = now.QuadPart - last.QuadPart;
      last                = now;
      return elapsed * s_freq;
    }

    int64 cpu_ticker() {
      LARGE_INTEGER now;
      QueryPerformanceCounter( &now );
      return now.QuadPart;
    }
  } // namespace timer
} // namespace styx
