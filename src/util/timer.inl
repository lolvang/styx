#include "../vecmath/vecmath.h"

#include "./timer.h"

#if( defined( _WIN32 ) || defined( _WIN64 ) )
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
  } // namespace timer
} // namespace styx

#else
#include <chrono>
namespace styx {
  namespace timer {

    Timer::Timer() {
      typedef std::chrono::high_resolution_clock Clock;

      auto period = Clock::period();
      s_freq      = fp64( Clock::period::num ) / fp64( Clock::period::den );
      auto now    = Clock::now();
      auto epoch  = now.time_since_epoch();
      last        = epoch.count();
    }

    fp64 Timer::tick() {
      typedef std::chrono::high_resolution_clock Clock;

      auto now     = Clock::now().time_since_epoch().count();
      auto elapsed = now - last;
      last         = now;

      return elapsed * s_freq;
    }

  } // namespace timer
} // namespace styx

#endif
