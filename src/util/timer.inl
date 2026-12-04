

#if ( defined( _WIN32 ) || defined( _WIN64 ) )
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
      const int64 elapsed = now.QuadPart - last;
      last                = now.QuadPart;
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

      s_freq = fp64( Clock::period::num ) / fp64( Clock::period::den );
      last   = int64( Clock::now().time_since_epoch().count() );
    }

    fp64 Timer::tick() {
      typedef std::chrono::high_resolution_clock Clock;

      int64 now     = int64( Clock::now().time_since_epoch().count() );
      int64 elapsed = now - last;
      last          = now;

      return elapsed * s_freq;
    }

  } // namespace timer
} // namespace styx

#endif
