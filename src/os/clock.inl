#if defined( _WIN32 )
#include <windows.h>

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      LARGE_INTEGER now;
      QueryPerformanceCounter( &now );
      return std::int64_t( now.QuadPart );
    }

    inline double tick_seconds() {
      static const double cached = []() {
        LARGE_INTEGER freq;
        QueryPerformanceFrequency( &freq );
        return 1.0 / double( freq.QuadPart );
      }();
      return cached;
    }
  } // namespace os
} // namespace styx

#else
#include <chrono>

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      return std::int64_t( std::chrono::steady_clock::now().time_since_epoch().count() );
    }

    inline double tick_seconds() {
      using period = std::chrono::steady_clock::period;
      return double( period::num ) / double( period::den );
    }
  } // namespace os
} // namespace styx
#endif
