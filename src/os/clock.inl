#if defined( _WIN32 )
#include "helpers/win32.h"

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      long long now = 0; // a LARGE_INTEGER
      QueryPerformanceCounter( reinterpret_cast<union _LARGE_INTEGER *>( &now ) );
      return std::int64_t( now );
    }

    inline double tick_seconds() {
      static const double cached = []() {
        long long freq = 0; // a LARGE_INTEGER
        QueryPerformanceFrequency( reinterpret_cast<union _LARGE_INTEGER *>( &freq ) );
        return 1.0 / double( freq );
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
