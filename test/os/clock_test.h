#pragma once

namespace styx {
  namespace clock_test {
    TEST_CASE( "os_clock" ) {
      const double tick = os::tick_seconds();
      CHECK( tick > 0.0 );
      CHECK( tick <= 1e-6 ); // at least microsecond resolution
      std::int64_t prev      = os::ticks();
      bool         monotonic = true;
      for( int i = 0; i < 1000; ++i ) {
        const std::int64_t now = os::ticks();
        monotonic              = monotonic && now >= prev;
        prev                   = now;
      }
      CHECK( monotonic );
    }

    TEST_CASE( "timer_on_os_clock" ) {
      timer::Timer      t;
      volatile unsigned sink = 0;
      for( int i = 0; i < 100000; ++i ) {
        sink = sink + unsigned( i );
      }
      const fp64 elapsed = t.tick();
      CHECK( elapsed > 0.0 );
      CHECK( elapsed < 10.0 );
      CHECK( t.tick() >= 0.0 );
    }
  } // namespace clock_test
} // namespace styx
