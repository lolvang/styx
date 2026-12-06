namespace styx {
  namespace timer {
    inline Timer::Timer() : s_freq( os::tick_seconds() ), last( os::ticks() ) {}

    inline fp64 Timer::tick() {
      const int64 now     = os::ticks();
      const int64 elapsed = now - last;
      last                = now;
      return elapsed * s_freq;
    }
  } // namespace timer
} // namespace styx
