#pragma once

// memory_tracker's shared code (namespace styx::mem::helpers, not part of the API): reading one
// arena's numbers for update() and for_each. The list the tracked arenas form
// (helpers::tracker_list) is in arena_helpers.inl, since every arena's release uses it. Code
// outside styx::mem calls these at its own risk: they may change without notice.

namespace styx {
  namespace mem {
    namespace helpers {
      // One arena's numbers, read with relaxed loads: the arena may be pushed to on another
      // thread meanwhile. Committed and reserved are the arena's own OS memory (0 for a buffer).
      inline arena_stats read_stats( const arena_state &s ) {
        const std::size_t pos  = load_relaxed( s.pos );
        const std::size_t high = load_relaxed( s.high );
        const std::size_t end  = load_relaxed( s.end );
        const bool        os   = s.reserved != 0;
        return arena_stats{ pos, pos > high ? pos : high, os ? end : 0, s.reserved };
      }

      inline void raise( std::size_t &peak, std::size_t value ) {
        if( value > peak ) {
          peak = value;
        }
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx
