#pragma once
#include <cstddef>
#include <cstdio>

// The fixed unstable map's internals that don't depend on its types (namespace
// styx::col::helpers, not part of the API). Its tags are the hash map's (map_helpers.inl).

namespace styx {
  namespace col {
    namespace helpers {
      // The slots for `capacity` entries: a power of two, at least 4, at most 3/4 full.
      inline usize unstable_map_slots( usize capacity ) {
        if( capacity > ( usize( 1 ) << 31 ) / 4 * 3 ) {
          mem::helpers::fail( "styx: fixed_unstable_map: more than 2^31 slots" );
        }
        usize n = 4;
        while( capacity * 4 > n * 3 ) {
          n *= 2;
        }
        return n;
      }

      // One entry too many: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void unstable_map_full( usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_unstable_map full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
