#pragma once
#include <cstddef>
#include <cstdio>

// The rings' shared code (namespace styx::col::helpers, not part of the API): their capacity
// and failure reports, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // The smallest power of two at least n, 0 for 0.
      inline usize ring_capacity( usize n ) {
        if( n == 0 ) {
          return 0;
        }
        usize c = 1;
        while( c < n ) {
          c *= 2;
        }
        return c;
      }

      // A push onto a full ring: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void ring_full( const char *kind, usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: %s full: capacity %zu", kind, capacity );
        mem::helpers::fail( msg );
      }

      // STYX_MEM_CHECK: a block ring's release to a position outside first .. next.
      inline void check_release( usize p, usize first, usize next ) {
#if defined( STYX_MEM_CHECK )
        if( p < first || p > next ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: block_ring: release to %zu outside %zu .. %zu", p, first, next
          );
          mem::helpers::fail( msg );
        }
#else
        (void)p;
        (void)first;
        (void)next;
#endif
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
