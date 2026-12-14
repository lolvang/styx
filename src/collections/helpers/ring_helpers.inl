#pragma once
#include <cstddef>
#include <cstdio>

// The rings' shared code (namespace styx::col::helpers, not part of the API): their capacity
// and failure reports, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // The smallest power of two at least n, 0 for 0.
      inline std::size_t ring_capacity( std::size_t n ) {
        if( n == 0 ) {
          return 0;
        }
        std::size_t c = 1;
        while( c < n ) {
          c *= 2;
        }
        return c;
      }

      // A push onto a full ring: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void ring_full( const char *kind, std::size_t capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: %s full: capacity %zu", kind, capacity );
        mem::helpers::fail( msg );
      }

      // STYX_MEM_CHECK: a block ring's release to a position outside first .. next.
      inline void check_release( std::size_t p, std::size_t first, std::size_t next ) {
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
