#pragma once
#include <cstddef>
#include <cstdio>

#include "../../helpers/compiler.inl"
#include "../../memory/arena.h"
#include "../../types/types.h"

// The collections' shared checks (namespace styx::col::helpers, not part of the API). They
// report through the arenas' failure hook, STYX_MEM_FAIL, then abort, and compile to nothing
// without STYX_MEM_CHECK.

namespace styx {
  namespace col {
    namespace helpers {
      // An index below `count`, or a report naming the collection `kind`.
      inline void check_index( usize i, usize count, const char *kind ) {
#if defined( STYX_MEM_CHECK )
        if( i >= count ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: index %zu out of range (count %zu)", kind, i, count
          );
          mem::helpers::fail( msg );
        }
#else
        (void)i;
        (void)count;
        (void)kind;
#endif
      }

      // A collection holding memory from `a` (data non-null) checks that the arena hasn't been
      // reset or released since it took it, when the count was `resets`.
      inline void check_resets(
        mem::arena_ref a, const void *data, usize resets, const char *kind
      ) {
#if defined( STYX_MEM_CHECK )
        if( data != nullptr && a.reset_count() != resets ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: its arena was reset or released under it", kind
          );
          mem::helpers::fail( msg );
        }
#else
        (void)a;
        (void)data;
        (void)resets;
        (void)kind;
#endif
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
