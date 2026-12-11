#pragma once
#include <cstddef>
#include <cstdio>

// The arrays' shared code (namespace styx::col::helpers, not part of the API): their failure
// reports and the block array's directory, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // A push past a fixed array's capacity: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void array_full( std::size_t capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_array full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }

      // The largest power of two of elements of `size` bytes that fits in `block_bytes`, at
      // least 1.
      constexpr std::size_t elements_per_block( std::size_t size, std::size_t block_bytes ) {
        std::size_t n = 1;
        while( n * 2 * size <= block_bytes ) {
          n *= 2;
        }
        return n;
      }

      // A block array's directory of block pointers.
      struct directory {
        void      **blocks;
        std::size_t cap;
      };

      // Room for one more block pointer: the same directory, or a new one twice as large (4 to
      // start) with the `count` pointers copied over. The old one stays until the arena's reset.
      inline directory grow_directory(
        mem::arena_ref a, void **blocks, std::size_t count, std::size_t cap, const char *kind
      ) {
        if( count < cap ) {
          return directory{ blocks, cap };
        }
        const std::size_t new_cap = cap != 0 ? cap * 2 : 4;
        void            **d       = static_cast<void **>( a.push_bytes(
          mem::helpers::element_bytes( new_cap, sizeof( void * ), kind ), alignof( void * )
        ) );
        if( count != 0 ) {
          mem::copy( d, blocks, count * sizeof( void * ) );
        }
        return directory{ d, new_cap };
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
