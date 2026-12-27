#pragma once
#include <cstddef>
#include <cstdio>

#include "../../memory/arena.h"
#include "../../types/types.h"

// The arrays' shared code (namespace styx::col::helpers, not part of the API): their failure
// reports and the block array's directory, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // A push past a fixed array's capacity: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void array_full( usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_array full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }

      // The largest power of two of elements of `size` bytes that fits in `block_bytes`, at
      // least 1.
      constexpr usize elements_per_block( usize size, usize block_bytes ) {
        usize n = 1;
        while( n * 2 * size <= block_bytes ) {
          n *= 2;
        }
        return n;
      }

      // log2 of a power of two.
      constexpr usize log2( usize power_of_two ) {
        usize s = 0;
        while( ( usize( 1 ) << s ) < power_of_two ) {
          ++s;
        }
        return s;
      }

      // A size given to a block array whose size is fixed at compile time, and not the same.
      [[noreturn]] inline void block_size_mismatch( usize given, usize fixed ) {
        char msg[160];
        std::snprintf(
          msg, sizeof msg, "styx: block_array: block size %zu given, fixed at %zu", given, fixed
        );
        mem::helpers::fail( msg );
      }

      // A block array's elements per block and its log2: constants when the block size is fixed
      // at compile time (BlockBytes > 0), so indexing shifts and masks by immediates; fields set
      // from the size given at run time when BlockBytes is 0.
      template <class T, usize BlockBytes> struct block_geometry {
        static constexpr usize per_block = elements_per_block( sizeof( T ), BlockBytes );
        static constexpr usize shift     = log2( per_block );

        explicit block_geometry( usize block_bytes ) {
          if( block_bytes != BlockBytes ) {
            block_size_mismatch( block_bytes, BlockBytes );
          }
        }
      };

      template <class T> struct block_geometry<T, 0> {
        usize per_block; // elements per block, a power of two
        usize shift;     // log2( per_block )

        explicit block_geometry( usize block_bytes )
        : per_block( elements_per_block( sizeof( T ), block_bytes ) ), shift( log2( per_block ) ) {}
      };

      // A block array's directory of block pointers.
      struct directory {
        void **blocks;
        usize  cap;
      };

      // Room for one more block pointer: the same directory, or a new one twice as large (4 to
      // start) with the `count` pointers copied over. The old one stays until the arena's reset.
      inline directory grow_directory(
        mem::arena_ref a, void **blocks, usize count, usize cap, const char *kind
      ) {
        if( count < cap ) {
          return directory{ blocks, cap };
        }
        const usize new_cap = cap != 0 ? cap * 2 : 4;
        void      **d       = static_cast<void **>( a.push_bytes(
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
