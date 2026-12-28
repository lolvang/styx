#pragma once
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _BitScanForward64
#endif

#include "../types/types.h"
#include "compiler.inl"

// Operations on the bits of integers that several layers need (namespace styx::helpers, not part of
// the API).

namespace styx {
  namespace helpers {
    // The index of the lowest set bit of x, which isn't 0.
    STYX_FORCE_INLINE uint32 lowest_bit( uint64 x ) {
#if defined( __clang__ ) || defined( __GNUC__ )
      return uint32( __builtin_ctzll( x ) );
#elif defined( _MSC_VER )
      unsigned long i;
      _BitScanForward64( &i, x );
      return uint32( i );
#else
#error "styx: lowest_bit needs a count of trailing zero bits for this compiler"
#endif
    }

    // splitmix64's scrambling: one-to-one, and every bit of x reaches all bits of the result.
    inline uint64 mix( uint64 x ) {
      x = ( x ^ ( x >> 30 ) ) * 0xbf58476d1ce4e5b9ull;
      x = ( x ^ ( x >> 27 ) ) * 0x94d049bb133111ebull;
      return x ^ ( x >> 31 );
    }

    // Two numbers as one, the same whichever comes first.
    inline uint64 pair_key( uint32 a, uint32 b ) {
      return a < b ? uint64( a ) << 32 | b : uint64( b ) << 32 | a;
    }
  } // namespace helpers
} // namespace styx
