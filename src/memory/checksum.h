#pragma once
#include <cstring>

#include "../types/types.h"

namespace styx {
  namespace mem {
    // A 64-bit sum of the bytes, to tell damaged data from whole: two blocks of one size that
    // differ within one 8-byte word, counted from the start, never have the same sum, and others
    // all but never. It is no protection against someone who changes both. The size isn't in it:
    // zeros added at the end may leave it as it is. To sum several blocks as one, give each the sum
    // of those before as `start`.
    inline uint64 checksum( const uint8 *data, usize size, uint64 start = 0 ) {
      uint64 h = start;
      for( usize at = 0; at < size; at += 8 ) {
        uint64      word = 0;
        const usize left = size - at;
        std::memcpy( &word, data + at, left < 8 ? left : 8 );
        h = ( h ^ word ) * 0x9e3779b97f4a7c15ull;
        h ^= h >> 32;
      }
      return h;
    }
  } // namespace mem
} // namespace styx
