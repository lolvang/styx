#pragma once
#include <cstddef>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _umul128
#endif

// The text types' shared code (namespace styx::col::helpers, not part of the API): the hash's
// finalizer, the integer formatter and the string builder's growth.

namespace styx {
  namespace col {
    namespace helpers {
      inline bool is_space( char c ) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
      }

      // a * b as 128 bits, folded to 64 by XOR of the halves: every input bit reaches many
      // output bits, unlike a plain 64-bit multiply, where the top bit only ever flips the top
      // bit (wyhash's and rapidhash's mixing step).
      template <class W> inline W load( const char *p ) {
        W w;
        mem::copy<sizeof( W )>( &w, p );
        return w;
      }

      // Whether the n <= 32 bytes at a and b are the same, with no loop (a loop here, clang
      // vectorises and sets up in front of the map's probe, costing every find): two or four
      // overlapping 8-byte words, two overlapping 4-byte words, or the bytes that also tell texts
      // below 4 bytes apart in hash().
      inline bool same_short( const char *a, const char *b, std::size_t n ) {
        if( n >= 8 ) {
          uint64 d = ( load<uint64>( a ) ^ load<uint64>( b ) ) |
                     ( load<uint64>( a + n - 8 ) ^ load<uint64>( b + n - 8 ) );
          if( n > 16 ) {
            d |= ( load<uint64>( a + 8 ) ^ load<uint64>( b + 8 ) ) |
                 ( load<uint64>( a + n - 16 ) ^ load<uint64>( b + n - 16 ) );
          }
          return d == 0;
        }
        if( n >= 4 ) {
          return ( ( load<uint32>( a ) ^ load<uint32>( b ) ) |
                   ( load<uint32>( a + n - 4 ) ^ load<uint32>( b + n - 4 ) ) ) == 0;
        }
        if( n == 0 ) {
          return true;
        }
        return a[0] == b[0] && a[n >> 1] == b[n >> 1] && a[n - 1] == b[n - 1];
      }

      inline uint64 mul_fold( uint64 a, uint64 b ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        uint64       hi;
        const uint64 lo = _umul128( a, b, &hi );
        return lo ^ hi;
#elif defined( __clang__ ) || defined( __GNUC__ )
        const unsigned __int128 r = static_cast<unsigned __int128>( a ) * b;
        return uint64( r ) ^ uint64( r >> 64 );
#else
#error "styx: mul_fold needs a 64x64->128-bit multiply for this compiler"
#endif
      }

      // splitmix64's finalizer.
      inline uint64 mix( uint64 x ) {
        x ^= x >> 30;
        x *= 0xbf58476d1ce4e5b9ull;
        x ^= x >> 27;
        x *= 0x94d049bb133111ebull;
        x ^= x >> 31;
        return x;
      }

      // Two digits per entry: "00" "01" ... "99".
      constexpr char k_digit_pairs[] = "0001020304050607080910111213141516171819"
                                       "2021222324252627282930313233343536373839"
                                       "4041424344454647484950515253545556575859"
                                       "6061626364656667686970717273747576777879"
                                       "8081828384858687888990919293949596979899";

      // The number of decimal digits of v (1 to 20).
      inline std::size_t digit_count( uint64 v ) {
        std::size_t n = 1;
        uint64      p = 10;
        while( n < 20 && v >= p ) {
          ++n;
          p *= 10;
        }
        return n;
      }

      // Writes v's digits at p, two at a time from the end; returns how many (at most 20).
      inline std::size_t format_uint( char *p, uint64 v ) {
        const std::size_t n = digit_count( v );
        char             *e = p + n;
        while( v >= 100 ) {
          const std::size_t r = std::size_t( v % 100 );
          v /= 100;
          e -= 2;
          e[0] = k_digit_pairs[2 * r];
          e[1] = k_digit_pairs[2 * r + 1];
        }
        if( v >= 10 ) {
          e -= 2;
          e[0] = k_digit_pairs[2 * v];
          e[1] = k_digit_pairs[2 * v + 1];
        } else {
          e[-1] = char( '0' + v );
        }
        return n;
      }

      // As format_uint, with a '-' for a negative v; at most 20 bytes.
      inline std::size_t format_int( char *p, int64 v ) {
        if( v < 0 ) {
          p[0] = '-';
          return 1 + format_uint( p + 1, 0 - uint64( v ) );
        }
        return format_uint( p, uint64( v ) );
      }

      // A string builder's buffer: its bytes and how many it can hold.
      struct text_block {
        char       *data;
        std::size_t cap;
      };

      // The smallest buffer a builder starts with.
      constexpr std::size_t k_min_text_block = 32;

      // A buffer of at least `need` bytes holding the `size` bytes of `data` (null when there is
      // none yet, cap 0): twice the capacity, or `need` if more. It grows in place when the
      // buffer is still the arena's last push, and otherwise is a new push with the bytes copied
      // over; the old buffer stays until the arena's reset.
      inline text_block grow_text(
        mem::arena_ref a, char *data, std::size_t size, std::size_t cap, std::size_t need
      ) {
        std::size_t new_cap = cap * 2;
        if( new_cap < need ) {
          new_cap = need;
        }
        if( new_cap < k_min_text_block ) {
          new_cap = k_min_text_block;
        }
        if( data != nullptr && a.resize_last( data, cap, new_cap ) ) {
          return text_block{ data, new_cap };
        }
        char *p = static_cast<char *>( a.push_bytes( new_cap, 1 ) );
        if( size != 0 ) {
          mem::copy( p, data, size );
        }
        return text_block{ p, new_cap };
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
