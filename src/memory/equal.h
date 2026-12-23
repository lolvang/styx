#pragma once
#include <cstddef>

#include "../helpers/compiler.inl"
#include "../vecmath/level.h"
#include "copy.h"

// styx::mem::equal: whether n bytes known at run time are the same, without the standard library.
//
//   mem::equal( a, b, n )              true when the n bytes at a and b are the same
//   mem::equal<MaxWidth>( a, b, n )    the same with registers no wider than MaxWidth bytes
//
// It is built as the run-time mem::copy is (copy.h). Below 256 bytes one branch per factor of 4
// in n picks blocks of 4, 16 or 64 bytes; four blocks, overlapping where they meet, are XORed
// pairwise, ORed together and tested once, with no further branch; a block wider than the
// register is a run of registers. 0 to 3 bytes compare the first, middle and last byte. From 256
// bytes a loop compares four registers per step and stops at the first difference, and four
// registers ending at the end finish it. At v4 (MaxWidth 64) everything below 64 bytes is one
// compare of two masked loads, which read nothing past n, with no branch on the length. Both
// paths are calls, as memcmp is.
//
// For random lengths up to 255 bytes the C runtimes' memcmp was 1.5-13x slower. From 255 bytes
// clang's (zig's, about a byte per cycle) was 14-37x slower and MSVC's 1.1-2.5x
// (explorations/mem_equal). equal tells only whether the bytes are the same; for an order, use
// memcmp.
//
// MaxWidth is a power of two of at least 4, clamped to the level's widest register for integer
// XOR: 64 bytes at v4, 32 at v3, 16 at v1, v2 and avx (256-bit integer XOR needs AVX2), 8 at the
// scalar level.
namespace styx {
  namespace mem {
#if defined( VECMATH_HAS_AVX512 )
    constexpr usize equal_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr usize equal_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
    constexpr usize equal_max_width = 16;
#else
    constexpr usize equal_max_width = 8;
#endif
    // From this many bytes equal loops with an early exit (equal_detail::long_n).
    constexpr usize equal_long_min = 256;

    namespace equal_detail {
      // One register of W bytes: diff( a, b ) is zero where the bytes at a and b agree, either
      // ORs two, any tells whether one has a bit set.
      template <usize W> struct lane;
      template <class Int> struct int_lane {
        using reg = Int;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          Int x, y;
          copy<sizeof( Int )>( &x, a );
          copy<sizeof( Int )>( &y, b );
          return Int( x ^ y );
        }
        static reg  either( reg x, reg y ) { return Int( x | y ); }
        static bool any( reg x ) { return x != 0; }
      };
      template <> struct lane<4> : int_lane<unsigned int> {};
      template <> struct lane<8> : int_lane<unsigned long long> {};
#if defined( VECMATH_HAS_SSE2 )
      template <> struct lane<16> {
        using reg = __m128i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm_xor_si128(
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) ),
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) )
          );
        }
        static reg  either( reg x, reg y ) { return _mm_or_si128( x, y ); }
        static bool any( reg x ) {
#if defined( VECMATH_HAS_SSE4 )
          return _mm_testz_si128( x, x ) == 0;
#else
          return _mm_movemask_epi8( _mm_cmpeq_epi8( x, _mm_setzero_si128() ) ) != 0xFFFF;
#endif
        }
      };
#endif
#if defined( VECMATH_HAS_NEON )
      template <> struct lane<16> {
        using reg = uint8x16_t;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return veorq_u8( vld1q_u8( a ), vld1q_u8( b ) );
        }
        static reg  either( reg x, reg y ) { return vorrq_u8( x, y ); }
        static bool any( reg x ) { return vmaxvq_u32( vreinterpretq_u32_u8( x ) ) != 0; }
      };
#endif
#if defined( VECMATH_HAS_AVX2 )
      template <> struct lane<32> {
        using reg = __m256i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm256_xor_si256(
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) ),
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) )
          );
        }
        static reg  either( reg x, reg y ) { return _mm256_or_si256( x, y ); }
        static bool any( reg x ) { return _mm256_testz_si256( x, x ) == 0; }
      };
#endif
#if defined( VECMATH_HAS_AVX512 )
      template <> struct lane<64> {
        using reg = __m512i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm512_xor_si512( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
        }
        static reg  either( reg x, reg y ) { return _mm512_or_si512( x, y ); }
        static bool any( reg x ) { return _mm512_test_epi64_mask( x, x ) != 0; }
      };
#endif

      // The difference of the V bytes at a and b, in registers of W (V a multiple of W).
      template <usize V, usize W>
      inline typename lane<W>::reg block( const unsigned char *a, const unsigned char *b ) {
        if constexpr( V == W ) {
          return lane<W>::diff( a, b );
        } else {
          return lane<W>::either(
            block<V / 2, W>( a, b ), block<V / 2, W>( a + V / 2, b + V / 2 )
          );
        }
      }

      // n bytes, V <= n < 4 V, in four blocks of V as copy_detail::quad lays them out: at the
      // start, at m, ending m before the end and ending at the end, where m is V when n >= 2 V
      // and 0 below. One test of all four.
      template <usize V, usize W>
      inline bool quad( const unsigned char *a, const unsigned char *b, usize n ) {
        constexpr usize w    = V < W ? V : W;
        using L              = lane<w>;
        usize           m    = ( n & ( 2 * V ) ) / 2;
        usize           last = n - V;
        typename L::reg d    = L::either(
          L::either( block<V, w>( a, b ), block<V, w>( a + m, b + m ) ),
          L::either( block<V, w>( a + last - m, b + last - m ), block<V, w>( a + last, b + last ) )
        );
        return !L::any( d );
      }

      // n < 256 bytes: a branch per factor of 4 in n and none inside a class, as
      // copy_detail::short_n. Out of line, as memcmp is a call.
      template <usize W>
      STYX_NOINLINE bool short_n( const unsigned char *a, const unsigned char *b, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        // At v4 everything below 64 bytes is one compare with masked loads, which read nothing
        // past n: no branch on the length below 64 (0 to 63 random bytes 1.1-1.3 ns against
        // 1.4-2.1 for the classes; explorations/mem_equal).
        if constexpr( W == 64 ) {
          if( n < 64 ) {
            const __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
            return _mm512_cmpneq_epi8_mask(
                     _mm512_maskz_loadu_epi8( k, a ), _mm512_maskz_loadu_epi8( k, b )
                   ) == 0;
          }
          return quad<64, W>( a, b, n );
        } else
#endif
        {
          if( n < 4 ) {
            if( n == 0 ) {
              return true;
            }
            return ( ( a[0] ^ b[0] ) | ( a[n / 2] ^ b[n / 2] ) | ( a[n - 1] ^ b[n - 1] ) ) == 0;
          }
          if( n < 16 ) {
            return quad<4, W>( a, b, n );
          }
          if( n < 64 ) {
            return quad<16, W>( a, b, n );
          }
          return quad<64, W>( a, b, n );
        }
      }

      // n >= 4 W bytes: four registers per step until the first difference, then four ending at
      // the end (overlapping the last step).
      template <usize W>
      STYX_NOINLINE bool long_n( const unsigned char *a, const unsigned char *b, usize n ) {
        using L = lane<W>;
        for( usize i = 0; i + 4 * W <= n; i += 4 * W ) {
          if( L::any( block<4 * W, W>( a + i, b + i ) ) ) {
            return false;
          }
        }
        return !L::any( block<4 * W, W>( a + n - 4 * W, b + n - 4 * W ) );
      }
    } // namespace equal_detail

    static_assert(
      equal_long_min >= 4 * equal_max_width && equal_long_min <= 256,
      "mem::equal: the long path needs 4 registers, and short_n compares below 256 bytes"
    );

    template <usize MaxWidth = equal_max_width>
    inline bool equal( const void *a, const void *b, usize n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 4,
        "mem::equal: MaxWidth must be a power of two of at least 4"
      );
      constexpr usize      w  = MaxWidth < equal_max_width ? MaxWidth : equal_max_width;
      const unsigned char *pa = static_cast<const unsigned char *>( a );
      const unsigned char *pb = static_cast<const unsigned char *>( b );
      if( n >= equal_long_min ) {
        return equal_detail::long_n<w>( pa, pb, n );
      }
      return equal_detail::short_n<w>( pa, pb, n );
    }
  } // namespace mem
} // namespace styx
