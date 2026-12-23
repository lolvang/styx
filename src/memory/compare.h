#pragma once
#include <cstddef>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _BitScanForward64
#include <stdlib.h> // _byteswap_ulong, _byteswap_uint64
#endif

#include "../helpers/compiler.inl"
#include "../vecmath/level.h"
#include "copy.h"
#include "equal.h"

// styx::mem::compare: the order of n bytes known at run time, as memcmp gives it, without the
// standard library.
//
//   mem::compare( a, b, n )              -1, 0 or 1 by the first byte that differs, read as
//                                        unsigned (-1 when a's is smaller); 0 when none does
//   mem::compare<MaxWidth>( a, b, n )    the same with registers no wider than MaxWidth bytes
//
// It keeps mem::equal's classes (equal.h). Below 4 bytes the first, middle and last byte make one
// big-endian number, and 4 to 15 bytes two overlapping words read big-endian (byte-swapped), so
// comparing them as numbers orders the bytes by the first that differs. From 16 to 255 bytes four
// blocks of 16 or 64 bytes, in ascending order and overlapping where they meet, each give a mask
// of the bytes that differ; the first block with a difference holds the first differing byte,
// which a chain of conditional moves picks with no branch. At v4 everything below 64 bytes is one
// compare with masked loads, which don't read past n, so there is no branch on the length at
// all. From 256 bytes a loop compares four registers per step and stops at the first difference.
// Both paths are calls, as memcmp is.
//
// For random lengths up to 255 bytes the C runtimes' memcmp was 1.4-10x slower, clang's (zig's,
// about a byte per cycle) far slower at every size. MSVC's memcmp is faster at fixed sizes of 16
// to 63 bytes (up to 1.1 ns), where every branch predicts, and at v2 from 64 to 255 bytes, where
// the UCRT picks its AVX2 code at run time; from 256 bytes mem::compare is faster at every
// level, except a long compare whose first difference lies 512 bytes to 1 KiB in at v4 (0.8x)
// and 128 bytes to 1 KiB in at v2 (0.87-0.93x) (explorations/mem_equal, compare.cpp).
//
// MaxWidth is a power of two of at least 8, clamped to the level's widest register for integer
// compares: 64 bytes at v4, 32 at v3, 16 at v1, v2 and avx, 8 at the scalar level, where blocks
// from 16 bytes are a loop of big-endian 8-byte words.
namespace styx {
  namespace mem {
#if defined( VECMATH_HAS_AVX512 )
    constexpr usize compare_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr usize compare_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
    constexpr usize compare_max_width = 16;
#else
    constexpr usize compare_max_width = 8;
#endif
    // From this many bytes compare loops with an early exit (compare_detail::long_n).
    constexpr usize compare_long_min = 256;

    namespace compare_detail {
      using u32 = unsigned int;
      using u64 = unsigned long long;

      inline u32 load_be32( const unsigned char *p ) {
        u32 x;
        copy<4>( &x, p );
#if defined( __clang__ ) || defined( __GNUC__ )
        return __builtin_bswap32( x );
#elif defined( _MSC_VER )
        return _byteswap_ulong( x );
#else
#error "styx: mem::compare needs a byte swap for this compiler"
#endif
      }
      inline u64 load_be64( const unsigned char *p ) {
        u64 x;
        copy<8>( &x, p );
#if defined( __clang__ ) || defined( __GNUC__ )
        return __builtin_bswap64( x );
#elif defined( _MSC_VER )
        return _byteswap_uint64( x );
#else
#error "styx: mem::compare needs a byte swap for this compiler"
#endif
      }
      // The index of the lowest set bit; x != 0.
      inline unsigned ctz64( u64 x ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        return unsigned( __builtin_ctzll( x ) );
#elif defined( _MSC_VER )
        unsigned long i;
        _BitScanForward64( &i, x );
        return unsigned( i );
#else
#error "styx: mem::compare needs a bit scan for this compiler"
#endif
      }
      template <class T> inline int order( T x, T y ) { return ( x > y ) - ( x < y ); }

      // The order of a[i] and b[i], with no branch; i == n (no difference) reads byte 0, which
      // then agrees (n > 0).
      inline int order_at( const unsigned char *a, const unsigned char *b, usize i, usize n ) {
        usize j = i == n ? 0 : i;
        return order( a[j], b[j] );
      }

      // Below 16 bytes, with no branch inside each class: the bytes as big-endian numbers.
      inline int short_order( const unsigned char *a, const unsigned char *b, usize n ) {
        if( n < 4 ) {
          if( n == 0 ) {
            return 0;
          }
          u32 x = ( u32( a[0] ) << 16 ) | ( u32( a[n / 2] ) << 8 ) | a[n - 1];
          u32 y = ( u32( b[0] ) << 16 ) | ( u32( b[n / 2] ) << 8 ) | b[n - 1];
          return order( x, y );
        }
        if( n < 8 ) {
          u64 x = ( u64( load_be32( a ) ) << 32 ) | load_be32( a + n - 4 );
          u64 y = ( u64( load_be32( b ) ) << 32 ) | load_be32( b + n - 4 );
          return order( x, y );
        }
        u64 x0 = load_be64( a ), y0 = load_be64( b );
        u64 x1 = load_be64( a + n - 8 ), y1 = load_be64( b + n - 8 );
        return x0 != y0 ? order( x0, y0 ) : order( x1, y1 );
      }

      // n >= 8 bytes as big-endian 8-byte words, the last one ending at n (the scalar level).
      inline int words( const unsigned char *a, const unsigned char *b, usize n ) {
        for( usize i = 0; i + 8 < n; i += 8 ) {
          u64 x = load_be64( a + i ), y = load_be64( b + i );
          if( x != y ) {
            return order( x, y );
          }
        }
        return order( load_be64( a + n - 8 ), load_be64( b + n - 8 ) );
      }

      // The mask of the bytes that differ in the W bytes at a and b, bit i for byte i.
      template <usize W> inline u64 neq( const unsigned char *a, const unsigned char *b );
#if defined( VECMATH_HAS_SSE2 )
      template <> inline u64 neq<16>( const unsigned char *a, const unsigned char *b ) {
        __m128i x = _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) );
        __m128i y = _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) );
        return u64( unsigned( _mm_movemask_epi8( _mm_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFu );
      }
#endif
#if defined( VECMATH_HAS_NEON )
      template <> inline u64 neq<16>( const unsigned char *a, const unsigned char *b ) {
        static constexpr uint8_t bits[16] = {
          1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128
        };
        uint8x16_t eq     = vceqq_u8( vld1q_u8( a ), vld1q_u8( b ) );
        uint8x16_t masked = vbicq_u8( vld1q_u8( bits ), eq );
        uint8x16_t p1     = vpaddq_u8( masked, masked );
        uint8x16_t p2     = vpaddq_u8( p1, p1 );
        uint8x16_t p3     = vpaddq_u8( p2, p2 );
        return u64( vgetq_lane_u16( vreinterpretq_u16_u8( p3 ), 0 ) );
      }
#endif
#if defined( VECMATH_HAS_AVX2 )
      template <> inline u64 neq<32>( const unsigned char *a, const unsigned char *b ) {
        __m256i x = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) );
        __m256i y = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) );
        return u64( unsigned( _mm256_movemask_epi8( _mm256_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFFFFFu );
      }
#endif
#if defined( VECMATH_HAS_AVX512 )
      template <> inline u64 neq<64>( const unsigned char *a, const unsigned char *b ) {
        return _mm512_cmpneq_epi8_mask( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
      }
#endif

      // The mask of the V <= 64 bytes that differ, in registers of W.
      template <usize V, usize W>
      inline u64 block_neq( const unsigned char *a, const unsigned char *b ) {
#if defined( VECMATH_HAS_NEON )
        if constexpr( W == 16 && V == 64 ) {
          static constexpr uint8_t bits[16] = {
            1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128
          };
          const uint8x16_t bv = vld1q_u8( bits );
          uint8x16_t m0 = vbicq_u8( bv, vceqq_u8( vld1q_u8( a ), vld1q_u8( b ) ) );
          uint8x16_t m1 = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 16 ), vld1q_u8( b + 16 ) ) );
          uint8x16_t m2 = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 32 ), vld1q_u8( b + 32 ) ) );
          uint8x16_t m3 = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 48 ), vld1q_u8( b + 48 ) ) );
          uint8x16_t p01   = vpaddq_u8( m0, m1 );
          uint8x16_t p23   = vpaddq_u8( m2, m3 );
          uint8x16_t q0123 = vpaddq_u8( p01, p23 );
          uint8x16_t r     = vpaddq_u8( q0123, q0123 );
          return vgetq_lane_u64( vreinterpretq_u64_u8( r ), 0 );
        }
#endif
        if constexpr( V == W ) {
          return neq<W>( a, b );
        } else {
          return block_neq<V / 2, W>( a, b ) |
                 ( block_neq<V / 2, W>( a + V / 2, b + V / 2 ) << ( V / 2 ) );
        }
      }

      // at plus the first differing byte of the V bytes there, or first when they agree: a
      // conditional move, not a branch (the top bit keeps the bit scan defined for no difference).
      template <usize V, usize W>
      inline usize first_at(
        const unsigned char *a, const unsigned char *b, usize at, usize first
      ) {
        u64   d = block_neq<V, W>( a + at, b + at );
        usize i = at + ctz64( d | ( u64( 1 ) << 63 ) );
        return d != 0 ? i : first;
      }

      // n from V to 4 V: four blocks of V at 0, q, q2 and n - V, with q = ( n - V ) / 3 rounded
      // up and q2 = 2 q no further than n - V, so they are in ascending order and no gap is wider
      // than V. The first block in that order with a difference holds the first differing byte
      // (every byte before it lies in an earlier block, or earlier in this one), so a chain from
      // the last block to the first finds it. Taking the least index over blocks in mem::equal's
      // layout instead, MSVC branched on which block differed, which mispredicts (7-13 against
      // 3.5 ns for differing bytes of 16 to 64).
      template <usize V, usize W>
      inline int quad( const unsigned char *a, const unsigned char *b, usize n ) {
        constexpr usize w     = V < W ? V : W;
        usize           last  = n - V;
        usize           q     = ( last + 2 ) / 3;
        usize           q2    = 2 * q < last ? 2 * q : last;
        usize           first = n;
        first                 = first_at<V, w>( a, b, last, first );
        first                 = first_at<V, w>( a, b, q2, first );
        first                 = first_at<V, w>( a, b, q, first );
        first                 = first_at<V, w>( a, b, 0, first );
        return order_at( a, b, first, n );
      }

      // n < 256 bytes: a branch per factor of 4 in n, as mem::equal. Out of line, as memcmp is.
      template <usize W>
      STYX_NOINLINE int short_n( const unsigned char *a, const unsigned char *b, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          if( n < 64 ) {
            // The sign from the bytes' own compares at the lowest differing bit, so nothing past
            // n is read even for n == 0.
            __mmask64 k    = _bzhi_u64( ~u64( 0 ), unsigned( n ) );
            __m512i   x    = _mm512_maskz_loadu_epi8( k, a );
            __m512i   y    = _mm512_maskz_loadu_epi8( k, b );
            u64       d    = _mm512_cmpneq_epi8_mask( x, y );
            u64       low  = d & ( u64( 0 ) - d );
            u64       less = _mm512_cmplt_epu8_mask( x, y );
            return int( ( d & ~less & low ) != 0 ) - int( ( less & low ) != 0 );
          }
        }
#endif
        if( n < 16 ) {
          return short_order( a, b, n );
        }
        if constexpr( W == 8 ) {
          return words( a, b, n );
        } else {
          if( n < 64 ) {
            return quad<16, W>( a, b, n );
          }
          return quad<64, W>( a, b, n );
        }
      }

      // n >= 256 bytes: four registers per step until the first difference, then four ending at
      // the end (overlapping the last step). Each step is tested once, as mem::equal's loop does
      // (four XORs ORed together); in the step that differs, a chain of conditional moves picks the
      // first differing byte, as in quad. Testing each register with a branch instead cost the
      // middle sizes, where the branch on which register differs is random, and the loop itself
      // ran slower (explorations/mem_equal, the flip table).
      template <usize W>
      STYX_NOINLINE int long_n( const unsigned char *a, const unsigned char *b, usize n ) {
        if constexpr( W == 8 ) {
          return words( a, b, n );
        } else {
          using L = equal_detail::lane<W>;
          for( usize i = 0;; i += 4 * W ) {
            usize at = i + 4 * W <= n ? i : n - 4 * W;
            if( !L::any( equal_detail::block<4 * W, W>( a + at, b + at ) ) ) {
              if( at + 4 * W >= n ) {
                return 0;
              }
              continue;
            }
            usize first = n;
            first       = first_at<W, W>( a, b, at + 3 * W, first );
            first       = first_at<W, W>( a, b, at + 2 * W, first );
            first       = first_at<W, W>( a, b, at + W, first );
            first       = first_at<W, W>( a, b, at, first );
            return order_at( a, b, first, n );
          }
        }
      }
    } // namespace compare_detail

    static_assert(
      compare_long_min >= 4 * compare_max_width && compare_long_min <= 256,
      "mem::compare: the long path needs 4 registers, and short_n compares below 256 bytes"
    );

    template <usize MaxWidth = compare_max_width>
    inline int compare( const void *a, const void *b, usize n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 8,
        "mem::compare: MaxWidth must be a power of two of at least 8"
      );
      constexpr usize      w  = MaxWidth < compare_max_width ? MaxWidth : compare_max_width;
      const unsigned char *pa = static_cast<const unsigned char *>( a );
      const unsigned char *pb = static_cast<const unsigned char *>( b );
      if( n >= compare_long_min ) {
        return compare_detail::long_n<w>( pa, pb, n );
      }
      return compare_detail::short_n<w>( pa, pb, n );
    }
  } // namespace mem
} // namespace styx
