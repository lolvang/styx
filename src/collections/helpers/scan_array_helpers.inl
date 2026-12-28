#pragma once
#include <cmath> // INFINITY
#include <cstddef>

#include "../../helpers/bits.inl"
#include "../../types/types.h"
#include "../../vecmath/level.h"

// scan_array's comparisons (namespace styx::col::helpers, not part of the API). The key of an
// entry is the fp32 it starts with.

namespace styx {
  namespace col {
    namespace helpers {
      // Below every number; the largest key of no entries.
      constexpr fp32 no_key = -INFINITY;

      // most when key is NaN.
      inline fp32 larger_key( fp32 most, fp32 key ) { return key > most ? key : most; }

      template <class T> inline fp32 key_of( const T &entry ) {
        return *reinterpret_cast<const fp32 *>( &entry );
      }

      // A bit for each of 16 values that is at least x; none for NaN.
      inline uint32 at_least_16( const fp32 *p, fp32 x ) {
#if defined( VECMATH_HAS_AVX512 )
        return _mm512_cmp_ps_mask( _mm512_loadu_ps( p ), _mm512_set1_ps( x ), _CMP_GE_OQ );
#elif defined( VECMATH_HAS_AVX )
        const __m256 limit = _mm256_set1_ps( x );
        const __m256 low   = _mm256_cmp_ps( _mm256_loadu_ps( p ), limit, _CMP_GE_OQ );
        const __m256 high  = _mm256_cmp_ps( _mm256_loadu_ps( p + 8 ), limit, _CMP_GE_OQ );
        return uint32( _mm256_movemask_ps( low ) ) | uint32( _mm256_movemask_ps( high ) ) << 8;
#elif defined( VECMATH_HAS_SSE2 )
        const __m128 limit = _mm_set1_ps( x );
        uint32       found = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          const __m128 is = _mm_cmpge_ps( _mm_loadu_ps( p + i ), limit );
          found |= uint32( _mm_movemask_ps( is ) ) << i;
        }
        return found;
#elif defined( VECMATH_HAS_NEON )
        const uint32      bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t  bit     = vld1q_u32( bits );
        const float32x4_t limit   = vdupq_n_f32( x );
        uint32            found   = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          found |= vaddvq_u32( vandq_u32( vcgeq_f32( vld1q_f32( p + i ), limit ), bit ) ) << i;
        }
        return found;
#else
        uint32 found = 0;
        for( uint32 i = 0; i < 16; ++i ) {
          found |= uint32( p[i] >= x ) << i;
        }
        return found;
#endif
      }

      // A bit for each of 64 entries whose key is at least x.
      template <class T> inline uint64 keys_at_least( const T *entries, fp32 x ) {
        uint64 found = 0;
        if constexpr( sizeof( T ) == sizeof( fp32 ) ) { // the keys lie together
          const fp32 *keys = reinterpret_cast<const fp32 *>( entries );
          for( uint32 i = 0; i < 64; i += 16 ) {
            found |= uint64( at_least_16( keys + i, x ) ) << i;
          }
        } else {
#if defined( VECMATH_HAS_SSE2 )
          const __m128 limit = _mm_set1_ps( x );
          for( uint32 i = 0; i < 64; i += 4 ) {
            const __m128 a    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i ) );
            const __m128 b    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 1 ) );
            const __m128 c    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 2 ) );
            const __m128 d    = _mm_load_ss( reinterpret_cast<const fp32 *>( entries + i + 3 ) );
            const __m128 keys = _mm_movelh_ps( _mm_unpacklo_ps( a, b ), _mm_unpacklo_ps( c, d ) );
            found |= uint64( _mm_movemask_ps( _mm_cmpge_ps( keys, limit ) ) ) << i;
          }
#else
          for( uint32 i = 0; i < 64; ++i ) {
            found |= uint64( key_of( entries[i] ) >= x ) << i;
          }
#endif
        }
        return found;
      }

      // The largest key of n entries, passing by NaN; no_key for none. Four at a time, as one
      // running largest would make each key wait for the one before.
      template <class T> inline fp32 largest_key( const T *entries, usize n ) {
        fp32  a = no_key, b = no_key, c = no_key, d = no_key;
        usize i = 0;
        for( ; i + 4 <= n; i += 4 ) {
          a = larger_key( a, key_of( entries[i] ) );
          b = larger_key( b, key_of( entries[i + 1] ) );
          c = larger_key( c, key_of( entries[i + 2] ) );
          d = larger_key( d, key_of( entries[i + 3] ) );
        }
        for( ; i < n; ++i ) {
          a = larger_key( a, key_of( entries[i] ) );
        }
        return larger_key( larger_key( a, b ), larger_key( c, d ) );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
