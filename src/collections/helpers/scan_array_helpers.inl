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
      // The smallest and largest of some keys, passing by NaN.
      struct key_range {
        fp32 smallest, largest;
      };
      // Of none: no search finds anything in it.
      constexpr key_range no_keys = { INFINITY, -INFINITY };

      // least or most when key is NaN.
      inline fp32 smaller_key( fp32 least, fp32 key ) { return key < least ? key : least; }
      inline fp32 larger_key( fp32 most, fp32 key ) { return key > most ? key : most; }

      inline key_range with_key( key_range r, fp32 key ) {
        return key_range{ smaller_key( r.smallest, key ), larger_key( r.largest, key ) };
      }
      inline key_range both_ranges( key_range a, key_range b ) {
        return key_range{
          smaller_key( a.smallest, b.smallest ), larger_key( a.largest, b.largest )
        };
      }

      template <class T> inline fp32 key_of( const T &entry ) {
        return *reinterpret_cast<const fp32 *>( &entry );
      }

      // A bit for each i below 16 with high[i] at least `least` and low[i] at most `most`; none for
      // NaN. With both the same array, the values from least to most.
      inline uint32 between_16( const fp32 *high, fp32 least, const fp32 *low, fp32 most ) {
#if defined( VECMATH_HAS_AVX512 )
        const __mmask16 up =
          _mm512_cmp_ps_mask( _mm512_loadu_ps( high ), _mm512_set1_ps( least ), _CMP_GE_OQ );
        return _mm512_mask_cmp_ps_mask(
          up, _mm512_loadu_ps( low ), _mm512_set1_ps( most ), _CMP_LE_OQ
        );
#elif defined( VECMATH_HAS_AVX )
        const __m256 bottom = _mm256_set1_ps( least ), top = _mm256_set1_ps( most );
        uint32       found = 0;
        for( uint32 i = 0; i < 16; i += 8 ) {
          const __m256 up   = _mm256_cmp_ps( _mm256_loadu_ps( high + i ), bottom, _CMP_GE_OQ );
          const __m256 down = _mm256_cmp_ps( _mm256_loadu_ps( low + i ), top, _CMP_LE_OQ );
          found |= uint32( _mm256_movemask_ps( _mm256_and_ps( up, down ) ) ) << i;
        }
        return found;
#elif defined( VECMATH_HAS_SSE2 )
        const __m128 bottom = _mm_set1_ps( least ), top = _mm_set1_ps( most );
        uint32       found = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          const __m128 up   = _mm_cmpge_ps( _mm_loadu_ps( high + i ), bottom );
          const __m128 down = _mm_cmple_ps( _mm_loadu_ps( low + i ), top );
          found |= uint32( _mm_movemask_ps( _mm_and_ps( up, down ) ) ) << i;
        }
        return found;
#elif defined( VECMATH_HAS_NEON )
        const uint32      bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t  bit     = vld1q_u32( bits );
        const float32x4_t bottom = vdupq_n_f32( least ), top = vdupq_n_f32( most );
        uint32            found = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          const uint32x4_t up   = vcgeq_f32( vld1q_f32( high + i ), bottom );
          const uint32x4_t down = vcleq_f32( vld1q_f32( low + i ), top );
          found |= vaddvq_u32( vandq_u32( vandq_u32( up, down ), bit ) ) << i;
        }
        return found;
#else
        uint32 found = 0;
        for( uint32 i = 0; i < 16; ++i ) {
          found |= ( uint32( high[i] >= least ) & uint32( low[i] <= most ) ) << i;
        }
        return found;
#endif
      }

#if defined( VECMATH_HAS_SSE2 )
      // The keys of four entries.
      template <class T> inline __m128 keys_of_4( const T *e ) {
        if constexpr( sizeof( T ) == sizeof( fp32 ) ) {
          return _mm_loadu_ps( reinterpret_cast<const fp32 *>( e ) );
        } else {
          const __m128 a = _mm_load_ss( reinterpret_cast<const fp32 *>( e ) );
          const __m128 b = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 1 ) );
          const __m128 c = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 2 ) );
          const __m128 d = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 3 ) );
          return _mm_movelh_ps( _mm_unpacklo_ps( a, b ), _mm_unpacklo_ps( c, d ) );
        }
      }
#endif

      // A bit for each of 64 entries with a key from least to most.
      template <class T> inline uint64 keys_between( const T *entries, fp32 least, fp32 most ) {
        uint64 found = 0;
        if constexpr( sizeof( T ) == sizeof( fp32 ) ) { // the keys lie together
          const fp32 *keys = reinterpret_cast<const fp32 *>( entries );
          for( uint32 i = 0; i < 64; i += 16 ) {
            found |= uint64( between_16( keys + i, least, keys + i, most ) ) << i;
          }
        } else {
#if defined( VECMATH_HAS_SSE2 )
          const __m128 bottom = _mm_set1_ps( least ), top = _mm_set1_ps( most );
          for( uint32 i = 0; i < 64; i += 4 ) {
            const __m128 keys = keys_of_4( entries + i );
            const __m128 is = _mm_and_ps( _mm_cmpge_ps( keys, bottom ), _mm_cmple_ps( keys, top ) );
            found |= uint64( _mm_movemask_ps( is ) ) << i;
          }
#else
          for( uint32 i = 0; i < 64; ++i ) {
            const fp32 key = key_of( entries[i] );
            found |= uint64( uint32( key >= least ) & uint32( key <= most ) ) << i;
          }
#endif
        }
        return found;
      }

      // The range of n entries' keys. Four at a time, as one running range would make each key wait
      // for the one before.
      template <class T> inline key_range range_of( const T *entries, usize n ) {
        key_range r[4] = { no_keys, no_keys, no_keys, no_keys };
        usize     i    = 0;
#if defined( VECMATH_HAS_SSE2 )
        __m128 low = _mm_set1_ps( INFINITY ), high = _mm_set1_ps( -INFINITY );
        for( ; i + 4 <= n; i += 4 ) {
          const __m128 keys = keys_of_4( entries + i );
          low               = _mm_min_ps( keys, low ); // the second one when a key is NaN
          high              = _mm_max_ps( keys, high );
        }
        alignas( 16 ) fp32 smallest[4], largest[4];
        _mm_store_ps( smallest, low );
        _mm_store_ps( largest, high );
        for( uint32 k = 0; k < 4; ++k ) {
          r[k] = key_range{ smallest[k], largest[k] };
        }
#else
        for( ; i + 4 <= n; i += 4 ) {
          for( uint32 k = 0; k < 4; ++k ) {
            r[k] = with_key( r[k], key_of( entries[i + k] ) );
          }
        }
#endif
        for( ; i < n; ++i ) {
          r[0] = with_key( r[0], key_of( entries[i] ) );
        }
        return both_ranges( both_ranges( r[0], r[1] ), both_ranges( r[2], r[3] ) );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
