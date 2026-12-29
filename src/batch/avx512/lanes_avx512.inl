#pragma once

// Wide lanes at AVX-512: 8 doubles in an __m512d (namespace styx::batch::avx512, not part of the
// API), for the scans where the full register pays: furthest_along on vec3s, whose transpose
// takes as many two-register permutes per 8 points as the avx one takes shuffles per 4. Only
// what that scan needs.

namespace styx {
  namespace batch {
    namespace avx512 {

      struct wide_lanes {
        static constexpr usize width = 8;
        using reg                    = __m512d;
        using mask                   = __mmask8;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm512_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm512_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm512_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm512_min_pd( a, b );
        }
        static STYX_FORCE_INLINE reg  set1( fp64 a ) { return _mm512_set1_pd( a ); }
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm512_cmp_pd_mask( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm512_cmp_pd_mask( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE reg select( mask m, const reg &a, const reg &b ) {
          return _mm512_mask_blend_pd( m, b, a );
        }
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          return set1( _mm512_reduce_max_pd( a ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          return set1( _mm512_reduce_min_pd( a ) );
        }
        static STYX_FORCE_INLINE fp64   first( const reg &a ) { return _mm512_cvtsd_f64( a ); }
        static STYX_FORCE_INLINE uint32 bits( mask m ) { return uint32( m ); }

        // The indices i to i + 7 as doubles, past e i again.
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          const reg at =
            _mm512_add_pd( set1( fp64( i ) ), _mm512_setr_pd( 0, 1, 2, 3, 4, 5, 6, 7 ) );
          const mask past = _mm512_cmp_pd_mask( at, set1( fp64( e ) ), _CMP_GE_OQ );
          return _mm512_mask_blend_pd( past, at, set1( fp64( i ) ) );
        }

        // Points two a register ([ x0 y0 z0 0 x1 y1 z1 0 ] and so on) into x, y and z: two
        // permutes per pair of registers, then 128-bit block shuffles.
        static STYX_FORCE_INLINE void transpose(
          const reg &q0, const reg &q1, const reg &q2, const reg &q3, reg &x, reg &y, reg &z
        ) {
          const __m512i ixy = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
          const __m512i iz  = _mm512_setr_epi64( 2, 6, 10, 14, 2, 6, 10, 14 );
          const reg     u   = _mm512_permutex2var_pd( q0, ixy, q1 ); // [ x0-3 y0-3 ]
          const reg     v   = _mm512_permutex2var_pd( q0, iz, q1 );  // [ z0-3 z0-3 ]
          const reg     u2  = _mm512_permutex2var_pd( q2, ixy, q3 ); // [ x4-7 y4-7 ]
          const reg     v2  = _mm512_permutex2var_pd( q2, iz, q3 );
          x                 = _mm512_shuffle_f64x2( u, u2, 0x44 );
          y                 = _mm512_shuffle_f64x2( u, u2, 0xEE );
          z                 = _mm512_shuffle_f64x2( v, v2, 0x44 );
        }

        static STYX_FORCE_INLINE reg two( const vec3 &a, const vec3 &b ) {
          return _mm512_insertf64x4( _mm512_castpd256_pd512( a.s ), b.s, 1 );
        }

        // Points i to i + 7 of an array of vec3, past e point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          usize k[8];
          for( usize j = 0; j < 8; ++j ) {
            k[j] = i + j < e ? i + j : i;
          }
          transpose(
            two( p[k[0]], p[k[1]] ), two( p[k[2]], p[k[3]] ), two( p[k[4]], p[k[5]] ),
            two( p[k[6]], p[k[7]] ), x, y, z
          );
        }

        // Points i to i + 7, all there (no clamps).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const fp64 *f = &p[i].x;
          transpose(
            _mm512_loadu_pd( f ), _mm512_loadu_pd( f + 8 ), _mm512_loadu_pd( f + 16 ),
            _mm512_loadu_pd( f + 24 ), x, y, z
          );
        }

        // The same of vec3f, widened two points a register and then transposed.
        static STYX_FORCE_INLINE reg two( const vec3f &a, const vec3f &b ) {
          return _mm512_cvtps_pd( _mm256_insertf128_ps( _mm256_castps128_ps256( a.s ), b.s, 1 ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          usize k[8];
          for( usize j = 0; j < 8; ++j ) {
            k[j] = i + j < e ? i + j : i;
          }
          transpose(
            two( p[k[0]], p[k[1]] ), two( p[k[2]], p[k[3]] ), two( p[k[4]], p[k[5]] ),
            two( p[k[6]], p[k[7]] ), x, y, z
          );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          const fp32 *f = &p[i].x;
          transpose(
            _mm512_cvtps_pd( _mm256_loadu_ps( f ) ), _mm512_cvtps_pd( _mm256_loadu_ps( f + 8 ) ),
            _mm512_cvtps_pd( _mm256_loadu_ps( f + 16 ) ),
            _mm512_cvtps_pd( _mm256_loadu_ps( f + 24 ) ), x, y, z
          );
        }
      };
    } // namespace avx512

    namespace helpers {
      using avx512::wide_lanes;
    } // namespace helpers
  } // namespace batch
} // namespace styx
