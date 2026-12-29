#pragma once

// The batch code's lanes at the avx level and up: 4 doubles in an __m256d (namespace
// styx::batch::avx, not part of the API).

namespace styx {
  namespace batch {
    namespace avx {

      struct lanes {
        static constexpr usize width = 4;
        using reg                    = __m256d;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm256_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) {
          return _mm256_sub_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm256_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm256_min_pd( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm256_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) {
          return _mm256_div_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return _mm256_sqrt_pd( a ); }
        static STYX_FORCE_INLINE reg zero() { return _mm256_setzero_pd(); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return _mm256_set1_pd( a ); }

        // a * b + c and a * b - c, fused with VECMATH_HAS_FMA as vecmath's scalar formulas are.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
#if defined( VECMATH_HAS_FMA )
          return _mm256_fmadd_pd( a, b, c );
#else
          return _mm256_add_pd( _mm256_mul_pd( a, b ), c );
#endif
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
#if defined( VECMATH_HAS_FMA )
          return _mm256_fmsub_pd( a, b, c );
#else
          return _mm256_sub_pd( _mm256_mul_pd( a, b ), c );
#endif
        }

        // The largest and smallest lane, in every lane.
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          const __m256d t = _mm256_max_pd( a, _mm256_permute2f128_pd( a, a, 1 ) );
          return _mm256_max_pd( t, _mm256_permute_pd( t, 0x5 ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          const __m256d t = _mm256_min_pd( a, _mm256_permute2f128_pd( a, a, 1 ) );
          return _mm256_min_pd( t, _mm256_permute_pd( t, 0x5 ) );
        }
        static STYX_FORCE_INLINE fp64 first( const reg &a ) { return _mm256_cvtsd_f64( a ); }

        // Lane masks: all bits set where a > b (a < b), compared ordered (false with NaN); and
        // per lane, a where the mask is set, else b.
        using mask = __m256d;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_LT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( _mm256_movemask_pd( m ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) { return _mm256_movemask_pd( m ) != 0; }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return _mm256_blendv_pd( b, a, m );
        }

        // Lane j's value into out[j].
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) {
          _mm256_storeu_pd( out, a );
        }

        // The indices of the points load_aos and load take from i, as doubles (exact below 2^53).
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          return _mm256_setr_pd(
            fp64( i ), fp64( i + 1 < e ? i + 1 : i ), fp64( i + 2 < e ? i + 2 : i ),
            fp64( i + 3 < e ? i + 3 : i )
          );
        }


        // Points i to i + 3 of an array of vec3 (each [ x y z 0 ]), transposed into x, y and z;
        // past e, point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const __m256d p0 = p[i].s;
          const __m256d p1 = p[i + 1 < e ? i + 1 : i].s;
          const __m256d p2 = p[i + 2 < e ? i + 2 : i].s;
          const __m256d p3 = p[i + 3 < e ? i + 3 : i].s;
          const __m256d t0 = _mm256_unpacklo_pd( p0, p1 ); // [ x0 x1 z0 z1 ]
          const __m256d t1 = _mm256_unpackhi_pd( p0, p1 ); // [ y0 y1 0 0 ]
          const __m256d t2 = _mm256_unpacklo_pd( p2, p3 ); // [ x2 x3 z2 z3 ]
          const __m256d t3 = _mm256_unpackhi_pd( p2, p3 ); // [ y2 y3 0 0 ]
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }


        // Points i to i + 3, all there (no clamps), transposed as load_aos does.
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const __m256d t0 = _mm256_unpacklo_pd( p[i].s, p[i + 1].s );
          const __m256d t1 = _mm256_unpackhi_pd( p[i].s, p[i + 1].s );
          const __m256d t2 = _mm256_unpacklo_pd( p[i + 2].s, p[i + 3].s );
          const __m256d t3 = _mm256_unpackhi_pd( p[i + 2].s, p[i + 3].s );
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, const vec3f &p2, const vec3f &p3, reg &x, reg &y, reg &z
        ) {
          const __m128 t0 = _mm_unpacklo_ps( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          const __m128 t1 = _mm_unpackhi_ps( p0.s, p1.s ); // [ z0 z1 . . ]
          const __m128 t2 = _mm_unpacklo_ps( p2.s, p3.s );
          const __m128 t3 = _mm_unpackhi_ps( p2.s, p3.s );
          x               = _mm256_cvtps_pd( _mm_movelh_ps( t0, t2 ) );
          y               = _mm256_cvtps_pd( _mm_movehl_ps( t2, t0 ) );
          z               = _mm256_cvtps_pd( _mm_movelh_ps( t1, t3 ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          widen_aos(
            p[i], p[i + 1 < e ? i + 1 : i], p[i + 2 < e ? i + 2 : i], p[i + 3 < e ? i + 3 : i], x,
            y, z
          );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1], p[i + 2], p[i + 3], x, y, z );
        }

        // Points p[idx[0]], p[idx[s]], p[idx[2 s]], p[idx[3 s]] (s = stride), all four, transposed:
        // for padded arrays, no clamps.
        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize stride, reg &x, reg &y, reg &z
        ) {
          const __m256d p0 = p[idx[0]].s;
          const __m256d p1 = p[idx[stride]].s;
          const __m256d p2 = p[idx[2 * stride]].s;
          const __m256d p3 = p[idx[3 * stride]].s;
          const __m256d t0 = _mm256_unpacklo_pd( p0, p1 );
          const __m256d t1 = _mm256_unpackhi_pd( p0, p1 );
          const __m256d t2 = _mm256_unpacklo_pd( p2, p3 );
          const __m256d t3 = _mm256_unpackhi_pd( p2, p3 );
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }

        // The first count (1 to 4) lanes of x, y and z as vec3s (w = 0), and of a as doubles.
        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const __m256d w  = _mm256_setzero_pd();
          const __m256d t0 = _mm256_unpacklo_pd( x, y ); // [ x0 y0 x2 y2 ]
          const __m256d t1 = _mm256_unpackhi_pd( x, y ); // [ x1 y1 x3 y3 ]
          const __m256d t2 = _mm256_unpacklo_pd( z, w ); // [ z0 0 z2 0 ]
          const __m256d t3 = _mm256_unpackhi_pd( z, w ); // [ z1 0 z3 0 ]
          out[0].s         = _mm256_permute2f128_pd( t0, t2, 0x20 );
          if( count > 1 ) {
            out[1].s = _mm256_permute2f128_pd( t1, t3, 0x20 );
          }
          if( count > 2 ) {
            out[2].s = _mm256_permute2f128_pd( t0, t2, 0x31 );
          }
          if( count > 3 ) {
            out[3].s = _mm256_permute2f128_pd( t1, t3, 0x31 );
          }
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 4 ) {
            _mm256_storeu_pd( out, a );
            return;
          }
          // Lane by lane (a loop over a temporary became a call to memcpy).
          const __m128d lo = _mm256_castpd256_pd128( a );
          _mm_store_sd( out, lo );
          if( count > 1 ) {
            _mm_storeh_pd( out + 1, lo );
          }
          if( count > 2 ) {
            _mm_store_sd( out + 2, _mm256_extractf128_pd( a, 1 ) );
          }
        }

        // Points i to i + 3 of records stride doubles apart, each starting with x, y and z (stride
        // 4 for vec3s), transposed; past e, point i again.
        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64   *p0 = p + i * stride;
          const fp64   *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const fp64   *p2 = p + ( i + 2 < e ? i + 2 : i ) * stride;
          const fp64   *p3 = p + ( i + 3 < e ? i + 3 : i ) * stride;
          const __m256d a  = _mm256_insertf128_pd(
            _mm256_castpd128_pd256( _mm_loadu_pd( p0 ) ), _mm_loadu_pd( p2 ), 1
          ); // [ x0 y0 x2 y2 ]
          const __m256d b = _mm256_insertf128_pd(
            _mm256_castpd128_pd256( _mm_loadu_pd( p1 ) ), _mm_loadu_pd( p3 ), 1
          ); // [ x1 y1 x3 y3 ]
          x = _mm256_unpacklo_pd( a, b );
          y = _mm256_unpackhi_pd( a, b );
          z = _mm256_setr_pd( p0[2], p1[2], p2[2], p3[2] );
        }

        // The first count (1 to 4) lanes, whole numbers below 2^31, as uint32s.
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const __m128i v = _mm256_cvttpd_epi32( a );
          if( count == 4 ) {
            _mm_storeu_si128( reinterpret_cast<__m128i *>( out ), v );
            return;
          }
          out[0] = uint32( _mm_cvtsi128_si32( v ) );
          if( count > 1 ) {
            out[1] = uint32( _mm_extract_epi32( v, 1 ) );
          }
          if( count > 2 ) {
            out[2] = uint32( _mm_extract_epi32( v, 2 ) );
          }
        }

        // Values i to i + 3 of an array; past e, value i again.
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return _mm256_loadu_pd( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return _mm256_loadu_pd( a + i );
          }
          return _mm256_setr_pd( a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i] );
        }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return _mm256_cvtps_pd( _mm_loadu_ps( a ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          return _mm256_setr_pd( a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i] );
        }
      };
      // fp32 lanes: 8 floats in an __m256, for scans that compute in fp32 (the float-shapes
      // plan's mixed precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 8;
        using reg                    = __m256;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return _mm256_set1_ps( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm256_add_ps( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm256_mul_ps( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm256_max_ps( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          return uint32( _mm256_movemask_ps( _mm256_cmp_ps( a, b, _CMP_GE_OQ ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) {
          __m128 m = _mm_max_ps( _mm256_castps256_ps128( a ), _mm256_extractf128_ps( a, 1 ) );
          m        = _mm_max_ps( m, _mm_movehl_ps( m, m ) );
          m        = _mm_max_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        // For the one-pass fp32 scan: masks, select, the smallest, lane indices as floats.
        using mask = __m256;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm256_cmp_ps( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm256_cmp_ps( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return _mm256_blendv_ps( b, a, m );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm256_min_ps( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) {
          __m128 m = _mm_min_ps( _mm256_castps256_ps128( a ), _mm256_extractf128_ps( a, 1 ) );
          m        = _mm_min_ps( m, _mm_movehl_ps( m, m ) );
          m        = _mm_min_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        static STYX_FORCE_INLINE reg iota() { return _mm256_setr_ps( 0, 1, 2, 3, 4, 5, 6, 7 ); }
        // Lanes i to i + 7 as floats; past e, i.
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = fp32( i + k < e ? i + k : i );
          }
          return _mm256_load_ps( v );
        }
        // Values i to i + 7, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return _mm256_loadu_ps( a ); }
        // Values i to i + 7; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 8 <= e ) {
            return _mm256_loadu_ps( a + i );
          }
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = a[i + k < e ? i + k : i];
          }
          return _mm256_load_ps( v );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return _mm256_set_m128(
            _mm256_cvtpd_ps( _mm256_loadu_pd( a + 4 ) ), _mm256_cvtpd_ps( _mm256_loadu_pd( a ) )
          );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 8 <= e ) {
            return loadu( a + i );
          }
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = fp32( a[i + k < e ? i + k : i] );
          }
          return _mm256_load_ps( v );
        }
      };
    } // namespace avx

    namespace helpers {
      using lanes   = avx::lanes;
      using lanes_f = avx::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
