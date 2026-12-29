#pragma once

// The batch code's lanes at v1 and v2: 2 doubles in an __m128d (namespace styx::batch::sse, not
// part of the API).

namespace styx {
  namespace batch {
    namespace sse {

      struct lanes {
        static constexpr usize width = 2;
        using reg                    = __m128d;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) {
          return _mm_sub_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm_min_pd( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) {
          return _mm_div_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return _mm_sqrt_pd( a ); }
        static STYX_FORCE_INLINE reg zero() { return _mm_setzero_pd(); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return _mm_set1_pd( a ); }
        // No FMA below v3.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
          return _mm_add_pd( _mm_mul_pd( a, b ), c );
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
          return _mm_sub_pd( _mm_mul_pd( a, b ), c );
        }

        using mask = __m128d;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm_cmpgt_pd( a, b );
        }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) {
          return _mm_cmplt_pd( a, b );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm_cmpeq_pd( a, b );
        }
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          return _mm_max_pd( a, _mm_shuffle_pd( a, a, 1 ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          return _mm_min_pd( a, _mm_shuffle_pd( a, a, 1 ) );
        }
        static STYX_FORCE_INLINE fp64   first( const reg &a ) { return _mm_cvtsd_f64( a ); }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( _mm_movemask_pd( m ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) { return _mm_movemask_pd( m ) != 0; }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return _mm_or_pd( _mm_and_pd( m, a ), _mm_andnot_pd( m, b ) ); // no blendv before SSE4.1
        }
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) { _mm_storeu_pd( out, a ); }
        static STYX_FORCE_INLINE reg  indices( usize i, usize e ) {
          return _mm_setr_pd( fp64( i ), fp64( i + 1 < e ? i + 1 : i ) );
        }


        // Points i and i + 1 of an array of vec3 (halves [ x y ] [ z 0 ]) as x, y and z; past e,
        // point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1 < e ? i + 1 : i];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        // Points i and i + 1, both there (no clamp).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, reg &x, reg &y, reg &z
        ) {
          const __m128 t = _mm_unpacklo_ps( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          x              = _mm_cvtps_pd( t );
          y              = _mm_cvtps_pd( _mm_movehl_ps( t, t ) );
          z              = _mm_cvtps_pd( _mm_unpackhi_ps( p0.s, p1.s ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1 < e ? i + 1 : i], x, y, z );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1], x, y, z );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize stride, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[idx[0]];
          const vec3 &p1 = p[idx[stride]];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }
        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const __m128d w = _mm_setzero_pd();
          out[0].h[0]     = _mm_unpacklo_pd( x, y );
          out[0].h[1]     = _mm_unpacklo_pd( z, w );
          if( count > 1 ) {
            out[1].h[0] = _mm_unpackhi_pd( x, y );
            out[1].h[1] = _mm_unpackhi_pd( z, w );
          }
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 2 ) {
            _mm_storeu_pd( out, a );
          } else {
            _mm_store_sd( out, a );
          }
        }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64   *p0 = p + i * stride;
          const fp64   *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const __m128d a = _mm_loadu_pd( p0 ), b = _mm_loadu_pd( p1 );
          x = _mm_unpacklo_pd( a, b );
          y = _mm_unpackhi_pd( a, b );
          z = _mm_setr_pd( p0[2], p1[2] );
        }
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const __m128i v = _mm_cvttpd_epi32( a );
          out[0]          = uint32( _mm_cvtsi128_si32( v ) );
          if( count > 1 ) {
            out[1] = uint32( _mm_cvtsi128_si32( _mm_srli_si128( v, 4 ) ) );
          }
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return _mm_loadu_pd( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return _mm_loadu_pd( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return _mm_cvtps_pd( _mm_castsi128_ps( _mm_loadl_epi64( (const __m128i *)a ) ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return loadu( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
      };
      // fp32 lanes: 4 floats in an __m128, for scans that compute in fp32 (the float-shapes
      // plan's mixed precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 4;
        using reg                    = __m128;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return _mm_set1_ps( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm_add_ps( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm_mul_ps( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm_max_ps( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          return uint32( _mm_movemask_ps( _mm_cmpge_ps( a, b ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) {
          __m128 m = _mm_max_ps( a, _mm_movehl_ps( a, a ) );
          m        = _mm_max_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        // For the one-pass fp32 scan: masks, select (SSE2 only), the smallest, lane indices.
        using mask = __m128;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm_cmpgt_ps( a, b );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm_cmpeq_ps( a, b );
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return _mm_or_ps( _mm_and_ps( m, a ), _mm_andnot_ps( m, b ) );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm_min_ps( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) {
          __m128 m = _mm_min_ps( a, _mm_movehl_ps( a, a ) );
          m        = _mm_min_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        static STYX_FORCE_INLINE reg iota() { return _mm_setr_ps( 0, 1, 2, 3 ); }
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          return _mm_setr_ps(
            fp32( i ), fp32( i + 1 < e ? i + 1 : i ), fp32( i + 2 < e ? i + 2 : i ),
            fp32( i + 3 < e ? i + 3 : i )
          );
        }
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return _mm_loadu_ps( a ); }
        // Values i to i + 3; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return _mm_loadu_ps( a + i );
          }
          return _mm_setr_ps(
            a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i + 3 < e ? i + 3 : i]
          );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return _mm_movelh_ps(
            _mm_cvtpd_ps( _mm_loadu_pd( a ) ), _mm_cvtpd_ps( _mm_loadu_pd( a + 2 ) )
          );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          return _mm_setr_ps(
            fp32( a[i] ), fp32( a[i + 1 < e ? i + 1 : i] ), fp32( a[i + 2 < e ? i + 2 : i] ),
            fp32( a[i + 3 < e ? i + 3 : i] )
          );
        }
      };
    } // namespace sse

    namespace helpers {
      using lanes   = sse::lanes;
      using lanes_f = sse::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
