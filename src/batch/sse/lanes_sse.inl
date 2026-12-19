#pragma once

// The batch code's lanes at v1 and v2: 2 doubles in an __m128d (namespace styx::batch::sse, not
// part of the API).

namespace styx {
  namespace batch {
    namespace sse {

      struct lanes {
        static constexpr std::size_t width = 2;
        using reg                          = __m128d;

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
        static STYX_FORCE_INLINE reg  indices( std::size_t i, std::size_t e ) {
          return _mm_setr_pd( fp64( i ), fp64( i + 1 < e ? i + 1 : i ) );
        }


        // Points i and i + 1 of an array of vec3 (halves [ x y ] [ z 0 ]) as x, y and z; past e,
        // point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, std::size_t i, std::size_t e, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1 < e ? i + 1 : i];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        // Points i and i + 1, both there (no clamp).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, std::size_t i, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, std::size_t stride, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[idx[0]];
          const vec3 &p1 = p[idx[stride]];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }
        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, std::size_t count, const reg &x, const reg &y, const reg &z
        ) {
          const __m128d w = _mm_setzero_pd();
          out[0].h[0]     = _mm_unpacklo_pd( x, y );
          out[0].h[1]     = _mm_unpacklo_pd( z, w );
          if( count > 1 ) {
            out[1].h[0] = _mm_unpackhi_pd( x, y );
            out[1].h[1] = _mm_unpackhi_pd( z, w );
          }
        }
        static STYX_FORCE_INLINE void store( fp64 *out, std::size_t count, const reg &a ) {
          if( count == 2 ) {
            _mm_storeu_pd( out, a );
          } else {
            _mm_store_sd( out, a );
          }
        }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, std::size_t stride, std::size_t i, std::size_t e, reg &x, reg &y, reg &z
        ) {
          const fp64   *p0 = p + i * stride;
          const fp64   *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const __m128d a = _mm_loadu_pd( p0 ), b = _mm_loadu_pd( p1 );
          x = _mm_unpacklo_pd( a, b );
          y = _mm_unpackhi_pd( a, b );
          z = _mm_setr_pd( p0[2], p1[2] );
        }
        static STYX_FORCE_INLINE void store_u32( uint32 *out, std::size_t count, const reg &a ) {
          const __m128i v = _mm_cvttpd_epi32( a );
          out[0]          = uint32( _mm_cvtsi128_si32( v ) );
          if( count > 1 ) {
            out[1] = uint32( _mm_cvtsi128_si32( _mm_srli_si128( v, 4 ) ) );
          }
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return _mm_loadu_pd( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, std::size_t i, std::size_t e ) {
          if( i + 2 <= e ) {
            return _mm_loadu_pd( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return _mm_cvtps_pd( _mm_castsi128_ps( _mm_loadl_epi64( (const __m128i *)a ) ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, std::size_t i, std::size_t e ) {
          if( i + 2 <= e ) {
            return loadu( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
      };
    } // namespace sse

    namespace helpers {
      using lanes = sse::lanes;
    } // namespace helpers
  } // namespace batch
} // namespace styx
