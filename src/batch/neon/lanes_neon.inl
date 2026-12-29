#pragma once

// The batch code's lanes on ARM64 NEON: 2 doubles in a float64x2_t (namespace styx::batch::neon,
// not part of the API).

namespace styx {
  namespace batch {
    namespace neon {

      struct lanes {
        static constexpr usize width = 2;
        using reg                    = float64x2_t;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) { return vaddq_f64( a, b ); }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) { return vsubq_f64( a, b ); }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return vmaxnmq_f64( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return vminnmq_f64( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) { return vmulq_f64( a, b ); }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) { return vdivq_f64( a, b ); }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return vsqrtq_f64( a ); }
        static STYX_FORCE_INLINE reg zero() { return vdupq_n_f64( 0.0 ); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return vdupq_n_f64( a ); }

        // a * b + c and a * b - c, fused with VECMATH_HAS_FMA as vecmath's formulas are.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
          return vfmaq_f64( c, a, b );
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
          return vfmaq_f64( vnegq_f64( c ), a, b );
        }

        using mask = uint64x2_t;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) { return vcgtq_f64( a, b ); }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) { return vcltq_f64( a, b ); }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) { return vceqq_f64( a, b ); }
        static STYX_FORCE_INLINE reg  hmax( const reg &a ) { return vpmaxnmq_f64( a, a ); }
        static STYX_FORCE_INLINE reg  hmin( const reg &a ) { return vpminnmq_f64( a, a ); }
        static STYX_FORCE_INLINE fp64 first( const reg &a ) { return vgetq_lane_f64( a, 0 ); }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( ( vgetq_lane_u64( m, 0 ) & 1u ) | ( vgetq_lane_u64( m, 1 ) & 2u ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) {
          return vmaxvq_u32( vreinterpretq_u32_u64( m ) ) != 0;
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return vbslq_f64( m, a, b );
        }
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) { vst1q_f64( out, a ); }
        static STYX_FORCE_INLINE reg  indices( usize i, usize e ) {
          const fp64 v[2] = { fp64( i ), fp64( i + 1 < e ? i + 1 : i ) };
          return vld1q_f64( v );
        }

        // Points i and i + 1 of an array of vec3 (halves [ x y ] [ z 0 ]) as x, y and z; past e,
        // point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1 < e ? i + 1 : i];
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        // Points i and i + 1, both there (no clamp).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1];
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, reg &x, reg &y, reg &z
        ) {
          const float32x4_t t = vzip1q_f32( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          x                   = vcvt_f64_f32( vget_low_f32( t ) );
          y                   = vcvt_f64_f32( vget_high_f32( t ) );
          z                   = vcvt_f64_f32( vget_low_f32( vzip2q_f32( p0.s, p1.s ) ) );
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
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const float64x2_t w = vdupq_n_f64( 0.0 );
          out[0].h[0]         = vzip1q_f64( x, y );
          out[0].h[1]         = vzip1q_f64( z, w );
          if( count > 1 ) {
            out[1].h[0] = vzip2q_f64( x, y );
            out[1].h[1] = vzip2q_f64( z, w );
          }
        }

        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 2 ) {
            vst1q_f64( out, a );
          } else {
            out[0] = vgetq_lane_f64( a, 0 );
          }
        }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64       *p0 = p + i * stride;
          const fp64       *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const float64x2_t a = vld1q_f64( p0 ), b = vld1q_f64( p1 );
          x = vzip1q_f64( a, b );
          y = vzip2q_f64( a, b );
          const fp64 zv[2] = { p0[2], p1[2] };
          z                = vld1q_f64( zv );
        }

        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const uint64x2_t v = vcvtq_u64_f64( a );
          out[0]             = uint32( vgetq_lane_u64( v, 0 ) );
          if( count > 1 ) {
            out[1] = uint32( vgetq_lane_u64( v, 1 ) );
          }
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return vld1q_f64( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return vld1q_f64( a + i );
          }
          return vdupq_n_f64( a[i] );
        }

        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return vcvt_f64_f32( vld1_f32( a ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return loadu( a + i );
          }
          return vdupq_n_f64( fp64( a[i] ) );
        }
      };

      // fp32 lanes: 4 floats in a float32x4_t, for scans that compute in fp32.
      struct lanes_f {
        static constexpr usize width = 4;
        using reg                    = float32x4_t;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return vdupq_n_f32( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) { return vaddq_f32( a, b ); }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) { return vmulq_f32( a, b ); }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return vmaxnmq_f32( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          static constexpr uint32_t w[4] = { 1, 2, 4, 8 };
          return vaddvq_u32( vandq_u32( vcgeq_f32( a, b ), vld1q_u32( w ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) { return vmaxnmvq_f32( a ); }

        using mask = uint32x4_t;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) { return vcgtq_f32( a, b ); }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) { return vceqq_f32( a, b ); }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return vbslq_f32( m, a, b );
        }
        static STYX_FORCE_INLINE reg  emin( const reg &a, const reg &b ) {
          return vminnmq_f32( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) { return vminnmvq_f32( a ); }
        static STYX_FORCE_INLINE reg  iota() {
          static constexpr fp32 v[4] = { 0.0f, 1.0f, 2.0f, 3.0f };
          return vld1q_f32( v );
        }
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          const fp32 v[4] = {
            fp32( i ), fp32( i + 1 < e ? i + 1 : i ), fp32( i + 2 < e ? i + 2 : i ),
            fp32( i + 3 < e ? i + 3 : i )
          };
          return vld1q_f32( v );
        }
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return vld1q_f32( a ); }
        // Values i to i + 3; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return vld1q_f32( a + i );
          }
          const fp32 v[4] = {
            a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i + 3 < e ? i + 3 : i]
          };
          return vld1q_f32( v );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return vcvt_high_f32_f64( vcvt_f32_f64( vld1q_f64( a ) ), vld1q_f64( a + 2 ) );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          const fp32 v[4] = {
            fp32( a[i] ), fp32( a[i + 1 < e ? i + 1 : i] ), fp32( a[i + 2 < e ? i + 2 : i] ),
            fp32( a[i + 3 < e ? i + 3 : i] )
          };
          return vld1q_f32( v );
        }
      };
    } // namespace neon

    namespace helpers {
      using lanes   = neon::lanes;
      using lanes_f = neon::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
