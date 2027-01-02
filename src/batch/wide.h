#pragma once

#include "../helpers/compiler.inl"
#include "../vecmath/vecmath.h"

// Doubles in lanes (namespace styx::batch::wide), for kernels that work on 4 or 8 things at once
// and are written once over the lane type F: f64x4 at every level, and f64x8 at v4. The solvers of
// physics are written this way.
//
// What a lane type gives, all of it lane by lane:
//
//   + - * /, root( a ), size_of( a )     size_of is the absolute value
//   lower( a, b ), higher( a, b )        b where they are equal or either is NaN
//   mul_add( a, b, c )                   a b + c, fused with VECMATH_HAS_FMA
//   mul_take( a, b, c )                  c - a b, likewise
//   above( a, b )                        a mask, set where a > b
//   both, either, only_not( m, n )       masks: only_not is m and not n
//   bits_of( m )                         the mask's lanes as bits, lane 0 lowest
//   pick( m, a, b ), only( m, a )        a where set, else b, or 0
//   take4, give4                         F::width runs of four doubles to four Fs, and back
//
// f64x4 also has take_run( p ), four doubles in a row, and total_of( a ), the sum of its lanes.

#if defined( VECMATH_HAS_AVX )
#include "avx/f64x4_avx.inl"
#else
#if defined( VECMATH_HAS_SSE2 )
#include "sse/f64x4_sse.inl"
#else
#if defined( VECMATH_HAS_NEON )
#include "neon/f64x4_neon.inl"
#else
#include "scalar/f64x4_scalar.inl"
#endif
#endif
#endif

#if defined( VECMATH_HAS_AVX512 )
#include "avx512/f64x8_avx512.inl"
#endif

namespace styx {
  namespace batch {
    namespace wide {
      // One lane read or written: for building the lanes and storing them back, not in the loops.
      template <class F> inline fp64 lane( const F &a, uint32 i ) {
        return reinterpret_cast<const fp64 *>( &a )[i];
      }
      template <class F> inline void set_lane( F &a, uint32 i, fp64 x ) {
        reinterpret_cast<fp64 *>( &a )[i] = x;
      }

      // ---- Vectors in lanes ----

      template <class F> struct vec3x {
        F x, y, z;
      };

      template <class F>
      STYX_FORCE_INLINE vec3x<F> operator+( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{ a.x + b.x, a.y + b.y, a.z + b.z };
      }
      template <class F>
      STYX_FORCE_INLINE vec3x<F> operator-( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{ a.x - b.x, a.y - b.y, a.z - b.z };
      }
      template <class F> STYX_FORCE_INLINE vec3x<F> operator*( const vec3x<F> &a, const F &s ) {
        return vec3x<F>{ a.x * s, a.y * s, a.z * s };
      }
      template <class F> STYX_FORCE_INLINE F dot( const vec3x<F> &a, const vec3x<F> &b ) {
        return mul_add( a.x, b.x, mul_add( a.y, b.y, a.z * b.z ) );
      }
      template <class F> STYX_FORCE_INLINE vec3x<F> cross( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{
          mul_take( a.z, b.y, a.y * b.z ), mul_take( a.x, b.z, a.z * b.x ),
          mul_take( a.y, b.x, a.x * b.y )
        };
      }
      // c + a s and c - a s
      template <class F>
      STYX_FORCE_INLINE vec3x<F> mul_add( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
        return vec3x<F>{ mul_add( a.x, s, c.x ), mul_add( a.y, s, c.y ), mul_add( a.z, s, c.z ) };
      }
      template <class F>
      STYX_FORCE_INLINE vec3x<F> mul_take( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
        return vec3x<F>{
          mul_take( a.x, s, c.x ), mul_take( a.y, s, c.y ), mul_take( a.z, s, c.z )
        };
      }

      template <class F> STYX_FORCE_INLINE vec3x<F> take_vec3( const vec3 *const *p ) {
        const fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<const fp64 *>( p[i] );
        }
        vec3x<F> r;
        F        w;
        take4( at, r.x, r.y, r.z, w );
        return r;
      }
      template <class F> STYX_FORCE_INLINE void give_vec3( vec3 *const *p, const vec3x<F> &a ) {
        fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<fp64 *>( p[i] );
        }
        give4( at, a.x, a.y, a.z, F( 0.0 ) );
      }

      // F::width of them in a row.
      template <class F> STYX_FORCE_INLINE vec3x<F> take_row( const vec3 *v ) {
        const vec3 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = v + i;
        }
        return take_vec3<F>( at );
      }

      template <class F> struct quatx {
        F x, y, z, w;
      };

      template <class F> STYX_FORCE_INLINE quatx<F> take_quat( const quat *const *p ) {
        const fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<const fp64 *>( p[i] );
        }
        quatx<F> r;
        take4( at, r.x, r.y, r.z, r.w );
        return r;
      }

      // v turned back by the unit quaternion q.
      template <class F>
      STYX_FORCE_INLINE vec3x<F> rotate_back( const vec3x<F> &v, const quatx<F> &q ) {
        // v + 2 w ( v x u ) + 2 u x ( u x v ), with t = 2 ( v x u )
        const vec3x<F> u = { q.x, q.y, q.z };
        const vec3x<F> c = cross( v, u );
        const vec3x<F> t = c + c;
        return mul_add( t, q.w, v ) + cross( t, u );
      }

      // 1 / a where a is above 0, else 0.
      template <class F> STYX_FORCE_INLINE F inverse_or_0( const F &a ) {
        const typename F::mask some = above( a, F( 0.0 ) );
        return only( some, F( 1.0 ) / pick( some, a, F( 1.0 ) ) );
      }

      // A symmetric 3 x 3 matrix in lanes.
      template <class F> struct sym3x {
        F xx, xy, xz, yy, yz, zz;
      };

      template <class F> STYX_FORCE_INLINE vec3x<F> mul( const sym3x<F> &m, const vec3x<F> &v ) {
        return vec3x<F>{
          mul_add( m.xx, v.x, mul_add( m.xy, v.y, m.xz * v.z ) ),
          mul_add( m.xy, v.x, mul_add( m.yy, v.y, m.yz * v.z ) ),
          mul_add( m.xz, v.x, mul_add( m.yz, v.y, m.zz * v.z ) )
        };
      }

      static_assert( sizeof( mat3::_r ) == 3 * sizeof( vec3 ), "its rows are read as vec3s" );
      template <class F> STYX_FORCE_INLINE sym3x<F> take_sym3( const mat3 *const *m ) {
        const vec3 *rows[3][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          for( int k = 0; k < 3; ++k ) {
            rows[k][i] = reinterpret_cast<const vec3 *>( m[i] ) + k;
          }
        }
        const vec3x<F> x = take_vec3<F>( rows[0] ), y = take_vec3<F>( rows[1] );
        const vec3x<F> z = take_vec3<F>( rows[2] );
        return sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
