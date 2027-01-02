#pragma once

// The level's lanes, which the algorithms in helpers/ are written over: the avx code from the avx
// level, the sse code at v1 and v2, else the scalar code. Each file is included once (the single
// header keeps only the first include of a file).

#if defined( VECMATH_HAS_AVX )
#include "../avx/lanes_avx.inl"
#else
#if defined( VECMATH_HAS_SSE2 )
#include "../sse/lanes_sse.inl"
#else
#if defined( VECMATH_HAS_NEON )
#include "../neon/lanes_neon.inl"
#else
#include "../scalar/lanes_scalar.inl"
#endif
#endif
#endif

// At AVX-512 also the wide lanes, for the scans that use them.
#if defined( VECMATH_HAS_AVX512 )
#include "../avx512/lanes_avx512.inl"
#endif

namespace styx {
  namespace batch {
    namespace helpers {
      // Vectors in lanes: one vector in every lane, or a point in each. The formulas are vecmath's:
      // dot is fmadd( ax, bx, ay by ) + az bz, each element of cross fmsub( a, b, c d ), fused with
      // VECMATH_HAS_FMA. Passed by value, MSVC keeps one register more free in the scans.
      struct lanes3 {
        lanes::reg x, y, z;
      };
      STYX_FORCE_INLINE lanes3 spread( const vec3 &v ) {
        return lanes3{ lanes::set1( v.x ), lanes::set1( v.y ), lanes::set1( v.z ) };
      }
      STYX_FORCE_INLINE lanes3 sub_lanes( lanes3 a, lanes3 b ) {
        return lanes3{ lanes::sub( a.x, b.x ), lanes::sub( a.y, b.y ), lanes::sub( a.z, b.z ) };
      }
      STYX_FORCE_INLINE lanes3 mul_lanes( lanes3 a, lanes::reg s ) {
        return lanes3{ lanes::mul( a.x, s ), lanes::mul( a.y, s ), lanes::mul( a.z, s ) };
      }
      STYX_FORCE_INLINE lanes::reg dot_lanes( lanes3 a, lanes3 b ) {
        return lanes::add(
          lanes::fmadd( a.x, b.x, lanes::mul( a.y, b.y ) ), lanes::mul( a.z, b.z )
        );
      }
      STYX_FORCE_INLINE lanes3 cross_lanes( lanes3 a, lanes3 b ) {
        return lanes3{
          lanes::fmsub( a.y, b.z, lanes::mul( a.z, b.y ) ),
          lanes::fmsub( a.z, b.x, lanes::mul( a.x, b.z ) ),
          lanes::fmsub( a.x, b.y, lanes::mul( a.y, b.x ) )
        };
      }
      STYX_FORCE_INLINE lanes::reg abs_lanes( lanes::reg h ) {
        return lanes::emax( h, lanes::sub( lanes::zero(), h ) );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
