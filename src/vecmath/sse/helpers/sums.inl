#pragma once

// Sums and dot products in lane 0, in the scalar formulas' order (not part of the API): the double
// sums for the sse code of the double types (namespace styx::sse), and the float dot products with
// FMA (namespace styx::fma; only levels with FMA and SSE4).

namespace styx {
  namespace sse {

    // Lane 0: p0 + p1 of p = [ p0 p1 ], the scalar version's sum.
    inline __m128d sum2_sd( const __m128d &p ) { return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); }

    // Lane 0: ( p0 + p1 ) + p2 of lo = [ p0 p1 ], hi = [ p2 .. ], the scalar version's order.
    inline __m128d sum3_sd( const __m128d &lo, const __m128d &hi ) {
      return _mm_add_sd( _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ), hi );
    }

    // Lane 0: ( ( p0 + p1 ) + p2 ) + p3 of lo = [ p0 p1 ], hi = [ p2 p3 ], the scalar version's
    // order, so dot, len and norm of vec4 and quat are bit for bit the scalar ones.
    inline __m128d sum4_sd( const __m128d &lo, const __m128d &hi ) {
      __m128d s = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
      s         = _mm_add_sd( s, hi );                         // [ ( p0+p1 )+p2 .. ]
      return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) );       // [ ( ( p0+p1 )+p2 )+p3 .. ]
    }

  } // namespace sse

#if defined( VECMATH_HAS_FMA ) && defined( VECMATH_HAS_SSE4 )
  namespace fma {

    // The float types' dot products for the sse code with FMA, in lane 0, fused as the scalar
    // formulas are: each sum of two products as fmadd( a, b, c * d ). Without FMA the sse code
    // computes the same sums unfused. a and b are copied first, as in dot3_sd.

    // fmadd( a0, b0, a1 * b1 ).
    inline __m128 dot2_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                     // [ p0 p1 p2 p3 ]
      return _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
    }

    // fmadd( a0, b0, a1 * b1 ) + a2 * b2.
    inline __m128 dot3_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
      __m128 s = _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
      return _mm_add_ss( s, _mm_movehl_ps( p, p ) );         // [ .. + p2 .. .. .. ]
    }

    // fmadd( a0, b0, a1 * b1 ) + fmadd( a2, b2, a3 * b3 ): the sse sum ( p0 + p1 ) + ( p2 + p3 )
    // with each pair fused.
    inline __m128 dot4_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
      __m128 s = _mm_fmadd_ps( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. a2 b2 + p3 .. ]
      return _mm_add_ss( s, _mm_movehl_ps( s, s ) );         // [ sum .. .. .. ]
    }

  } // namespace fma
#endif
} // namespace styx
