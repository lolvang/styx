#pragma once

// Dot products of the float types in lane 0, in the scalar formulas' order (namespace
// styx::helpers, not part of the API): used by the sse and the avx code. With FMA each sum of two
// products is fused as there: fmadd( a, b, c * d ).

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // Lanes 1 and 3 of p in lanes 0 and 2: [ p1 .. p3 .. ].
    inline __m128 odd_ps( const __m128 &p ) {
#if defined( VECMATH_HAS_SSE4 )
      return _mm_movehdup_ps( p );
#else
      return _mm_shuffle_ps( p, p, _MM_SHUFFLE( 3, 3, 1, 1 ) );
#endif
    }

    // Below, a and b are copied first: on the references MSVC loads them again for the FMA.

    // a0 b0 + a1 b1.
    inline __m128 dot2_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y ); // [ p0 p1 p2 p3 ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ss( x, y, odd_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
#else
      return _mm_add_ss( p, odd_ps( p ) ); // [ p0 + p1 .. .. .. ]
#endif
    }

    // ( a0 b0 + a1 b1 ) + a2 b2. Not the sum of four with a zero lane: p2 + 0 turns a -0 p2 into
    // +0.
    inline __m128 dot3_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y ); // [ p0 p1 p2 p3 ]
#if defined( VECMATH_HAS_FMA )
      __m128 s = _mm_fmadd_ss( x, y, odd_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
#else
      __m128 s = _mm_add_ss( p, odd_ps( p ) ); // [ p0 + p1 .. .. .. ]
#endif
      return _mm_add_ss( s, _mm_movehl_ps( p, p ) ); // [ .. + p2 .. .. .. ]
    }

    // ( a0 b0 + a1 b1 ) + ( a2 b2 + a3 b3 ): the order of _mm_dp_ps( .., 0xff ), which is much
    // slower, and whose speed varies from loop to loop.
    inline __m128 dot4_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y ); // [ p0 p1 p2 p3 ]
#if defined( VECMATH_HAS_FMA )
      __m128 s = _mm_fmadd_ps( x, y, odd_ps( p ) ); // [ a0 b0 + p1 .. a2 b2 + p3 .. ]
#else
      __m128 s = _mm_add_ps( p, odd_ps( p ) ); // [ p0 + p1 .. p2 + p3 .. ]
#endif
      return _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ sum .. .. .. ]
    }

    // The square root of lane 0, in all lanes. sqrt_ss before the broadcast: clang turns a
    // broadcast of sqrt_ps into a sqrt of all four lanes after the broadcast, which is slower.
    inline __m128 sqrt_all_ps( const __m128 &v ) {
      __m128 l = _mm_sqrt_ss( v );                              // [ sqrt(v) .. .. .. ]
      return _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    }

  } // namespace helpers
} // namespace styx
#endif
