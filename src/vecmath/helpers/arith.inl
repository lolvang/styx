#pragma once

// Multiply-adds on four floats, fused where the level has FMA (namespace styx::helpers, not
// part of the API): used by the sse and the avx code.

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // a * b + c, a * b - c and c - a * b on four floats: fused with FMA (one rounding), else a
    // product and a sum (two), as fmadd, fmsub and fnmadd.
    inline __m128 mul_add_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ps( a, b, c );
#else
      return _mm_add_ps( _mm_mul_ps( a, b ), c );
#endif
    }

    inline __m128 mul_sub_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ps( a, b, c );
#else
      return _mm_sub_ps( _mm_mul_ps( a, b ), c );
#endif
    }

    inline __m128 neg_mul_add_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fnmadd_ps( a, b, c );
#else
      return _mm_sub_ps( c, _mm_mul_ps( a, b ) );
#endif
    }

  } // namespace helpers
} // namespace styx
#endif
