#pragma once

// Internal helpers of sse/mat3f_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN
    // for negative or infinite elements, so it is cleared to +0. Lanes below: x is [ x0 x1 x2 .. ],
    // row k of b is b[k] = [ bk0 bk1 bk2 0 ].
    inline __m128 mat3f_row( const __m128 &x, const mat3f &b ) {
      __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
      __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
      __m128 x2 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ x2 x2 x2 x2 ]
#if defined( VECMATH_HAS_FMA )
      __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
      sum        = _mm_fmadd_ps( x2, b._r[2].s, sum );
#else
      __m128 sum = _mm_mul_ps( x0, b._r[0].s );                    // x0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x1, b._r[1].s ) ); // + x1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
      __m128 mask = helpers::mask_xyz_ps();
      return _mm_and_ps( sum, mask ); // w = +0
    }

  } // namespace sse
} // namespace styx
