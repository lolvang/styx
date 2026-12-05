#pragma once

// Internal helpers of sse/mat2f_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // m00 m11 - m01 m10 in lane 0, as the scalar version: fmsub( m00, m11, m01 m10 ).
    inline __m128 mat2f_det( const mat2f &m ) {
      __m128 r0  = m._r[0].s;                                           // [ m00 m01 0 0 ]
      __m128 r1  = m._r[1].s;                                           // [ m10 m11 0 0 ]
      __m128 r1s = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ m11 m10 .. ]
      __m128 p   = _mm_mul_ps( r0, r1s );                               // [ m00 m11  m01 m10 .. ]
      __m128 p1  = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) );   // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ss( r0, r1s, p1 );
#else
      return _mm_sub_ss( p, p1 );
#endif
    }

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] with x = [ x0 x1 .. .. ],
    // each element broadcast and multiplied by a whole row of b, added as in the scalar version
    // (with FMA fmadd( x0, b[0], x1 b[1] )). z and w are x0 0 + x1 0, -0 or NaN for negative or
    // infinite elements, so they are cleared to +0. Lanes below: row k of b is b[k] = [ bk0 bk1 0 0
    // ].
    inline __m128 mat2f_row( const __m128 &x, const mat2f &b ) {
      __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
      __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
#if defined( VECMATH_HAS_FMA )
      __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
#else
      __m128 sum = _mm_add_ps( _mm_mul_ps( x0, b._r[0].s ), _mm_mul_ps( x1, b._r[1].s ) );
#endif
      __m128 mask = helpers::mask_xy_ps();
      return _mm_and_ps( sum, mask ); // [ .. .. 0 0 ]
    }

  } // namespace sse
} // namespace styx
