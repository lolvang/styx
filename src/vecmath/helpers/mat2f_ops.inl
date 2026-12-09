#pragma once

// The operations of a whole mat2f in one register, used by sse/mat2f_sse.inl and avx/mat2f_avx.inl
// (namespace styx::helpers, not part of the API). m is a whole mat2f, [ m00 m01 m10 m11 ]. Fused
// with FMA where the level has it, as the scalar version on an FMA build.

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // Row n of m as a vec2f's register, [ mn0 mn1 0 0 ].
    inline __m128 m2f_row( const __m128 &m, uint32 n ) {
      __m128 zero = _mm_setzero_ps();
      return n == 0 ? _mm_movelh_ps( m, zero ) : _mm_movehl_ps( zero, m );
    }

    // Row n of the matrix whose elements are a, [ mn0 mn1 0 0 ], by an 8-byte load (a load port,
    // not a shuffle).
    inline __m128 m2f_row_load( const fp32 *a, uint32 n ) {
      return _mm_castpd_ps( _mm_load_sd( (const double *)( a + 2 * n ) ) );
    }

    // m00 m11 - m01 m10 in lane 0, as the scalar version.
    inline __m128 m2f_det( const __m128 &m ) {
      __m128 ms = _mm_shuffle_ps( m, m, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ m11 m10 m01 m00 ]
      __m128 p  = _mm_mul_ps( m, ms );                               // [ m00 m11, m01 m10, .. ]
      __m128 p1 = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ss( m, ms, p1 );
#else
      return _mm_sub_ss( p, p1 );
#endif
    }

    // a * b: element ( i, j ) is a[i][0] b[0][j] + a[i][1] b[1][j], as in the scalar version
    // (with FMA fmadd( a[i][0], b[0][j], a[i][1] b[1][j] )).
    inline __m128 m2f_product( const __m128 &a, const __m128 &b ) {
      __m128 x0 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ a00 a00 a10 a10 ]
      __m128 x1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 3, 1, 1 ) ); // [ a01 a01 a11 a11 ]
      __m128 b0 = _mm_movelh_ps( b, b );                             // [ b00 b01 b00 b01 ]
      __m128 b1 = _mm_movehl_ps( b, b );                             // [ b10 b11 b10 b11 ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ps( x0, b0, _mm_mul_ps( x1, b1 ) );
#else
      return _mm_add_ps( _mm_mul_ps( x0, b0 ), _mm_mul_ps( x1, b1 ) );
#endif
    }

  } // namespace helpers
} // namespace styx
#endif
