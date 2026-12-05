#pragma once

#include "lanes.inl"

// Internal helpers of avx/mat2_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // m00 m11 - m01 m10 in lane 0, as the scalar version: fmsub( m00, m11, m01 m10 ).
    inline __m128d mat2_det( const mat2 &m ) {
      __m128d x0  = avx::low_pd( m._r[0].s );    // [ m00 m01 ]
      __m128d x1  = avx::low_pd( m._r[1].s );    // [ m10 m11 ]
      __m128d x1s = _mm_shuffle_pd( x1, x1, 1 ); // [ m11 m10 ]
      __m128d p   = _mm_mul_pd( x0, x1s );       // [ m00 m11  m01 m10 ]
      __m128d p1  = _mm_unpackhi_pd( p, p );     // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_sd( x0, x1s, p1 );
#else
      return _mm_sub_sd( p, p1 );
#endif
    }

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] on the 128-bit halves (a
    // mat2 row is [ bk0 bk1 0 0 ]), added as in the scalar version, with FMA
    // fmadd( x0, b[0], x1 b[1] ); z and w are +0.
    inline __m256d mat2_avx_row( const fp64 *x, const mat2 &b ) {
      __m128d x0 = _mm_loaddup_pd( &x[0] );             // [ x0 x0 ]
      __m128d x1 = _mm_loaddup_pd( &x[1] );             // [ x1 x1 ]
      __m128d b0 = _mm256_castpd256_pd128( b._r[0].s ); // [ b00 b01 ]
      __m128d b1 = _mm256_castpd256_pd128( b._r[1].s ); // [ b10 b11 ]
#if defined( VECMATH_HAS_FMA )
      __m128d sum = _mm_fmadd_pd( x0, b0, _mm_mul_pd( x1, b1 ) );
#else
      __m128d sum = _mm_add_pd( _mm_mul_pd( x0, b0 ), _mm_mul_pd( x1, b1 ) );
#endif
      return _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    }

  } // namespace avx
} // namespace styx
