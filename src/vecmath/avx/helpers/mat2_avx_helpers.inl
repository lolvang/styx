#pragma once

#include "lanes.inl"

// Internal helpers of avx/mat2_avx.inl (namespace styx::avx, not part of the API). A mat2 is one
// ymm, [ m00 m01 m10 m11 ]; its rows are the 128-bit halves h[0] and h[1].

namespace styx {
  namespace avx {

    // [ r0 | r1 ].
    inline __m256d mat2_from_rows( const __m128d &r0, const __m128d &r1 ) {
      return _mm256_insertf128_pd( _mm256_castpd128_pd256( r0 ), r1, 1 );
    }

    // m00 m11 - m01 m10 in lane 0, as the scalar version: fmsub( m00, m11, m01 m10 ).
    inline __m128d mat2_det( const mat2 &m ) {
      __m128d x0  = m._m.h[0];                   // [ m00 m01 ]
      __m128d x1  = m._m.h[1];                   // [ m10 m11 ]
      __m128d x1s = _mm_shuffle_pd( x1, x1, 1 ); // [ m11 m10 ]
      __m128d p   = _mm_mul_pd( x0, x1s );       // [ m00 m11  m01 m10 ]
      __m128d p1  = _mm_unpackhi_pd( p, p );     // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_sd( x0, x1s, p1 );
#else
      return _mm_sub_sd( p, p1 );
#endif
    }

    // [ x0 x0 x0 x0 ] for lane k of m ( m00, m01, m10 or m11 ).
    template <int K> inline __m256d mat2_lane4( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( K, K, K, K ) );
#else
      __m256d half = _mm256_permute2f128_pd( m, m, K < 2 ? 0x00 : 0x11 ); // that row in both
      return _mm256_permute_pd( half, ( K & 1 ) ? 0xF : 0x0 );
#endif
    }

    // [ m11 m10 m01 m00 ], the lanes reversed: with AVX2 one lane permute; with AVX only, the
    // halves swapped ( [ m10 m11 m00 m01 ] ) and each half's two lanes swapped.
    inline __m256d mat2_rev( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( 0, 1, 2, 3 ) );
#else
      return _mm256_permute_pd( _mm256_permute2f128_pd( m, m, 0x01 ), 0x5 );
#endif
    }

    // The determinant in all four lanes, each lane computed as the scalar version does. With FMA
    // that is fmsub( m00, m11, m01 m10 ): each factor broadcast first, so the chain is one lane
    // move, the product and the subtraction, with no lane extract after it. Without FMA it is
    // m00 m11 - m01 m10: p = m * rev( m ) = [ m00 m11  m01 m10  m10 m01  m11 m00 ] and
    // [ p0 p0 p3 p3 ] - [ p1 p1 p2 p2 ] subtract the same two rounded products in every lane
    // (p3 = p0 and p2 = p1, the products commute), so a zero determinant is +0 everywhere.
    inline __m256d mat2_det4( const __m256d &m ) {
#if defined( VECMATH_HAS_FMA )
      __m256d bc = _mm256_mul_pd( mat2_lane4<1>( m ), mat2_lane4<2>( m ) );
      return _mm256_fmsub_pd( mat2_lane4<0>( m ), mat2_lane4<3>( m ), bc );
#else
      __m256d p = _mm256_mul_pd( m, mat2_rev( m ) );
      return _mm256_sub_pd( _mm256_permute_pd( p, 0xC ), _mm256_permute_pd( p, 0x3 ) );
#endif
    }

    // [ m11 m01 m10 m00 ], the adjugate before its signs: the reversed lanes with m01 and m10
    // kept in place (with AVX only the same reversal as mat2_det4's, so the two share it).
    inline __m256d mat2_adj_unsigned( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( 0, 2, 1, 3 ) );
#else
      return _mm256_blend_pd( mat2_rev( m ), m, 0x6 );
#endif
    }

    // x times b for x = [ x0 x1 ] (v * m): x0 b[0] + x1 b[1], added as in the scalar version,
    // with FMA fmadd( x0, b[0], x1 b[1] ).
    inline __m128d mat2_row_mul( const __m128d &x, const mat2 &b ) {
      __m128d x0 = _mm_unpacklo_pd( x, x ); // [ x0 x0 ]
      __m128d x1 = _mm_unpackhi_pd( x, x ); // [ x1 x1 ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_pd( x0, b._m.h[0], _mm_mul_pd( x1, b._m.h[1] ) );
#else
      return _mm_add_pd( _mm_mul_pd( x0, b._m.h[0] ), _mm_mul_pd( x1, b._m.h[1] ) );
#endif
    }

    // a * b, both rows at once: element ( i, j ) is a[i][0] b[0][j] + a[i][1] b[1][j], as in the
    // scalar version (with FMA fmadd( a[i][0], b[0][j], a[i][1] b[1][j] )).
    inline __m256d mat2_product( const mat2 &a, const mat2 &b ) {
      __m256d x0 = _mm256_permute_pd( a._m.s, 0x0 );  // [ a00 a00 a10 a10 ]
      __m256d x1 = _mm256_permute_pd( a._m.s, 0xF );  // [ a01 a01 a11 a11 ]
      __m256d b0 = _mm256_broadcast_pd( &b._m.h[0] ); // [ b00 b01 b00 b01 ]
      __m256d b1 = _mm256_broadcast_pd( &b._m.h[1] ); // [ b10 b11 b10 b11 ]
#if defined( VECMATH_HAS_FMA )
      return _mm256_fmadd_pd( x0, b0, _mm256_mul_pd( x1, b1 ) );
#else
      return _mm256_add_pd( _mm256_mul_pd( x0, b0 ), _mm256_mul_pd( x1, b1 ) );
#endif
    }

  } // namespace avx
} // namespace styx
