#pragma once

// Dot products in lane 0, in the scalar formulas' order and fusion: the double types', and the
// float types' with FMA (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // The double types' dot products for the avx code, in lane 0, in the scalar formulas' order and
    // fusion: the first two products added as fmadd( a0, b0, a1 * b1 ) with VECMATH_HAS_FMA (plain
    // without it), the further products added plain. Fusing those too (a chain of FMAs) needs every
    // element of a and b in lane 0 and made dot 40-60% slower at v3 (explorations/fma).

    // a0 b0 + a1 b1, given the products p = [ p0 p1 ] of a = [ a0 a1 ] and b = [ b0 b1 ].
    inline __m128d sum2_sd( const __m128d &a, const __m128d &b, const __m128d &p ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_sd( a, b, _mm_unpackhi_pd( p, p ) ); // [ a0 b0 + p1 .. ]
#else
      (void)a; // the factors are only needed for the FMA
      (void)b;
      return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); // [ p0 + p1 .. ]
#endif
    }

    // a0 b0 + a1 b1.
    inline __m128d dot2_sd( const __m128d &a, const __m128d &b ) {
      __m128d x = a, y = b; // see dot3_sd
      return sum2_sd( x, y, _mm_mul_pd( x, y ) );
    }

    // ( a0 b0 + a1 b1 ) + a2 b2 of the first three lanes.
    // a and b are copied first: on the references MSVC loads them again for the FMA, two more loads
    // per dot, which made the bench's dot 40% slower.
    inline __m128d dot3_sd( const __m256d &a, const __m256d &b ) {
      __m256d x = a, y = b;
      __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 0 ]
      __m128d lo = _mm256_castpd256_pd128( p );
      __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
      return _mm_add_sd( s, _mm256_extractf128_pd( p, 1 ) ); // ( p0+p1 ) + p2
    }

    // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3, the order of sum4_sd.
    inline __m128d dot4_sd( const __m256d &a, const __m256d &b ) {
      __m256d x = a, y = b;               // see dot3_sd
      __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 p3 ]
      __m128d lo = _mm256_castpd256_pd128( p );
      __m128d hi = _mm256_extractf128_pd( p, 1 );
      __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
      s          = _mm_add_sd( s, hi );                  // ( p0+p1 )+p2
      return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) ); // ( ( p0+p1 )+p2 )+p3
    }

#if defined( VECMATH_HAS_FMA )
    // The float types' dot products with FMA, in lane 0, fused as the scalar formulas are: each sum
    // of two products as fmadd( a, b, c * d ). Without FMA the float avx code computes the same
    // sums unfused. a and b are copied first, as in dot3_sd.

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

    // fmadd( a0, b0, a1 * b1 ) + fmadd( a2, b2, a3 * b3 ): the sum ( p0 + p1 ) + ( p2 + p3 ) with
    // each pair fused.
    inline __m128 dot4_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
      __m128 s = _mm_fmadd_ps( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. a2 b2 + p3 .. ]
      return _mm_add_ss( s, _mm_movehl_ps( s, s ) );         // [ sum .. .. .. ]
    }
#endif

  } // namespace avx
} // namespace styx
