#pragma once

// The 2x2 block products of the mat4 (double) inverse, avx/mat4_avx.inl (not part of the API).
// With AVX2 they use its lane permutes (namespace styx::avx2), else AVX only (styx::avx). At v4
// the inverse keeps two blocks per zmm, and namespace styx::avx512 has the same products on both
// 256-bit halves at once.

namespace styx {
#if defined( VECMATH_HAS_AVX512 )
  namespace avx512 {
    // Two 2x2 row-major matrices per register, one per 256-bit half, each [ a0 a1 a2 a3 ] =
    // [ a0 a1 ; a2 a3 ]. The products are the avx2 ones below, shuffled within each half, so they
    // give the same bits.

    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ], per half
    inline __m512d mat2_mul( __m512d a, __m512d b ) {
      __m512d b0303 = _mm512_permutex_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm512_fmadd_pd( a, b0303, _mm512_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ], per half
    inline __m512d mat2_adj_mul( __m512d a, __m512d b ) {
      __m512d a3300 = _mm512_permutex_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m512d a1122 = _mm512_permute_pd( a, 0x33 );                       // [ a1 a1 a2 a2 ]
      __m512d b2301 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return _mm512_fmsub_pd( a3300, b, _mm512_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ], per half
    inline __m512d mat2_mul_adj( __m512d a, __m512d b ) {
      __m512d b3030 = _mm512_permutex_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm512_fmsub_pd( a, b3030, _mm512_mul_pd( a1032, b2121 ) );
    }

    // Each half's determinant fmsub( a0, a3, a1 a2 ), in all four of its lanes.
    inline __m512d mat2_dets( __m512d a ) {
      __m512d a3210 = _mm512_permutex_pd( a, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ a3 a2 a1 a0 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d a2301 = _mm512_permutex_pd( a, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ a2 a3 a0 a1 ]
      __m512d d     = _mm512_fmsub_pd( a, a3210, _mm512_mul_pd( a1032, a2301 ) );
      return _mm512_permutex_pd( d, 0x00 );
    }
  } // namespace avx512
#endif
#if defined( VECMATH_HAS_AVX2 )
  namespace avx2 {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ]. Each lane fuses its first product.

    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b0303 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmadd_pd( a, b0303, _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a3300 = _mm256_permute4x64_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );                           // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b2 b3 b0 b1 ]
      return _mm256_fmsub_pd( a3300, b, _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b3030 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmsub_pd( a, b3030, _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace avx2
#else
  namespace avx {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b_lo  = _mm256_permute2f128_pd( b, b, 0x00 ); // [ b0 b1 b0 b1 ]
      __m256d b_hi  = _mm256_permute2f128_pd( b, b, 0x11 ); // [ b2 b3 b2 b3 ]
      __m256d b0303 = _mm256_blend_pd( b_lo, b_hi, 0xA );   // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );          // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_blend_pd( b_hi, b_lo, 0xA );   // [ b2 b1 b2 b1 ]
      return _mm256_add_pd( _mm256_mul_pd( a, b0303 ), _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a2301 = _mm256_permute2f128_pd( a, a, 0x01 ); // [ a2 a3 a0 a1 ]
      __m256d a3300 = _mm256_permute_pd( a2301, 0x3 );      // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );          // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b2 b3 b0 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a3300, b ), _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b1032    = _mm256_permute_pd( b, 0x5 );                  // [ b1 b0 b3 b2 ]
      __m256d b1032_lo = _mm256_permute2f128_pd( b1032, b1032, 0x00 ); // [ b1 b0 b1 b0 ]
      __m256d b1032_hi = _mm256_permute2f128_pd( b1032, b1032, 0x11 ); // [ b3 b2 b3 b2 ]
      __m256d b3030    = _mm256_blend_pd( b1032_hi, b1032_lo, 0xA );   // [ b3 b0 b3 b0 ]
      __m256d a1032    = _mm256_permute_pd( a, 0x5 );                  // [ a1 a0 a3 a2 ]
      __m256d b_lo     = _mm256_permute2f128_pd( b, b, 0x00 );         // [ b0 b1 b0 b1 ]
      __m256d b_hi     = _mm256_permute2f128_pd( b, b, 0x11 );         // [ b2 b3 b2 b3 ]
      __m256d b2121    = _mm256_blend_pd( b_hi, b_lo, 0xA );           // [ b2 b1 b2 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a, b3030 ), _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace avx
#endif
} // namespace styx
