#pragma once

// Internal helpers of avx/quat_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated product, which gives the same
    // bits.
    //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
    //
    // With VECMATH_HAS_FMA each pair is fused on its first product, as in the scalar code:
    // fmadd( ar, b, io ) + fmadd( aj', b', ko ). The permutes move from the products to b and the
    // signs to the broadcast a elements (-x * y is -( x * y ) exactly), so jo is a product of two
    // registers and can be fused: 2 multiplies, 2 FMAs and 1 add instead of 4 multiplies and 3
    // adds. io's signs (- in lanes 1 and 3) come from fmsubadd instead (ar b - io there is the
    // same rounding as ar b + ( -io )). VECMATH_HAS_FMA comes with AVX2 here (v3, v4); the plain
    // code is the avx level's.
    inline __m256d quat_mul( const quat &a, const quat &b ) {
#if defined( VECMATH_HAS_FMA )
      __m256d b_i = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // br bk bj bi
      __m256d b_j = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // bk br bi bj
      __m256d b_k = _mm256_permute_pd( b.s, 0b0101 );                        // bj bi br bk
      __m256d a_j = _mm256_xor_pd( _mm256_set1_pd( a.j ), _mm256_setr_pd( 0.0, 0.0, -0.0, -0.0 ) );
      __m256d a_k = _mm256_xor_pd( _mm256_set1_pd( a.k ), _mm256_setr_pd( -0.0, 0.0, 0.0, -0.0 ) );
      __m256d io  = _mm256_mul_pd( _mm256_set1_pd( a.i ), b_i );          // ir ik ij ii
      __m256d ko  = _mm256_mul_pd( a_k, b_k );                            // -kj ki kr -kk
      __m256d s0  = _mm256_fmsubadd_pd( _mm256_set1_pd( a.r ), b.s, io ); // ro + io, - in 1, 3
      __m256d s1  = _mm256_fmadd_pd( a_j, b_j, ko );                      // jo + ko
      return _mm256_add_pd( s0, s1 );
#else
      __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                 // ii ij ik ir
      __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                 // ji jj jk jr
      __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                 // ki kj kk kr
      __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                 // ri rj rk rr
      io         = _mm256_permute_pd( io, 0b0101 );                             // ij ii ir ik
      io         = _mm256_permute2f128_pd( io, io, 0b00000001 );                // ir ik ij ii
      jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );                // jk jr ji jj
      ko         = _mm256_permute_pd( ko, 0b0101 );                             // kj ki kr kk
      io         = _mm256_xor_pd( io, _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 ) ); // ir -ik ij -ii
      jo         = _mm256_xor_pd( jo, _mm256_setr_pd( 0.0, 0.0, -0.0, -0.0 ) ); // jk jr -ji -jj
      ko         = _mm256_xor_pd( ko, _mm256_setr_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
      return _mm256_add_pd( _mm256_add_pd( ro, io ), _mm256_add_pd( jo, ko ) );
#endif
    }

  } // namespace avx
} // namespace styx
