#pragma once

// Internal helpers of sse/quatf_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated product, which gives the same
    // bits.
    //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
    // With VECMATH_HAS_FMA each pair is fused on its first product, as in the scalar code:
    // fmadd( ar, b, io ) + fmadd( aj', b', ko ), the permutes on b and the signs on the broadcast a
    // elements (-x * y is -( x * y ) exactly), except io's (- in lanes 1 and 3), which fmsubadd
    // applies (ar b - io there is the same rounding as ar b + ( -io )).
    inline __m128 quatf_mul( const quatf &a, const quatf &b ) {
      const __m128 sign_j = _mm_setr_ps( 0.f, 0.f, -0.f, -0.f );
      const __m128 sign_k = _mm_setr_ps( -0.f, 0.f, 0.f, -0.f );
#if defined( VECMATH_HAS_FMA )
      __m128 b_i = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) );       // br bk bj bi
      __m128 b_j = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) );       // bk br bi bj
      __m128 b_k = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 2, 3, 0, 1 ) );       // bj bi br bk
      __m128 io  = _mm_mul_ps( _mm_set_ps1( a.i ), b_i );                       // ir ik ij ii
      __m128 ko  = _mm_mul_ps( _mm_xor_ps( _mm_set_ps1( a.k ), sign_k ), b_k ); // -kj ki kr -kk
      __m128 s0  = _mm_fmsubadd_ps( _mm_set_ps1( a.r ), b.s, io ); // ro + io, - in lanes 1, 3
      __m128 s1  = _mm_fmadd_ps( _mm_xor_ps( _mm_set_ps1( a.j ), sign_j ), b_j, ko ); // jo + ko
      return _mm_add_ps( s0, s1 );
#else
      const __m128 sign_i = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );

      __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );               // ii ij ik ir
      __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );               // ji jj jk jr
      __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );               // ki kj kk kr
      __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );               // ri rj rk rr
      io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // ir ik ij ii
      jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // jk jr ji jj
      ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // kj ki kr kk
      io        = _mm_xor_ps( io, sign_i );                            // ir -ik ij -ii
      jo        = _mm_xor_ps( jo, sign_j );                            // jk jr -ji -jj
      ko        = _mm_xor_ps( ko, sign_k );                            // -kj ki kr -kk
      return _mm_add_ps( _mm_add_ps( ro, io ), _mm_add_ps( jo, ko ) );
#endif
    }

  } // namespace sse
} // namespace styx
