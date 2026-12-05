#pragma once

// Conversions between the storage types (namespace styx::helpers, not part of the API): used by
// conversions.inl, the scalar and the sse code.

namespace styx {
  namespace helpers {

    inline vec_union make_vec_union( fp64 a, fp64 b, fp64 c, fp64 d ) {
      vec_union r;
      r.a[0] = a;
      r.a[1] = b;
      r.a[2] = c;
      r.a[3] = d;
      return r;
    }

    // 4 floats -> 4 doubles. __AVX__ is defined by clang/gcc for AVX targets and by MSVC for
    // /arch:AVX and up.
    inline vec_union cvt_vec_union( const __m128 &v ) {
      vec_union r;
#if defined( __AVX__ )
      r.s = _mm256_cvtps_pd( v );
#else
      r.h[0] = _mm_cvtps_pd( v );
      r.h[1] = _mm_cvtps_pd( _mm_movehl_ps( v, v ) );
#endif
      return r;
    }

    // 4 doubles -> 4 floats.
    inline __m128 cvt_m128( const vec_union &v ) {
#if defined( __AVX__ )
      return _mm256_cvtpd_ps( v.s );
#else
      return _mm_movelh_ps( _mm_cvtpd_ps( v.h[0] ), _mm_cvtpd_ps( v.h[1] ) );
#endif
    }

  } // namespace helpers
} // namespace styx
