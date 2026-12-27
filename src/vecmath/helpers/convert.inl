#pragma once

// Conversions between the storage types (namespace styx::helpers, not part of the API): used by
// conversions.inl and the code of every level. Each uses only the registers of its level: the AVX
// register from avx, the SSE registers from v1, the elements in the scalar build.

namespace styx {
  namespace helpers {
    // float_below takes this much of a float's size, and this, off it: one or two floats,
    // or more of them below about 1e-30.
    constexpr fp32 float_step_ratio = 1.2e-7f, float_step_least = 1e-37f;


    inline vec_union make_vec_union( fp64 a, fp64 b, fp64 c, fp64 d ) {
      vec_union r;
      r.a[0] = a;
      r.a[1] = b;
      r.a[2] = c;
      r.a[3] = d;
      return r;
    }

    inline vec_union_f make_vec_union_f( fp32 a, fp32 b, fp32 c, fp32 d ) {
      vec_union_f r;
      r.a[0] = a;
      r.a[1] = b;
      r.a[2] = c;
      r.a[3] = d;
      return r;
    }

#if defined( VECMATH_HAS_SSE2 )
    inline vec_union_f make_vec_union_f( const __m128 &v ) {
      vec_union_f r;
      r.s = v;
      return r;
    }
#elif defined( VECMATH_HAS_NEON )
    inline vec_union_f make_vec_union_f( const float32x4_t &v ) {
      vec_union_f r;
      r.s = v;
      return r;
    }
#endif

    // 4 floats -> 4 doubles, 4 doubles -> 4 floats: from and to an SSE/NEON register, and
    // between the storage types at every level.
#if defined( VECMATH_HAS_SSE2 )
    inline vec_union cvt_vec_union( const __m128 &v ) {
      vec_union r;
#if defined( VECMATH_HAS_AVX )
      r.s = _mm256_cvtps_pd( v );
#else
      r.h[0] = _mm_cvtps_pd( v );
      r.h[1] = _mm_cvtps_pd( _mm_movehl_ps( v, v ) );
#endif
      return r;
    }
    inline __m128 cvt_m128( const vec_union &v ) {
#if defined( VECMATH_HAS_AVX )
      return _mm256_cvtpd_ps( v.s );
#else
      return _mm_movelh_ps( _mm_cvtpd_ps( v.h[0] ), _mm_cvtpd_ps( v.h[1] ) );
#endif
    }
    inline vec_union   cvt_vec_union( const vec_union_f &v ) { return cvt_vec_union( v.s ); }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( cvt_m128( v ) );
    }
#elif defined( VECMATH_HAS_NEON )
    inline vec_union cvt_vec_union( const float32x4_t &v ) {
      vec_union r;
      r.h[0] = vcvt_f64_f32( vget_low_f32( v ) );
      r.h[1] = vcvt_high_f64_f32( v );
      return r;
    }
    inline float32x4_t cvt_f32x4( const vec_union &v ) {
      return vcvt_high_f32_f64( vcvt_f32_f64( v.h[0] ), v.h[1] );
    }
    inline vec_union   cvt_vec_union( const vec_union_f &v ) { return cvt_vec_union( v.s ); }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( cvt_f32x4( v ) );
    }
#else
    inline vec_union cvt_vec_union( const vec_union_f &v ) {
      return make_vec_union( v.a[0], v.a[1], v.a[2], v.a[3] );
    }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( (fp32)v.a[0], (fp32)v.a[1], (fp32)v.a[2], (fp32)v.a[3] );
    }
#endif

  } // namespace helpers
} // namespace styx
