#pragma once

// VECMATH_FAST_NORM helpers of the float sse code (namespace styx::sse, not part of the API).

namespace styx {
#if defined( VECMATH_FAST_NORM_ON )
  namespace sse {
    // VECMATH_FAST_NORM: the float norm multiplies by an approximate 1 / sqrt instead of taking a
    // square root and dividing (see explorations/fast_norm). len keeps sqrt: it was no faster.

    // True when lane 0 of s is a positive, normal, finite float: the range where fast_rsqrt is
    // accurate. Zero, denormals, inf, NaN and negatives take the exact code.
    inline bool fast_norm_ok( const __m128 &s ) {
      uint32 bits = uint32( _mm_cvtsi128_si32( _mm_castps_si128( s ) ) );
      return bits - 0x00800000u < 0x7f800000u - 0x00800000u;
    }

    // 1 / sqrt( s ) per lane: rsqrt (12 bits) and one Newton step, y ( 1.5 - 0.5 s y^2 ), about
    // 22 bits. rsqrt differs between CPU vendors, so the result can too. rsqrt14 at v4 (exactly
    // specified, same on every CPU) was tried: max error 3.6 -> 2.8 ulp, but 0.05-0.13 ns slower
    // on Zen 5 (latency 0.87 against 0.71 ns), so not used.
    inline __m128 fast_rsqrt( const __m128 &s ) {
      __m128 y   = _mm_rsqrt_ps( s );
      __m128 hs  = _mm_mul_ps( s, _mm_set1_ps( 0.5f ) );
      __m128 hsy = _mm_mul_ps( hs, _mm_mul_ps( y, y ) );
      return _mm_mul_ps( y, _mm_sub_ps( _mm_set1_ps( 1.5f ), hsy ) );
    }
  } // namespace sse
#endif
} // namespace styx
