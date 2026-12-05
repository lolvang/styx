#pragma once

// Trigonometry: sin and cos of one angle, computed together.
//
// Quality vs speed, chosen with one define (default: quality):
//   default            Same algorithm on every compiler and SIMD path. Double: polynomial with an
//                      exact range reduction, within 1-2 ulp of the C library, and within 1 ulp
//                      near the zeros of sin/cos. Float: computed in double and rounded, so it is
//                      correctly rounded.
//   VECMATH_FAST_TRIG  Fastest version per compiler. MSVC: Intel SVML (_mm_sincos_ps/pd, up to
//                      2 ulp for float, 4 ulp for double). Clang/gcc: double as above; float with a
//                      float polynomial on a double-precision reduction (within 2 ulp). On with
//                      VECMATH_FAST_SIMD too, unless defined as 0 (see vecmath.h).
//
// Method (Cephes, Stephen L. Moshier): |x| = j*pi/4 + r with j even and |r| <= pi/4; sin(r) and
// cos(r) are short minimax polynomials and j selects which one is sin or cos and the signs.
// The reduction r = |x| - j*pi/4 must keep r accurate when it is tiny (near the zeros of sin and
// cos), which needs pi/4 to more bits than a double holds:
//   - with FMA: pi/4 = A + B + C, each subtraction one fused multiply-add (one rounding);
//   - without FMA: pi/4 split in 5 parts whose first 4 have <= 22 significant bits, so every
//     product j * part is exact for an int32 j and only the subtractions round.
// With FMA every Horner step of the polynomials is fused too (same accuracy, ~15% faster).
// "With FMA" is VECMATH_HAS_FMA, so the results follow the level's family, like the rest of
// vecmath (v1, v2 and avx give the same bits when built for a CPU with FMA).
// |x| >= 1e9 (j must fit in an int32), inf and NaN go to std::sin / std::cos.
// Only SSE2 (and FMA with VECMATH_HAS_FMA) is used, so this works on every path, including the
// scalar ones.

namespace styx {
  // Sine and cosine of the same angle, returned together by sin_cos.
  struct sincos_res64 { // sin_cos( fp64 )
    fp64 sin, cos;
  };
  struct sincos_res32 { // sin_cos( fp32 )
    fp32 sin, cos;
  };
} // namespace styx

#include "helpers/sincos.inl"

namespace styx {


#if defined( VECMATH_FAST_TRIG_ON ) && defined( _MSC_VER ) && !defined( __clang__ )
  // ---- fast, MSVC: Intel SVML ---------------------------------------------------------------
  inline sincos_res64 sin_cos( fp64 x ) {
    __m128d      cv;
    sincos_res64 r;
    r.sin = _mm_cvtsd_f64( _mm_sincos_pd( &cv, _mm_set1_pd( x ) ) );
    r.cos = _mm_cvtsd_f64( cv );
    return r;
  }
  inline sincos_res32 sin_cos( fp32 x ) {
    __m128       cv;
    sincos_res32 r;
    r.sin = _mm_cvtss_f32( _mm_sincos_ps( &cv, _mm_set1_ps( x ) ) );
    r.cos = _mm_cvtss_f32( cv );
    return r;
  }

#else
  // ---- default (and fast on clang/gcc): polynomial --------------------------------------------
  // sin and cos of x.
  inline sincos_res64 sin_cos( fp64 x ) {
    if( !( std::fabs( x ) < helpers::sincos::MAX_ARG ) ) { // also inf and NaN
      sincos_res64 r;
      r.sin = std::sin( x );
      r.cos = std::cos( x );
      return r;
    }
    return helpers::sincos::sincos_poly( x );
  }

#if defined( VECMATH_FAST_TRIG_ON )
  inline sincos_res32 sin_cos( fp32 x ) {
    if( !( std::fabs( x ) < fp32( helpers::sincos::MAX_ARG ) ) ) {
      sincos_res32 r;
      r.sin = std::sin( x );
      r.cos = std::cos( x );
      return r;
    }
    return helpers::sincos::sincos_poly( x );
  }
#else
  // float through the double algorithm, rounded once: correctly rounded
  inline sincos_res32 sin_cos( fp32 x ) {
    sincos_res64 d = sin_cos( fp64( x ) );
    sincos_res32 r;
    r.sin = fp32( d.sin );
    r.cos = fp32( d.cos );
    return r;
  }
#endif
#endif

} // namespace styx
