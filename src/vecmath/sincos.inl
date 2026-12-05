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

  namespace sincos_impl {

    static const double FOPI = 1.27323954473516268615; // 4/pi

    // pi/4 = A + B + C to 2.8e-50 (each the nearest double to what is left), for FMA
    static const double PIO4_A = 0.7853981633974483, PIO4_B = 3.061616997868383e-17,
                        PIO4_C = -7.486924524295849e-34;
    // pi/4 in 5 parts, parts 1-4 with <= 22 significant bits (sum error 8.8e-45), without FMA
    static const double PIO4_X1 = 0.785398006439209, PIO4_X2 = 1.569582082083798e-07,
                        PIO4_X3 = 3.111685984834994e-14, PIO4_X4 = 1.0111329792051767e-21,
                        PIO4_X5 = 1.4519279869896803e-28;

    // double polynomial coefficients (Cephes sin.c)
    static const double S0 = 1.58962301576546568060e-10, S1 = -2.50507477628578072866e-8,
                        S2 = 2.75573136213857245213e-6, S3 = -1.98412698295895385996e-4,
                        S4 = 8.33333333332211858878e-3, S5 = -1.66666666666666307295e-1;
    static const double C0 = -1.13585365213876817300e-11, C1 = 2.08757008419747316778e-9,
                        C2 = -2.75573141792967388112e-7, C3 = 2.48015872888517045348e-5,
                        C4 = -1.38888888888730564116e-3, C5 = 4.16666666666665929218e-2;

    static const double MAX_ARG = 1e9; // beyond this the octant no longer fits in an int32

    // a * b + c: one fused multiply-add with VECMATH_HAS_FMA, else a multiply and an add
    inline __m128d horner( __m128d a, __m128d b, __m128d c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_pd( a, b, c );
#else
      return _mm_add_pd( _mm_mul_pd( a, b ), c );
#endif
    }

    inline __m128i even( __m128i j ) {
      return _mm_and_si128( _mm_add_epi32( j, _mm_set1_epi32( 1 ) ), _mm_set1_epi32( ~1 ) );
    }

    // sin and cos of angle (|angle| < MAX_ARG), computed in SSE2 registers
    inline sincos_res64 sincos_poly( fp64 angle ) {
      __m128d x        = _mm_set1_pd( angle );
      __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
      x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );

      __m128i j =
        even( _mm_cvttpd_epi32( _mm_mul_pd( x, _mm_set1_pd( FOPI ) ) ) ); // [j0, j1, 0, 0]
      __m128d y = _mm_cvtepi32_pd( j );
      // each j in both 32-bit halves of its 64-bit lane, so 32-bit masks are 64-bit masks
      __m128i jj = _mm_shuffle_epi32( j, _MM_SHUFFLE( 1, 1, 0, 0 ) );

#if defined( VECMATH_HAS_FMA )
      x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_A ), x );
      x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_B ), x );
      x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_C ), x );
#else
      x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X1 ) ) );
      x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X2 ) ) );
      x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X3 ) ) );
      x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X4 ) ) );
      x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X5 ) ) );
#endif

      __m128d swap_sin =
        _mm_castsi128_pd( _mm_slli_epi64( _mm_and_si128( jj, _mm_set1_epi32( 4 ) ), 61 ) );
      __m128d poly_mask = _mm_castsi128_pd(
        _mm_cmpeq_epi32( _mm_and_si128( jj, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() )
      );
      __m128d sign_cos = _mm_castsi128_pd( _mm_slli_epi64(
        _mm_andnot_si128( _mm_sub_epi32( jj, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 61
      ) );
      sign_sin         = _mm_xor_pd( sign_sin, swap_sin );

      __m128d z  = _mm_mul_pd( x, x );
      __m128d yc = _mm_set1_pd( C0 );
      yc         = horner( yc, z, _mm_set1_pd( C1 ) );
      yc         = horner( yc, z, _mm_set1_pd( C2 ) );
      yc         = horner( yc, z, _mm_set1_pd( C3 ) );
      yc         = horner( yc, z, _mm_set1_pd( C4 ) );
      yc         = horner( yc, z, _mm_set1_pd( C5 ) );
      yc         = _mm_mul_pd( _mm_mul_pd( yc, z ), z );
      yc = _mm_add_pd( _mm_sub_pd( yc, _mm_mul_pd( z, _mm_set1_pd( 0.5 ) ) ), _mm_set1_pd( 1.0 ) );
      __m128d ys = _mm_set1_pd( S0 );
      ys         = horner( ys, z, _mm_set1_pd( S1 ) );
      ys         = horner( ys, z, _mm_set1_pd( S2 ) );
      ys         = horner( ys, z, _mm_set1_pd( S3 ) );
      ys         = horner( ys, z, _mm_set1_pd( S4 ) );
      ys         = horner( ys, z, _mm_set1_pd( S5 ) );
      ys         = horner( _mm_mul_pd( ys, z ), x, x );

      // octants 0, 1 (mod 4): sin = ys, cos = yc; otherwise swapped
      sincos_res64 r;
      r.sin = _mm_cvtsd_f64( _mm_xor_pd(
        _mm_or_pd( _mm_and_pd( poly_mask, ys ), _mm_andnot_pd( poly_mask, yc ) ), sign_sin
      ) );
      r.cos = _mm_cvtsd_f64( _mm_xor_pd(
        _mm_or_pd( _mm_and_pd( poly_mask, yc ), _mm_andnot_pd( poly_mask, ys ) ), sign_cos
      ) );
      return r;
    }

#if defined( VECMATH_FAST_TRIG_ON ) && !( defined( _MSC_VER ) && !defined( __clang__ ) )
    // Fast float (clang/gcc): reduction in double (two SSE2 halves), polynomial in float
    // (Cephes sinf.c). Within 2 ulp. |x| < MAX_ARG.
    inline sincos_res32 sincos_poly( fp32 angle ) {
      __m128 x        = _mm_set1_ps( angle );
      __m128 sign_sin = _mm_and_ps( x, _mm_set1_ps( -0.0f ) );
      x               = _mm_andnot_ps( _mm_set1_ps( -0.0f ), x );

      __m128d lo = _mm_cvtps_pd( x ), hi = _mm_cvtps_pd( _mm_movehl_ps( x, x ) );
      __m128i jlo = _mm_cvttpd_epi32( _mm_mul_pd( lo, _mm_set1_pd( FOPI ) ) );
      __m128i jhi = _mm_cvttpd_epi32( _mm_mul_pd( hi, _mm_set1_pd( FOPI ) ) );
      __m128i j   = even( _mm_unpacklo_epi64( jlo, jhi ) );
      __m128d ylo = _mm_cvtepi32_pd( j ),
              yhi = _mm_cvtepi32_pd( _mm_shuffle_epi32( j, _MM_SHUFFLE( 3, 2, 3, 2 ) ) );
      lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( PIO4_X1 ) ) );
      lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( PIO4_X2 ) ) );
      lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( PIO4_X3 ) ) );
      hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( PIO4_X1 ) ) );
      hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( PIO4_X2 ) ) );
      hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( PIO4_X3 ) ) );
      __m128 r    = _mm_movelh_ps( _mm_cvtpd_ps( lo ), _mm_cvtpd_ps( hi ) );

      __m128 swap_sin =
        _mm_castsi128_ps( _mm_slli_epi32( _mm_and_si128( j, _mm_set1_epi32( 4 ) ), 29 ) );
      __m128 poly_mask = _mm_castsi128_ps(
        _mm_cmpeq_epi32( _mm_and_si128( j, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() )
      );
      __m128 sign_cos = _mm_castsi128_ps( _mm_slli_epi32(
        _mm_andnot_si128( _mm_sub_epi32( j, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 29
      ) );
      sign_sin        = _mm_xor_ps( sign_sin, swap_sin );

      __m128 z  = _mm_mul_ps( r, r );
      __m128 yc = _mm_add_ps(
        _mm_mul_ps( _mm_set1_ps( 2.443315711809948e-5f ), z ), _mm_set1_ps( -1.388731625493765e-3f )
      );
      yc = _mm_add_ps( _mm_mul_ps( yc, z ), _mm_set1_ps( 4.166664568298827e-2f ) );
      yc = _mm_mul_ps( _mm_mul_ps( yc, z ), z );
      yc =
        _mm_add_ps( _mm_sub_ps( yc, _mm_mul_ps( z, _mm_set1_ps( 0.5f ) ) ), _mm_set1_ps( 1.0f ) );
      __m128 ys = _mm_add_ps(
        _mm_mul_ps( _mm_set1_ps( -1.9515295891e-4f ), z ), _mm_set1_ps( 8.3321608736e-3f )
      );
      ys = _mm_add_ps( _mm_mul_ps( ys, z ), _mm_set1_ps( -1.6666654611e-1f ) );
      ys = _mm_add_ps( _mm_mul_ps( _mm_mul_ps( ys, z ), r ), r );

      sincos_res32 res;
      res.sin = _mm_cvtss_f32( _mm_xor_ps(
        _mm_or_ps( _mm_and_ps( poly_mask, ys ), _mm_andnot_ps( poly_mask, yc ) ), sign_sin
      ) );
      res.cos = _mm_cvtss_f32( _mm_xor_ps(
        _mm_or_ps( _mm_and_ps( poly_mask, yc ), _mm_andnot_ps( poly_mask, ys ) ), sign_cos
      ) );
      return res;
    }
#endif

  } // namespace sincos_impl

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
    if( !( std::fabs( x ) < sincos_impl::MAX_ARG ) ) { // also inf and NaN
      sincos_res64 r;
      r.sin = std::sin( x );
      r.cos = std::cos( x );
      return r;
    }
    return sincos_impl::sincos_poly( x );
  }

#if defined( VECMATH_FAST_TRIG_ON )
  inline sincos_res32 sin_cos( fp32 x ) {
    if( !( std::fabs( x ) < fp32( sincos_impl::MAX_ARG ) ) ) {
      sincos_res32 r;
      r.sin = std::sin( x );
      r.cos = std::cos( x );
      return r;
    }
    return sincos_impl::sincos_poly( x );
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
