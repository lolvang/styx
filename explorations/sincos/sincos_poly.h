// SIMD sin+cos computed together with Cephes-style polynomials.
// Method: |x| is reduced to r in [-pi/4, pi/4] with octant j (x = j*pi/4 + r, j even). sin(r)
// and cos(r) come from short minimax polynomials (Cephes sinf.c / sin.c, Stephen L. Moshier);
// j's bits pick which polynomial gives sin/cos and the signs.
//
// Reduction variants (r = |x| - j*pi/4 needs pi/4 to more bits than one float/double holds):
//   sincos_ps       float, reduction in float with pi/4 split in 3 floats (Cephes)
//   sincos_ps_dred  float, reduction in double (option 1), polynomial still in float
//   sincos_pd(4)    double, reduction with pi/4 split in 3 doubles (Cephes)
//   sincos_pd(4)_fma double, reduction with FMA and pi/4 = A + B + C (option 2; needs FMA)
// *_checked wrappers send lanes outside the reduction's range (or inf) to std::sin/cos.
#pragma once
#include <cmath>
#include <immintrin.h>

// AVX2 CPUs (x86-64-v3) all have FMA; MSVC /arch:AVX2 doesn't define __FMA__
#if defined( __FMA__ ) || defined( __AVX2__ )
#define POLY_HAVE_FMA 1
#endif

namespace poly {

  // ================================ float =================================================
  static const float  FOPI_F = 1.27323954473516f; // 4/pi
  static const double FOPI   = 1.27323954473516268615;

  // j (int32 octants, already even) + reduced r -> sin, cos
  inline void finish_ps( __m128 r, __m128i j, __m128 sign_sin, __m128 &s, __m128 &c ) {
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
    yc = _mm_add_ps( _mm_sub_ps( yc, _mm_mul_ps( z, _mm_set1_ps( 0.5f ) ) ), _mm_set1_ps( 1.0f ) );
    __m128 ys = _mm_add_ps(
      _mm_mul_ps( _mm_set1_ps( -1.9515295891e-4f ), z ), _mm_set1_ps( 8.3321608736e-3f )
    );
    ys = _mm_add_ps( _mm_mul_ps( ys, z ), _mm_set1_ps( -1.6666654611e-1f ) );
    ys = _mm_add_ps( _mm_mul_ps( _mm_mul_ps( ys, z ), r ), r );

    s = _mm_xor_ps(
      _mm_or_ps( _mm_and_ps( poly_mask, ys ), _mm_andnot_ps( poly_mask, yc ) ), sign_sin
    );
    c = _mm_xor_ps(
      _mm_or_ps( _mm_and_ps( poly_mask, yc ), _mm_andnot_ps( poly_mask, ys ) ), sign_cos
    );
  }

  inline __m128i even( __m128i j ) {
    return _mm_and_si128( _mm_add_epi32( j, _mm_set1_epi32( 1 ) ), _mm_set1_epi32( ~1 ) );
  }

  // float, reduction in float (pi/4 in 3 float parts)
  inline void sincos_ps( __m128 x, __m128 &s, __m128 &c ) {
    __m128 sign_sin = _mm_and_ps( x, _mm_set1_ps( -0.0f ) );
    x               = _mm_andnot_ps( _mm_set1_ps( -0.0f ), x );
    __m128i j       = even( _mm_cvttps_epi32( _mm_mul_ps( x, _mm_set1_ps( FOPI_F ) ) ) );
    __m128  y       = _mm_cvtepi32_ps( j );
    x               = _mm_sub_ps( x, _mm_mul_ps( y, _mm_set1_ps( 0.78515625f ) ) );
    x               = _mm_sub_ps( x, _mm_mul_ps( y, _mm_set1_ps( 2.4187564849853515625e-4f ) ) );
    x               = _mm_sub_ps( x, _mm_mul_ps( y, _mm_set1_ps( 3.77489497744594108e-8f ) ) );
    finish_ps( x, j, sign_sin, s, c );
  }

  // Cephes pi/4 in 3 doubles (DP1 has 24 significant bits so y*DP1 is exact for |y| < 2^29)
  static const double DP1 = 7.85398125648498535156e-1, DP2 = 3.77489470793079817668e-8,
                      DP3 = 2.69515142907905952645e-15;
  // pi/4 = A + B + C to 2.8e-50 (each the nearest double to the remainder); for FMA reduction
  static const double PIO4_A = 0.7853981633974483, PIO4_B = 3.061616997868383e-17,
                      PIO4_C = -7.486924524295849e-34;


  // pi/4 in 5 parts; parts 1-4 have <= 22 significant bits, so y * part is exact for every
  // int32 octant y and only the subtractions round (option 2b: no FMA needed). Sum error 8.8e-45.
  static const double PIO4_X1 = 0.785398006439209, PIO4_X2 = 1.569582082083798e-07,
                      PIO4_X3 = 3.111685984834994e-14, PIO4_X4 = 1.0111329792051767e-21,
                      PIO4_X5 = 1.4519279869896803e-28;

  // float, reduction in double (option 1), two SSE2 halves (no AVX needed)
  inline void sincos_ps_dred_sse2( __m128 x, __m128 &s, __m128 &c ) {
    __m128 sign_sin = _mm_and_ps( x, _mm_set1_ps( -0.0f ) );
    x               = _mm_andnot_ps( _mm_set1_ps( -0.0f ), x );
    __m128d lo = _mm_cvtps_pd( x ), hi = _mm_cvtps_pd( _mm_movehl_ps( x, x ) );
    __m128i jlo = _mm_cvttpd_epi32( _mm_mul_pd( lo, _mm_set1_pd( FOPI ) ) );
    __m128i jhi = _mm_cvttpd_epi32( _mm_mul_pd( hi, _mm_set1_pd( FOPI ) ) );
    __m128i j   = even( _mm_unpacklo_epi64( jlo, jhi ) );
    __m128d ylo = _mm_cvtepi32_pd( j ),
            yhi = _mm_cvtepi32_pd( _mm_shuffle_epi32( j, _MM_SHUFFLE( 3, 2, 3, 2 ) ) );
    lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( DP1 ) ) );
    lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( DP2 ) ) );
    lo          = _mm_sub_pd( lo, _mm_mul_pd( ylo, _mm_set1_pd( DP3 ) ) );
    hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( DP1 ) ) );
    hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( DP2 ) ) );
    hi          = _mm_sub_pd( hi, _mm_mul_pd( yhi, _mm_set1_pd( DP3 ) ) );
    __m128 r    = _mm_movelh_ps( _mm_cvtpd_ps( lo ), _mm_cvtpd_ps( hi ) );
    finish_ps( r, j, sign_sin, s, c );
  }
  // float, reduction in double (option 1); one 256-bit register when AVX is available
  inline void sincos_ps_dred( __m128 x, __m128 &s, __m128 &c ) {
#if defined( __AVX__ )
    __m128 sign_sin = _mm_and_ps( x, _mm_set1_ps( -0.0f ) );
    x               = _mm_andnot_ps( _mm_set1_ps( -0.0f ), x );
    __m256d xd      = _mm256_cvtps_pd( x );
    __m128i j       = even( _mm256_cvttpd_epi32( _mm256_mul_pd( xd, _mm256_set1_pd( FOPI ) ) ) );
    __m256d y       = _mm256_cvtepi32_pd( j );
    xd              = _mm256_sub_pd( xd, _mm256_mul_pd( y, _mm256_set1_pd( DP1 ) ) );
    xd              = _mm256_sub_pd( xd, _mm256_mul_pd( y, _mm256_set1_pd( DP2 ) ) );
    xd              = _mm256_sub_pd( xd, _mm256_mul_pd( y, _mm256_set1_pd( DP3 ) ) );
    __m128 r        = _mm256_cvtpd_ps( xd );
    finish_ps( r, j, sign_sin, s, c );
#else
    sincos_ps_dred_sse2( x, s, c );
#endif
  }

  // ================================ double ================================================
  static const double S0 = 1.58962301576546568060e-10, S1 = -2.50507477628578072866e-8,
                      S2 = 2.75573136213857245213e-6, S3 = -1.98412698295895385996e-4,
                      S4 = 8.33333333332211858878e-3, S5 = -1.66666666666666307295e-1;
  static const double C0 = -1.13585365213876817300e-11, C1 = 2.08757008419747316778e-9,
                      C2 = -2.75573141792967388112e-7, C3 = 2.48015872888517045348e-5,
                      C4 = -1.38888888888730564116e-3, C5 = 4.16666666666665929218e-2;

  // ---- 2 lanes, SSE2 ----
  // octants for 2 doubles; jj has each j in both 32-bit halves of its 64-bit lane
  inline __m128d octants_pd( __m128d ax, __m128i &jj ) {
    __m128i j = even( _mm_cvttpd_epi32( _mm_mul_pd( ax, _mm_set1_pd( FOPI ) ) ) ); // [j0, j1, 0, 0]
    jj        = _mm_shuffle_epi32( j, _MM_SHUFFLE( 1, 1, 0, 0 ) );
    return _mm_cvtepi32_pd( j );
  }
  // a * b + c: one fused multiply-add when fused (needs FMA), else a multiply and an add
  inline __m128d horner_pd( __m128d a, __m128d b, __m128d c, bool fused ) {
#if defined( POLY_HAVE_FMA )
    if( fused ) {
      return _mm_fmadd_pd( a, b, c );
    }
#endif
    (void)fused;
    return _mm_add_pd( _mm_mul_pd( a, b ), c );
  }
  // fused: every Horner step and the last ys r + r fused (styx sin_cos with VECMATH_HAS_FMA)
  inline void finish_pd(
    __m128d r, __m128i jj, __m128d sign_sin, __m128d &s, __m128d &c, bool fused = false
  ) {
    __m128d swap_sin =
      _mm_castsi128_pd( _mm_slli_epi64( _mm_and_si128( jj, _mm_set1_epi32( 4 ) ), 61 ) );
    __m128d poly_mask = _mm_castsi128_pd(
      _mm_cmpeq_epi32( _mm_and_si128( jj, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() )
    );
    __m128d sign_cos = _mm_castsi128_pd( _mm_slli_epi64(
      _mm_andnot_si128( _mm_sub_epi32( jj, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 61
    ) );
    sign_sin         = _mm_xor_pd( sign_sin, swap_sin );

    __m128d z  = _mm_mul_pd( r, r );
    __m128d yc = _mm_set1_pd( C0 );
    yc         = horner_pd( yc, z, _mm_set1_pd( C1 ), fused );
    yc         = horner_pd( yc, z, _mm_set1_pd( C2 ), fused );
    yc         = horner_pd( yc, z, _mm_set1_pd( C3 ), fused );
    yc         = horner_pd( yc, z, _mm_set1_pd( C4 ), fused );
    yc         = horner_pd( yc, z, _mm_set1_pd( C5 ), fused );
    yc         = _mm_mul_pd( _mm_mul_pd( yc, z ), z );
    yc = _mm_add_pd( _mm_sub_pd( yc, _mm_mul_pd( z, _mm_set1_pd( 0.5 ) ) ), _mm_set1_pd( 1.0 ) );
    __m128d ys = _mm_set1_pd( S0 );
    ys         = horner_pd( ys, z, _mm_set1_pd( S1 ), fused );
    ys         = horner_pd( ys, z, _mm_set1_pd( S2 ), fused );
    ys         = horner_pd( ys, z, _mm_set1_pd( S3 ), fused );
    ys         = horner_pd( ys, z, _mm_set1_pd( S4 ), fused );
    ys         = horner_pd( ys, z, _mm_set1_pd( S5 ), fused );
    ys         = horner_pd( _mm_mul_pd( ys, z ), r, r, fused );

    s = _mm_xor_pd(
      _mm_or_pd( _mm_and_pd( poly_mask, ys ), _mm_andnot_pd( poly_mask, yc ) ), sign_sin
    );
    c = _mm_xor_pd(
      _mm_or_pd( _mm_and_pd( poly_mask, yc ), _mm_andnot_pd( poly_mask, ys ) ), sign_cos
    );
  }

  inline void sincos_pd( __m128d x, __m128d &s, __m128d &c ) {
    __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
    x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );
    __m128i jj;
    __m128d y = octants_pd( x, jj );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( DP1 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( DP2 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( DP3 ) ) );
    finish_pd( x, jj, sign_sin, s, c );
  }


  // option 2b: exact-product split, works without FMA (SSE2)
  inline void sincos_pd_split( __m128d x, __m128d &s, __m128d &c ) {
    __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
    x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );
    __m128i jj;
    __m128d y = octants_pd( x, jj );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X1 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X2 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X3 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X4 ) ) );
    x         = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X5 ) ) );
    finish_pd( x, jj, sign_sin, s, c );
  }

#if defined( POLY_HAVE_FMA )
  // option 2: x - y*(A + B + C), each step one fused multiply-subtract (a single rounding)
  inline void sincos_pd_fma( __m128d x, __m128d &s, __m128d &c ) {
    __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
    x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );
    __m128i jj;
    __m128d y = octants_pd( x, jj );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_A ), x );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_B ), x );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_C ), x );
    finish_pd( x, jj, sign_sin, s, c );
  }

  // option 2 with the polynomials fused too (styx sin_cos with VECMATH_HAS_FMA)
  inline void sincos_pd_fma_fpoly( __m128d x, __m128d &s, __m128d &c ) {
    __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
    x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );
    __m128i jj;
    __m128d y = octants_pd( x, jj );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_A ), x );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_B ), x );
    x         = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_C ), x );
    finish_pd( x, jj, sign_sin, s, c, true );
  }
#endif

#if defined( __AVX2__ )
  // ---- 4 lanes, AVX2 ----
  inline __m256d octants_pd4( __m256d ax, __m256i &j ) {
    __m128i j32 = even( _mm256_cvttpd_epi32( _mm256_mul_pd( ax, _mm256_set1_pd( FOPI ) ) ) );
    j           = _mm256_cvtepi32_epi64( j32 );
    return _mm256_cvtepi32_pd( j32 );
  }
  inline void finish_pd4( __m256d r, __m256i j, __m256d sign_sin, __m256d &s, __m256d &c ) {
    __m256d swap_sin = _mm256_castsi256_pd(
      _mm256_slli_epi64( _mm256_and_si256( j, _mm256_set1_epi64x( 4 ) ), 61 )
    );
    __m256d poly_mask = _mm256_castsi256_pd(
      _mm256_cmpeq_epi64( _mm256_and_si256( j, _mm256_set1_epi64x( 2 ) ), _mm256_setzero_si256() )
    );
    __m256d sign_cos = _mm256_castsi256_pd( _mm256_slli_epi64(
      _mm256_andnot_si256(
        _mm256_sub_epi64( j, _mm256_set1_epi64x( 2 ) ), _mm256_set1_epi64x( 4 )
      ),
      61
    ) );
    sign_sin         = _mm256_xor_pd( sign_sin, swap_sin );

    __m256d z  = _mm256_mul_pd( r, r );
    __m256d yc = _mm256_set1_pd( C0 );
    yc         = _mm256_add_pd( _mm256_mul_pd( yc, z ), _mm256_set1_pd( C1 ) );
    yc         = _mm256_add_pd( _mm256_mul_pd( yc, z ), _mm256_set1_pd( C2 ) );
    yc         = _mm256_add_pd( _mm256_mul_pd( yc, z ), _mm256_set1_pd( C3 ) );
    yc         = _mm256_add_pd( _mm256_mul_pd( yc, z ), _mm256_set1_pd( C4 ) );
    yc         = _mm256_add_pd( _mm256_mul_pd( yc, z ), _mm256_set1_pd( C5 ) );
    yc         = _mm256_mul_pd( _mm256_mul_pd( yc, z ), z );
    yc         = _mm256_add_pd(
      _mm256_sub_pd( yc, _mm256_mul_pd( z, _mm256_set1_pd( 0.5 ) ) ), _mm256_set1_pd( 1.0 )
    );
    __m256d ys = _mm256_set1_pd( S0 );
    ys         = _mm256_add_pd( _mm256_mul_pd( ys, z ), _mm256_set1_pd( S1 ) );
    ys         = _mm256_add_pd( _mm256_mul_pd( ys, z ), _mm256_set1_pd( S2 ) );
    ys         = _mm256_add_pd( _mm256_mul_pd( ys, z ), _mm256_set1_pd( S3 ) );
    ys         = _mm256_add_pd( _mm256_mul_pd( ys, z ), _mm256_set1_pd( S4 ) );
    ys         = _mm256_add_pd( _mm256_mul_pd( ys, z ), _mm256_set1_pd( S5 ) );
    ys         = _mm256_add_pd( _mm256_mul_pd( _mm256_mul_pd( ys, z ), r ), r );

    s = _mm256_xor_pd(
      _mm256_or_pd( _mm256_and_pd( poly_mask, ys ), _mm256_andnot_pd( poly_mask, yc ) ), sign_sin
    );
    c = _mm256_xor_pd(
      _mm256_or_pd( _mm256_and_pd( poly_mask, yc ), _mm256_andnot_pd( poly_mask, ys ) ), sign_cos
    );
  }

  inline void sincos_pd4( __m256d x, __m256d &s, __m256d &c ) {
    __m256d sign_sin = _mm256_and_pd( x, _mm256_set1_pd( -0.0 ) );
    x                = _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), x );
    __m256i j;
    __m256d y = octants_pd4( x, j );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( DP1 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( DP2 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( DP3 ) ) );
    finish_pd4( x, j, sign_sin, s, c );
  }

  inline void sincos_pd4_split( __m256d x, __m256d &s, __m256d &c ) {
    __m256d sign_sin = _mm256_and_pd( x, _mm256_set1_pd( -0.0 ) );
    x                = _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), x );
    __m256i j;
    __m256d y = octants_pd4( x, j );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( PIO4_X1 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( PIO4_X2 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( PIO4_X3 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( PIO4_X4 ) ) );
    x         = _mm256_sub_pd( x, _mm256_mul_pd( y, _mm256_set1_pd( PIO4_X5 ) ) );
    finish_pd4( x, j, sign_sin, s, c );
  }
  inline void sincos_pd4_fma( __m256d x, __m256d &s, __m256d &c ) {
    __m256d sign_sin = _mm256_and_pd( x, _mm256_set1_pd( -0.0 ) );
    x                = _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), x );
    __m256i j;
    __m256d y = octants_pd4( x, j );
    x         = _mm256_fnmadd_pd( y, _mm256_set1_pd( PIO4_A ), x );
    x         = _mm256_fnmadd_pd( y, _mm256_set1_pd( PIO4_B ), x );
    x         = _mm256_fnmadd_pd( y, _mm256_set1_pd( PIO4_C ), x );
    finish_pd4( x, j, sign_sin, s, c );
  }
#endif


  // ================================ float through double ==================================
  // Same double algorithm for float input: convert to double, compute, round back to float.
  // 4 lanes: one AVX2 call, or two 2-lane SSE2 calls without AVX2.
  template <void ( *D2 )( __m128d, __m128d &, __m128d & )>
  inline void sincos_ps_via_pd2( __m128 x, __m128 &s, __m128 &c ) {
    __m128d s0, c0, s1, c1;
    D2( _mm_cvtps_pd( x ), s0, c0 );
    D2( _mm_cvtps_pd( _mm_movehl_ps( x, x ) ), s1, c1 );
    s = _mm_movelh_ps( _mm_cvtpd_ps( s0 ), _mm_cvtpd_ps( s1 ) );
    c = _mm_movelh_ps( _mm_cvtpd_ps( c0 ), _mm_cvtpd_ps( c1 ) );
  }
  // one angle in every lane: a single 2-lane double call is enough
  template <void ( *D2 )( __m128d, __m128d &, __m128d & )>
  inline void sincos_ps_via_pd_broadcast( float x, __m128 &s, __m128 &c ) {
    __m128d sd, cd;
    D2( _mm_set1_pd( x ), sd, cd );
    s = _mm_set1_ps( (float)_mm_cvtsd_f64( sd ) );
    c = _mm_set1_ps( (float)_mm_cvtsd_f64( cd ) );
  }
#if defined( __AVX2__ )
  template <void ( *D4 )( __m256d, __m256d &, __m256d & )>
  inline void sincos_ps_via_pd4( __m128 x, __m128 &s, __m128 &c ) {
    __m256d sd, cd;
    D4( _mm256_cvtps_pd( x ), sd, cd );
    s = _mm256_cvtpd_ps( sd );
    c = _mm256_cvtpd_ps( cd );
  }
#endif

  // ================================ checked wrappers ======================================
  // Lanes with |x| >= limit (or inf) are recomputed with std::sin/cos; one compare + movemask
  // when all lanes are in range. NaN compares false and the polynomial already returns NaN.
  template <void ( *F )( __m128, __m128 &, __m128 & )>
  inline void checked_ps( __m128 x, __m128 &s, __m128 &c, float limit ) {
    F( x, s, c );
    int m = _mm_movemask_ps(
      _mm_cmpge_ps( _mm_andnot_ps( _mm_set1_ps( -0.0f ), x ), _mm_set1_ps( limit ) )
    );
    if( m ) {
      alignas( 16 ) float xs[4], ss[4], cs[4];
      _mm_store_ps( xs, x ), _mm_store_ps( ss, s ), _mm_store_ps( cs, c );
      for( int k = 0; k < 4; ++k ) {
        if( m & ( 1 << k ) ) {
          ss[k] = std::sin( xs[k] ), cs[k] = std::cos( xs[k] );
        }
      }
      s = _mm_load_ps( ss ), c = _mm_load_ps( cs );
    }
  }
  template <void ( *F )( __m128d, __m128d &, __m128d & )>
  inline void checked_pd( __m128d x, __m128d &s, __m128d &c, double limit ) {
    F( x, s, c );
    int m = _mm_movemask_pd(
      _mm_cmpge_pd( _mm_andnot_pd( _mm_set1_pd( -0.0 ), x ), _mm_set1_pd( limit ) )
    );
    if( m ) {
      alignas( 16 ) double xs[2], ss[2], cs[2];
      _mm_store_pd( xs, x ), _mm_store_pd( ss, s ), _mm_store_pd( cs, c );
      for( int k = 0; k < 2; ++k ) {
        if( m & ( 1 << k ) ) {
          ss[k] = std::sin( xs[k] ), cs[k] = std::cos( xs[k] );
        }
      }
      s = _mm_load_pd( ss ), c = _mm_load_pd( cs );
    }
  }
#if defined( __AVX2__ )
  template <void ( *F )( __m256d, __m256d &, __m256d & )>
  inline void checked_pd4( __m256d x, __m256d &s, __m256d &c, double limit ) {
    F( x, s, c );
    int m = _mm256_movemask_pd( _mm256_cmp_pd(
      _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), x ), _mm256_set1_pd( limit ), _CMP_GE_OQ
    ) );
    if( m ) {
      alignas( 32 ) double xs[4], ss[4], cs[4];
      _mm256_store_pd( xs, x ), _mm256_store_pd( ss, s ), _mm256_store_pd( cs, c );
      for( int k = 0; k < 4; ++k ) {
        if( m & ( 1 << k ) ) {
          ss[k] = std::sin( xs[k] ), cs[k] = std::cos( xs[k] );
        }
      }
      s = _mm256_load_pd( ss ), c = _mm256_load_pd( cs );
    }
  }
#endif

  // Range limits: float reduction 8192 (Cephes); double reduction (incl. float dred) 1e9,
  // bounded by the int32 octant (|x| * 4/pi < 2^31).
  inline void sincos_ps_checked( __m128 x, __m128 &s, __m128 &c ) {
    checked_ps<sincos_ps>( x, s, c, 8192.0f );
  }
  inline void sincos_ps_dred_sse2_checked( __m128 x, __m128 &s, __m128 &c ) {
    checked_ps<sincos_ps_dred_sse2>( x, s, c, 1e9f );
  }
  inline void sincos_ps_dred_checked( __m128 x, __m128 &s, __m128 &c ) {
    checked_ps<sincos_ps_dred>( x, s, c, 1e9f );
  }
  inline void sincos_pd_checked( __m128d x, __m128d &s, __m128d &c ) {
    checked_pd<sincos_pd>( x, s, c, 1e9 );
  }
  inline void sincos_pd_split_checked( __m128d x, __m128d &s, __m128d &c ) {
    checked_pd<sincos_pd_split>( x, s, c, 1e9 );
  }
#if defined( POLY_HAVE_FMA )
  inline void sincos_pd_fma_checked( __m128d x, __m128d &s, __m128d &c ) {
    checked_pd<sincos_pd_fma>( x, s, c, 1e9 );
  }
  inline void sincos_pd_fma_fpoly_checked( __m128d x, __m128d &s, __m128d &c ) {
    checked_pd<sincos_pd_fma_fpoly>( x, s, c, 1e9 );
  }
#endif
#if defined( __AVX2__ )
  inline void sincos_pd4_checked( __m256d x, __m256d &s, __m256d &c ) {
    checked_pd4<sincos_pd4>( x, s, c, 1e9 );
  }
  inline void sincos_pd4_split_checked( __m256d x, __m256d &s, __m256d &c ) {
    checked_pd4<sincos_pd4_split>( x, s, c, 1e9 );
  }
  inline void sincos_pd4_fma_checked( __m256d x, __m256d &s, __m256d &c ) {
    checked_pd4<sincos_pd4_fma>( x, s, c, 1e9 );
  }
#endif

  inline void sincos_ps_via_split2( __m128 x, __m128 &s, __m128 &c ) {
    sincos_ps_via_pd2<sincos_pd_split_checked>( x, s, c );
  }
#if defined( POLY_HAVE_FMA )
  inline void sincos_ps_via_fma2( __m128 x, __m128 &s, __m128 &c ) {
    sincos_ps_via_pd2<sincos_pd_fma_checked>( x, s, c );
  }
  inline void sincos_ps_via_fma_fpoly2( __m128 x, __m128 &s, __m128 &c ) {
    sincos_ps_via_pd2<sincos_pd_fma_fpoly_checked>( x, s, c );
  }
#endif
#if defined( __AVX2__ )
  inline void sincos_ps_via_split4( __m128 x, __m128 &s, __m128 &c ) {
    sincos_ps_via_pd4<sincos_pd4_split_checked>( x, s, c );
  }
  inline void sincos_ps_via_fma4( __m128 x, __m128 &s, __m128 &c ) {
    sincos_ps_via_pd4<sincos_pd4_fma_checked>( x, s, c );
  }
#endif

} // namespace poly
