#pragma once

// The polynomial sin_cos of sincos.inl (namespace styx::helpers::sincos, not part of the API).

namespace styx {
  namespace helpers {
    namespace sincos {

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
      inline sincos_res64 sincos_poly( __m128d x ) {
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
        yc =
          _mm_add_pd( _mm_sub_pd( yc, _mm_mul_pd( z, _mm_set1_pd( 0.5 ) ) ), _mm_set1_pd( 1.0 ) );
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
      inline sincos_res64 sincos_poly( fp64 angle ) { return sincos_poly( _mm_set1_pd( angle ) ); }

    } // namespace sincos
  } // namespace helpers
} // namespace styx
