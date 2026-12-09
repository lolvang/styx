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

#if defined( VECMATH_HAS_SSE2 )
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

      // sin and cos of angle (|angle| < MAX_ARG), computed in SSE2 registers (v1 and up)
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

#else
      // The bits of a double, and back.
      union f64_bits {
        fp64     d;
        uint64_t u;
      };

      // The same operations in plain doubles and integers, for the scalar build (no SSE
      // registers): the same bits as the SSE2 code, fused where it fuses (helpers::fmadd). The
      // octant pick and the signs are bit masks on the results, as in the SSE2 code: they compile
      // the same way wherever the function is inlined. A ternary select was faster back to back
      // in isolation, but became a branch in clang's v3 kernels and AVX-512 mask moves at v4,
      // despite __builtin_unpredictable (chains' orbit camera 1-1.5 ns slower at v3 and v4, clang
      // and MSVC). A branch follows the angle's octant, so it mispredicts on varied angles (as
      // branches, clang's v3 scalar build took 3.5 ns per sin_cos on 16 repeating angles but 7.4
      // on random ones, against 4.2 for the SSE2 code on both).
      VECMATH_FORCE_INLINE sincos_res64 sincos_poly( fp64 angle ) {
        f64_bits a;
        a.d               = angle;
        uint64_t sign_sin = a.u & 0x8000000000000000ull;
        fp64     x        = std::fabs( angle );
        uint64_t j        = ( uint64_t( int32_t( x * FOPI ) ) + 1 ) & ~uint64_t( 1 ); // even
        // j as a double, exactly: j in the low bits of 2^52, then 2^52 subtracted. Not
        // fp64( j ): that is cvtsi2sd, which writes only the low half of its register, and where
        // clang picks a register the function got untouched from its caller, the conversion
        // waits for the caller's last write there (see sin_cos( fp32 ) in sincos.inl). This is a
        // move that writes the whole register.
        f64_bits yb;
        yb.u   = 0x4330000000000000ull | j;
        fp64 y = yb.d - 4503599627370496.0;

#if defined( VECMATH_HAS_FMA )
        // x - y * A as y * -A + x: the same bits, and MSVC then needs no xor to negate y
        x = fmadd( y, -PIO4_A, x );
        x = fmadd( y, -PIO4_B, x );
        x = fmadd( y, -PIO4_C, x );
#else
        x = x - y * PIO4_X1;
        x = x - y * PIO4_X2;
        x = x - y * PIO4_X3;
        x = x - y * PIO4_X4;
        x = x - y * PIO4_X5;
#endif

        sign_sin ^= ( j & 4 ) << 61;
        uint64_t sign_cos = ( ~( j - 2 ) & 4 ) << 61;
        uint64_t poly     = ( ( j & 2 ) >> 1 ) - 1; // all ones in octants 0, 1 (mod 4)

        fp64 z  = x * x;
        fp64 yc = C0;
        yc      = fmadd( yc, z, C1 );
        yc      = fmadd( yc, z, C2 );
        yc      = fmadd( yc, z, C3 );
        yc      = fmadd( yc, z, C4 );
        yc      = fmadd( yc, z, C5 );
        yc      = yc * z * z;
        yc      = ( yc - z * 0.5 ) + 1.0;
        fp64 ys = S0;
        ys      = fmadd( ys, z, S1 );
        ys      = fmadd( ys, z, S2 );
        ys      = fmadd( ys, z, S3 );
        ys      = fmadd( ys, z, S4 );
        ys      = fmadd( ys, z, S5 );
        ys      = fmadd( ys * z, x, x );

        // octants 0, 1 (mod 4): sin = ys, cos = yc; otherwise swapped
        f64_bits sb, cb, rs, rc;
        sb.d = ys;
        cb.d = yc;
        rs.u = ( ( sb.u & poly ) | ( cb.u & ~poly ) ) ^ sign_sin;
        rc.u = ( ( cb.u & poly ) | ( sb.u & ~poly ) ) ^ sign_cos;
        sincos_res64 r;
        r.sin = rs.d;
        r.cos = rc.d;
        return r;
      }
#endif

    } // namespace sincos
  } // namespace helpers
} // namespace styx
