#pragma once

// fmadd, fmsub and fnmadd on scalars (namespace styx::helpers, not part of the API), used by the
// scalar code of every folder.

namespace styx {
  namespace helpers {

    // a * b + c, a * b - c and c - a * b, fused (one rounding) with VECMATH_HAS_FMA, else a
    // multiply and an add. The scalar code writes every multiply-add it fuses with these. Without
    // FMA the product is its own statement, so clang doesn't fuse it either when the CPU has FMA
    // but the level doesn't (e.g. v2 built for a v3 CPU).
#if defined( VECMATH_HAS_FMA )
    inline fp32 fmadd( fp32 a, fp32 b, fp32 c ) {
      return _mm_cvtss_f32( _mm_fmadd_ss( _mm_set_ss( a ), _mm_set_ss( b ), _mm_set_ss( c ) ) );
    }
    inline fp32 fmsub( fp32 a, fp32 b, fp32 c ) {
      return _mm_cvtss_f32( _mm_fmsub_ss( _mm_set_ss( a ), _mm_set_ss( b ), _mm_set_ss( c ) ) );
    }
    inline fp32 fnmadd( fp32 a, fp32 b, fp32 c ) {
      return _mm_cvtss_f32( _mm_fnmadd_ss( _mm_set_ss( a ), _mm_set_ss( b ), _mm_set_ss( c ) ) );
    }
    inline fp64 fmadd( fp64 a, fp64 b, fp64 c ) {
      return _mm_cvtsd_f64( _mm_fmadd_sd( _mm_set_sd( a ), _mm_set_sd( b ), _mm_set_sd( c ) ) );
    }
    inline fp64 fmsub( fp64 a, fp64 b, fp64 c ) {
      return _mm_cvtsd_f64( _mm_fmsub_sd( _mm_set_sd( a ), _mm_set_sd( b ), _mm_set_sd( c ) ) );
    }
    inline fp64 fnmadd( fp64 a, fp64 b, fp64 c ) {
      return _mm_cvtsd_f64( _mm_fnmadd_sd( _mm_set_sd( a ), _mm_set_sd( b ), _mm_set_sd( c ) ) );
    }
#else
    inline fp32 fmadd( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return p + c;
    }
    inline fp32 fmsub( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return p - c;
    }
    inline fp32 fnmadd( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return c - p;
    }
    inline fp64 fmadd( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return p + c;
    }
    inline fp64 fmsub( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return p - c;
    }
    inline fp64 fnmadd( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return c - p;
    }
#endif

  } // namespace helpers
} // namespace styx
