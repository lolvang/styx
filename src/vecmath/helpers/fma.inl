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
    // The compiler's own fused multiply-add, one instruction with FMA enabled: __builtin_fma in
    // clang and gcc (clang-cl too), the CRT's fma in MSVC, which MSVC compiles inline with
    // /arch:AVX2 and up (it calls the CRT only with /fp:strict). Not _mm_fmadd_sd and friends:
    // those need SSE registers, which the scalar build doesn't have, and MSVC keeps the move that
    // clears the upper lanes after each one (one more cycle per step of a Horner chain: MSVC's
    // scalar sin_cos took 5.4 ns per call, against 3.8 with this). Any other compiler stops here,
    // so the build says what to add instead of quietly losing the fused rounding. The negations
    // are exact, and the compilers fold them into vfmsub and vfnmadd.
#if defined( __clang__ ) || defined( __GNUC__ )
#define VECMATH_FMA64( a, b, c ) __builtin_fma( a, b, c )
#define VECMATH_FMA32( a, b, c ) __builtin_fmaf( a, b, c )
#elif defined( _MSC_VER )
#define VECMATH_FMA64( a, b, c ) ::fma( a, b, c )
#define VECMATH_FMA32( a, b, c ) ::fmaf( a, b, c )
#else
#error "vecmath: no fused multiply-add for this compiler; add its builtin in helpers/fma.inl"
#endif
    inline fp32 fmadd( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( a, b, c ); }
    inline fp32 fmsub( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( a, b, -c ); }
    inline fp32 fnmadd( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( -a, b, c ); }
    inline fp64 fmadd( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( a, b, c ); }
    inline fp64 fmsub( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( a, b, -c ); }
    inline fp64 fnmadd( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( -a, b, c ); }
#undef VECMATH_FMA64
#undef VECMATH_FMA32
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
