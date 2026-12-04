#pragma once

#include <cmath>
#include <cstdint>
#include <immintrin.h>
#include <utility>

// define FEPS and DEPS as 4*machine_epsilon for binary32 and binary64
#define FEPS ( fp32( 4 * 1.19e-07 ) )
#define DEPS ( fp64( 4 * 2.22e-16 ) )

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef abs_def
#define abs_def( a ) ( ( ( a ) > 0 ) ? ( a ) : ( -a ) )
#endif

// The double types use an AVX path, so they may use bare __m256d values and _mm256_* intrinsics.
// Without it no code may hold a bare __m256d value: MSVC moves those with AVX instructions even
// when not building for AVX. Cross-type conversions use vec_union instead (see below).
#if defined( VECMATH_AVX ) || defined( VECMATH_AVX2 )
#define VECMATH_AVX_DOUBLE
#endif
namespace styx {
#if defined( USE_FAST_INTS )
  typedef int_fast8_t  int8;
  typedef int_fast16_t int16;
  typedef int_fast32_t int32;
  typedef int_fast64_t int64;

  typedef uint_fast8_t  uint8;
  typedef uint_fast16_t uint16;
  typedef uint_fast32_t uint32;
  typedef uint_fast64_t uint64;
#else
  typedef int8_t  int8;
  typedef int16_t int16;
  typedef int32_t int32;
  typedef int64_t int64;

  typedef uint8_t  uint8;
  typedef uint16_t uint16;
  typedef uint32_t uint32;
  typedef uint64_t uint64;
#endif

  typedef float  fp32;
  typedef double fp64;

  // Read one lane of a SIMD register. MSVC exposes lanes as union members,
  // clang and gcc as vector subscripts.
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp32 lane( const __m128 &v, int i ) { return v.m128_f32[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v.m256d_f64[i]; }
#else
  inline fp32 lane( const __m128 &v, int i ) { return v[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v[i]; }
#endif

#if defined( VECMATH_FAST_NORM ) && ( defined( VECMATH_SSE4 ) || defined( VECMATH_SSE2 ) )
  // VECMATH_FAST_NORM: the float norm multiplies by an approximate 1 / sqrt instead of taking a
  // square root and dividing (see explorations/fast_norm). len keeps sqrt: it was no faster.

  // True when lane 0 of s is a positive, normal, finite float: the range where fast_rsqrt is
  // accurate. Zero, denormals, inf, NaN and negatives take the exact code.
  inline bool fast_norm_ok( const __m128 &s ) {
    uint32 bits = uint32( _mm_cvtsi128_si32( _mm_castps_si128( s ) ) );
    return bits - 0x00800000u < 0x7f800000u - 0x00800000u;
  }

  // 1 / sqrt( s ) per lane: rsqrt (12 bits) and one Newton step, y ( 1.5 - 0.5 s y^2 ), about
  // 22 bits. rsqrt differs between CPU vendors, so the result can too.
  inline __m128 fast_rsqrt( const __m128 &s ) {
    __m128 y   = _mm_rsqrt_ps( s );
    __m128 hs  = _mm_mul_ps( s, _mm_set1_ps( 0.5f ) );
    __m128 hsy = _mm_mul_ps( hs, _mm_mul_ps( y, y ) );
    return _mm_mul_ps( y, _mm_sub_ps( _mm_set1_ps( 1.5f ), hsy ) );
  }
#endif

  inline fp32 reps( fp32 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return ( e > 0 ) ? ( FEPS * fp32( 1 << ( e ) ) ) : FEPS;
  }

  inline fp64 reps( fp64 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return ( e > 0 ) ? ( DEPS * fp64( 1ull << ( e ) ) ) : DEPS;
  }

  inline bool close( fp32 a, fp32 b ) { return abs_def( ( a - b ) ) < reps( a ); }

  inline bool close( fp64 a, fp64 b ) { return abs_def( ( a - b ) ) < reps( a ); }

  inline fp32  sgn( fp32 val ) { return std::copysign( 1.f, val ); }
  inline fp64  sgn( fp64 val ) { return std::copysign( 1.0, val ); }
  inline int64 sgn( int64 val ) { return int64( ( 0LL <= val ) - ( val < 0LL ) ); }
  inline int32 sgn( int32 val ) { return int32( ( 0 <= val ) - ( val < 0 ) ); }

  /*
  inline bool leq(const scalar a, const scalar b)     { return close(a, b)   || a<b;  }
  inline bool geq(const scalar a, const scalar b)     { return close(a, b)   || a>b;  }
  inline bool less(const scalar a, const scalar b)    { return !(close(a, b) || a>b); }
  inline bool greater(const scalar a, const scalar b) { return !(close(a, b) || a<b); }
  inline bool close(const vec3 &a, const vec3 &b) {
    return close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z);
  }
  inline bool operator < (const vec3 &a, const vec3 &b) {
    return a.x<b.x && a.y < b.y && a.z < b.z;
  }
  inline bool operator > (const vec3 &a, const vec3 &b) {
    return a.x > b.x && a.y > b.y && a.z > b.z;
  }
  inline bool operator <= (const vec3 &a, const vec3 &b) {
    return a.x <= b.x && a.y <= b.y && a.z <= b.z;
  }
  inline bool operator >= (const vec3 &a, const vec3 &b) {
    return a.x >= b.x && a.y >= b.y && a.z >= b.z;
  }
  */

  struct vec2;
  struct vec2f;
  struct vec3;
  struct vec3f;
  struct vec4;
  struct vec4f;
  struct quat;
  struct quatf;
  struct mat2;
  struct mat2f;
  struct mat3;
  struct mat3f;
  struct mat4;
  struct mat4f;
  struct vec_union_f {
    union alignas( 16 ) {
      __m128 s;
      fp32   a[4];
      struct {
        fp32 x, y, z, w;
      };
      struct {
        fp32 i, j, k, r;
      };
    };
  };
  // Storage of the double types, and the type the conversion API passes (to256d(), constructors
  // and assignments from it, matN rows), so e.g. vec4( v3 ) and v3 = v4 just work. Only the AVX
  // paths touch .s: MSVC moves a bare __m256d with AVX instructions even when not building for
  // AVX. Everything else goes through .a or .h, which compile to SSE (or scalar) code on every
  // compiler and merge into single AVX instructions where AVX is enabled.
  struct vec_union {
    union alignas( 32 ) {
      __m256d s;
      fp64    a[4];
      __m128d h[2]; // SSE halves: lanes 0-1 and 2-3
      struct {
        fp64 x, y, z, w;
      };
      struct {
        fp64 i, j, k, r;
      };
    };
  };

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

  inline fp64 clamp( fp64 a, fp64 lo, fp64 hi ) {
    fp64 t = max_define( lo, a );
    return min_define( t, hi );
  }
  inline fp32 clampf( fp32 a, fp32 lo, fp32 hi ) {
    fp32 t = max_define( lo, a );
    return min_define( t, hi );
  }

} // namespace styx

// Trigonometry: sin and cos of one angle, computed together.
//
// Quality vs speed, chosen with one define (default: quality):
//   default            Same algorithm on every compiler and SIMD path. Double: polynomial with an
//                      exact range reduction, within 1-2 ulp of the C library, and within 1 ulp
//                      near the zeros of sin/cos. Float: computed in double and rounded, so it is
//                      correctly rounded.
//   VECMATH_FAST_TRIG  Fastest version per compiler. MSVC: Intel SVML (_mm_sincos_ps/pd, up to
//                      2 ulp for float, 4 ulp for double). Clang/gcc: double as above; float with a
//                      float polynomial on a double-precision reduction (within 2 ulp).
//
// Method (Cephes, Stephen L. Moshier): |x| = j*pi/4 + r with j even and |r| <= pi/4; sin(r) and
// cos(r) are short minimax polynomials and j selects which one is sin or cos and the signs.
// The reduction r = |x| - j*pi/4 must keep r accurate when it is tiny (near the zeros of sin and
// cos), which needs pi/4 to more bits than a double holds:
//   - with FMA: pi/4 = A + B + C, each subtraction one fused multiply-add (one rounding);
//   - without FMA: pi/4 split in 5 parts whose first 4 have <= 22 significant bits, so every
//     product j * part is exact for an int32 j and only the subtractions round.
// |x| >= 1e9 (j must fit in an int32), inf and NaN go to std::sin / std::cos.
// Only SSE2 is used, so this works on every path, including the scalar ones.

#if defined( __FMA__ ) || ( defined( _MSC_VER ) && !defined( __clang__ ) && defined( __AVX2__ ) )
#define VECMATH_SINCOS_FMA // AVX2 CPUs all have FMA; MSVC defines no __FMA__ macro
#endif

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

    inline __m128i even( __m128i j ) {
      return _mm_and_si128( _mm_add_epi32( j, _mm_set1_epi32( 1 ) ), _mm_set1_epi32( ~1 ) );
    }

    // sin and cos of angle (|angle| < MAX_ARG), computed in SSE2 registers
    inline sincos_res64 sincos_poly( fp64 angle ) {
      __m128d x        = _mm_set1_pd( angle );
      __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
      x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );

      __m128i j = even( _mm_cvttpd_epi32( _mm_mul_pd( x, _mm_set1_pd( FOPI ) ) ) ); // [j0, j1, 0, 0]
      __m128d y = _mm_cvtepi32_pd( j );
      // each j in both 32-bit halves of its 64-bit lane, so 32-bit masks are 64-bit masks
      __m128i jj = _mm_shuffle_epi32( j, _MM_SHUFFLE( 1, 1, 0, 0 ) );

#if defined( VECMATH_SINCOS_FMA )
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
        _mm_cmpeq_epi32( _mm_and_si128( jj, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() ) );
      __m128d sign_cos = _mm_castsi128_pd( _mm_slli_epi64(
        _mm_andnot_si128( _mm_sub_epi32( jj, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 61 ) );
      sign_sin         = _mm_xor_pd( sign_sin, swap_sin );

      __m128d z  = _mm_mul_pd( x, x );
      __m128d yc = _mm_set1_pd( C0 );
      yc         = _mm_add_pd( _mm_mul_pd( yc, z ), _mm_set1_pd( C1 ) );
      yc         = _mm_add_pd( _mm_mul_pd( yc, z ), _mm_set1_pd( C2 ) );
      yc         = _mm_add_pd( _mm_mul_pd( yc, z ), _mm_set1_pd( C3 ) );
      yc         = _mm_add_pd( _mm_mul_pd( yc, z ), _mm_set1_pd( C4 ) );
      yc         = _mm_add_pd( _mm_mul_pd( yc, z ), _mm_set1_pd( C5 ) );
      yc         = _mm_mul_pd( _mm_mul_pd( yc, z ), z );
      yc = _mm_add_pd( _mm_sub_pd( yc, _mm_mul_pd( z, _mm_set1_pd( 0.5 ) ) ), _mm_set1_pd( 1.0 ) );
      __m128d ys = _mm_set1_pd( S0 );
      ys         = _mm_add_pd( _mm_mul_pd( ys, z ), _mm_set1_pd( S1 ) );
      ys         = _mm_add_pd( _mm_mul_pd( ys, z ), _mm_set1_pd( S2 ) );
      ys         = _mm_add_pd( _mm_mul_pd( ys, z ), _mm_set1_pd( S3 ) );
      ys         = _mm_add_pd( _mm_mul_pd( ys, z ), _mm_set1_pd( S4 ) );
      ys         = _mm_add_pd( _mm_mul_pd( ys, z ), _mm_set1_pd( S5 ) );
      ys         = _mm_add_pd( _mm_mul_pd( _mm_mul_pd( ys, z ), x ), x );

      // octants 0, 1 (mod 4): sin = ys, cos = yc; otherwise swapped
      sincos_res64 r;
      r.sin = _mm_cvtsd_f64(
        _mm_xor_pd( _mm_or_pd( _mm_and_pd( poly_mask, ys ), _mm_andnot_pd( poly_mask, yc ) ),
                    sign_sin ) );
      r.cos = _mm_cvtsd_f64(
        _mm_xor_pd( _mm_or_pd( _mm_and_pd( poly_mask, yc ), _mm_andnot_pd( poly_mask, ys ) ),
                    sign_cos ) );
      return r;
    }

#if defined( VECMATH_FAST_TRIG ) && !( defined( _MSC_VER ) && !defined( __clang__ ) )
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
        _mm_cmpeq_epi32( _mm_and_si128( j, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() ) );
      __m128 sign_cos = _mm_castsi128_ps( _mm_slli_epi32(
        _mm_andnot_si128( _mm_sub_epi32( j, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 29 ) );
      sign_sin        = _mm_xor_ps( sign_sin, swap_sin );

      __m128 z  = _mm_mul_ps( r, r );
      __m128 yc = _mm_add_ps( _mm_mul_ps( _mm_set1_ps( 2.443315711809948e-5f ), z ),
                              _mm_set1_ps( -1.388731625493765e-3f ) );
      yc        = _mm_add_ps( _mm_mul_ps( yc, z ), _mm_set1_ps( 4.166664568298827e-2f ) );
      yc        = _mm_mul_ps( _mm_mul_ps( yc, z ), z );
      yc = _mm_add_ps( _mm_sub_ps( yc, _mm_mul_ps( z, _mm_set1_ps( 0.5f ) ) ), _mm_set1_ps( 1.0f ) );
      __m128 ys = _mm_add_ps( _mm_mul_ps( _mm_set1_ps( -1.9515295891e-4f ), z ),
                              _mm_set1_ps( 8.3321608736e-3f ) );
      ys        = _mm_add_ps( _mm_mul_ps( ys, z ), _mm_set1_ps( -1.6666654611e-1f ) );
      ys        = _mm_add_ps( _mm_mul_ps( _mm_mul_ps( ys, z ), r ), r );

      sincos_res32 res;
      res.sin = _mm_cvtss_f32(
        _mm_xor_ps( _mm_or_ps( _mm_and_ps( poly_mask, ys ), _mm_andnot_ps( poly_mask, yc ) ),
                    sign_sin ) );
      res.cos = _mm_cvtss_f32(
        _mm_xor_ps( _mm_or_ps( _mm_and_ps( poly_mask, yc ), _mm_andnot_ps( poly_mask, ys ) ),
                    sign_cos ) );
      return res;
    }
#endif

  } // namespace sincos_impl

#if defined( VECMATH_FAST_TRIG ) && defined( _MSC_VER ) && !defined( __clang__ )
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

#if defined( VECMATH_FAST_TRIG )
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

namespace styx {

  struct mat2 {
    vec_union _r[2];

    mat2() {}
    explicit mat2( fp64 s );

    mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 );

    mat2( const vec2 &r0, const vec2 &r1 );
    mat2( const __m128 &r0, const __m128 &r1 );
    explicit mat2( const vec_union &r0, const vec_union &r1 );

    explicit mat2( const mat2f &m ); // change of precision

    mat2 &operator=( const mat2 &o );
    mat2 &operator+=( const mat2 &o );
    mat2 &operator-=( const mat2 &o );
    mat2 &operator*=( const mat2 &o );
    mat2 &operator*=( fp64 o );
    mat2 &operator/=( fp64 o );

    vec2 &operator()( uint32 n ); // row as vec3
    fp64 &operator()( uint32 row, uint32 col );

    static mat2 identity();
  };

  bool operator==( const mat2 &a, const mat2 &b );
  bool operator!=( const mat2 &a, const mat2 &b );
  bool close( const mat2 &a, const mat2 &b );

  mat2 operator+( const mat2 &a, const mat2 &b ); // element-wise add
  mat2 operator-( const mat2 &a, const mat2 &b ); // element-wise subtract
  mat2 operator*( const mat2 &a, const mat2 &b ); // matrix multiplication
  vec2 operator*( const vec2 &v, const mat2 &m ); // row-vector * matrix mul
  vec2 operator*( const mat2 &m, const vec2 &v ); // matrix * columnt vector mul
  mat2 operator*( const mat2 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat2 operator*( const fp64 v, const mat2 &m );  // elemtwise multiplication by scalar
  mat2 operator/( const mat2 &m, const fp64 &s ); // elementwise division by scalar

  mat2 transpose( const mat2 &m );
  fp64 determinant( const mat2 &m );
  mat2 inverse( const mat2 &m );
  mat2 per_elem_mul( const mat2 &a, const mat2 &b );

} // namespace styx

namespace styx {

  struct mat2f {
    vec_union_f _r[2];

    mat2f() {}
    explicit mat2f( fp32 s );

    mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 );

    mat2f( const vec2f &r0, const vec2f &r1 );
    mat2f( const __m128 &r0, const __m128 &r1 );
    explicit mat2f( const vec_union &r0, const vec_union &r1 );

    explicit mat2f( const mat2 &m ); // change of precision

    mat2f &operator=( const mat2f &o );
    mat2f &operator+=( const mat2f &o );
    mat2f &operator-=( const mat2f &o );
    mat2f &operator*=( const mat2f &o );
    mat2f &operator*=( fp32 o );
    mat2f &operator/=( fp32 o );

    vec2f &operator()( uint32 n ); // row as vec
    fp32 & operator()( uint32 row, uint32 col );

    static mat2f identity();
  };

  bool operator==( const mat2f &a, const mat2f &b );
  bool operator!=( const mat2f &a, const mat2f &b );
  bool close( const mat2f &a, const mat2f &b );

  mat2f operator+( const mat2f &a, const mat2f &b ); // element-wise add
  mat2f operator-( const mat2f &a, const mat2f &b ); // element-wise subtract
  mat2f operator*( const mat2f &a, const mat2f &b ); // matrix multiplication
  vec2f operator*( const vec2f &v, const mat2f &m ); // row-vector * matrix mul
  vec2f operator*( const mat2f &m, const vec2f &v ); // matrix * column vector mul
  mat2f operator*( const mat2f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat2f operator*( const fp32 v, const mat2f &m );   // elemtwise multiplication by scalar
  mat2f operator/( const mat2f &m, const fp32 &s );  // elementwise division by scalar

  mat2f transpose( const mat2f &m );
  fp32  determinant( const mat2f &m );
  mat2f inverse( const mat2f &m );
  mat2f per_elem_mul( const mat2f &a, const mat2f &b );

} // namespace styx

namespace styx {

  struct mat3 {
    vec_union _r[3];

    mat3() {}
    explicit mat3( fp64 s );
    // clang-format off
      mat3(
        fp64 m00, fp64 m01, fp64 m02,
        fp64 m10, fp64 m11, fp64 m12,
        fp64 m20, fp64 m21, fp64 m22
      );
    // clang-format on
    mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 );
    mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
    explicit mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3( const mat3f &m ); // change of precision

    mat3 &operator=( const mat3 &o );
    mat3 &operator+=( const mat3 &o );
    mat3 &operator-=( const mat3 &o );
    mat3 &operator*=( const mat3 &o );
    mat3 &operator*=( fp64 o );
    mat3 &operator/=( fp64 o );

    vec3 &operator()( uint32 n ); // row as vec3
    fp64 &operator()( uint32 row, uint32 col );

    static mat3 identity();
  };

  bool operator==( const mat3 &a, const mat3 &b );
  bool operator!=( const mat3 &a, const mat3 &b );
  bool close( const mat3 &a, const mat3 &b );

  mat3 operator+( const mat3 &a, const mat3 &b ); // element-wise add
  mat3 operator-( const mat3 &a, const mat3 &b ); // element-wise subtract
  mat3 operator*( const mat3 &a, const mat3 &b ); // matrix multiplication
  vec3 operator*( const vec3 &v, const mat3 &m ); // row-vector * matrix mul
  vec3 operator*( const mat3 &m, const vec3 &v ); // matrix * columnt vector mul
  mat3 operator*( const mat3 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat3 operator*( const fp64 v, const mat3 &m );  // elemtwise multiplication by scalar
  mat3 operator/( const mat3 &m, const fp64 &s ); // elementwise division by scalar

  mat3 transpose( const mat3 &m );
  fp64 determinant( const mat3 &m );
  mat3 inverse( const mat3 &m );
  mat3 per_elem_mul( const mat3 &a, const mat3 &b );

} // namespace styx

namespace styx {

  struct mat3f {
    vec_union_f _r[3];

    mat3f() {}
    explicit mat3f( fp32 s );
    // clang-format off
      mat3f(
        fp32 m00, fp32 m01, fp32 m02,
        fp32 m10, fp32 m11, fp32 m12,
        fp32 m20, fp32 m21, fp32 m22
      );
    // clang-format on
    mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 );
    mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
    explicit mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3f( const mat3 &m ); // change of precision

    mat3f &operator=( const mat3f &o );
    mat3f &operator+=( const mat3f &o );
    mat3f &operator-=( const mat3f &o );
    mat3f &operator*=( const mat3f &o );
    mat3f &operator*=( fp32 o );
    mat3f &operator/=( fp32 o );

    vec3f &operator()( uint32 n ); // row as vec3
    fp32 & operator()( uint32 row, uint32 col );

    static mat3f identity();
  };

  bool operator==( const mat3f &a, const mat3f &b );
  bool operator!=( const mat3f &a, const mat3f &b );
  bool close( const mat3f &a, const mat3f &b );

  mat3f operator+( const mat3f &a, const mat3f &b ); // element-wise add
  mat3f operator-( const mat3f &a, const mat3f &b ); // element-wise subtract
  mat3f operator*( const mat3f &a, const mat3f &b ); // matrix multiplication
  vec3f operator*( const vec3f &v, const mat3f &m ); // row-vector * matrix mul
  mat3f operator*( const mat3f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat3f operator*( const fp32 v, const mat3f &m );   // elemtwise multiplication by scalar
  vec3f operator*( const mat3f &m, const vec3f &v ); // matrix * columnt vector mul

  mat3f operator/( const mat3f &m, const fp32 &s ); // elementwise division by scalar

  mat3f transpose( const mat3f &m );
  fp32  determinant( const mat3f &m );
  mat3f inverse( const mat3f &m );
  mat3f per_elem_mul( const mat3f &a, const mat3f &b );

} // namespace styx

namespace styx {

  struct mat4 {
    vec_union _r[4];

    mat4() {}
    explicit mat4( fp64 s );
    // clang-format off
    mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    );
    // clang-format on
    mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 );
    mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
    explicit mat4( const vec_union &r0, const vec_union &r1, const vec_union &r2,
                   const vec_union &r3 );

    explicit mat4( const mat4f &m ); // change of precision

    mat4 &operator=( const mat4 &o );
    mat4 &operator+=( const mat4 &o );
    mat4 &operator-=( const mat4 &o );
    mat4 &operator*=( const mat4 &o );
    mat4 &operator*=( fp64 o );
    mat4 &operator/=( fp64 o );

    vec4 &operator()( uint32 n ); // row as vec4
    fp64 &operator()( uint32 row, uint32 col );

    static mat4 identity();
  };

  bool operator==( const mat4 &a, const mat4 &b );
  bool operator!=( const mat4 &a, const mat4 &b );
  bool close( const mat4 &a, const mat4 &b );

  mat4 operator+( const mat4 &m );
  mat4 operator-( const mat4 &m );

  mat4 operator+( const mat4 &a, const mat4 &b ); // Element-wise add
  mat4 operator-( const mat4 &a, const mat4 &b ); // Element-wise subtract
  mat4 operator*( const mat4 &a, const mat4 &b ); // Matrix multiplication
  vec4 operator*( const vec4 &v, const mat4 &m ); // row vector *matrix mul
  vec4 operator*( const mat4 &m, const vec4 &v ); // matrix * column vector mul
  mat4 operator*( const mat4 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat4 operator*( const fp64 v, const mat4 &m );  // elemtwise multiplication by scalar
  mat4 operator/( const mat4 &m, const fp64 &s ); // elementwise division by scalar

  mat4 transpose( const mat4 &m );
  fp64 determinant( const mat4 &m );
  mat4 inverse( const mat4 &m );
  mat4 per_elem_mul( const mat4 &a, const mat4 &b );

} // namespace styx

namespace styx {

  struct mat4f {
    vec_union_f _r[4];

    mat4f() {}
    explicit mat4f( fp32 s );
    // clang-format off
      mat4f(
        fp32 m00, fp32 m01, fp32 m02, fp32 m03,
        fp32 m10, fp32 m11, fp32 m12, fp32 m13,
        fp32 m20, fp32 m21, fp32 m22, fp32 m23,
        fp32 m30, fp32 m31, fp32 m32, fp32 m33
      );
    // clang-format on
    mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 );
    mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
    explicit mat4f( const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3 );

    explicit mat4f( const mat4 &m ); // change of precision

    mat4f &operator=( const mat4f &o );
    mat4f &operator+=( const mat4f &o );
    mat4f &operator-=( const mat4f &o );
    mat4f &operator*=( const mat4f &o );
    mat4f &operator*=( fp32 o );
    mat4f &operator/=( fp32 o );

    vec4f &operator()( uint32 n ); // row as vec4
    fp32 & operator()( uint32 row, uint32 col );

    static mat4f identity();
  };

  bool operator==( const mat4f &a, const mat4f &b );
  bool operator!=( const mat4f &a, const mat4f &b );
  bool close( const mat4f &a, const mat4f &b );

  mat4f operator+( const mat4f &m );
  mat4f operator-( const mat4f &m );

  mat4f operator+( const mat4f &a, const mat4f &b ); // Element-wise add
  mat4f operator-( const mat4f &a, const mat4f &b ); // Element-wise subtract
  mat4f operator*( const mat4f &a, const mat4f &b ); // Matrix multiplication
  vec4f operator*( const vec4f &v, const mat4f &m ); // row vector *matric mul
  vec4f operator*( const mat4f &m, const vec4f &v ); // matric * column vector mul
  mat4f operator*( const mat4f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat4f operator*( const fp32 v, const mat4f &m );   // elemtwise multiplication by scalar
  mat4f operator/( const mat4f &m, const fp32 &s );  // Element-wise divide by scalar

  mat4f transpose( const mat4f &m );
  fp32  determinant( const mat4f &m );
  mat4f inverse( const mat4f &m );
  mat4f per_elem_mul( const mat4f &a, const mat4f &b );

} // namespace styx

namespace styx {

  struct vec3;

  struct quat : public vec_union {
    quat() {}
    quat( fp64 x, fp64 y, fp64 z, fp64 w );
    quat( const vec3 &v, fp64 s );
    explicit quat( fp64 s );
    quat( const __m128 &d );
    explicit quat( const vec_union &d );
    explicit quat( const vec_union_f &d );
#if defined( VECMATH_AVX_DOUBLE )
    quat( const __m256d &d );
#endif

    quat &operator=( const quat &o );
    quat &operator=( const __m128 &o );
#if defined( VECMATH_AVX_DOUBLE )
    quat &operator=( const __m256d &o );
#endif
    quat &operator+=( const quat &o );
    quat &operator-=( const quat &o );
    quat &operator*=( const quat &o );
    quat &operator*=( fp64 o );
    quat &operator/=( const quat &o );
    quat &operator/=( fp64 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp64 operator()( uint32 n );

    // generator functions
    static quat identity();
    static quat rotation( const vec3 &unit_axel, fp64 radians );
    static quat rotation_x( fp64 radians );
    static quat rotation_y( fp64 radians );
    static quat rotation_z( fp64 radians );
  };

  // Comparison operators
  bool operator==( const quat &a, const quat &b );
  bool operator!=( const quat &a, const quat &b );
  bool close( const quat &a, const quat &b );

  // Unary operators
  inline quat operator+( const quat &v ) { return v; };
  quat        operator-( const quat &v );

  // Binary operators
  quat operator+( const quat &a, const quat &b );
  quat operator-( const quat &a, const quat &b );
  quat operator*( const quat &a, const quat &b );
  quat operator*( const quat &a, fp64 b );
  quat operator*( fp64 a, const quat &b );
  quat operator/( const quat &a, fp64 b );

  // operations functions
  fp64 dot( const quat &a, const quat &b );
  fp64 len( const quat &a );
  fp64 len_sqr( const quat &a );
  quat norm( const quat &a );
  quat clamp( const quat &a, const quat &min, const quat &max );
  quat emin( const quat &a, const quat &b );
  quat emax( const quat &a, const quat &b );
  quat conj( const quat &a );
  vec3 rotate( const vec3 &v, const quat &r );
  quat sgn( const quat &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec3f;

  struct quatf : public vec_union_f {
    quatf() {}
    quatf( fp32 x, fp32 y, fp32 z, fp32 w );
    quatf( const vec3f &v, fp32 s );
    explicit quatf( fp32 s );
    quatf( const __m128 &d );
    explicit quatf( const vec_union &d );
    explicit quatf( const vec_union_f &d );

    quatf &operator=( const quatf &o );
    quatf &operator=( const __m128 &o );
    quatf &operator+=( const quatf &o );
    quatf &operator-=( const quatf &o );
    quatf &operator*=( const quatf &o );
    quatf &operator*=( fp32 o );
    quatf &operator/=( const quatf &o );
    quatf &operator/=( fp32 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp32 operator()( uint32 n );

    // generator functions
    static quatf identity();
    static quatf rotation( const vec3f &unit_axel, fp32 radians );
    static quatf rotation_x( fp32 radians );
    static quatf rotation_y( fp32 radians );
    static quatf rotation_z( fp32 radians );
  };

  // Comparison operators
  bool operator==( const quatf &a, const quatf &b );
  bool operator!=( const quatf &a, const quatf &b );
  bool close( const quatf &a, const quatf &b );

  // Unary operators
  inline quatf operator+( const quatf &v ) { return v; };
  quatf        operator-( const quatf &v );

  // Binary operators
  quatf operator+( const quatf &a, const quatf &b );
  quatf operator-( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, fp32 b );
  quatf operator*( fp32 a, const quatf &b );
  quatf operator/( const quatf &a, fp32 b );

  // operations functions
  fp32  dot( const quatf &a, const quatf &b );
  fp32  len( const quatf &a );
  fp32  len_sqr( const quatf &a );
  quatf norm( const quatf &a );
  quatf clamp( const quatf &a, const quatf &min, const quatf &max );
  quatf emin( const quatf &a, const quatf &b );
  quatf emax( const quatf &a, const quatf &b );
  quatf conj( const quatf &a );
  vec3f rotate( const vec3f &v, const quatf &r );
  quatf sgn( const quatf &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec2 : public vec_union {
    vec2() {}
    vec2( fp64 x, fp64 y );
    explicit vec2( fp64 s );
    vec2( const __m128 &d );
    explicit vec2( const vec_union &d );
    explicit vec2( const vec_union_f &d );
#if defined( VECMATH_AVX_DOUBLE )
    vec2( const __m256d &d );
#endif

    vec2 &operator=( const vec2 &o );
    vec2 &operator=( const __m128 &o );
#if defined( VECMATH_AVX_DOUBLE )
    vec2 &operator=( const __m256d &o );
#endif
    vec2 &operator+=( const vec2 &o );
    vec2 &operator+=( const fp64 s );
    vec2 &operator-=( const vec2 &o );
    vec2 &operator-=( const fp64 s );
    vec2 &operator*=( const vec2 &o );
    vec2 &operator*=( fp64 o );
    vec2 &operator/=( const vec2 &o );
    vec2 &operator/=( fp64 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp64 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec2 &a, const vec2 &b );
  bool operator!=( const vec2 &a, const vec2 &b );
  bool close( const vec2 &a, const vec2 &b );

  // Unary operators
  inline vec2 operator+( const vec2 &v ) { return v; };
  vec2        operator-( const vec2 &v );

  // Binary operators
  vec2 operator+( const vec2 &a, const vec2 &b );
  vec2 operator+( const vec2 &v, const fp64 s );
  vec2 operator+( const fp64 s, const vec2 &v );
  vec2 operator-( const vec2 &a, const vec2 &b );
  vec2 operator-( const vec2 &v, const fp64 s );
  vec2 operator-( const fp64 s, const vec2 &v );
  vec2 operator*( const vec2 &a, const vec2 &b );
  vec2 operator*( const vec2 &v, const fp64 s );
  vec2 operator*( const fp64 s, const vec2 &v );
  vec2 operator/( const vec2 &a, const vec2 &b );
  vec2 operator/( const vec2 &v, const fp64 s );
  vec2 operator/( const fp64 s, const vec2 &v );

  fp64 dot( const vec2 &a, const vec2 &b );
  fp64 len( const vec2 &a );
  fp64 len_sqr( const vec2 &a );
  vec2 norm( const vec2 &v );
  vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max );
  vec2 emin( const vec2 &a, const vec2 &b );
  vec2 emax( const vec2 &a, const vec2 &b );
  vec2 rot_90( const vec2 &a );
  vec2 rot_n90( const vec2 &a );
  vec2 sgn( const vec2 &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1

} // namespace styx

namespace styx {

  struct vec2f : public vec_union_f {
    vec2f() {}
    vec2f( fp32 x, fp32 y );
    explicit vec2f( fp32 s );
    vec2f( const __m128 &d );
    explicit vec2f( const vec_union &d );
    explicit vec2f( const vec_union_f &d );

    vec2f &operator=( const vec2f &o );
    vec2f &operator=( const __m128 &o );
    vec2f &operator+=( const vec2f &o );
    vec2f &operator+=( const fp32 s );
    vec2f &operator-=( const vec2f &o );
    vec2f &operator-=( const fp32 s );
    vec2f &operator*=( const vec2f &o );
    vec2f &operator*=( fp32 o );
    vec2f &operator/=( const vec2f &o );
    vec2f &operator/=( fp32 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp32 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec2f &a, const vec2f &b );
  bool operator!=( const vec2f &a, const vec2f &b );
  bool close( const vec2f &a, const vec2f &b );

  // Unary operators
  inline vec2f operator+( const vec2f &v ) { return v; };
  vec2f        operator-( const vec2f &v );

  // Binary operators
  vec2f operator+( const vec2f &a, const vec2f &b );
  vec2f operator+( const vec2f &v, const fp32 s );
  vec2f operator+( const fp32 s, const vec2f &v );
  vec2f operator-( const vec2f &a, const vec2f &b );
  vec2f operator-( const vec2f &v, const fp32 s );
  vec2f operator-( const fp32 s, const vec2f &v );
  vec2f operator*( const vec2f &a, const vec2f &b );
  vec2f operator*( const vec2f &v, const fp32 s );
  vec2f operator*( const fp32 s, const vec2f &v );
  vec2f operator/( const vec2f &a, const vec2f &b );
  vec2f operator/( const vec2f &v, const fp32 s );
  vec2f operator/( const fp32 s, const vec2f &v );

  fp32  dot( const vec2f &a, const vec2f &b );
  fp32  len( const vec2f &a );
  fp32  len_sqr( const vec2f &a );
  vec2f norm( const vec2f &v );
  vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max );
  vec2f emin( const vec2f &a, const vec2f &b );
  vec2f emax( const vec2f &a, const vec2f &b );
  vec2f rot_90( const vec2f &a );
  vec2f rot_n90( const vec2f &a );
  vec2f sgn( const vec2f &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1

} // namespace styx

namespace styx {

  struct vec3 : public vec_union {
    vec3() {}
    vec3( fp64 x, fp64 y, fp64 z );
    explicit vec3( fp64 v );
    vec3( const __m128 &d );
    explicit vec3( const vec_union &d );
    explicit vec3( const vec_union_f &d );
#if defined( VECMATH_AVX_DOUBLE )
    vec3( const __m256d &d );
#endif

    vec3 &operator=( const vec3 &o );
    vec3 &operator=( const __m128 &o );
#if defined( VECMATH_AVX_DOUBLE )
    vec3 &operator=( const __m256d &o );
#endif
    vec3 &operator+=( const vec3 &o );
    vec3 &operator+=( const fp64 v );
    vec3 &operator-=( const vec3 &o );
    vec3 &operator-=( const fp64 v );
    vec3 &operator*=( const vec3 &o );
    vec3 &operator*=( fp64 o );
    vec3 &operator/=( const vec3 &o );
    vec3 &operator/=( fp64 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp64 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec3 &a, const vec3 &b );
  bool operator!=( const vec3 &a, const vec3 &b );
  bool close( const vec3 &a, const vec3 &b );

  // Unary operators
  inline vec3 operator+( const vec3 &v ) { return v; };
  vec3        operator-( const vec3 &v );

  // Binary operators
  vec3 operator+( const vec3 &a, const vec3 &b );
  vec3 operator+( const vec3 &v, const fp64 s );
  vec3 operator+( const fp64 s, const vec3 &v );
  vec3 operator-( const vec3 &a, const vec3 &b );
  vec3 operator-( const vec3 &v, const fp64 s );
  vec3 operator-( const fp64 s, const vec3 &v );
  vec3 operator*( const vec3 &a, const vec3 &b );
  vec3 operator*( const vec3 &v, const fp64 s );
  vec3 operator*( const fp64 s, const vec3 &v );
  vec3 operator/( const vec3 &a, const vec3 &b );
  vec3 operator/( const vec3 &v, const fp64 s );
  vec3 operator/( const fp64 s, const vec3 &v );

  fp64 dot( const vec3 &a, const vec3 &b );
  vec3 cross( const vec3 &a, const vec3 &b );
  fp64 len( const vec3 &a );
  fp64 len_sqr( const vec3 &a );
  vec3 norm( const vec3 &v );
  vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max );
  vec3 emin( const vec3 &a, const vec3 &b );
  vec3 emax( const vec3 &a, const vec3 &b );
  vec3 sgn( const vec3 &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec3f : public vec_union_f {
    vec3f() {}
    vec3f( fp32 x, fp32 y, fp32 z );
    explicit vec3f( fp32 s );
    vec3f( const __m128 &d );
    explicit vec3f( const vec_union &d );
    explicit vec3f( const vec_union_f &d );

    vec3f &operator=( const vec3f &o );
    vec3f &operator=( const __m128 &o );
    vec3f &operator+=( const vec3f &o );
    vec3f &operator+=( const fp32 s );
    vec3f &operator-=( const vec3f &o );
    vec3f &operator-=( const fp32 s );
    vec3f &operator*=( const vec3f &o );
    vec3f &operator*=( fp32 o );
    vec3f &operator/=( const vec3f &o );
    vec3f &operator/=( fp32 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp32 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec3f &a, const vec3f &b );
  bool operator!=( const vec3f &a, const vec3f &b );
  bool close( const vec3f &a, const vec3f &b );

  // Unary operators
  inline vec3f operator+( const vec3f &v ) { return v; };
  vec3f        operator-( const vec3f &v );

  // Binary operators
  vec3f operator+( const vec3f &a, const vec3f &b );
  vec3f operator+( const vec3f &v, const fp32 s );
  vec3f operator+( const fp32 s, const vec3f &v );
  vec3f operator-( const vec3f &a, const vec3f &b );
  vec3f operator-( const vec3f &v, const fp32 s );
  vec3f operator-( const fp32 s, const vec3f &v );
  vec3f operator*( const vec3f &a, const vec3f &b );
  vec3f operator*( const vec3f &v, const fp32 s );
  vec3f operator*( const fp32 s, const vec3f &v );
  vec3f operator/( const vec3f &a, const vec3f &b );
  vec3f operator/( const vec3f &v, const fp32 s );
  vec3f operator/( const fp32 s, const vec3f &v );

  fp32  dot( const vec3f &a, const vec3f &b );
  vec3f cross( const vec3f &a, const vec3f &b );
  fp32  len( const vec3f &a );
  fp32  len_sqr( const vec3f &a );
  vec3f norm( const vec3f &v );
  vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max );
  vec3f emin( const vec3f &a, const vec3f &b );
  vec3f emax( const vec3f &a, const vec3f &b );
  vec3f sgn( const vec3f &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec4 : public vec_union {
    vec4() {}
    vec4( fp64 x, fp64 y, fp64 z, fp64 w );
    explicit vec4( fp64 v );
    vec4( const __m128 &d );
    explicit vec4( const vec_union &d );
    explicit vec4( const vec_union_f &d );
#if defined( VECMATH_AVX_DOUBLE )
    vec4( const __m256d &d );
#endif

    vec4 &operator=( const vec4 &o );
    vec4 &operator=( const __m128 &o );
#if defined( VECMATH_AVX_DOUBLE )
    vec4 &operator=( const __m256d &o );
#endif
    vec4 &operator+=( const vec4 &o );
    vec4 &operator+=( const fp64 v );
    vec4 &operator-=( const vec4 &o );
    vec4 &operator-=( const fp64 v );
    vec4 &operator*=( const vec4 &o );
    vec4 &operator*=( fp64 o );
    vec4 &operator/=( const vec4 &o );
    vec4 &operator/=( fp64 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp64 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec4 &a, const vec4 &b );
  bool operator!=( const vec4 &a, const vec4 &b );
  bool close( const vec4 &a, const vec4 &b );

  // Unary operators
  inline vec4 operator+( const vec4 &v ) { return v; };
  vec4        operator-( const vec4 &v );

  // Binary operators
  vec4 operator+( const vec4 &a, const vec4 &b );
  vec4 operator+( const vec4 &v, const fp64 s );
  vec4 operator+( const fp64 s, const vec4 &v );
  vec4 operator-( const vec4 &a, const vec4 &b );
  vec4 operator-( const vec4 &v, const fp64 s );
  vec4 operator-( const fp64 s, const vec4 &v );
  vec4 operator*( const vec4 &a, const vec4 &b );
  vec4 operator*( const vec4 &v, const fp64 s );
  vec4 operator*( const fp64 s, const vec4 &v );
  vec4 operator/( const vec4 &a, const vec4 &b );
  vec4 operator/( const vec4 &v, const fp64 s );
  vec4 operator/( const fp64 s, const vec4 &v );

  fp64 dot( const vec4 &a, const vec4 &b );
  fp64 len( const vec4 &a );
  fp64 len_sqr( const vec4 &a );
  vec4 norm( const vec4 &v );
  vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max );
  vec4 emin( const vec4 &a, const vec4 &b );
  vec4 emax( const vec4 &a, const vec4 &b );
  vec4 sgn( const vec4 &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec4f : public vec_union_f {
    vec4f() {}
    vec4f( fp32 x, fp32 y, fp32 z, fp32 w );
    explicit vec4f( fp32 s );
    vec4f( const __m128 &d );
    explicit vec4f( const vec_union &d );
    explicit vec4f( const vec_union_f &d );

    vec4f &operator=( const vec4f &o );
    vec4f &operator=( const __m128 &o );
    vec4f &operator+=( const vec4f &o );
    vec4f &operator+=( const fp32 s );
    vec4f &operator-=( const vec4f &o );
    vec4f &operator-=( const fp32 s );
    vec4f &operator*=( const vec4f &o );
    vec4f &operator*=( fp32 o );
    vec4f &operator/=( const vec4f &o );
    vec4f &operator/=( fp32 o );

    __m128    to128() const;
    vec_union to256d() const;

    fp32 operator()( uint32 n );
  };

  // Comparison operators
  bool operator==( const vec4f &a, const vec4f &b );
  bool operator!=( const vec4f &a, const vec4f &b );
  bool close( const vec4f &a, const vec4f &b );

  // Unary operators
  inline vec4f operator+( const vec4f &v ) { return v; };
  vec4f        operator-( const vec4f &v );

  // Binary operators
  vec4f operator+( const vec4f &a, const vec4f &b );
  vec4f operator+( const vec4f &v, const fp32 s );
  vec4f operator+( const fp32 s, const vec4f &v );
  vec4f operator-( const vec4f &a, const vec4f &b );
  vec4f operator-( const vec4f &v, const fp32 s );
  vec4f operator-( const fp32 s, const vec4f &v );
  vec4f operator*( const vec4f &a, const vec4f &b );
  vec4f operator*( const vec4f &v, const fp32 s );
  vec4f operator*( const fp32 s, const vec4f &v );
  vec4f operator/( const vec4f &a, const vec4f &b );
  vec4f operator/( const vec4f &v, const fp32 s );
  vec4f operator/( const fp32 s, const vec4f &v );

  fp32  dot( const vec4f &a, const vec4f &b );
  fp32  len( const vec4f &a );
  fp32  len_sqr( const vec4f &a );
  vec4f norm( const vec4f &v );
  vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max );
  vec4f emin( const vec4f &a, const vec4f &b );
  vec4f emax( const vec4f &a, const vec4f &b );
  vec4f sgn( const vec4f &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

#if defined( VECMATH_SSE4 )

// TODO: whole file uses fp32 implementation, implement sse4 version
namespace styx {

  // clang-format off
    inline mat2f::mat2f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f(
      fp32 m00, fp32 m01,
      fp32 m10, fp32 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    _r[0].s = r0;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2f &mat2f::operator+=( const mat2f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2f &mat2f::operator-=( const mat2f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    mat2f r = *this; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2f & mat2f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2f & mat2f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2f &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    mat2f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2f operator-( const mat2f &m ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r = a; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1]: broadcast each element of v and multiply-add whole rows,
  // added as in the scalar version. z and w are v0 * 0 + v1 * 0, -0 or NaN for negative or
  // infinite elements, so they are cleared to +0.
  // Lanes below: v is [ v0 v1 0 0 ], row k of m is m[k] = [ mk0 mk1 0 0 ].
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    __m128 x    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 sum  = _mm_add_ps( _mm_mul_ps( x, m._r[0].s ), _mm_mul_ps( y, m._r[1].s ) );
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    vec2f  r;
    r.s = _mm_and_ps( sum, mask ); // [ v0m00+v1m10 v0m01+v1m11 0 0 ]
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: both rows in one register, multiplied by
  // [ v0 v1 v0 v1 ], then the even and odd products added, as in the scalar version; z and w are
  // +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );                // [ m00 m01 m10 m11 ]
    __m128 p    = _mm_mul_ps( rows, vv );                               // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r   = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp32 determinant( const mat2f &m ) {
    return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2f( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                  a._r[1].y * b._r[1].y );
  }

} // namespace styx

// TODO: whole file uses fp32 implementation, implement sse4 version
namespace styx {

  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = r0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[2].s = r2;
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    mat3f r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f &mat3f::operator()( uint32 n ) { return *( (vec3f *)&_r[n] ); }

  inline fp32 &mat3f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2]: broadcast each element of v and multiply-add
  // whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 0 ], row k of m is m[k] = [ mk0 mk1 mk2 0 ].
  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    __m128 x    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 sum  = _mm_mul_ps( x, m._r[0].s );                            // v0 * m[0]
    sum         = _mm_add_ps( sum, _mm_mul_ps( y, m._r[1].s ) );         // + v1 * m[1]
    sum         = _mm_add_ps( sum, _mm_mul_ps( z, m._r[2].s ) );         // + v2 * m[2]
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  r;
    r.s = _mm_and_ps( sum, mask ); // w = 0 (it could be -0 or NaN: v0 * 0 with v0 < 0 or inf)
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );           // [ det .. .. .. ]
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ det det det det ]
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );      // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {

  inline mat4f::mat4f( fp32 s ) {
    __m128 ss = _mm_set_ps1( s );
    _r[0].s   = ss;
    _r[1].s   = ss;
    _r[2].s   = ss;
    _r[3].s   = ss;
  }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    _r[0].s = _mm_set_ps( m03, m02, m01, m00 );
    _r[1].s = _mm_set_ps( m13, m12, m11, m10 );
    _r[2].s = _mm_set_ps( m23, m22, m21, m20 );
    _r[3].s = _mm_set_ps( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // clang-format off
  inline mat4f::mat4f( const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3 ) {
    _r[0].x = (fp32)r0.a[0]; _r[0].y = (fp32)r0.a[1];
    _r[0].z = (fp32)r0.a[2]; _r[0].w = (fp32)r0.a[3];
    _r[1].x = (fp32)r1.a[0]; _r[1].y = (fp32)r1.a[1];
    _r[1].z = (fp32)r1.a[2]; _r[1].w = (fp32)r1.a[3];
    _r[2].x = (fp32)r2.a[0]; _r[2].y = (fp32)r2.a[1];
    _r[2].z = (fp32)r2.a[2]; _r[2].w = (fp32)r2.a[3];
    _r[3].x = (fp32)r3.a[0]; _r[3].y = (fp32)r3.a[1];
    _r[3].z = (fp32)r3.a[2]; _r[3].w = (fp32)r3.a[3];
  }
  // clang-format on

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_add_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_add_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_sub_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_sub_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      __m128 os = _mm_set_ps1(o);
      _r[0].s = _mm_mul_ps(_r[0].s, os);
      _r[1].s = _mm_mul_ps(_r[1].s, os);
      _r[2].s = _mm_mul_ps(_r[2].s, os);
      _r[3].s = _mm_mul_ps(_r[3].s, os);
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      __m128 invo = _mm_set_ps1(1/o);
      _r[0].s = _mm_mul_ps(_r[0].s, invo);
      _r[1].s = _mm_mul_ps(_r[1].s, invo);
      _r[2].s = _mm_mul_ps(_r[2].s, invo);
      _r[3].s = _mm_mul_ps(_r[3].s, invo);
      return *this;
    }
  // clang-format on

  inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

  inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = _mm_set_ps( 0, 0, 0, 1 );
    r._r[1].s = _mm_set_ps( 0, 0, 1, 0 );
    r._r[2].s = _mm_set_ps( 0, 1, 0, 0 );
    r._r[3].s = _mm_set_ps( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[0].s, b._r[0].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[1].s, b._r[1].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[2].s, b._r[2].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[3].s, b._r[3].s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[0].s, b._r[0].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[1].s, b._r[1].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[2].s, b._r[2].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[3].s, b._r[3].s ) ) ) != 0 );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( _mm_setzero_ps(), m._r[0].s );
    r._r[1].s = _mm_sub_ps( _mm_setzero_ps(), m._r[1].s );
    r._r[2].s = _mm_sub_ps( _mm_setzero_ps(), m._r[2].s );
    r._r[3].s = _mm_sub_ps( _mm_setzero_ps(), m._r[3].s );
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_add_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_sub_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_sub_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m128 row = a._r[i].s;                                             // [ a0 a1 a2 a3 ]
      __m128 x   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ a0 a0 a0 a0 ]
      __m128 y   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ a1 a1 a1 a1 ]
      __m128 z   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ a2 a2 a2 a2 ]
      __m128 w   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ a3 a3 a3 a3 ]
      __m128 sum = _mm_mul_ps( x, b._r[0].s );                            // a0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( y, b._r[1].s ) );         // + a1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( z, b._r[2].s ) );         // + a2 * b[2]
      sum        = _mm_add_ps( sum, _mm_mul_ps( w, b._r[3].s ) );         // + a3 * b[3]
      r._r[i].s  = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    __m128 x   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_mul_ps( x, m._r[0].s );                            // v0 * m[0]
    sum        = _mm_add_ps( sum, _mm_mul_ps( y, m._r[1].s ) );         // + v1 * m[1]
    sum        = _mm_add_ps( sum, _mm_mul_ps( z, m._r[2].s ) );         // + v2 * m[2]
    sum        = _mm_add_ps( sum, _mm_mul_ps( w, m._r[3].s ) );         // + v3 * m[3]
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
 // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
 // version. No horizontal sums.
 // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z p0w ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z p1w ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z p2w ]
    __m128 p3   = _mm_mul_ps( m._r[3].s, v.s ); // [ p3x p3y p3z p3w ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z p0w p1w ]
    __m128 p23l = _mm_unpacklo_ps( p2, p3 );    // [ p2x p3x p2y p3y ]
    __m128 p23h = _mm_unpackhi_ps( p2, p3 );    // [ p2z p3z p2w p3w ]
    __m128 x    = _mm_movelh_ps( p01l, p23l );  // [ p0x p1x p2x p3x ]
    __m128 y    = _mm_movehl_ps( p23l, p01l );  // [ p0y p1y p2y p3y ]
    __m128 z    = _mm_movelh_ps( p01h, p23h );  // [ p0z p1z p2z p3z ]
    __m128 w    = _mm_movehl_ps( p23h, p01h );  // [ p0w p1w p2w p3w ]
    __m128 sum  = _mm_add_ps( x, y );           // x + y
    sum         = _mm_add_ps( sum, z );         // + z
    sum         = _mm_add_ps( sum, w );         // + w
    vec4f r;
    r.s = sum;
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( m._r[0].s, vs );
    r._r[1].s = _mm_mul_ps( m._r[1].s, vs );
    r._r[2].s = _mm_mul_ps( m._r[2].s, vs );
    r._r[3].s = _mm_mul_ps( m._r[3].s, vs );
    return r;
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( vs, m._r[0].s );
    r._r[1].s = _mm_mul_ps( vs, m._r[1].s );
    r._r[2].s = _mm_mul_ps( vs, m._r[2].s );
    r._r[3].s = _mm_mul_ps( vs, m._r[3].s );
    return r;
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    __m128 invs = _mm_set_ps1( 1 / s );
    return mat4f( _mm_mul_ps( m._r[0].s, invs ), _mm_mul_ps( m._r[1].s, invs ),
                  _mm_mul_ps( m._r[2].s, invs ), _mm_mul_ps( m._r[3].s, invs ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    __m128 t0 = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // A E B F
    __m128 t1 = _mm_unpacklo_ps( m._r[2].s, m._r[3].s ); // I M J N
    __m128 t2 = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // C G D H
    __m128 t3 = _mm_unpackhi_ps( m._r[2].s, m._r[3].s ); // K O L P
    return mat4f( _mm_movelh_ps( t0, t1 ),               // A E I M
                  _mm_movehl_ps( t1, t0 ),               // B F J N
                  _mm_movelh_ps( t2, t3 ),               // C G K O
                  _mm_movehl_ps( t3, t2 )                // D H L P
    );
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    __m128 r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = _mm_sub_ps( _mm_mul_ps( r0, r1_rot ), _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = _mm_sub_ps( _mm_mul_ps( r2, r3_rot ), _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = _mm_sub_ps( _mm_mul_ps( r02_lo, r13_hi ), _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 p     = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
    __m128 low2  = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    __m128 q     = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
  }

  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m128 mat2_mul( __m128 a, __m128 b ) {
      __m128 b0303 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_add_ps( _mm_mul_ps( a, b0303 ), _mm_mul_ps( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m128 mat2_adj_mul( __m128 a, __m128 b ) {
      __m128 a3300 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m128 a1122 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 1, 1 ) ); // [ a1 a1 a2 a2 ]
      __m128 b2301 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a3300, b ), _mm_mul_ps( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m128 mat2_mul_adj( __m128 a, __m128 b ) {
      __m128 b3030 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a, b3030 ), _mm_mul_ps( a1032, b2121 ) );
    }
  } // namespace detail

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = M._r[0].s;               // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s;               // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s;               // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s;               // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 ); // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 ); // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 ); // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    __m128 det_sub  = _mm_sub_ps( _mm_mul_ps( r02_even, r13_odd ),
                                  _mm_mul_ps( r02_odd, r13_even ) ); // [ |A| |B| |C| |D| ]
    __m128 det_a    = _mm_shuffle_ps( det_sub, det_sub, 0x00 );      // [ |A| |A| |A| |A| ]
    __m128 det_b    = _mm_shuffle_ps( det_sub, det_sub, 0x55 );      // [ |B| |B| |B| |B| ]
    __m128 det_c    = _mm_shuffle_ps( det_sub, det_sub, 0xAA );      // [ |C| |C| |C| |C| ]
    __m128 det_d    = _mm_shuffle_ps( det_sub, det_sub, 0xFF );      // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = detail::mat2_adj_mul( D, C );
    __m128 a_b = detail::mat2_adj_mul( A, B );
    __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m128 x3x2z3z2 = _mm_shuffle_ps( x, z, _MM_SHUFFLE( 2, 3, 2, 3 ) ); // [ x3 x2 z3 z2 ]
    __m128 signs    = _mm_setr_ps( 1.f, -1.f, 1.f, -1.f );               // [ 1 -1 1 -1 ]
    __m128 t        = _mm_mul_ps( r0, _mm_mul_ps( x3x2z3z2, signs ) );   // [ t0 t1 t2 t3 ]
    __m128 t_pairs  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ t1 t0 t3 t2 ]
    t               = _mm_add_ps( t, t_pairs );                          // [ t01 t01 t23 t23 ]
    __m128 t_halves = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ t23 t23 t01 t01 ]
    __m128 det_m    = _mm_add_ps( t, t_halves );                         // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m128 adj_signs = _mm_setr_ps( 1.f, -1.f, -1.f, 1.f ); // [ 1 -1 -1 1 ]
    __m128 rdet      = _mm_div_ps( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                = _mm_mul_ps( x, rdet );
    y                = _mm_mul_ps( y, rdet );
    z                = _mm_mul_ps( z, rdet );
    w                = _mm_mul_ps( w, rdet );
    mat4f r;
    r._r[0].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ z2 z0 w2 w0 ]
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_mul_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_mul_ps( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx

namespace styx {
  static const __m128 quatf_vec_mask =
    _mm_castsi128_ps( _mm_set_epi32( 0, 0xffffffff, 0xffffffff, 0xffffffff ) );
  static const __m128 quatf_r_mask = _mm_castsi128_ps( _mm_set_epi32( 0xffffffff, 0, 0, 0 ) );

  struct vec3;

  static __m128 quatf_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
  static __m128 quatf_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    s = _mm_and_ps( v.s, quatf_vec_mask );
    r = o;
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( i ), o.s );                      // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( j ), o.s );                      // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( k ), o.s );                      // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( r ), o.s );                      // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );      // ir ik ij ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );      // jk jr ji jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );      // kj ki kr kk
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );     // ir -ik ij -ii
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );     // jk jr -ji -jj
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );     // -kj ki kr -kk
    s         = _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ); // ro + ko + jo + io
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline __m128    quatf::to128() const { return s; }
  inline vec_union quatf::to256d() const { return cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( unit_axel.s, _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, quatf_vec_mask );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) { return quatf( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );                        // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );                        // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );                        // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );                        // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );          // ir ik ij ii
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );         // ir -ik ij -ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );          // jk jr ji jj
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );         // jk jr -ji -jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );          // kj ki kr kk
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );         // -kj ki kr -kk
    return quatf( _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ) ); // ro + ko + jo + io
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

  // operations functions
  inline fp32 dot( const quatf &a, const quatf &b ) {
    // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }
  inline fp32 len( const quatf &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) );
  }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
#if defined( VECMATH_FAST_NORM )
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    if( fast_norm_ok( s ) ) {
      __m128 r = fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return quatf( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
    __m128 b = _mm_shuffle_ps( s, s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ s s s s ]
    return quatf( _mm_div_ps( a.s, _mm_sqrt_ps( b ) ) );
#else
    return quatf( _mm_div_ps( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) ) );
#endif
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    __m128 vec = _mm_sub_ps( _mm_setzero_ps(), _mm_and_ps( quatf_vec_mask, a.s ) );
    __m128 r   = _mm_and_ps( quatf_r_mask, a.s );
    return quatf( _mm_or_ps( vec, r ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m128 t    = _mm_add_ps( _mm_mul_ps( rr, v.s ), _mm_mul_ps( r_rot1, v_rot2 ) ); // rr v + ..
    t           = _mm_sub_ps( t, _mm_mul_ps( r_rot2, v_rot1 ) );            // [ ti tj tk .. ]
    __m128 p    = _mm_mul_ps( r.s, v.s );                                   // [ rivi rjvj rkvk 0 ]
    __m128 p_sw = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 2, 3, 0, 1 ) );        // [ rjvj rivi 0 rkvk ]
    __m128 s    = _mm_add_ps( p, p_sw );                                    // [ p01 p01 p2 p2 ]
    __m128 s_sw = _mm_shuffle_ps( s, s, _MM_SHUFFLE( 1, 0, 3, 2 ) );        // [ p2 p2 p01 p01 ]
    __m128 tr   = _mm_xor_ps( _mm_add_ps( s, s_sw ), _mm_set1_ps( -0.f ) ); // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m128 out    = _mm_sub_ps( _mm_mul_ps( rr, t ), _mm_mul_ps( tr, r.s ) );
    out           = _mm_sub_ps( out, _mm_mul_ps( t_rot1, r_rot2 ) );
    out           = _mm_add_ps( out, _mm_mul_ps( t_rot2, r_rot1 ) );
    __m128 xyz    = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  res;
    res.s = _mm_and_ps( out, xyz ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, quatf_signbits ), quatf_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m128 vec2f_mask =
    _mm_cmpge_ps( _mm_set_ps( 0.f, 0.f, 1.f, 1.f ), _mm_set_ps( 1.f, 1.f, 0.f, 0.f ) );
  static __m128 vec2f_signbits = _mm_setr_ps( -0.f, -0.f, 0.f, 0.f );
  static __m128 vec2f_onebits  = _mm_setr_ps( 1.f, 1.f, 0.f, 0.f );

  inline vec2f::vec2f( fp32 x, fp32 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ); }
  inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, vec2f_mask ); }

  inline vec2f::vec2f( const vec_union &d ) {
    s = cvt_m128( d );
    z = 0;
    w = 0;
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, vec2f_mask );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), vec2f_mask );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec2f_mask );
    return *this;
  }

  inline __m128    vec2f::to128() const { return s; }
  inline vec_union vec2f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) { return vec2f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return vec2f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) ) );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return vec2f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ), v.s ) );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ) ) );
  }
  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
  }

  inline fp32 dot( const vec2f &a, const vec2f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    return _mm_cvtss_f32( sums );
  }

  inline fp32 len( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }

  inline fp32 len_sqr( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( sums );                                        // DCBA
  }

  inline vec2f norm( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
#if defined( VECMATH_FAST_NORM )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return vec2f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    sums = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) ); // __m128(sqrt(DCBA))
    return vec2f( _mm_div_ps( a.s, sums ) );
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return vec2f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) { return vec2f( _mm_min_ps( a.s, b.s ) ); }
  inline vec2f emax( const vec2f &a, const vec2f &b ) { return vec2f( _mm_max_ps( a.s, b.s ) ); }
  inline vec2f rot_90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) );   // 0   0   x   y
    return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) ); // 0   0   x  -y
  }
  inline vec2f rot_n90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) );   // 0   0   x   y
    return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) ); // 0   0  -x   y
  }
  inline vec2f sgn( const vec2f &a ) {
    return vec2f( _mm_or_ps( _mm_and_ps( a.s, vec2f_signbits ), vec2f_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m128 vec3f_mask = _mm_cmpge_ps( _mm_setr_ps( 1, 1, 1, 0 ), _mm_setr_ps( 0, 0, 0, 1 ) );
  static __m128 vec3f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, 0.f );
  static __m128 vec3f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 0.f );

  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ); }
  inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, vec3f_mask ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = cvt_m128( d );
    w = 0;
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, vec3f_mask );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), vec3f_mask );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec3f_mask );
    return *this;
  }

  inline __m128    vec3f::to128() const { return s; }
  inline vec_union vec3f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) { return vec3f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline fp32 dot( const vec3f &a, const vec3f &b ) {
    // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    __m128 t1     = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m128 t2     = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
    __m128 result = _mm_sub_ps( _mm_mul_ps( a.s, t2 ),                     //[ 0 az*bx ay*bz ax*by ]
                                _mm_mul_ps( b.s, t1 )                      //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3f( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

  inline fp32 len( const vec3f &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) );
  }

  inline fp32 len_sqr( const vec3f &a ) { return dot( a, a ); }

  inline vec3f norm( const vec3f &a ) {
#if defined( VECMATH_FAST_NORM )
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    if( fast_norm_ok( s ) ) {
      __m128 r = fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return vec3f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
    __m128 b = _mm_shuffle_ps( s, s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ s s s s ]
    return vec3f( _mm_div_ps( a.s, _mm_sqrt_ps( b ) ) );
#else
    return vec3f( _mm_div_ps( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) ) );
#endif
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return vec3f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) { return vec3f( _mm_min_ps( a.s, b.s ) ); }
  inline vec3f emax( const vec3f &a, const vec3f &b ) { return vec3f( _mm_max_ps( a.s, b.s ) ); }
  inline vec3f sgn( const vec3f &a ) {
    return vec3f( _mm_or_ps( _mm_and_ps( a.s, vec3f_signbits ), vec3f_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m128 vec4f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
  static __m128 vec4f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );
  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = cvt_m128( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline __m128    vec4f::to128() const { return s; }
  inline vec_union vec4f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) { return vec4f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec4f operator+( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_add_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator+( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_add_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec4f operator-( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator-( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_sub_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec4f operator*( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator*( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec4f operator/( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator/( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }

  inline fp32 len( const vec4f &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) );
  }

  inline fp32 len_sqr( const vec4f &a ) { return dot( a, a ); }

  inline vec4f norm( const vec4f &a ) {
#if defined( VECMATH_FAST_NORM )
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    if( fast_norm_ok( s ) ) {
      __m128 r = fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return vec4f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
    __m128 b = _mm_shuffle_ps( s, s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ s s s s ]
    return vec4f( _mm_div_ps( a.s, _mm_sqrt_ps( b ) ) );
#else
    return vec4f( _mm_div_ps( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) ) );
#endif
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, vec4f_signbits ), vec4f_onebits ) );
  }

} // namespace styx

#elif defined( VECMATH_SSE2 )

// TODO: whole file uses fp32 implementation, implement sse2 version
namespace styx {

  // clang-format off
    inline mat2f::mat2f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f(
      fp32 m00, fp32 m01,
      fp32 m10, fp32 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    _r[0].s = r0;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2f &mat2f::operator+=( const mat2f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2f &mat2f::operator-=( const mat2f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    mat2f r = *this; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2f & mat2f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2f & mat2f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2f &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    mat2f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2f operator-( const mat2f &m ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r = a; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1]: broadcast each element of v and multiply-add whole rows,
  // added as in the scalar version. z and w are v0 * 0 + v1 * 0, -0 or NaN for negative or
  // infinite elements, so they are cleared to +0.
  // Lanes below: v is [ v0 v1 0 0 ], row k of m is m[k] = [ mk0 mk1 0 0 ].
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    __m128 x    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 sum  = _mm_add_ps( _mm_mul_ps( x, m._r[0].s ), _mm_mul_ps( y, m._r[1].s ) );
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    vec2f  r;
    r.s = _mm_and_ps( sum, mask ); // [ v0m00+v1m10 v0m01+v1m11 0 0 ]
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: both rows in one register, multiplied by
  // [ v0 v1 v0 v1 ], then the even and odd products added, as in the scalar version; z and w are
  // +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );                // [ m00 m01 m10 m11 ]
    __m128 p    = _mm_mul_ps( rows, vv );                               // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r   = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp32 determinant( const mat2f &m ) {
    return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2f( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                  a._r[1].y * b._r[1].y );
  }

} // namespace styx

// TODO: whole file uses fp32 implementation, implement sse2 version
namespace styx {

  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = r0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[2].s = r2;
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    mat3f r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f &mat3f::operator()( uint32 n ) { return *( (vec3f *)&_r[n] ); }

  inline fp32 &mat3f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2]: broadcast each element of v and multiply-add
  // whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 0 ], row k of m is m[k] = [ mk0 mk1 mk2 0 ].
  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    __m128 x    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z    = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 sum  = _mm_mul_ps( x, m._r[0].s );                            // v0 * m[0]
    sum         = _mm_add_ps( sum, _mm_mul_ps( y, m._r[1].s ) );         // + v1 * m[1]
    sum         = _mm_add_ps( sum, _mm_mul_ps( z, m._r[2].s ) );         // + v2 * m[2]
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  r;
    r.s = _mm_and_ps( sum, mask ); // w = 0 (it could be -0 or NaN: v0 * 0 with v0 < 0 or inf)
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

    __m128 q01  = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
    __m128 q    = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );              // [ det .. .. .. ]
    __m128 det1 = _mm_unpacklo_ps( q, _mm_set1_ps( 1.f ) );             // [ det 1 .. 1 ]
    __m128 det  = _mm_shuffle_ps( q, det1, _MM_SHUFFLE( 1, 0, 0, 0 ) ); // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {
  inline mat4f::mat4f( fp32 s ) {
    __m128 ss = _mm_set_ps1( s );
    _r[0].s   = ss;
    _r[1].s   = ss;
    _r[2].s   = ss;
    _r[3].s   = ss;
  }

  // clang-format off
  inline mat4f::mat4f( 
    fp32 m00, fp32 m01, fp32 m02, fp32 m03, 
    fp32 m10, fp32 m11, fp32 m12, fp32 m13, 
    fp32 m20, fp32 m21, fp32 m22, fp32 m23, 
    fp32 m30, fp32 m31, fp32 m32, fp32 m33 
  ) {                         
    _r[0].s = _mm_set_ps( m03, m02, m01, m00 );
    _r[1].s = _mm_set_ps( m13, m12, m11, m10 );
    _r[2].s = _mm_set_ps( m23, m22, m21, m20 );
    _r[3].s = _mm_set_ps( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // clang-format off
  inline mat4f::mat4f(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
    _r[0].x = (fp32)r0.a[0]; _r[0].y = (fp32)r0.a[1];
    _r[0].z = (fp32)r0.a[2]; _r[0].w = (fp32)r0.a[3];
    _r[1].x = (fp32)r1.a[0]; _r[1].y = (fp32)r1.a[1];
    _r[1].z = (fp32)r1.a[2]; _r[1].w = (fp32)r1.a[3];
    _r[2].x = (fp32)r2.a[0]; _r[2].y = (fp32)r2.a[1];
    _r[2].z = (fp32)r2.a[2]; _r[2].w = (fp32)r2.a[3];
    _r[3].x = (fp32)r3.a[0]; _r[3].y = (fp32)r3.a[1];
    _r[3].z = (fp32)r3.a[2]; _r[3].w = (fp32)r3.a[3];
  }
  // clang-format on

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_add_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_add_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_sub_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_sub_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      __m128 os = _mm_set_ps1(o);
      _r[0].s = _mm_mul_ps(_r[0].s, os);
      _r[1].s = _mm_mul_ps(_r[1].s, os);
      _r[2].s = _mm_mul_ps(_r[2].s, os);
      _r[3].s = _mm_mul_ps(_r[3].s, os);      
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      __m128 invo = _mm_set_ps1(1/o);
      _r[0].s = _mm_mul_ps(_r[0].s, invo);
      _r[1].s = _mm_mul_ps(_r[1].s, invo);
      _r[2].s = _mm_mul_ps(_r[2].s, invo);
      _r[3].s = _mm_mul_ps(_r[3].s, invo);      
      return *this;
    }
  // clang-format on

  inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

  inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = _mm_set_ps( 0, 0, 0, 1 );
    r._r[1].s = _mm_set_ps( 0, 0, 1, 0 );
    r._r[2].s = _mm_set_ps( 0, 1, 0, 0 );
    r._r[3].s = _mm_set_ps( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[0].s, b._r[0].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[1].s, b._r[1].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[2].s, b._r[2].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[3].s, b._r[3].s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[0].s, b._r[0].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[1].s, b._r[1].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[2].s, b._r[2].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[3].s, b._r[3].s ) ) ) != 0 );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( _mm_setzero_ps(), m._r[0].s );
    r._r[1].s = _mm_sub_ps( _mm_setzero_ps(), m._r[1].s );
    r._r[2].s = _mm_sub_ps( _mm_setzero_ps(), m._r[2].s );
    r._r[3].s = _mm_sub_ps( _mm_setzero_ps(), m._r[3].s );
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_add_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_sub_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_sub_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m128 row = a._r[i].s;                                             // [ a0 a1 a2 a3 ]
      __m128 x   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ a0 a0 a0 a0 ]
      __m128 y   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ a1 a1 a1 a1 ]
      __m128 z   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ a2 a2 a2 a2 ]
      __m128 w   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ a3 a3 a3 a3 ]
      __m128 sum = _mm_mul_ps( x, b._r[0].s );                            // a0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( y, b._r[1].s ) );         // + a1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( z, b._r[2].s ) );         // + a2 * b[2]
      sum        = _mm_add_ps( sum, _mm_mul_ps( w, b._r[3].s ) );         // + a3 * b[3]
      r._r[i].s  = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    __m128 x   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_mul_ps( x, m._r[0].s );                            // v0 * m[0]
    sum        = _mm_add_ps( sum, _mm_mul_ps( y, m._r[1].s ) );         // + v1 * m[1]
    sum        = _mm_add_ps( sum, _mm_mul_ps( z, m._r[2].s ) );         // + v2 * m[2]
    sum        = _mm_add_ps( sum, _mm_mul_ps( w, m._r[3].s ) );         // + v3 * m[3]
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
 // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
 // version. No horizontal sums.
 // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z p0w ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z p1w ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z p2w ]
    __m128 p3   = _mm_mul_ps( m._r[3].s, v.s ); // [ p3x p3y p3z p3w ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z p0w p1w ]
    __m128 p23l = _mm_unpacklo_ps( p2, p3 );    // [ p2x p3x p2y p3y ]
    __m128 p23h = _mm_unpackhi_ps( p2, p3 );    // [ p2z p3z p2w p3w ]
    __m128 x    = _mm_movelh_ps( p01l, p23l );  // [ p0x p1x p2x p3x ]
    __m128 y    = _mm_movehl_ps( p23l, p01l );  // [ p0y p1y p2y p3y ]
    __m128 z    = _mm_movelh_ps( p01h, p23h );  // [ p0z p1z p2z p3z ]
    __m128 w    = _mm_movehl_ps( p23h, p01h );  // [ p0w p1w p2w p3w ]
    __m128 sum  = _mm_add_ps( x, y );           // x + y
    sum         = _mm_add_ps( sum, z );         // + z
    sum         = _mm_add_ps( sum, w );         // + w
    vec4f r;
    r.s = sum;
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( m._r[0].s, vs );
    r._r[1].s = _mm_mul_ps( m._r[1].s, vs );
    r._r[2].s = _mm_mul_ps( m._r[2].s, vs );
    r._r[3].s = _mm_mul_ps( m._r[3].s, vs );
    return r;
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( vs, m._r[0].s );
    r._r[1].s = _mm_mul_ps( vs, m._r[1].s );
    r._r[2].s = _mm_mul_ps( vs, m._r[2].s );
    r._r[3].s = _mm_mul_ps( vs, m._r[3].s );
    return r;
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    __m128 invs = _mm_set_ps1( 1 / s );
    return mat4f( _mm_mul_ps( m._r[0].s, invs ), _mm_mul_ps( m._r[1].s, invs ),
                  _mm_mul_ps( m._r[2].s, invs ), _mm_mul_ps( m._r[3].s, invs ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    __m128 t0 = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // A E B F
    __m128 t1 = _mm_unpacklo_ps( m._r[2].s, m._r[3].s ); // I M J N
    __m128 t2 = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // C G D H
    __m128 t3 = _mm_unpackhi_ps( m._r[2].s, m._r[3].s ); // K O L P
    return mat4f( _mm_movelh_ps( t0, t1 ),               // A E I M
                  _mm_movehl_ps( t1, t0 ),               // B F J N
                  _mm_movelh_ps( t2, t3 ),               // C G K O
                  _mm_movehl_ps( t3, t2 )                // D H L P
    );
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    __m128 r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = _mm_sub_ps( _mm_mul_ps( r0, r1_rot ), _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = _mm_sub_ps( _mm_mul_ps( r2, r3_rot ), _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = _mm_sub_ps( _mm_mul_ps( r02_lo, r13_hi ), _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 p     = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
    __m128 low2  = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    __m128 q     = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
  }

  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m128 mat2_mul( __m128 a, __m128 b ) {
      __m128 b0303 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_add_ps( _mm_mul_ps( a, b0303 ), _mm_mul_ps( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m128 mat2_adj_mul( __m128 a, __m128 b ) {
      __m128 a3300 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m128 a1122 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 1, 1 ) ); // [ a1 a1 a2 a2 ]
      __m128 b2301 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a3300, b ), _mm_mul_ps( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m128 mat2_mul_adj( __m128 a, __m128 b ) {
      __m128 b3030 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a, b3030 ), _mm_mul_ps( a1032, b2121 ) );
    }
  } // namespace detail

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = M._r[0].s;               // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s;               // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s;               // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s;               // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 ); // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 ); // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 ); // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    __m128 det_sub  = _mm_sub_ps( _mm_mul_ps( r02_even, r13_odd ),
                                  _mm_mul_ps( r02_odd, r13_even ) ); // [ |A| |B| |C| |D| ]
    __m128 det_a    = _mm_shuffle_ps( det_sub, det_sub, 0x00 );      // [ |A| |A| |A| |A| ]
    __m128 det_b    = _mm_shuffle_ps( det_sub, det_sub, 0x55 );      // [ |B| |B| |B| |B| ]
    __m128 det_c    = _mm_shuffle_ps( det_sub, det_sub, 0xAA );      // [ |C| |C| |C| |C| ]
    __m128 det_d    = _mm_shuffle_ps( det_sub, det_sub, 0xFF );      // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = detail::mat2_adj_mul( D, C );
    __m128 a_b = detail::mat2_adj_mul( A, B );
    __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m128 x3x2z3z2 = _mm_shuffle_ps( x, z, _MM_SHUFFLE( 2, 3, 2, 3 ) ); // [ x3 x2 z3 z2 ]
    __m128 signs    = _mm_setr_ps( 1.f, -1.f, 1.f, -1.f );               // [ 1 -1 1 -1 ]
    __m128 t        = _mm_mul_ps( r0, _mm_mul_ps( x3x2z3z2, signs ) );   // [ t0 t1 t2 t3 ]
    __m128 t_pairs  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ t1 t0 t3 t2 ]
    t               = _mm_add_ps( t, t_pairs );                          // [ t01 t01 t23 t23 ]
    __m128 t_halves = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ t23 t23 t01 t01 ]
    __m128 det_m    = _mm_add_ps( t, t_halves );                         // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m128 adj_signs = _mm_setr_ps( 1.f, -1.f, -1.f, 1.f ); // [ 1 -1 -1 1 ]
    __m128 rdet      = _mm_div_ps( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                = _mm_mul_ps( x, rdet );
    y                = _mm_mul_ps( y, rdet );
    z                = _mm_mul_ps( z, rdet );
    w                = _mm_mul_ps( w, rdet );
    mat4f r;
    r._r[0].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ z2 z0 w2 w0 ]
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_mul_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_mul_ps( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx

#include <math.h>

namespace styx {
  static const __m128 quatf_vec_mask =
    _mm_castsi128_ps( _mm_set_epi32( 0, 0xffffffff, 0xffffffff, 0xffffffff ) );
  static const __m128 quatf_r_mask = _mm_castsi128_ps( _mm_set_epi32( 0xffffffff, 0, 0, 0 ) );

  struct vec3;
  static const __m128 quatf_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
  static const __m128 quatf_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    s = _mm_and_ps( v.s, quatf_vec_mask );
    r = o;
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( i ), o.s );                      // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( j ), o.s );                      // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( k ), o.s );                      // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( r ), o.s );                      // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );      // ir ik ij ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );      // jk jr ji jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );      // kj ki kr kk
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );     // ir -ik ij -ii
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );     // jk jr -ji -jj
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );     // -kj ki kr -kk
    s         = _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ); // ro + ko + jo + io
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline __m128    quatf::to128() const { return s; }
  inline vec_union quatf::to256d() const { return cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( unit_axel.s, _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, quatf_vec_mask );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) { return quatf( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );                        // ii ij ik ir
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );          // ir ik ij ii
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );         // ir -ik ij -ii
    __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );                        // ji jj jk jr
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );          // jk jr ji jj
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );         // jk jr -ji -jj
    __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );                        // ki kj kk kr
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );          // kj ki kr kk
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );         // -kj ki kr -kk
    __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );                        // ri rj rk rr
    return quatf( _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ) ); // ro + ko + jo + io
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

  // operations functions
  inline fp32 dot( const quatf &a, const quatf &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }
  inline fp32 len( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline quatf norm( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
#if defined( VECMATH_FAST_NORM )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return quatf( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    sums = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) ); // __m128(sqrt(DCBA))
    return quatf( _mm_div_ps( a.s, sums ) );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    __m128 vec = _mm_sub_ps( _mm_setzero_ps(), _mm_and_ps( quatf_vec_mask, a.s ) );
    __m128 r   = _mm_and_ps( quatf_r_mask, a.s );
    return quatf( _mm_or_ps( vec, r ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m128 t    = _mm_add_ps( _mm_mul_ps( rr, v.s ), _mm_mul_ps( r_rot1, v_rot2 ) ); // rr v + ..
    t           = _mm_sub_ps( t, _mm_mul_ps( r_rot2, v_rot1 ) );            // [ ti tj tk .. ]
    __m128 p    = _mm_mul_ps( r.s, v.s );                                   // [ rivi rjvj rkvk 0 ]
    __m128 p_sw = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 2, 3, 0, 1 ) );        // [ rjvj rivi 0 rkvk ]
    __m128 s    = _mm_add_ps( p, p_sw );                                    // [ p01 p01 p2 p2 ]
    __m128 s_sw = _mm_shuffle_ps( s, s, _MM_SHUFFLE( 1, 0, 3, 2 ) );        // [ p2 p2 p01 p01 ]
    __m128 tr   = _mm_xor_ps( _mm_add_ps( s, s_sw ), _mm_set1_ps( -0.f ) ); // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m128 out    = _mm_sub_ps( _mm_mul_ps( rr, t ), _mm_mul_ps( tr, r.s ) );
    out           = _mm_sub_ps( out, _mm_mul_ps( t_rot1, r_rot2 ) );
    out           = _mm_add_ps( out, _mm_mul_ps( t_rot2, r_rot1 ) );
    __m128 xyz    = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  res;
    res.s = _mm_and_ps( out, xyz ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, quatf_signbits ), quatf_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m128 vec2f_mask =
    _mm_cmpge_ps( _mm_set_ps( 0.f, 0.f, 1.f, 1.f ), _mm_set_ps( 1.f, 1.f, 0.f, 0.f ) );
  static __m128 vec2f_signbits = _mm_setr_ps( -0.f, -0.f, 0.f, 0.f );
  static __m128 vec2f_onebits  = _mm_setr_ps( 1.f, 1.f, 0.f, 0.f );

  inline vec2f::vec2f( fp32 x, fp32 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ); }
  inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, vec2f_mask ); }
  inline vec2f::vec2f( const vec_union &d ) {
    s = cvt_m128( d );
    z = 0;
    w = 0;
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, vec2f_mask );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
    return *this;
  }
  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), vec2f_mask );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec2f_mask );
    return *this;
  }

  inline __m128    vec2f::to128() const { return s; }
  inline vec_union vec2f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 3 ) == 3 ) != 0 );
  }

  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 3 ) != 3 ) != 0 );
  }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) { return vec2f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec2f operator+( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ) ) );
  }

  inline vec2f operator+( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ) ) );
  }
  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_mul_ps( a.s, b.s ) );
  }

  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }

  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
  }

  inline fp32 dot( const vec2f &a, const vec2f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    return _mm_cvtss_f32( sums );
  }

  inline fp32 len( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }

  inline fp32 len_sqr( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( sums );                                        // DCBA
  }

  inline vec2f norm( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
#if defined( VECMATH_FAST_NORM )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return vec2f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    sums = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) ); // __m128(sqrt(DCBA))
    return vec2f( _mm_div_ps( a.s, sums ) );
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return vec2f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) { return vec2f( _mm_min_ps( a.s, b.s ) ); }
  inline vec2f emax( const vec2f &a, const vec2f &b ) { return vec2f( _mm_max_ps( a.s, b.s ) ); }
  inline vec2f rot_90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) );
  }
  inline vec2f rot_n90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) );
  }
  inline vec2f sgn( const vec2f &a ) {
    return vec2f( _mm_or_ps( _mm_and_ps( a.s, vec2f_signbits ), vec2f_onebits ) );
  }

} // namespace styx

namespace styx {

  static const __m128 vec3f_mask =
    _mm_cmpge_ps( _mm_set_ps( 0.f, 1.f, 1.f, 1.f ), _mm_set_ps( 1.f, 0.f, 0.f, 0.f ) );
  static const __m128 vec3f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, 0.f );
  static const __m128 vec3f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 0.f );

  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ); }
  inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, vec3f_mask ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = cvt_m128( d );
    w = 0;
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, vec3f_mask );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), vec3f_mask );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec3f_mask );
    return *this;
  }

  inline __m128    vec3f::to128() const { return s; }
  inline vec_union vec3f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) { return vec3f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_add_ps( a.s, b.s ) );
  }

  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
  }

  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
  }

  inline fp32 dot( const vec3f &a, const vec3f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    __m128 t1     = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m128 t2     = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
    __m128 result = _mm_sub_ps( _mm_mul_ps( a.s, t2 ),                     //[ 0 az*bx ay*bz ax*by ]
                                _mm_mul_ps( b.s, t1 )                      //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3f( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

  inline fp32 len( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }

  inline fp32 len_sqr( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }

  inline vec3f norm( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
#if defined( VECMATH_FAST_NORM )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return vec3f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    sums = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) ); // __m128(sqrt(DCBA))
    return vec3f( _mm_div_ps( a.s, sums ) );
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return vec3f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) { return vec3f( _mm_min_ps( a.s, b.s ) ); }
  inline vec3f emax( const vec3f &a, const vec3f &b ) { return vec3f( _mm_max_ps( a.s, b.s ) ); }

  inline vec3f sgn( const vec3f &a ) {
    return vec3f( _mm_or_ps( _mm_and_ps( a.s, vec3f_signbits ), vec3f_onebits ) );
  }

} // namespace styx

namespace styx {

  static const __m128 vec4f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
  static const __m128 vec4f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );
  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = cvt_m128( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline __m128    vec4f::to128() const { return s; }
  inline vec_union vec4f::to256d() const { return cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) { return vec4f( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    return vec4f( _mm_add_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    return vec4f( _mm_add_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    return vec4f( _mm_sub_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec4f operator*( const vec4f &v, const fp32 o ) {
    return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec4f operator*( const fp32 o, const vec4f &v ) {
    return vec4f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    return vec4f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    return vec4f( _mm_div_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }

  inline fp32 len( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }

  inline fp32 len_sqr( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // B   A   AB DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }

  inline vec4f norm( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
#if defined( VECMATH_FAST_NORM )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return vec4f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    sums = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) ); // __m128(sqrt(DCBA))
    return vec4f( _mm_div_ps( a.s, sums ) );
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }

  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, vec4f_signbits ), vec4f_onebits ) );
  }

} // namespace styx

#else // VECMATH_FLOAT

namespace styx {

  // clang-format off
    inline mat2f::mat2f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f(
      fp32 m00, fp32 m01,
      fp32 m10, fp32 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    _r[0].s = r0;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2f &mat2f::operator+=( const mat2f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2f &mat2f::operator-=( const mat2f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    mat2f r = *this; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2f & mat2f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2f & mat2f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2f &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    mat2f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2f operator-( const mat2f &m ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r = a; // z and w are already 0 in every mat2f; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    vec2f r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    vec2f r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r   = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp32 determinant( const mat2f &m ) {
    return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2f( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                  a._r[1].y * b._r[1].y );
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = r0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[2].s = r2;
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    mat3f r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f &mat3f::operator()( uint32 n ) { return *( (vec3f *)&_r[n] ); }

  inline fp32 &mat3f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x + v.z * m._r[2].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y + v.z * m._r[2].y;
    r.z = v.x * m._r[0].z + v.y * m._r[1].z + v.z * m._r[2].z;
    r.w = 0;
    return r;
  }

  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    vec3f r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y + m._r[0].z * v.z;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y + m._r[1].z * v.z;
    r.z = m._r[2].x * v.x + m._r[2].y * v.y + m._r[2].z * v.z;
    r.w = 0;
    return r;
  }

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                  m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  inline mat3f inverse( const mat3f &m ) {
    vec3f x0  = vec3f( m._r[0].x, m._r[1].x, m._r[2].x );
    vec3f x1  = vec3f( m._r[0].y, m._r[1].y, m._r[2].y );
    vec3f x2  = vec3f( m._r[0].z, m._r[1].z, m._r[2].z );
    fp32  det = dot( x0, cross( x1, x2 ) );
    return mat3f( cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) ) / det;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat4f::mat4f(fp32 s) {
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4f::mat4f(
      fp32 m00, fp32 m01, fp32 m02, fp32 m03,
      fp32 m10, fp32 m11, fp32 m12, fp32 m13,
      fp32 m20, fp32 m21, fp32 m22, fp32 m23,
      fp32 m30, fp32 m31, fp32 m32, fp32 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4f::mat4f(const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
    }
  // clang-format on
  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // clang-format off
    inline mat4f::mat4f(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
      _r[0].x = (fp32)r0.a[0]; _r[0].y = (fp32)r0.a[1]; _r[0].z = (fp32)r0.a[2]; _r[0].w = (fp32)r0.a[3];
      _r[1].x = (fp32)r1.a[0]; _r[1].y = (fp32)r1.a[1]; _r[1].z = (fp32)r1.a[2]; _r[1].w = (fp32)r1.a[3];
      _r[2].x = (fp32)r2.a[0]; _r[2].y = (fp32)r2.a[1]; _r[2].z = (fp32)r2.a[2]; _r[2].w = (fp32)r2.a[3];
      _r[3].x = (fp32)r3.a[0]; _r[3].y = (fp32)r3.a[1]; _r[3].z = (fp32)r3.a[2]; _r[3].w = (fp32)r3.a[3];
    }
  // clang-format on

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator+=(const mat4f &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4f & mat4f::operator-=(const mat4f &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] +
                       _r[i].a[2] * o._r[2].a[j] + _r[i].a[3] * o._r[3].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      fp32 n = 1/o;
      _r[0].x *= n; _r[0].y *= n; _r[0].z *= n; _r[0].w *= n;
      _r[1].x *= n; _r[1].y *= n; _r[1].z *= n; _r[1].w *= n;
      _r[2].x *= n; _r[2].y *= n; _r[2].z *= n; _r[2].w *= n;
      _r[3].x *= n; _r[3].y *= n; _r[3].z *= n; _r[3].w *= n;
      return *this;
    }
  // clang-format on

  inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

  inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    r._r[3].w = 1;
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
           a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
           a._r[3].w == b._r[3].w;
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
           a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
           a._r[3].w != b._r[3].w;
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] +
                       a._r[i].a[2] * b._r[2].a[j] + a._r[i].a[3] * b._r[3].a[j];
      }
    }
    return r;
  }

  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    vec4f r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x + v.z * m._r[2].x + v.w * m._r[3].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y + v.z * m._r[2].y + v.w * m._r[3].y;
    r.z = v.x * m._r[0].z + v.y * m._r[1].z + v.z * m._r[2].z + v.w * m._r[3].z;
    r.w = v.x * m._r[0].w + v.y * m._r[1].w + v.z * m._r[2].w + v.w * m._r[3].w;
    return r;
  }

  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    vec4f r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y + m._r[0].z * v.z + m._r[0].w * v.w;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y + m._r[1].z * v.z + m._r[1].w * v.w;
    r.z = m._r[2].x * v.x + m._r[2].y * v.y + m._r[2].z * v.z + m._r[2].w * v.w;
    r.w = m._r[3].x * v.x + m._r[3].y * v.y + m._r[3].z * v.z + m._r[3].w * v.w;
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    return mat4f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                  m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                  m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                  m._r[3].w * v );
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    return mat4f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                  m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                  m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                  m._r[3].w * v );
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    // clang-format off
      fp32 n = 1/s;
      return mat4f(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
    // clang-format on
  }

  inline mat4f transpose( const mat4f &m ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat4f &mat ) {
    fp32 a  = mat._r[0].x;
    fp32 e  = mat._r[0].y;
    fp32 i  = mat._r[0].z;
    fp32 m  = mat._r[0].w;
    fp32 b  = mat._r[1].x;
    fp32 f  = mat._r[1].y;
    fp32 j  = mat._r[1].z;
    fp32 n  = mat._r[1].w;
    fp32 c  = mat._r[2].x;
    fp32 g  = mat._r[2].y;
    fp32 k  = mat._r[2].z;
    fp32 o  = mat._r[2].w;
    fp32 d  = mat._r[3].x;
    fp32 h  = mat._r[3].y;
    fp32 l  = mat._r[3].z;
    fp32 p  = mat._r[3].w;
    fp32 t0 = ( ( k * d ) - ( c * l ) );
    fp32 t1 = ( ( o * h ) - ( g * p ) );
    fp32 t2 = ( ( b * k ) - ( j * c ) );
    fp32 t3 = ( ( f * o ) - ( n * g ) );
    fp32 t4 = ( ( j * d ) - ( b * l ) );
    fp32 t5 = ( ( n * h ) - ( f * p ) );
    fp32 dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
    fp32 dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
    fp32 dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
    fp32 dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
    return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
  }

  inline mat4f inverse( const mat4f &mat ) {
    fp32 mA   = mat._r[0].x;
    fp32 mE   = mat._r[0].y;
    fp32 mI   = mat._r[0].z;
    fp32 mM   = mat._r[0].w;
    fp32 mB   = mat._r[1].x;
    fp32 mF   = mat._r[1].y;
    fp32 mJ   = mat._r[1].z;
    fp32 mN   = mat._r[1].w;
    fp32 mC   = mat._r[2].x;
    fp32 mG   = mat._r[2].y;
    fp32 mK   = mat._r[2].z;
    fp32 mO   = mat._r[2].w;
    fp32 mD   = mat._r[3].x;
    fp32 mH   = mat._r[3].y;
    fp32 mL   = mat._r[3].z;
    fp32 mP   = mat._r[3].w;
    fp32 tmp0 = ( ( mK * mD ) - ( mC * mL ) );
    fp32 tmp1 = ( ( mO * mH ) - ( mG * mP ) );
    fp32 tmp2 = ( ( mB * mK ) - ( mJ * mC ) );
    fp32 tmp3 = ( ( mF * mO ) - ( mN * mG ) );
    fp32 tmp4 = ( ( mJ * mD ) - ( mB * mL ) );
    fp32 tmp5 = ( ( mN * mH ) - ( mF * mP ) );
    fp32 c0x  = ( ( ( mJ * tmp1 ) - ( mL * tmp3 ) ) - ( mK * tmp5 ) );
    fp32 c0y  = ( ( ( mN * tmp0 ) - ( mP * tmp2 ) ) - ( mO * tmp4 ) );
    fp32 c0z  = ( ( ( mD * tmp3 ) + ( mC * tmp5 ) ) - ( mB * tmp1 ) );
    fp32 c0w  = ( ( ( mH * tmp2 ) + ( mG * tmp4 ) ) - ( mF * tmp0 ) );
    fp32 di   = ( 1.0f / ( ( ( ( mA * c0x ) + ( mE * c0y ) ) + ( mI * c0z ) ) + ( mM * c0w ) ) );
    fp32 c1x  = mI * tmp1;
    fp32 c1y  = mM * tmp0;
    fp32 c1z  = mA * tmp1;
    fp32 c1w  = mE * tmp0;
    fp32 c2x  = mI * tmp5;
    fp32 c2y  = mM * tmp4;
    fp32 c2z  = mA * tmp5;
    fp32 c2w  = mE * tmp4;
    fp32 c3x  = mI * tmp3;
    fp32 c3y  = mM * tmp2;
    fp32 c3z  = mA * tmp3;
    fp32 c3w  = mE * tmp2;
    tmp0      = ( ( mI * mB ) - ( mA * mJ ) );
    tmp1      = ( ( mM * mF ) - ( mE * mN ) );
    tmp2      = ( ( mI * mD ) - ( mA * mL ) );
    tmp3      = ( ( mM * mH ) - ( mE * mP ) );
    tmp4      = ( ( mI * mC ) - ( mA * mK ) );
    tmp5      = ( ( mM * mG ) - ( mE * mO ) );
    c2x       = ( ( ( mL * tmp1 ) - ( mJ * tmp3 ) ) + c2x );
    c2y       = ( ( ( mP * tmp0 ) - ( mN * tmp2 ) ) + c2y );
    c2z       = ( ( ( mB * tmp3 ) - ( mD * tmp1 ) ) - c2z );
    c2w       = ( ( ( mF * tmp2 ) - ( mH * tmp0 ) ) - c2w );
    c3x       = ( ( ( mJ * tmp5 ) - ( mK * tmp1 ) ) + c3x );
    c3y       = ( ( ( mN * tmp4 ) - ( mO * tmp0 ) ) + c3y );
    c3z       = ( ( ( mC * tmp1 ) - ( mB * tmp5 ) ) - c3z );
    c3w       = ( ( ( mG * tmp0 ) - ( mF * tmp4 ) ) - c3w );
    c1x       = ( ( ( mK * tmp3 ) - ( mL * tmp5 ) ) - c1x );
    c1y       = ( ( ( mO * tmp2 ) - ( mP * tmp4 ) ) - c1y );
    c1z       = ( ( ( mD * tmp5 ) - ( mC * tmp3 ) ) + c1z );
    c1w       = ( ( ( mH * tmp4 ) - ( mG * tmp2 ) ) + c1w );
    // clang-format off
      return mat4f(
        c0x * di, c1x * di, c2x * di, c3x * di,
        c0y * di, c1y * di, c2y * di, c3y * di,
        c0z * di, c1z * di, c2z * di, c3z * di,
        c0w * di, c1w * di, c2w * di, c3w * di
      );
    // clang-format on
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
      }
    }
    return r;
  }

} // namespace styx

#include <math.h>

namespace styx {

  struct vec3f;

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) {
    this->i = i;
    this->j = j;
    this->k = k;
    this->r = r;
  }
  inline quatf::quatf( fp32 o ) {
    i = o;
    j = o;
    k = o;
    r = o;
  }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    i = v.i;
    j = v.j;
    k = v.k;
    r = o;
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) {
    i = (fp32)d.a[0];
    j = (fp32)d.a[1];
    k = (fp32)d.a[2];
    r = (fp32)d.a[3];
  }

  inline quatf &quatf::operator=( const quatf &o ) {
    i = o.i;
    j = o.j;
    k = o.k;
    r = o.r;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    i += o.i;
    j += o.j;
    k += o.k;
    r += o.r;
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    i -= o.i;
    j -= o.j;
    k -= o.k;
    r -= o.r;
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    fp32 ii = i * o.i, jj = j * o.j, kk = k * o.k, rr = r * o.r;
    fp32 ri = r * o.i, ir = i * o.r, jk = j * o.k, kj = k * o.j;
    fp32 rj = r * o.j, jr = j * o.r, ki = k * o.i, ik = i * o.k;
    fp32 rk = r * o.k, kr = k * o.r, ij = i * o.j, ji = j * o.i;

    i = ri + ir + jk - kj;
    j = rj + jr + ki - ik;
    k = rk + kr + ij - ji;
    r = rr - ii - jj - kk;
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    i *= o;
    j *= o;
    k *= o;
    r *= o;
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    i /= o.i;
    j /= o.j;
    k /= o.k;
    r /= o.r;
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    i /= o;
    j /= o;
    k /= o;
    r /= o;
    return *this;
  }

  inline __m128    quatf::to128() const { return s; }
  inline vec_union quatf::to256d() const { return make_vec_union( i, j, k, r ); }

  inline fp32 quatf::operator()( uint32 n ) { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) { return quatf( -v.i, -v.j, -v.k, -v.r ); }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( ( ( a.r * b.i ) + ( a.i * b.r ) + ( a.j * b.k ) - ( a.k * b.j ) ),
                  ( ( a.r * b.j ) + ( a.j * b.r ) + ( a.k * b.i ) - ( a.i * b.k ) ),
                  ( ( a.r * b.k ) + ( a.k * b.r ) + ( a.i * b.j ) - ( a.j * b.i ) ),
                  ( ( a.r * b.r ) - ( a.i * b.i ) - ( a.j * b.j ) - ( a.k * b.k ) ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( a.i * b, a.j * b, a.k * b, a.r * b );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( a * b.i, a * b.j, a * b.k, a * b.r );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( a.i / b, a.j / b, a.k / b, a.r / b );
  }

  // operations functions
  inline fp32 dot( const quatf &a, const quatf &b ) {
    return a.i * b.i + a.j * b.j + a.k * b.k + a.r * b.r;
  }
  inline fp32 len( const quatf &a ) {
    return sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
  }
  inline fp32  len_sqr( const quatf &a ) { return a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r; }
  inline quatf norm( const quatf &a ) {
    fp32 l = sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
    return quatf( a.i / l, a.j / l, a.k / l, a.r / l );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    quatf r;
    r.i = clampf( a.i, min.i, max.i );
    r.j = clampf( a.j, min.j, max.j );
    r.k = clampf( a.k, min.k, max.k );
    r.r = clampf( a.r, min.r, max.r );
    return r;
  }
  inline quatf emin( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = min_define( a.i, b.i );
    r.j = min_define( a.j, b.j );
    r.k = min_define( a.k, b.k );
    r.r = min_define( a.r, b.r );
    return r;
  }
  inline quatf emax( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = max_define( a.i, b.i );
    r.j = max_define( a.j, b.j );
    r.k = max_define( a.k, b.k );
    r.r = max_define( a.r, b.r );
    return r;
  }
  inline quatf conj( const quatf &a ) { return quatf( -a.i, -a.j, -a.k, a.r ); }
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    // returns r*quatf(v,0)*conj(r)
    fp32 ti = ( r.r * v.i ) + ( r.j * v.k ) - ( r.k * v.j );
    fp32 tj = ( r.r * v.j ) + ( r.k * v.i ) - ( r.i * v.k );
    fp32 tk = ( r.r * v.k ) + ( r.i * v.j ) - ( r.j * v.i );
    fp32 tr = -( r.i * v.i ) - ( r.j * v.j ) - ( r.k * v.k );

    return vec3f( ( ( ti * r.r ) - ( tr * r.i ) - ( tj * r.k ) + ( tk * r.j ) ),
                  ( ( tj * r.r ) - ( tr * r.j ) - ( tk * r.i ) + ( ti * r.k ) ),
                  ( ( tk * r.r ) - ( tr * r.k ) - ( ti * r.j ) + ( tj * r.i ) ) );
  }
  inline quatf sgn( const quatf &a ) {
    using std::copysign;
    return quatf( copysign( 1.f, a.i ), copysign( 1.f, a.j ), copysign( 1.f, a.k ),
                  copysign( 1.f, a.r ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec2f::vec2f( fp32 x, fp32 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2f::vec2f( fp32 s ) {
    x = s;
    y = s;
    z = 0;
    w = 0;
  }
  inline vec2f::vec2f( const __m128 &d ) {
    s = d;
    z = 0;
    w = 0;
  }
  inline vec2f::vec2f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = 0;
    w = 0;
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    vec_union_f::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = o;
    z = 0;
    w = 0;
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }

  inline vec2f &vec2f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    return *this;
  }

  inline __m128    vec2f::to128() const { return s; }
  inline vec_union vec2f::to256d() const { return make_vec_union( x, y, 0, 0 ); }

  inline fp32 vec2f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2f &a, const vec2f &b ) { return a.x != b.x || a.y != b.y; }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) {
    vec2f ret;
    ret.x = -v.x;
    ret.y = -v.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    vec2f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    vec2f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    vec2f ret;
    ret.x = a.x - b.x;
    ret.y = a.y - b.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const vec2f &v, const fp32 o ) {
    vec2f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    vec2f r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    vec2f r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline fp32 dot( const vec2f &a, const vec2f &b ) { return a.x * b.x + a.y * b.y; }

  inline fp32 len( const vec2f &a ) { return sqrtf( a.x * a.x + a.y * a.y ); }

  inline fp32 len_sqr( const vec2f &a ) { return a.x * a.x + a.y * a.y; }

  inline vec2f norm( const vec2f &a ) {
    vec2f r;
    fp32  b = sqrtf( a.x * a.x + a.y * a.y );
    r.x     = a.x / b;
    r.y     = a.y / b;
    r.z     = 0;
    r.w     = 0;
    return r;
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    vec2f r;
    r.x = clampf( a.x, min.x, max.x );
    r.y = clampf( a.y, min.y, max.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f rot_90( const vec2f &a ) { return vec2f( -a.y, a.x ); }
  inline vec2f rot_n90( const vec2f &a ) { return vec2f( a.y, -a.x ); }

  inline vec2f sgn( const vec2f &a ) {
    using std::copysign;
    return vec2f( copysign( 1.f, a.x ), copysign( 1.f, a.y ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3f::vec3f( fp32 s ) {
    x = s;
    y = s;
    z = s;
    w = 0;
  }
  inline vec3f::vec3f( const __m128 &d ) {
    s = d;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = (fp32)d.a[2];
    w = 0;
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    x = o.x;
    y = o.y;
    z = o.z;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = o;
    w = 0;
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    z += o;
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    z -= o;
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    z *= o;
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    z /= o;
    return *this;
  }

  inline __m128    vec3f::to128() const { return s; }
  inline vec_union vec3f::to256d() const { return make_vec_union( x, y, z, 0 ); }

  inline fp32 vec3f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z;
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) {
    vec3f r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = v.z + o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = a.z / b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = 0;
    return ret;
  }

  inline fp32 dot( const vec3f &a, const vec3f &b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = a.y * b.z - a.z * b.y;
    ret.y = a.z * b.x - a.x * b.z;
    ret.z = a.x * b.y - a.y * b.x;
    ret.w = 0;
    return ret;
  }

  inline fp32 len( const vec3f &a ) { return sqrtf( a.x * a.x + a.y * a.y + a.z * a.z ); }

  inline fp32 len_sqr( const vec3f &a ) { return a.x * a.x + a.y * a.y + a.z * a.z; }

  inline vec3f norm( const vec3f &a ) {
    vec3f ret;
    fp32  b = sqrtf( a.x * a.x + a.y * a.y + a.z * a.z );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = 0;
    return ret;
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    vec3f r;
    r.x = clampf( a.x, min.x, max.x );
    r.y = clampf( a.y, min.y, max.y );
    r.z = clampf( a.z, min.z, max.z );
    r.w = 0;
    return r;
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3f sgn( const vec3f &a ) {
    using std::copysign;
    return vec3f( copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4f::vec4f( fp32 o ) {
    x = o;
    y = o;
    z = o;
    w = o;
  }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = (fp32)d.a[2];
    w = (fp32)d.a[3];
  }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    z += o;
    w += o;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    z -= o;
    w -= o;
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline __m128    vec4f::to128() const { return s; }
  inline vec_union vec4f::to256d() const { return make_vec_union( x, y, z, w ); }

  inline fp32 vec4f::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) {
    vec4f ret;
    ret.x = -v.x;
    ret.y = -v.y;
    ret.z = -v.z;
    ret.w = -v.w;
    return ret;
  }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    vec4f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = a.w + b.w;
    return r;
  }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = v.z + o;
    ret.w = v.w + o;
    return ret;
  }

  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = o + v.w;
    return ret;
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    vec4f r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = a.w - b.w;
    return r;
  }

  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = v.w - o;
    return ret;
  }

  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = o - v.w;
    return ret;
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = a.w * b.w;
    return ret;
  }
  inline vec4f operator*( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = v.w * o;
    return ret;
  }

  inline vec4f operator*( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = o * v.w;
    return ret;
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = a.x / b.x;
    ret.y = a.y / b.y;
    ret.z = a.z / b.z;
    ret.w = a.w / b.w;
    return ret;
  }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = v.w / o;
    return ret;
  }

  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = o / v.w;
    return ret;
  }

  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  }

  inline fp32 len( const vec4f &a ) {
    return sqrtf( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w );
  }

  inline fp32 len_sqr( const vec4f &a ) { return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w; }

  inline vec4f norm( const vec4f &a ) {
    vec4f ret;
    fp32  b = sqrtf( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = a.w / b;
    return ret;
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    vec4f ret;
    ret.x = clampf( a.x, min.x, max.x );
    ret.y = clampf( a.y, min.y, max.y );
    ret.z = clampf( a.z, min.z, max.z );
    ret.w = clampf( a.w, min.w, max.w );
    return ret;
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = min_define( a.w, b.w );
    return ret;
  }
  inline vec4f emax( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = max_define( a.w, b.w );
    return ret;
  }

  inline vec4f sgn( const vec4f &a ) {
    using std::copysign;
    return vec4f( copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ),
                  copysign( 1.f, a.w ) );
  }

} // namespace styx

#endif

#if defined( VECMATH_AVX2 )

// TODO: whole file uses fp64 implementation, implement avx2 version
namespace styx {

  // clang-format off
    inline mat2::mat2( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2(
      fp64 m00, fp64 m01,
      fp64 m10, fp64 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0].s = r0.s;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2 &mat2::operator+=( const mat2 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2 &mat2::operator-=( const mat2 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    mat2 r = *this; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2 & mat2::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2 & mat2::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2 mat2::identity() {
    mat2 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2 operator-( const mat2 &m ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r = a; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] on the 128-bit halves (a mat2 row is [ mk0 mk1 0 0 ]),
  // added as in the scalar version; z and w are +0.
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    __m128d x   = _mm_loaddup_pd( &v.a[0] );                              // [ v0 v0 ]
    __m128d y   = _mm_loaddup_pd( &v.a[1] );                              // [ v1 v1 ]
    __m128d r0  = _mm256_castpd256_pd128( m._r[0].s );                    // [ m00 m01 ]
    __m128d r1  = _mm256_castpd256_pd128( m._r[1].s );                    // [ m10 m11 ]
    __m128d sum = _mm_add_pd( _mm_mul_pd( x, r0 ), _mm_mul_pd( y, r1 ) ); // v0 m[0] + v1 m[1]
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = _mm256_castpd256_pd128( v.s );                          // [ v0 v1 ]
    __m128d p0  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[0].s ), v01 ); // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[1].s ), v01 ); // [ p10 p11 ]
    __m128d sum = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ p00+p01 p10+p11 0 0 ]
    return r;
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    mat2 r    = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp64 determinant( const mat2 &m ) { return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x; }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                 a._r[1].y * b._r[1].y );
  }

} // namespace styx

// TODO: whole file uses fp64 implementation, implement avx2 version
namespace styx {

  // clang-format off
    inline mat3::mat3( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = fp64( lane( r0, 2 ) );
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = fp64( lane( r1, 2 ) );
    _r[1].w = 0;
    _r[2].x = fp64( lane( r2, 0 ) );
    _r[2].y = fp64( lane( r2, 1 ) );
    _r[2].z = fp64( lane( r2, 2 ) );
    _r[2].w = 0;
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = r0.s;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[2].s = r2.s;
    _r[2].w = 0;
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3 &mat3::operator+=( const mat3 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3 &mat3::operator-=( const mat3 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    mat3 r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3 & mat3::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3 & mat3::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3 &mat3::operator()( uint32 n ) { return *( (vec3 *)&_r[n] ); }

  inline fp64 &mat3::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2]: broadcast each element of v and multiply-add
  // whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 0 ], row k of m is m[k] = [ mk0 mk1 mk2 0 ].
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    __m256d x   = _mm256_broadcast_sd( &v.a[0] );                      // [ v0 v0 v0 v0 ]
    __m256d y   = _mm256_broadcast_sd( &v.a[1] );                      // [ v1 v1 v1 v1 ]
    __m256d z   = _mm256_broadcast_sd( &v.a[2] );                      // [ v2 v2 v2 v2 ]
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    vec3 r;
    r.s = _mm256_blend_pd( sum, _mm256_setzero_pd(), 0x8 ); // w = 0 (it could be -0 or NaN)
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );           // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );           // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );           // [ p2x p2y p2z 0 ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );              // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );              // [ p0y p1y 0 0 ]
    __m256d p2l  = _mm256_unpacklo_pd( p2, zero );            // [ p2x 0 p2z 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );            // [ p2y 0 0 0 ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p2l, 0x20 ); // [ p0x p1x p2x 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 ); // [ p0y p1y p2y 0 ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p2l, 0x31 ); // [ p0z p1z p2z 0 ]
    vec3    r;
    r.s = _mm256_add_pd( _mm256_add_pd( x, y ), z ); // ( x + y ) + z
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    // clang-format off
      return mat3(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3 transpose( const mat3 &m ) {
    mat3 r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ], di = rot2( a ) b - a rot2( b ) is
  // cross( a, b ) rotated by one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    __m256d r0      = m._r[0].s;                                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                                              // [ m20 m21 m22 0 ]
    __m256d r0_rot2 = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 .. ]
    __m256d r1_rot2 = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 .. ]
    __m256d r2_rot2 = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_sub_pd( _mm256_mul_pd( r1_rot2, r2 ), _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_sub_pd( _mm256_mul_pd( r2_rot2, r0 ), _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_sub_pd( _mm256_mul_pd( r0_rot2, r1 ), _mm256_mul_pd( r0, r1_rot2 ) );

    // det in lane 2, from the first column broadcast from memory (a load, no shuffle)
    __m256d m00 = _mm256_broadcast_sd( &m._r[0].x ); // [ m00 m00 m00 m00 ]
    __m256d m10 = _mm256_broadcast_sd( &m._r[1].x ); // [ m10 m10 m10 m10 ]
    __m256d m20 = _mm256_broadcast_sd( &m._r[2].x ); // [ m20 m20 m20 m20 ]
    __m256d q01 = _mm256_add_pd( _mm256_mul_pd( d0, m00 ), _mm256_mul_pd( d1, m10 ) );
    __m256d q   = _mm256_add_pd( q01, _mm256_mul_pd( d2, m20 ) );        // [ .. .. det .. ]
    __m256d det = _mm256_permute4x64_pd( q, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ det det det det ]
    det         = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 );    // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    // clang-format off
      return mat3(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {
  inline mat4::mat4( fp64 s ) {
    __m256d ss = _mm256_set1_pd( s );
    _r[0].s    = ss;
    _r[1].s    = ss;
    _r[2].s    = ss;
    _r[3].s    = ss;
  }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    _r[0].s = _mm256_set_pd( m03, m02, m01, m00 );
    _r[1].s = _mm256_set_pd( m13, m12, m11, m10 );
    _r[2].s = _mm256_set_pd( m23, m22, m21, m20 );
    _r[3].s = _mm256_set_pd( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = _mm256_cvtps_pd( r0 );
    _r[1].s = _mm256_cvtps_pd( r1 );
    _r[2].s = _mm256_cvtps_pd( r2 );
    _r[3].s = _mm256_cvtps_pd( r3 );
  }

  inline mat4::mat4( const vec_union &r0, const vec_union &r1, const vec_union &r2,
                     const vec_union &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_add_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_sub_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    __m256d os = _mm256_set1_pd( o );
    _r[0].s    = _mm256_mul_pd( _r[0].s, os );
    _r[1].s    = _mm256_mul_pd( _r[1].s, os );
    _r[2].s    = _mm256_mul_pd( _r[2].s, os );
    _r[3].s    = _mm256_mul_pd( _r[3].s, os );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    __m256d n = _mm256_set1_pd( 1 / o );
    _r[0].s   = _mm256_mul_pd( _r[0].s, n );
    _r[1].s   = _mm256_mul_pd( _r[1].s, n );
    _r[2].s   = _mm256_mul_pd( _r[2].s, n );
    _r[3].s   = _mm256_mul_pd( _r[3].s, n );
    return *this;
  }

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)&_r[n] ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r;
    r._r[0].s = _mm256_set_pd( 0, 0, 0, 1 );
    r._r[1].s = _mm256_set_pd( 0, 0, 1, 0 );
    r._r[2].s = _mm256_set_pd( 0, 1, 0, 0 );
    r._r[3].s = _mm256_set_pd( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) != 0;
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[0].s );
    r._r[1].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[1].s );
    r._r[2].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[2].s );
    r._r[3].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[3].s );
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_add_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_sub_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m256d x   = _mm256_broadcast_sd( &a._r[i].a[0] );                // [ a0 a0 a0 a0 ]
      __m256d y   = _mm256_broadcast_sd( &a._r[i].a[1] );                // [ a1 a1 a1 a1 ]
      __m256d z   = _mm256_broadcast_sd( &a._r[i].a[2] );                // [ a2 a2 a2 a2 ]
      __m256d w   = _mm256_broadcast_sd( &a._r[i].a[3] );                // [ a3 a3 a3 a3 ]
      __m256d sum = _mm256_mul_pd( x, b._r[0].s );                       // a0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, b._r[1].s ) ); // + a1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, b._r[2].s ) ); // + a2 * b[2]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, b._r[3].s ) ); // + a3 * b[3]
      r._r[i].s   = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    __m256d x   = _mm256_broadcast_sd( &v.a[0] );                      // [ v0 v0 v0 v0 ]
    __m256d y   = _mm256_broadcast_sd( &v.a[1] );                      // [ v1 v1 v1 v1 ]
    __m256d z   = _mm256_broadcast_sd( &v.a[2] );                      // [ v2 v2 v2 v2 ]
    __m256d w   = _mm256_broadcast_sd( &v.a[3] );                      // [ v3 v3 v3 v3 ]
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, m._r[3].s ) ); // + v3 * m[3]
    vec4 r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
  // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
  // version. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z p0w ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z p1w ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z p2w ]
    __m256d p3   = _mm256_mul_pd( m._r[3].s, v.s );            // [ p3x p3y p3z p3w ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );               // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y p0w p1w ]
    __m256d p23l = _mm256_unpacklo_pd( p2, p3 );               // [ p2x p3x p2z p3z ]
    __m256d p23h = _mm256_unpackhi_pd( p2, p3 );               // [ p2y p3y p2w p3w ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p23l, 0x20 ); // [ p0x p1x p2x p3x ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p23h, 0x20 ); // [ p0y p1y p2y p3y ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p23l, 0x31 ); // [ p0z p1z p2z p3z ]
    __m256d w    = _mm256_permute2f128_pd( p01h, p23h, 0x31 ); // [ p0w p1w p2w p3w ]
    __m256d sum  = _mm256_add_pd( x, y );                      // x + y
    sum          = _mm256_add_pd( sum, z );                    // + z
    sum          = _mm256_add_pd( sum, w );                    // + w
    vec4 r;
    r.s = sum;
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( m._r[0].s, vs );
    r._r[1].s  = _mm256_mul_pd( m._r[1].s, vs );
    r._r[2].s  = _mm256_mul_pd( m._r[2].s, vs );
    r._r[3].s  = _mm256_mul_pd( m._r[3].s, vs );
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( vs, m._r[0].s );
    r._r[1].s  = _mm256_mul_pd( vs, m._r[1].s );
    r._r[2].s  = _mm256_mul_pd( vs, m._r[2].s );
    r._r[3].s  = _mm256_mul_pd( vs, m._r[3].s );
    return r;
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    mat4    r;
    __m256d n = _mm256_set1_pd( 1 / s );
    r._r[0].s = _mm256_mul_pd( m._r[0].s, n );
    r._r[1].s = _mm256_mul_pd( m._r[1].s, n );
    r._r[2].s = _mm256_mul_pd( m._r[2].s, n );
    r._r[3].s = _mm256_mul_pd( m._r[3].s, n );
    return r;
  }

  inline mat4 transpose( const mat4 &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    mat4    r;
    __m256d t0 = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s );   // A E B F
    __m256d t1 = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s );   // I M J N
    __m256d t2 = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s );   // C G D H
    __m256d t3 = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s );   // K O L P
    r._r[0].s  = _mm256_permute2f128_pd( t0, t1, 0b00100000 ); // A E I M
    r._r[1].s  = _mm256_permute2f128_pd( t2, t3, 0b00100000 ); // B F J N
    r._r[2].s  = _mm256_permute2f128_pd( t0, t1, 0b00110001 ); // C G K O
    r._r[3].s  = _mm256_permute2f128_pd( t2, t3, 0b00110001 ); // D H L P
    return r;
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m256d r0_rot = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_permute4x64_pd( r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_sub_pd( _mm256_mul_pd( r0, r1_rot ), _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_sub_pd( _mm256_mul_pd( r2, r3_rot ), _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c_lr   = _mm256_mul_pd( r02_lo, r13_hi );
    __m256d c      = _mm256_sub_pd( c_lr, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );        // [ b23 b03 b01 -b12 ]
    __m256d p     = _mm256_mul_pd( a, b_neg );            // [ a01b23 a12b03 a23b01 a03b12 ]
    __m256d c_rev = _mm256_permute4x64_pd( c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
    __m256d q     = _mm256_blend_pd( cc, _mm256_setzero_pd(), 0xC ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m256d s     = _mm256_sub_pd( p, q );          // [ s0 s1 s2 s3 ]
    __m128d s_lo  = _mm256_castpd256_pd128( s );    // [ s0 s1 ]
    __m128d s_hi  = _mm256_extractf128_pd( s, 1 );  // [ s2 s3 ]
    __m128d t     = _mm_add_pd( s_lo, s_hi );       // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );        // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) ); // s02 + s13
  }

  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b0303 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_add_pd( _mm256_mul_pd( a, b0303 ), _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a3300 = _mm256_permute4x64_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );                           // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b2 b3 b0 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a3300, b ), _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b3030 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a, b3030 ), _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace detail

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    __m256d det_sub  = _mm256_sub_pd( _mm256_mul_pd( r02_even, r13_odd ),
                                      _mm256_mul_pd( r02_odd, r13_even ) ); // [ |A| |C| |B| |D| ]
    __m256d det_a    = _mm256_permute4x64_pd( det_sub, 0x00 );              // [ |A| |A| |A| |A| ]
    __m256d det_c    = _mm256_permute4x64_pd( det_sub, 0x55 );              // [ |C| |C| |C| |C| ]
    __m256d det_b    = _mm256_permute4x64_pd( det_sub, 0xAA );              // [ |B| |B| |B| |B| ]
    __m256d det_d    = _mm256_permute4x64_pd( det_sub, 0xFF );              // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d d_c = detail::mat2_adj_mul( D, C );
    __m256d a_b = detail::mat2_adj_mul( A, B );
    __m256d x   = _mm256_sub_pd( _mm256_mul_pd( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m256d y   = _mm256_sub_pd( _mm256_mul_pd( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m256d z   = _mm256_sub_pd( _mm256_mul_pd( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m256d w   = _mm256_sub_pd( _mm256_mul_pd( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m256d xz_hi    = _mm256_permute2f128_pd( x, z, 0x31 );                  // [ x2 x3 z2 z3 ]
    __m256d x3x2z3z2 = _mm256_permute_pd( xz_hi, 0x5 );                       // [ x3 x2 z3 z2 ]
    __m256d signs    = _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 );                // [ 1 -1 1 -1 ]
    __m256d t        = _mm256_mul_pd( r0, _mm256_mul_pd( x3x2z3z2, signs ) ); // [ t0 t1 t2 t3 ]
    t                = _mm256_hadd_pd( t, t );                                // [ t01 t01 t23 t23 ]
    __m256d t_halves = _mm256_permute2f128_pd( t, t, 0x01 );                  // [ t23 t23 t01 t01 ]
    __m256d det_m    = _mm256_add_pd( t, t_halves );                          // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m256d adj_signs = _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ); // [ 1 -1 -1 1 ]
    __m256d rdet      = _mm256_div_pd( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                 = _mm256_mul_pd( x, rdet );
    y                 = _mm256_mul_pd( y, rdet );
    z                 = _mm256_mul_pd( z, rdet );
    w                 = _mm256_mul_pd( w, rdet );
    __m256d xy_hi     = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo     = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi     = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo     = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    mat4    r;
    r._r[0].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ); // [ z2 z0 w2 w0 ]
    return r;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_mul_pd( a._r[3].s, b._r[3].s );
    return r;
  }
} // namespace styx

namespace styx {
  struct vec3;
  static const __m256d quat_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
  static const __m256d quat_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
  static const __m256d quat_vec_mask = _mm256_castsi256_pd(
    _mm256_set_epi64x( 0, 0xffffffffffffffff, 0xffffffffffffffff, 0xffffffffffffffff ) );
  static const __m256d quat_r_mask =
    _mm256_castsi256_pd( _mm256_set_epi64x( 0xffffffffffffffff, 0, 0, 0 ) );

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) { s = _mm256_set_pd( r, k, j, i ); }
  inline quat::quat( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline quat::quat( const vec3 &v, fp64 o ) {
    s = _mm256_and_pd( v.s, quat_vec_mask );
    r = o;
  }
  inline quat::quat( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline quat::quat( const __m256d &d ) { s = d; }
  inline quat::quat( const vec_union &d ) : quat( d.s ) {}

  inline quat &quat::operator=( const quat &o ) {
    s = o.s;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline quat &quat::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( i ), o.s );                  // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( j ), o.s );                  // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( k ), o.s );                  // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( r ), o.s );                  // ri rj rk rr
    io         = _mm256_permute4x64_pd( io, _MM_SHUFFLE( 0, 1, 2, 3 ) );     // ir ik ij ii
    jo         = _mm256_permute4x64_pd( jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );     // jk jr ji jj
    ko         = _mm256_permute4x64_pd( ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );     // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // ir -ik ij -ii
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // jk jr -ji -jj
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    s = _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) );   // ro + ko + jo + io
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline __m128    quat::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union quat::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( unit_axel.s, _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 0, 1 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 1, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 1, 0, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }

  // Comparison operators
  inline bool operator==( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) {
    return quat( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( _mm256_add_pd( a.s, b.s ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( _mm256_sub_pd( a.s, b.s ) );
  }
  inline quat operator*( const quat &a, const quat &b ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                // ri rj rk rr
    io         = _mm256_permute4x64_pd( io, _MM_SHUFFLE( 0, 1, 2, 3 ) );     // ir ik ij ii
    jo         = _mm256_permute4x64_pd( jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );     // ir -ik ij -ii
    ko         = _mm256_permute4x64_pd( ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );     // jk jr ji jj
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // kj ki kr kk
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    return quat(
      _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ) ); // ro + ko + jo + io
  }
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( _mm256_mul_pd( a.s, _mm256_set1_pd( b ) ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( _mm256_mul_pd( _mm256_set1_pd( a ), b.s ) );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( _mm256_div_pd( a.s, _mm256_set1_pd( b ) ) );
  }

  // operations functions
  inline fp64 dot( const quat &a, const quat &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline fp64 len( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }
  inline fp64 len_sqr( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline quat norm( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return quat( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return quat( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline quat emin( const quat &a, const quat &b ) { return quat( _mm256_min_pd( a.s, b.s ) ); }
  inline quat emax( const quat &a, const quat &b ) { return quat( _mm256_max_pd( a.s, b.s ) ); }
  inline quat conj( const quat &a ) {
    __m256d vec = _mm256_sub_pd( _mm256_setzero_pd(), _mm256_and_pd( quat_vec_mask, a.s ) );
    __m256d r   = _mm256_and_pd( quat_r_mask, a.s );
    return quat( _mm256_or_pd( vec, r ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    __m256d r_rot1 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m256d r_rot2 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m256d rr     = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m256d v_rot1 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m256d v_rot2 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t    = _mm256_add_pd( _mm256_mul_pd( rr, v.s ), _mm256_mul_pd( r_rot1, v_rot2 ) );
    t            = _mm256_sub_pd( t, _mm256_mul_pd( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m256d p    = _mm256_mul_pd( r.s, v.s );                           // [ rivi rjvj rkvk 0 ]
    __m256d p_sw = _mm256_permute_pd( p, 0x5 );                         // [ rjvj rivi 0 rkvk ]
    __m256d s    = _mm256_add_pd( p, p_sw );                            // [ p01 p01 p2 p2 ]
    __m256d s_sw = _mm256_permute2f128_pd( s, s, 0x01 );                // [ p2 p2 p01 p01 ]
    __m256d tr   = _mm256_xor_pd( _mm256_add_pd( s, s_sw ), _mm256_set1_pd( -0.0 ) ); // [ tr .. ]

    // out = t * conj( r ), vector part
    __m256d t_rot1 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m256d out    = _mm256_sub_pd( _mm256_mul_pd( rr, t ), _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_sub_pd( out, _mm256_mul_pd( t_rot1, r_rot2 ) );
    out            = _mm256_add_pd( out, _mm256_mul_pd( t_rot2, r_rot1 ) );
    vec3 res;
    res.s = _mm256_blend_pd( out, _mm256_setzero_pd(), 0x8 ); // w = 0
    return res;
  }
  inline quat sgn( const quat &a ) {
    return quat( _mm256_or_pd( _mm256_and_pd( a.s, quat_signbits ), quat_onebits ) );
  }
} // namespace styx

namespace styx {

  static __m256d vec2_mask     = _mm256_cmp_pd( _mm256_set_pd( 0.0, 0.0, 1.0, 1.0 ),
                                            _mm256_set_pd( 1.0, 1.0, 0.0, 0.0 ), _CMP_GE_OQ );
  static __m256d vec2_signbits = _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 );
  static __m256d vec2_onebits  = _mm256_setr_pd( 1.0, 1.0, 0.0, 0.0 );

  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask ); }
  inline vec2::vec2( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec2_mask ); }
  inline vec2::vec2( const __m256d &d ) { s = _mm256_and_pd( d, vec2_mask ); }
  inline vec2::vec2( const vec_union &d ) : vec2( d.s ) {}

  inline vec2 &vec2::operator=( const vec2 &o ) {
    s = o.s;
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec2_mask );
    return *this;
  }

  inline __m128  vec2::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec2::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 3 ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 3 ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s ); //[A B C D]
    ab         = _mm256_hadd_pd( ab, ab );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( ab ) );
  }

  inline fp64 len( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( aa ) ) );
  }

  inline fp64 len_sqr( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( aa ) );
  }

  inline vec2 norm( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return vec2( _mm256_div_pd( a.s, _mm256_sqrt_pd( aa ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return vec2( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) { return vec2( _mm256_min_pd( a.s, b.s ) ); }
  inline vec2 emax( const vec2 &a, const vec2 &b ) { return vec2( _mm256_max_pd( a.s, b.s ) ); }
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    return vec2( _mm256_or_pd( _mm256_and_pd( a.s, vec2_signbits ), vec2_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m256d vec3_mask     = _mm256_cmp_pd( _mm256_set_pd( 0.0, 1.0, 1.0, 1.0 ),
                                            _mm256_set_pd( 1.0, 0.0, 0.0, 0.0 ), _CMP_GE_OQ );
  static __m256d vec3_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 );
  static __m256d vec3_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 0.0 );

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ); }
  inline vec3::vec3( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec3_mask ); }
  inline vec3::vec3( const __m256d &d ) { s = _mm256_and_pd( d, vec3_mask ); }
  inline vec3::vec3( const vec_union &d ) : vec3( d.s ) {}

  inline vec3 &vec3::operator=( const vec3 &o ) {
    s = o.s;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec3_mask );
    return *this;
  }

  inline __m128  vec3::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec3::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 7 ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 7 ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ) ) );
  }
  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ), v.s ) );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ) ) );
  }
  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ), v.s ) );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec3_mask ), v.s ) );
  }

  // ( p0 + p1 ) + p2 on the 128-bit halves, the scalar version's order. Two 256-bit hadds after
  // a cross-lane permute (as in vec4's dot) took 0.73 ns, the scalar code 0.56.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    __m256d p  = _mm256_mul_pd( a.s, b.s );                   // [ p0 p1 p2 0 ]
    __m128d lo = _mm256_castpd256_pd128( p );                 // [ p0 p1 ]
    __m128d hi = _mm256_extractf128_pd( p, 1 );               // [ p2 0 ]
    __m128d s  = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
    return _mm_cvtsd_f64( _mm_add_sd( s, hi ) );              // ( p0+p1 ) + p2
  }

  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d t1     = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m256d t2     = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
    __m256d result = _mm256_sub_pd( _mm256_mul_pd( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
                                    _mm256_mul_pd( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3( _mm256_permute4x64_pd( result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

  inline fp64 len( const vec3 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline vec3 norm( const vec3 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return vec3( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return vec3( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) { return vec3( _mm256_min_pd( a.s, b.s ) ); }
  inline vec3 emax( const vec3 &a, const vec3 &b ) { return vec3( _mm256_max_pd( a.s, b.s ) ); }
  inline vec3 sgn( const vec3 &a ) {
    return vec3( _mm256_or_pd( _mm256_and_pd( a.s, vec3_signbits ), vec3_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m256d vec4_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
  static __m256d vec4_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4::vec4( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline vec4::vec4( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline vec4::vec4( const __m256d &d ) { s = d; }
  inline vec4::vec4( const vec_union &d ) : vec4( d.s ) {}

  inline vec4 &vec4::operator=( const vec4 &o ) {
    s = o.s;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline vec4 &vec4::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline __m128    vec4::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec4::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec4::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_add_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_add_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_sub_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }

  inline fp64 len( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }

  inline fp64 len_sqr( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }

  inline vec4 norm( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return vec4( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return vec4( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) { return vec4( _mm256_min_pd( a.s, b.s ) ); }
  inline vec4 emax( const vec4 &a, const vec4 &b ) { return vec4( _mm256_max_pd( a.s, b.s ) ); }
  inline vec4 sgn( const vec4 &a ) {
    return vec4( _mm256_or_pd( _mm256_and_pd( a.s, vec4_signbits ), vec4_onebits ) );
  }
} // namespace styx

#elif defined( VECMATH_AVX )

// TODO: whole file uses fp64 implementation, implement avx version
namespace styx {

  // clang-format off
    inline mat2::mat2( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2(
      fp64 m00, fp64 m01,
      fp64 m10, fp64 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0].s = r0.s;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2 &mat2::operator+=( const mat2 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2 &mat2::operator-=( const mat2 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    mat2 r = *this; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2 & mat2::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2 & mat2::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2 mat2::identity() {
    mat2 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2 operator-( const mat2 &m ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r = a; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] on the 128-bit halves (a mat2 row is [ mk0 mk1 0 0 ]),
  // added as in the scalar version; z and w are +0.
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    __m128d x   = _mm_loaddup_pd( &v.a[0] );                              // [ v0 v0 ]
    __m128d y   = _mm_loaddup_pd( &v.a[1] );                              // [ v1 v1 ]
    __m128d r0  = _mm256_castpd256_pd128( m._r[0].s );                    // [ m00 m01 ]
    __m128d r1  = _mm256_castpd256_pd128( m._r[1].s );                    // [ m10 m11 ]
    __m128d sum = _mm_add_pd( _mm_mul_pd( x, r0 ), _mm_mul_pd( y, r1 ) ); // v0 m[0] + v1 m[1]
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = _mm256_castpd256_pd128( v.s );                          // [ v0 v1 ]
    __m128d p0  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[0].s ), v01 ); // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[1].s ), v01 ); // [ p10 p11 ]
    __m128d sum = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ p00+p01 p10+p11 0 0 ]
    return r;
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    mat2 r    = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp64 determinant( const mat2 &m ) { return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x; }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                 a._r[1].y * b._r[1].y );
  }

} // namespace styx

// TODO: whole file uses fp64 implementation, implement avx version
namespace styx {

  // clang-format off
    inline mat3::mat3( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = fp64( lane( r0, 2 ) );
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = fp64( lane( r1, 2 ) );
    _r[1].w = 0;
    _r[2].x = fp64( lane( r2, 0 ) );
    _r[2].y = fp64( lane( r2, 1 ) );
    _r[2].z = fp64( lane( r2, 2 ) );
    _r[2].w = 0;
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = r0.s;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[2].s = r2.s;
    _r[2].w = 0;
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3 &mat3::operator+=( const mat3 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3 &mat3::operator-=( const mat3 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    mat3 r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3 & mat3::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3 & mat3::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3 &mat3::operator()( uint32 n ) { return *( (vec3 *)&_r[n] ); }

  inline fp64 &mat3::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2]: broadcast each element of v and multiply-add
  // whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 0 ], row k of m is m[k] = [ mk0 mk1 mk2 0 ].
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    __m256d x   = _mm256_broadcast_sd( &v.a[0] );                      // [ v0 v0 v0 v0 ]
    __m256d y   = _mm256_broadcast_sd( &v.a[1] );                      // [ v1 v1 v1 v1 ]
    __m256d z   = _mm256_broadcast_sd( &v.a[2] );                      // [ v2 v2 v2 v2 ]
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    vec3 r;
    r.s = _mm256_blend_pd( sum, _mm256_setzero_pd(), 0x8 ); // w = 0 (it could be -0 or NaN)
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );           // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );           // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );           // [ p2x p2y p2z 0 ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );              // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );              // [ p0y p1y 0 0 ]
    __m256d p2l  = _mm256_unpacklo_pd( p2, zero );            // [ p2x 0 p2z 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );            // [ p2y 0 0 0 ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p2l, 0x20 ); // [ p0x p1x p2x 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 ); // [ p0y p1y p2y 0 ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p2l, 0x31 ); // [ p0z p1z p2z 0 ]
    vec3    r;
    r.s = _mm256_add_pd( _mm256_add_pd( x, y ), z ); // ( x + y ) + z
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    // clang-format off
      return mat3(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3 transpose( const mat3 &m ) {
    mat3 r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ], di = rot2( a ) b - a rot2( b ) is
  // cross( a, b ) rotated by one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    // rot2 from the row and its halves swapped (no 4-lane permute in avx)
    __m256d r0      = m._r[0].s;                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                              // [ m20 m21 m22 0 ]
    __m256d r0_sw   = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 0 m00 m01 ]
    __m256d r0_rot2 = _mm256_shuffle_pd( r0_sw, r0, 0x4 );    // [ m02 m00 m01 .. ]
    __m256d r1_sw   = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 0 m10 m11 ]
    __m256d r1_rot2 = _mm256_shuffle_pd( r1_sw, r1, 0x4 );    // [ m12 m10 m11 .. ]
    __m256d r2_sw   = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 0 m20 m21 ]
    __m256d r2_rot2 = _mm256_shuffle_pd( r2_sw, r2, 0x4 );    // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_sub_pd( _mm256_mul_pd( r1_rot2, r2 ), _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_sub_pd( _mm256_mul_pd( r2_rot2, r0 ), _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_sub_pd( _mm256_mul_pd( r0_rot2, r1 ), _mm256_mul_pd( r0, r1_rot2 ) );

    // det in lane 2, from the first column broadcast from memory (a load, no shuffle)
    __m256d m00  = _mm256_broadcast_sd( &m._r[0].x ); // [ m00 m00 m00 m00 ]
    __m256d m10  = _mm256_broadcast_sd( &m._r[1].x ); // [ m10 m10 m10 m10 ]
    __m256d m20  = _mm256_broadcast_sd( &m._r[2].x ); // [ m20 m20 m20 m20 ]
    __m256d q01  = _mm256_add_pd( _mm256_mul_pd( d0, m00 ), _mm256_mul_pd( d1, m10 ) );
    __m256d q    = _mm256_add_pd( q01, _mm256_mul_pd( d2, m20 ) );     // [ .. .. det .. ]
    __m256d q_hi = _mm256_permute2f128_pd( q, q, 0x11 );               // [ det .. det .. ]
    __m256d det  = _mm256_permute_pd( q_hi, 0x0 );                     // [ det det det det ]
    det          = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 ); // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    // clang-format off
      return mat3(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {
  inline mat4::mat4( fp64 s ) {
    __m256d ss = _mm256_set1_pd( s );
    _r[0].s    = ss;
    _r[1].s    = ss;
    _r[2].s    = ss;
    _r[3].s    = ss;
  }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    _r[0].s = _mm256_set_pd( m03, m02, m01, m00 );
    _r[1].s = _mm256_set_pd( m13, m12, m11, m10 );
    _r[2].s = _mm256_set_pd( m23, m22, m21, m20 );
    _r[3].s = _mm256_set_pd( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = _mm256_cvtps_pd( r0 );
    _r[1].s = _mm256_cvtps_pd( r1 );
    _r[2].s = _mm256_cvtps_pd( r2 );
    _r[3].s = _mm256_cvtps_pd( r3 );
  }

  inline mat4::mat4( const vec_union &r0, const vec_union &r1, const vec_union &r2,
                     const vec_union &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_add_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_sub_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    __m256d os = _mm256_set1_pd( o );
    _r[0].s    = _mm256_mul_pd( _r[0].s, os );
    _r[1].s    = _mm256_mul_pd( _r[1].s, os );
    _r[2].s    = _mm256_mul_pd( _r[2].s, os );
    _r[3].s    = _mm256_mul_pd( _r[3].s, os );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    __m256d n = _mm256_set1_pd( 1 / o );
    _r[0].s   = _mm256_mul_pd( _r[0].s, n );
    _r[1].s   = _mm256_mul_pd( _r[1].s, n );
    _r[2].s   = _mm256_mul_pd( _r[2].s, n );
    _r[3].s   = _mm256_mul_pd( _r[3].s, n );
    return *this;
  }

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)&_r[n] ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r;
    r._r[0].s = _mm256_set_pd( 0, 0, 0, 1 );
    r._r[1].s = _mm256_set_pd( 0, 0, 1, 0 );
    r._r[2].s = _mm256_set_pd( 0, 1, 0, 0 );
    r._r[3].s = _mm256_set_pd( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) != 0;
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[0].s );
    r._r[1].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[1].s );
    r._r[2].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[2].s );
    r._r[3].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[3].s );
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_add_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_sub_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m256d x   = _mm256_broadcast_sd( &a._r[i].a[0] );                // [ a0 a0 a0 a0 ]
      __m256d y   = _mm256_broadcast_sd( &a._r[i].a[1] );                // [ a1 a1 a1 a1 ]
      __m256d z   = _mm256_broadcast_sd( &a._r[i].a[2] );                // [ a2 a2 a2 a2 ]
      __m256d w   = _mm256_broadcast_sd( &a._r[i].a[3] );                // [ a3 a3 a3 a3 ]
      __m256d sum = _mm256_mul_pd( x, b._r[0].s );                       // a0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, b._r[1].s ) ); // + a1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, b._r[2].s ) ); // + a2 * b[2]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, b._r[3].s ) ); // + a3 * b[3]
      r._r[i].s   = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    __m256d x   = _mm256_broadcast_sd( &v.a[0] );                      // [ v0 v0 v0 v0 ]
    __m256d y   = _mm256_broadcast_sd( &v.a[1] );                      // [ v1 v1 v1 v1 ]
    __m256d z   = _mm256_broadcast_sd( &v.a[2] );                      // [ v2 v2 v2 v2 ]
    __m256d w   = _mm256_broadcast_sd( &v.a[3] );                      // [ v3 v3 v3 v3 ]
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, m._r[3].s ) ); // + v3 * m[3]
    vec4 r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
  // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
  // version. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z p0w ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z p1w ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z p2w ]
    __m256d p3   = _mm256_mul_pd( m._r[3].s, v.s );            // [ p3x p3y p3z p3w ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );               // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y p0w p1w ]
    __m256d p23l = _mm256_unpacklo_pd( p2, p3 );               // [ p2x p3x p2z p3z ]
    __m256d p23h = _mm256_unpackhi_pd( p2, p3 );               // [ p2y p3y p2w p3w ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p23l, 0x20 ); // [ p0x p1x p2x p3x ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p23h, 0x20 ); // [ p0y p1y p2y p3y ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p23l, 0x31 ); // [ p0z p1z p2z p3z ]
    __m256d w    = _mm256_permute2f128_pd( p01h, p23h, 0x31 ); // [ p0w p1w p2w p3w ]
    __m256d sum  = _mm256_add_pd( x, y );                      // x + y
    sum          = _mm256_add_pd( sum, z );                    // + z
    sum          = _mm256_add_pd( sum, w );                    // + w
    vec4 r;
    r.s = sum;
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( m._r[0].s, vs );
    r._r[1].s  = _mm256_mul_pd( m._r[1].s, vs );
    r._r[2].s  = _mm256_mul_pd( m._r[2].s, vs );
    r._r[3].s  = _mm256_mul_pd( m._r[3].s, vs );
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( vs, m._r[0].s );
    r._r[1].s  = _mm256_mul_pd( vs, m._r[1].s );
    r._r[2].s  = _mm256_mul_pd( vs, m._r[2].s );
    r._r[3].s  = _mm256_mul_pd( vs, m._r[3].s );
    return r;
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    mat4    r;
    __m256d n = _mm256_set1_pd( 1 / s );
    r._r[0].s = _mm256_mul_pd( m._r[0].s, n );
    r._r[1].s = _mm256_mul_pd( m._r[1].s, n );
    r._r[2].s = _mm256_mul_pd( m._r[2].s, n );
    r._r[3].s = _mm256_mul_pd( m._r[3].s, n );
    return r;
  }

  inline mat4 transpose( const mat4 &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    mat4    r;
    __m256d t0 = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s );   // A E B F
    __m256d t1 = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s );   // I M J N
    __m256d t2 = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s );   // C G D H
    __m256d t3 = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s );   // K O L P
    r._r[0].s  = _mm256_permute2f128_pd( t0, t1, 0b00100000 ); // A E I M
    r._r[1].s  = _mm256_permute2f128_pd( t2, t3, 0b00100000 ); // B F J N
    r._r[2].s  = _mm256_permute2f128_pd( t0, t1, 0b00110001 ); // C G K O
    r._r[3].s  = _mm256_permute2f128_pd( t2, t3, 0b00110001 ); // D H L P
    return r;
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    // [ x1 x2 x3 x0 ]: swap the halves, then take x1 x3 from x and x2 x0 from the swap
    __m256d r0_sw  = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 m03 m00 m01 ]
    __m256d r1_sw  = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 m13 m10 m11 ]
    __m256d r2_sw  = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 m23 m20 m21 ]
    __m256d r3_sw  = _mm256_permute2f128_pd( r3, r3, 0x01 ); // [ m32 m33 m30 m31 ]
    __m256d r0_rot = _mm256_shuffle_pd( r0, r0_sw, 0x5 );    // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_shuffle_pd( r1, r1_sw, 0x5 );    // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_shuffle_pd( r2, r2_sw, 0x5 );    // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_shuffle_pd( r3, r3_sw, 0x5 );    // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_sub_pd( _mm256_mul_pd( r0, r1_rot ), _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_sub_pd( _mm256_mul_pd( r2, r3_rot ), _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c_lr   = _mm256_mul_pd( r02_lo, r13_hi );
    __m256d c      = _mm256_sub_pd( c_lr, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );        // [ b23 b03 b01 -b12 ]
    __m256d p     = _mm256_mul_pd( a, b_neg );            // [ a01b23 a12b03 a23b01 a03b12 ]
    __m256d c_sw  = _mm256_permute2f128_pd( c, c, 0x01 ); // [ b02 b13 a02 a13 ]
    __m256d c_rev = _mm256_permute_pd( c_sw, 0x5 );       // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev );            // [ a02b13 a13b02 b02a13 b13a02 ]
    __m256d q     = _mm256_blend_pd( cc, _mm256_setzero_pd(), 0xC ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m256d s     = _mm256_sub_pd( p, q );          // [ s0 s1 s2 s3 ]
    __m128d s_lo  = _mm256_castpd256_pd128( s );    // [ s0 s1 ]
    __m128d s_hi  = _mm256_extractf128_pd( s, 1 );  // [ s2 s3 ]
    __m128d t     = _mm_add_pd( s_lo, s_hi );       // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );        // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) ); // s02 + s13
  }

  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b_lo  = _mm256_permute2f128_pd( b, b, 0x00 ); // [ b0 b1 b0 b1 ]
      __m256d b_hi  = _mm256_permute2f128_pd( b, b, 0x11 ); // [ b2 b3 b2 b3 ]
      __m256d b0303 = _mm256_blend_pd( b_lo, b_hi, 0xA );   // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );          // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_blend_pd( b_hi, b_lo, 0xA );   // [ b2 b1 b2 b1 ]
      return _mm256_add_pd( _mm256_mul_pd( a, b0303 ), _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a2301 = _mm256_permute2f128_pd( a, a, 0x01 ); // [ a2 a3 a0 a1 ]
      __m256d a3300 = _mm256_permute_pd( a2301, 0x3 );      // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );          // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b2 b3 b0 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a3300, b ), _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b1032    = _mm256_permute_pd( b, 0x5 );                  // [ b1 b0 b3 b2 ]
      __m256d b1032_lo = _mm256_permute2f128_pd( b1032, b1032, 0x00 ); // [ b1 b0 b1 b0 ]
      __m256d b1032_hi = _mm256_permute2f128_pd( b1032, b1032, 0x11 ); // [ b3 b2 b3 b2 ]
      __m256d b3030    = _mm256_blend_pd( b1032_hi, b1032_lo, 0xA );   // [ b3 b0 b3 b0 ]
      __m256d a1032    = _mm256_permute_pd( a, 0x5 );                  // [ a1 a0 a3 a2 ]
      __m256d b_lo     = _mm256_permute2f128_pd( b, b, 0x00 );         // [ b0 b1 b0 b1 ]
      __m256d b_hi     = _mm256_permute2f128_pd( b, b, 0x11 );         // [ b2 b3 b2 b3 ]
      __m256d b2121    = _mm256_blend_pd( b_hi, b_lo, 0xA );           // [ b2 b1 b2 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a, b3030 ), _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace detail

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    __m256d det_sub  = _mm256_sub_pd( _mm256_mul_pd( r02_even, r13_odd ),
                                      _mm256_mul_pd( r02_odd, r13_even ) ); // [ |A| |C| |B| |D| ]
    __m256d det_lo   = _mm256_permute2f128_pd( det_sub, det_sub, 0x00 );    // [ |A| |C| |A| |C| ]
    __m256d det_hi   = _mm256_permute2f128_pd( det_sub, det_sub, 0x11 );    // [ |B| |D| |B| |D| ]
    __m256d det_a    = _mm256_permute_pd( det_lo, 0x0 );                    // [ |A| |A| |A| |A| ]
    __m256d det_c    = _mm256_permute_pd( det_lo, 0xF );                    // [ |C| |C| |C| |C| ]
    __m256d det_b    = _mm256_permute_pd( det_hi, 0x0 );                    // [ |B| |B| |B| |B| ]
    __m256d det_d    = _mm256_permute_pd( det_hi, 0xF );                    // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d d_c = detail::mat2_adj_mul( D, C );
    __m256d a_b = detail::mat2_adj_mul( A, B );
    __m256d x   = _mm256_sub_pd( _mm256_mul_pd( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m256d y   = _mm256_sub_pd( _mm256_mul_pd( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m256d z   = _mm256_sub_pd( _mm256_mul_pd( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m256d w   = _mm256_sub_pd( _mm256_mul_pd( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m256d xz_hi    = _mm256_permute2f128_pd( x, z, 0x31 );                  // [ x2 x3 z2 z3 ]
    __m256d x3x2z3z2 = _mm256_permute_pd( xz_hi, 0x5 );                       // [ x3 x2 z3 z2 ]
    __m256d signs    = _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 );                // [ 1 -1 1 -1 ]
    __m256d t        = _mm256_mul_pd( r0, _mm256_mul_pd( x3x2z3z2, signs ) ); // [ t0 t1 t2 t3 ]
    t                = _mm256_hadd_pd( t, t );                                // [ t01 t01 t23 t23 ]
    __m256d t_halves = _mm256_permute2f128_pd( t, t, 0x01 );                  // [ t23 t23 t01 t01 ]
    __m256d det_m    = _mm256_add_pd( t, t_halves );                          // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m256d adj_signs = _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ); // [ 1 -1 -1 1 ]
    __m256d rdet      = _mm256_div_pd( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                 = _mm256_mul_pd( x, rdet );
    y                 = _mm256_mul_pd( y, rdet );
    z                 = _mm256_mul_pd( z, rdet );
    w                 = _mm256_mul_pd( w, rdet );
    __m256d xy_hi     = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo     = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi     = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo     = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    mat4    r;
    r._r[0].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ); // [ z2 z0 w2 w0 ]
    return r;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_mul_pd( a._r[3].s, b._r[3].s );
    return r;
  }
} // namespace styx

namespace styx {

  struct vec3;
  static const __m256d quat_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
  static const __m256d quat_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
  static const __m256d quat_vec_mask = _mm256_castsi256_pd(
    _mm256_set_epi64x( 0, 0xffffffffffffffff, 0xffffffffffffffff, 0xffffffffffffffff ) );
  static const __m256d quat_r_mask =
    _mm256_castsi256_pd( _mm256_set_epi64x( 0xffffffffffffffff, 0, 0, 0 ) );

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) { s = _mm256_set_pd( r, k, j, i ); }
  inline quat::quat( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline quat::quat( const vec3 &v, fp64 o ) {
    s = _mm256_and_pd( v.s, quat_vec_mask );
    r = o;
  }
  inline quat::quat( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  quat::quat( const __m256d &d ) { s = d; }
  inline quat::quat( const vec_union &d ) : quat( d.s ) {}

  inline quat &quat::operator=( const quat &o ) {
    s = o.s;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline quat &quat::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( i ), o.s );                  // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( j ), o.s );                  // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( k ), o.s );                  // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( r ), o.s );                  // ri rj rk rr
    io         = _mm256_permute_pd( io, 0b0101 );                            // ij ii ir ik
    io         = _mm256_permute2f128_pd( io, io, 0b00000001 );               // ir ik ij ii
    jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );               // jk jr ji jj
    ko         = _mm256_permute_pd( ko, 0b0101 );                            // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // ir -ik ij -ii
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    s = _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) );   // ro + ko + jo + io
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline __m128    quat::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union quat::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( unit_axel.s, _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 0, 1 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 1, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 1, 0, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }

  // Comparison operators
  inline bool operator==( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) {
    return quat( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( _mm256_add_pd( a.s, b.s ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( _mm256_sub_pd( a.s, b.s ) );
  }
  inline quat operator*( const quat &a, const quat &b ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                // ri rj rk rr
    io         = _mm256_permute_pd( io, 0b0101 );                            // ij ii ir ik
    io         = _mm256_permute2f128_pd( io, io, 0b00000001 );               // ir ik ij ii
    jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );               // jk jr ji jj
    ko         = _mm256_permute_pd( ko, 0b0101 );                            // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // ir -ik ij -ii
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    return quat(
      _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ) ); // ro + ko + jo + io
  }
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( _mm256_mul_pd( a.s, _mm256_set1_pd( b ) ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( _mm256_mul_pd( _mm256_set1_pd( a ), b.s ) );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( _mm256_div_pd( a.s, _mm256_set1_pd( b ) ) );
  }

  // operations functions
  inline fp64 dot( const quat &a, const quat &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline fp64 len( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }
  inline fp64 len_sqr( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline quat norm( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return quat( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return quat( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline quat emin( const quat &a, const quat &b ) { return quat( _mm256_min_pd( a.s, b.s ) ); }
  inline quat emax( const quat &a, const quat &b ) { return quat( _mm256_max_pd( a.s, b.s ) ); }
  inline quat conj( const quat &a ) {
    __m256d vec = _mm256_sub_pd( _mm256_setzero_pd(), _mm256_and_pd( quat_vec_mask, a.s ) );
    __m256d r   = _mm256_and_pd( quat_r_mask, a.s );
    return quat( _mm256_or_pd( vec, r ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    // rot1 / rot2 from x, its halves swapped and its low half twice (no 4-lane permute in avx)
    __m256d r_sw   = _mm256_permute2f128_pd( r.s, r.s, 0x01 ); // [ rk rr ri rj ]
    __m256d r_lo   = _mm256_permute2f128_pd( r.s, r.s, 0x00 ); // [ ri rj ri rj ]
    __m256d r_hi   = _mm256_permute2f128_pd( r.s, r.s, 0x11 ); // [ rk rr rk rr ]
    __m256d r_rot1 = _mm256_shuffle_pd( r_lo, r_sw, 0x1 );     // [ rj rk ri .. ]
    __m256d r_rot2 = _mm256_shuffle_pd( r_sw, r.s, 0x4 );      // [ rk ri rj .. ]
    __m256d rr     = _mm256_permute_pd( r_hi, 0xF );           // [ rr rr rr rr ]
    __m256d v_sw   = _mm256_permute2f128_pd( v.s, v.s, 0x01 ); // [ vk 0 vi vj ]
    __m256d v_lo   = _mm256_permute2f128_pd( v.s, v.s, 0x00 ); // [ vi vj vi vj ]
    __m256d v_rot1 = _mm256_shuffle_pd( v_lo, v_sw, 0x1 );     // [ vj vk vi .. ]
    __m256d v_rot2 = _mm256_shuffle_pd( v_sw, v.s, 0x4 );      // [ vk vi vj .. ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t    = _mm256_add_pd( _mm256_mul_pd( rr, v.s ), _mm256_mul_pd( r_rot1, v_rot2 ) );
    t            = _mm256_sub_pd( t, _mm256_mul_pd( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m256d p    = _mm256_mul_pd( r.s, v.s );                           // [ rivi rjvj rkvk 0 ]
    __m256d p_sw = _mm256_permute_pd( p, 0x5 );                         // [ rjvj rivi 0 rkvk ]
    __m256d s    = _mm256_add_pd( p, p_sw );                            // [ p01 p01 p2 p2 ]
    __m256d s_sw = _mm256_permute2f128_pd( s, s, 0x01 );                // [ p2 p2 p01 p01 ]
    __m256d tr   = _mm256_xor_pd( _mm256_add_pd( s, s_sw ), _mm256_set1_pd( -0.0 ) ); // [ tr .. ]

    // out = t * conj( r ), vector part
    __m256d t_sw   = _mm256_permute2f128_pd( t, t, 0x01 ); // [ tk .. ti tj ]
    __m256d t_lo   = _mm256_permute2f128_pd( t, t, 0x00 ); // [ ti tj ti tj ]
    __m256d t_rot1 = _mm256_shuffle_pd( t_lo, t_sw, 0x1 ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_shuffle_pd( t_sw, t, 0x4 );    // [ tk ti tj .. ]
    __m256d out    = _mm256_sub_pd( _mm256_mul_pd( rr, t ), _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_sub_pd( out, _mm256_mul_pd( t_rot1, r_rot2 ) );
    out            = _mm256_add_pd( out, _mm256_mul_pd( t_rot2, r_rot1 ) );
    vec3 res;
    res.s = _mm256_blend_pd( out, _mm256_setzero_pd(), 0x8 ); // w = 0
    return res;
  }
  inline quat sgn( const quat &a ) {
    return quat( _mm256_or_pd( _mm256_and_pd( a.s, quat_signbits ), quat_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m256d vec2_mask     = _mm256_cmp_pd( _mm256_set_pd( 0.0, 0.0, 1.0, 1.0 ),
                                            _mm256_set_pd( 1.0, 1.0, 0.0, 0.0 ), _CMP_GE_OQ );
  static __m256d vec2_signbits = _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 );
  static __m256d vec2_onebits  = _mm256_setr_pd( 1.0, 1.0, 0.0, 0.0 );

  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 o ) { s = _mm256_and_pd( _mm256_set1_pd( o ), vec2_mask ); }
  inline vec2::vec2( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec2_mask ); }
  inline vec2::vec2( const __m256d &d ) { s = _mm256_and_pd( d, vec2_mask ); }
  inline vec2::vec2( const vec_union &d ) : vec2( d.s ) {}

  inline vec2 &vec2::operator=( const vec2 &o ) {
    s = o.s;
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 o ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( o ), vec2_mask ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 o ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( o ), vec2_mask ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec2_mask );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec2_mask );
    return *this;
  }

  inline __m128  vec2::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec2::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 3 ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 3 ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }
  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask ), v.s ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s ); //[A B C D]
    ab         = _mm256_hadd_pd( ab, ab );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( ab ) );
  }

  inline fp64 len( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( aa ) ) );
  }

  inline fp64 len_sqr( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( aa ) );
  }

  inline vec2 norm( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return vec2( _mm256_div_pd( a.s, _mm256_sqrt_pd( aa ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return vec2( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) { return vec2( _mm256_min_pd( a.s, b.s ) ); }
  inline vec2 emax( const vec2 &a, const vec2 &b ) { return vec2( _mm256_max_pd( a.s, b.s ) ); }
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    return vec2( _mm256_or_pd( _mm256_and_pd( a.s, vec2_signbits ), vec2_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m256d vec3_mask     = _mm256_cmp_pd( _mm256_set_pd( 0.0, 1.0, 1.0, 1.0 ),
                                            _mm256_set_pd( 1.0, 0.0, 0.0, 0.0 ), _CMP_GE_OQ );
  static __m256d vec3_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 );
  static __m256d vec3_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 0.0 );

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ); }
  inline vec3::vec3( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec3_mask ); }
  inline vec3::vec3( const __m256d &d ) { s = _mm256_and_pd( d, vec3_mask ); }
  inline vec3::vec3( const vec_union &d ) : vec3( d.s ) {}

  inline vec3 &vec3::operator=( const vec3 &o ) {
    s = o.s;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec3_mask );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec3_mask );
    return *this;
  }

  inline __m128  vec3::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec3::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 7 ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return ( _mm256_movemask_pd( t ) & 7 ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ) ) );
  }
  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ), v.s ) );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ) ) );
  }
  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ), v.s ) );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_mul_pd( v.s, _mm256_set1_pd( o ) ) );
  }
  inline vec3 operator*( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_mul_pd( _mm256_set1_pd( o ), v.s ) );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_div_pd( v.s, _mm256_set1_pd( o ) ) );
  }
  inline vec3 operator/( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask ), v.s ) );
  }

  // ( p0 + p1 ) + p2 on the 128-bit halves, the scalar version's order. Two 256-bit hadds after
  // a cross-lane permute (as in vec4's dot) took 0.73 ns, the scalar code 0.56.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    __m256d p  = _mm256_mul_pd( a.s, b.s );                   // [ p0 p1 p2 0 ]
    __m128d lo = _mm256_castpd256_pd128( p );                 // [ p0 p1 ]
    __m128d hi = _mm256_extractf128_pd( p, 1 );               // [ p2 0 ]
    __m128d s  = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
    return _mm_cvtsd_f64( _mm_add_sd( s, hi ) );              // ( p0+p1 ) + p2
  }

  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d t1  = _mm256_setr_pd( a.y, a.z, a.x, 0 );      //[ 0 ax az ay ]
    __m256d t2  = _mm256_setr_pd( b.y, b.z, b.x, 0 );      //[ 0 bx bz by ]
    __m256d ret = _mm256_sub_pd( _mm256_mul_pd( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
                                 _mm256_mul_pd( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3( lane( ret, 1 ), lane( ret, 2 ), lane( ret, 0 ) );
  }

  inline fp64 len( const vec3 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline vec3 norm( const vec3 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return vec3( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return vec3( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) { return vec3( _mm256_min_pd( a.s, b.s ) ); }
  inline vec3 emax( const vec3 &a, const vec3 &b ) { return vec3( _mm256_max_pd( a.s, b.s ) ); }
  inline vec3 sgn( const vec3 &a ) {
    return vec3( _mm256_or_pd( _mm256_and_pd( a.s, vec3_signbits ), vec3_onebits ) );
  }

} // namespace styx

namespace styx {

  static __m256d vec4_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
  static __m256d vec4_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4::vec4( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline vec4::vec4( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline vec4::vec4( const __m256d &d ) { s = d; }
  inline vec4::vec4( const vec_union &d ) : vec4( d.s ) {}

  inline vec4 &vec4::operator=( const vec4 &o ) {
    s = o.s;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline vec4 &vec4::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline __m128    vec4::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec4::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec4::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_add_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_add_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_sub_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }

  inline fp64 len( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }

  inline fp64 len_sqr( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }

  inline vec4 norm( const vec4 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return vec4( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return vec4( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) { return vec4( _mm256_min_pd( a.s, b.s ) ); }
  inline vec4 emax( const vec4 &a, const vec4 &b ) { return vec4( _mm256_max_pd( a.s, b.s ) ); }
  inline vec4 sgn( const vec4 &a ) {
    return vec4( _mm256_or_pd( _mm256_and_pd( a.s, vec4_signbits ), vec4_onebits ) );
  }
} // namespace styx

#else // defined( VECMATH_DOUBLE )

namespace styx {

  // clang-format off
    inline mat2::mat2( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2(
      fp64 m00, fp64 m01,
      fp64 m10, fp64 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0]   = r0;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1]   = r1;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // clang-format off
    inline mat2 &mat2::operator+=( const mat2 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2 &mat2::operator-=( const mat2 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    mat2 r = *this; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat2 & mat2::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2 & mat2::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2 mat2::identity() {
    mat2 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2 operator-( const mat2 &m ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r = a; // z and w are already 0 in every mat2; only x and y are overwritten
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
      }
    }
    return r;
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    vec2 r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    mat2 r    = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp64 determinant( const mat2 &m ) { return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x; }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    return mat2( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                 a._r[1].y * b._r[1].y );
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat3::mat3( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = fp64( lane( r0, 2 ) );
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = fp64( lane( r1, 2 ) );
    _r[1].w = 0;
    _r[2].x = fp64( lane( r2, 0 ) );
    _r[2].y = fp64( lane( r2, 1 ) );
    _r[2].z = fp64( lane( r2, 2 ) );
    _r[2].w = 0;
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0]   = r0;
    _r[0].w = 0;
    _r[1]   = r1;
    _r[1].w = 0;
    _r[2]   = r2;
    _r[2].w = 0;
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3 &mat3::operator+=( const mat3 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3 &mat3::operator-=( const mat3 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    mat3 r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] + _r[i].a[2] * o._r[2].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3 & mat3::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3 & mat3::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3 &mat3::operator()( uint32 n ) { return *( (vec3 *)&_r[n] ); }

  inline fp64 &mat3::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {

    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] =
          a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] + a._r[i].a[2] * b._r[2].a[j];
      }
    }
    return r;
  }

  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec3 r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x + v.z * m._r[2].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y + v.z * m._r[2].y;
    r.z = v.x * m._r[0].z + v.y * m._r[1].z + v.z * m._r[2].z;
    r.w = 0;
    return r;
  }

  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    vec3 r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y + m._r[0].z * v.z;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y + m._r[1].z * v.z;
    r.z = m._r[2].x * v.x + m._r[2].y * v.y + m._r[2].z * v.z;
    r.w = 0;
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) {
    return mat3( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v,
                 m._r[1].z * v, m._r[2].x * v, m._r[2].y * v, m._r[2].z * v );
  }

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    // clang-format off
      return mat3(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3 transpose( const mat3 &m ) {
    mat3 r;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // return dot( vec3( m._r[0].s ), cross( vec3( m._r[1].s ), vec3( m._r[2].s ) ) );
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      return a*e*i + b*f*g + c*d*h - c*e*g - b*d*i - a*f*h;
    // clang-format on
  }

  inline mat3 inverse( const mat3 &m ) {
    vec3 x0  = vec3( m._r[0].x, m._r[1].x, m._r[2].x );
    vec3 x1  = vec3( m._r[0].y, m._r[1].y, m._r[2].y );
    vec3 x2  = vec3( m._r[0].z, m._r[1].z, m._r[2].z );
    fp64 det = dot( x0, cross( x1, x2 ) );
    return mat3( cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) ) / det;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    // clang-format off
      return mat3(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat4::mat4(fp64 s){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4::mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4::mat4(const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
    }
  // clang-format on
  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].x = (fp64)lane( r0, 0 );
    _r[0].y = (fp64)lane( r0, 1 );
    _r[0].z = (fp64)lane( r0, 2 );
    _r[0].w = (fp64)lane( r0, 3 );
    _r[1].x = (fp64)lane( r1, 0 );
    _r[1].y = (fp64)lane( r1, 1 );
    _r[1].z = (fp64)lane( r1, 2 );
    _r[1].w = (fp64)lane( r1, 3 );
    _r[2].x = (fp64)lane( r2, 0 );
    _r[2].y = (fp64)lane( r2, 1 );
    _r[2].z = (fp64)lane( r2, 2 );
    _r[2].w = (fp64)lane( r2, 3 );
    _r[3].x = (fp64)lane( r3, 0 );
    _r[3].y = (fp64)lane( r3, 1 );
    _r[3].z = (fp64)lane( r3, 2 );
    _r[3].w = (fp64)lane( r3, 3 );
  }

  // clang-format off
  inline mat4::mat4(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  // clang-format on

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator += (const mat4 &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4 & mat4::operator -= (const mat4 &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] +
                       _r[i].a[2] * o._r[2].a[j] + _r[i].a[3] * o._r[3].a[j];
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4 & mat4::operator/=(fp64 o) {
      fp64 s = 1/o;
      _r[0].x *= s; _r[0].y *= s; _r[0].z *= s; _r[0].w *= s;
      _r[1].x *= s; _r[1].y *= s; _r[1].z *= s; _r[1].w *= s;
      _r[2].x *= s; _r[2].y *= s; _r[2].z *= s; _r[2].w *= s;
      _r[3].x *= s; _r[3].y *= s; _r[3].z *= s; _r[3].w *= s;
      return *this;
    }
  // clang-format on

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)( &_r[n] ) ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    r._r[3].w = 1;
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
           a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
           a._r[3].w == b._r[3].w;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
           a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
           a._r[3].w != b._r[3].w;
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] +
                       a._r[i].a[2] * b._r[2].a[j] + a._r[i].a[3] * b._r[3].a[j];
      }
    }
    return r;
  }

  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec4 r;
    r.x = v.x * m._r[0].x + v.y * m._r[1].x + v.z * m._r[2].x + v.w * m._r[3].x;
    r.y = v.x * m._r[0].y + v.y * m._r[1].y + v.z * m._r[2].y + v.w * m._r[3].y;
    r.z = v.x * m._r[0].z + v.y * m._r[1].z + v.z * m._r[2].z + v.w * m._r[3].z;
    r.w = v.x * m._r[0].w + v.y * m._r[1].w + v.z * m._r[2].w + v.w * m._r[3].w;
    return r;
  }

  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4 r;
    r.x = m._r[0].x * v.x + m._r[0].y * v.y + m._r[0].z * v.z + m._r[0].w * v.w;
    r.y = m._r[1].x * v.x + m._r[1].y * v.y + m._r[1].z * v.z + m._r[1].w * v.w;
    r.z = m._r[2].x * v.x + m._r[2].y * v.y + m._r[2].z * v.z + m._r[2].w * v.w;
    r.w = m._r[3].x * v.x + m._r[3].y * v.y + m._r[3].z * v.z + m._r[3].w * v.w;
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    return mat4( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                 m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                 m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                 m._r[3].w * v );
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    return mat4( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                 m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                 m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                 m._r[3].w * v );
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    // clang-format off
      fp64 n = 1/s;
      return mat4(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
    // clang-format on
  }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp64 determinant( const mat4 &mat ) {
    // clang-format off
      fp64 a  = mat._r[0].x; fp64 e  = mat._r[0].y; fp64 i  = mat._r[0].z; fp64 m  = mat._r[0].w;
      fp64 b  = mat._r[1].x; fp64 f  = mat._r[1].y; fp64 j  = mat._r[1].z; fp64 n  = mat._r[1].w;
      fp64 c  = mat._r[2].x; fp64 g  = mat._r[2].y; fp64 k  = mat._r[2].z; fp64 o  = mat._r[2].w;
      fp64 d  = mat._r[3].x; fp64 h  = mat._r[3].y; fp64 l  = mat._r[3].z; fp64 p  = mat._r[3].w;
    // clang-format on
    fp64 t0 = ( ( k * d ) - ( c * l ) );
    fp64 t1 = ( ( o * h ) - ( g * p ) );
    fp64 t2 = ( ( b * k ) - ( j * c ) );
    fp64 t3 = ( ( f * o ) - ( n * g ) );
    fp64 t4 = ( ( j * d ) - ( b * l ) );
    fp64 t5 = ( ( n * h ) - ( f * p ) );
    fp64 dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
    fp64 dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
    fp64 dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
    fp64 dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
    return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
  }

  inline mat4 inverse( const mat4 &mat ) {
    fp64 mA   = mat._r[0].x;
    fp64 mE   = mat._r[0].y;
    fp64 mI   = mat._r[0].z;
    fp64 mM   = mat._r[0].w;
    fp64 mB   = mat._r[1].x;
    fp64 mF   = mat._r[1].y;
    fp64 mJ   = mat._r[1].z;
    fp64 mN   = mat._r[1].w;
    fp64 mC   = mat._r[2].x;
    fp64 mG   = mat._r[2].y;
    fp64 mK   = mat._r[2].z;
    fp64 mO   = mat._r[2].w;
    fp64 mD   = mat._r[3].x;
    fp64 mH   = mat._r[3].y;
    fp64 mL   = mat._r[3].z;
    fp64 mP   = mat._r[3].w;
    fp64 tmp0 = ( ( mK * mD ) - ( mC * mL ) );
    fp64 tmp1 = ( ( mO * mH ) - ( mG * mP ) );
    fp64 tmp2 = ( ( mB * mK ) - ( mJ * mC ) );
    fp64 tmp3 = ( ( mF * mO ) - ( mN * mG ) );
    fp64 tmp4 = ( ( mJ * mD ) - ( mB * mL ) );
    fp64 tmp5 = ( ( mN * mH ) - ( mF * mP ) );
    fp64 c0x  = ( ( ( mJ * tmp1 ) - ( mL * tmp3 ) ) - ( mK * tmp5 ) );
    fp64 c0y  = ( ( ( mN * tmp0 ) - ( mP * tmp2 ) ) - ( mO * tmp4 ) );
    fp64 c0z  = ( ( ( mD * tmp3 ) + ( mC * tmp5 ) ) - ( mB * tmp1 ) );
    fp64 c0w  = ( ( ( mH * tmp2 ) + ( mG * tmp4 ) ) - ( mF * tmp0 ) );
    fp64 di   = ( 1.0 / ( ( ( ( mA * c0x ) + ( mE * c0y ) ) + ( mI * c0z ) ) + ( mM * c0w ) ) );
    fp64 c1x  = mI * tmp1;
    fp64 c1y  = mM * tmp0;
    fp64 c1z  = mA * tmp1;
    fp64 c1w  = mE * tmp0;
    fp64 c2x  = mI * tmp5;
    fp64 c2y  = mM * tmp4;
    fp64 c2z  = mA * tmp5;
    fp64 c2w  = mE * tmp4;
    fp64 c3x  = mI * tmp3;
    fp64 c3y  = mM * tmp2;
    fp64 c3z  = mA * tmp3;
    fp64 c3w  = mE * tmp2;
    tmp0      = ( ( mI * mB ) - ( mA * mJ ) );
    tmp1      = ( ( mM * mF ) - ( mE * mN ) );
    tmp2      = ( ( mI * mD ) - ( mA * mL ) );
    tmp3      = ( ( mM * mH ) - ( mE * mP ) );
    tmp4      = ( ( mI * mC ) - ( mA * mK ) );
    tmp5      = ( ( mM * mG ) - ( mE * mO ) );
    c2x       = ( ( ( mL * tmp1 ) - ( mJ * tmp3 ) ) + c2x );
    c2y       = ( ( ( mP * tmp0 ) - ( mN * tmp2 ) ) + c2y );
    c2z       = ( ( ( mB * tmp3 ) - ( mD * tmp1 ) ) - c2z );
    c2w       = ( ( ( mF * tmp2 ) - ( mH * tmp0 ) ) - c2w );
    c3x       = ( ( ( mJ * tmp5 ) - ( mK * tmp1 ) ) + c3x );
    c3y       = ( ( ( mN * tmp4 ) - ( mO * tmp0 ) ) + c3y );
    c3z       = ( ( ( mC * tmp1 ) - ( mB * tmp5 ) ) - c3z );
    c3w       = ( ( ( mG * tmp0 ) - ( mF * tmp4 ) ) - c3w );
    c1x       = ( ( ( mK * tmp3 ) - ( mL * tmp5 ) ) - c1x );
    c1y       = ( ( ( mO * tmp2 ) - ( mP * tmp4 ) ) - c1y );
    c1z       = ( ( ( mD * tmp5 ) - ( mC * tmp3 ) ) + c1z );
    c1w       = ( ( ( mH * tmp4 ) - ( mG * tmp2 ) ) + c1w );
    // clang-format off
      return mat4(
        c0x * di, c1x * di, c2x * di, c3x * di,
        c0y * di, c1y * di, c2y * di, c3y * di,
        c0z * di, c1z * di, c2z * di, c3z * di,
        c0w * di, c1w * di, c2w * di, c3w * di
      );
    // clang-format on
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
      }
    }
    return r;
  }

} // namespace styx

#include <math.h>

namespace styx {

  struct vec3;

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    this->i = i;
    this->j = j;
    this->k = k;
    this->r = r;
  }
  inline quat::quat( fp64 v ) {
    i = v;
    j = v;
    k = v;
    r = v;
  }
  inline quat::quat( const vec3 &v, fp64 o ) {
    i = v.i;
    j = v.j;
    k = v.k;
    r = o;
  }
  inline quat::quat( const __m128 &d ) {
    i = (fp64)lane( d, 0 );
    j = (fp64)lane( d, 1 );
    k = (fp64)lane( d, 2 );
    r = (fp64)lane( d, 3 );
  }
  inline quat::quat( const vec_union &d ) { vec_union::operator=( d ); }

  inline quat &quat::operator=( const quat &o ) {
    i = o.i;
    j = o.j;
    k = o.k;
    r = o.r;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    i = (fp64)lane( o, 0 );
    j = (fp64)lane( o, 1 );
    k = (fp64)lane( o, 2 );
    r = (fp64)lane( o, 3 );
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    i += o.i;
    j += o.j;
    k += o.k;
    r += o.r;
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    i -= o.i;
    j -= o.j;
    k -= o.k;
    r -= o.r;
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    fp64 ii = i * o.i, jj = j * o.j, kk = k * o.k, rr = r * o.r;
    fp64 ri = r * o.i, ir = i * o.r, jk = j * o.k, kj = k * o.j;
    fp64 rj = r * o.j, jr = j * o.r, ki = k * o.i, ik = i * o.k;
    fp64 rk = r * o.k, kr = k * o.r, ij = i * o.j, ji = j * o.i;

    i = ri + ir + jk - kj;
    j = rj + jr + ki - ik;
    k = rk + kr + ij - ji;
    r = rr - ii - jj - kk;
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    i *= o;
    j *= o;
    k *= o;
    r *= o;
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    i /= o.i;
    j /= o.j;
    k /= o.k;
    r /= o.r;
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    i /= o;
    j /= o;
    k /= o;
    r /= o;
    return *this;
  }

  inline __m128 quat::to128() const {
    return _mm_setr_ps( (float)i, (float)j, (float)k, (float)r );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quat &a, const quat &b ) {
    return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) { return quat( -v.i, -v.j, -v.k, -v.r ); }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
  }
  inline quat operator*( const quat &a, const quat &b ) {
    return quat( ( ( a.r * b.i ) + ( a.i * b.r ) + ( a.j * b.k ) - ( a.k * b.j ) ),
                 ( ( a.r * b.j ) + ( a.j * b.r ) + ( a.k * b.i ) - ( a.i * b.k ) ),
                 ( ( a.r * b.k ) + ( a.k * b.r ) + ( a.i * b.j ) - ( a.j * b.i ) ),
                 ( ( a.r * b.r ) - ( a.i * b.i ) - ( a.j * b.j ) - ( a.k * b.k ) ) );
  }
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( a.i * b, a.j * b, a.k * b, a.r * b );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( a * b.i, a * b.j, a * b.k, a * b.r );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( a.i / b, a.j / b, a.k / b, a.r / b );
  }

  // operations functions
  inline fp64 dot( const quat &a, const quat &b ) {
    return a.i * b.i + a.j * b.j + a.k * b.k + a.r * b.r;
  }
  inline fp64 len( const quat &a ) { return sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r ); }
  inline fp64 len_sqr( const quat &a ) { return a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r; }
  inline quat norm( const quat &a ) {
    fp64 l = sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
    return quat( a.i / l, a.j / l, a.k / l, a.r / l );
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    quat r;
    r.i = clamp( a.i, min.i, max.i );
    r.j = clamp( a.j, min.j, max.j );
    r.k = clamp( a.k, min.k, max.k );
    r.r = clamp( a.r, min.r, max.r );
    return r;
  }
  inline quat emin( const quat &a, const quat &b ) {
    quat r;
    r.i = min_define( a.i, b.i );
    r.j = min_define( a.j, b.j );
    r.k = min_define( a.k, b.k );
    r.r = min_define( a.r, b.r );
    return r;
  }
  inline quat emax( const quat &a, const quat &b ) {
    quat r;
    r.i = max_define( a.i, b.i );
    r.j = max_define( a.j, b.j );
    r.k = max_define( a.k, b.k );
    r.r = max_define( a.r, b.r );
    return r;
  }
  inline quat conj( const quat &a ) { return quat( -a.i, -a.j, -a.k, a.r ); }
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    // returns r*quat(v,0)*conj(r)
    fp64 ti = ( r.r * v.i ) + ( r.j * v.k ) - ( r.k * v.j );
    fp64 tj = ( r.r * v.j ) + ( r.k * v.i ) - ( r.i * v.k );
    fp64 tk = ( r.r * v.k ) + ( r.i * v.j ) - ( r.j * v.i );
    fp64 tr = -( r.i * v.i ) - ( r.j * v.j ) - ( r.k * v.k );

    return vec3( ( ( ti * r.r ) - ( tr * r.i ) - ( tj * r.k ) + ( tk * r.j ) ),
                 ( ( tj * r.r ) - ( tr * r.j ) - ( tk * r.i ) + ( ti * r.k ) ),
                 ( ( tk * r.r ) - ( tr * r.k ) - ( ti * r.j ) + ( tj * r.i ) ) );
  }
  inline quat sgn( const quat &a ) {
    using std::copysign;
    return quat( copysign( 1.0, a.i ), copysign( 1.0, a.j ), copysign( 1.0, a.k ),
                 copysign( 1.0, a.r ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 o ) {
    x = o;
    y = o;
    z = 0;
    w = 0;
  }
  inline vec2::vec2( const __m128 &d ) {
    x = (fp64)lane( d, 0 );
    y = (fp64)lane( d, 1 );
    z = 0;
    w = 0;
  }
  inline vec2::vec2( const vec_union &d ) {
    vec_union::operator=( d );
    z = 0;
    w = 0;
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    vec_union::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    x = (fp64)lane( o, 0 );
    y = (fp64)lane( o, 1 );
    z = 0;
    w = 0;
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 o ) {
    x += o;
    y += o;
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 o ) {
    x -= o;
    y -= o;
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    return *this;
  }

  inline __m128    vec2::to128() const { return _mm_setr_ps( (float)x, (float)y, 0, 0 ); }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2 &a, const vec2 &b ) { return a.x != b.x || a.y != b.y; }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    vec2 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) { return a.x * b.x + a.y * b.y; }

  inline fp64 len( const vec2 &a ) { return sqrt( a.x * a.x + a.y * a.y ); }

  inline fp64 len_sqr( const vec2 &a ) { return a.x * a.x + a.y * a.y; }

  inline vec2 norm( const vec2 &a ) {
    vec2 r;
    fp64 b = sqrt( a.x * a.x + a.y * a.y );
    r.x    = a.x / b;
    r.y    = a.y / b;
    r.z    = 0;
    r.w    = 0;
    return r;
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    vec2 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 rot_90( const vec2 &a ) { return vec2( -a.y, a.x ); }
  inline vec2 rot_n90( const vec2 &a ) { return vec2( a.y, -a.x ); }

  inline vec2 sgn( const vec2 &a ) {
    using std::copysign;
    return vec2( copysign( 1.0, a.x ), copysign( 1.0, a.y ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) {
    x = v;
    y = v;
    z = v;
    w = 0;
  }
  inline vec3::vec3( const __m128 &d ) {
    x = (fp64)lane( d, 0 );
    y = (fp64)lane( d, 1 );
    z = (fp64)lane( d, 2 );
    w = 0;
  }
  inline vec3::vec3( const vec_union &d ) {
    vec_union::operator=( d );
    w = 0;
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    x = o.x;
    y = o.y;
    z = o.z;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    x = (fp64)lane( o, 0 );
    y = (fp64)lane( o, 1 );
    z = (fp64)lane( o, 2 );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    return *this;
  }

  inline vec3 &vec3::operator-=( const vec3 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    return *this;
  }

  inline __m128    vec3::to128() const { return _mm_setr_ps( (float)x, (float)y, (float)z, 0 ); }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    vec3 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = 0;
    return r;
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x + b.x;
    ret.y = a.y + b.y;
    ret.z = a.z + b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    vec3 ret;
    ret.x = v.x + s;
    ret.y = v.y + s;
    ret.z = v.z + s;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x - b.x;
    ret.y = a.y - b.y;
    ret.z = a.z - b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x / b.x;
    ret.y = a.y / b.y;
    ret.z = a.z / b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = 0;
    return ret;
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }

  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.y * b.z - a.z * b.y;
    ret.y = a.z * b.x - a.x * b.z;
    ret.z = a.x * b.y - a.y * b.x;
    ret.w = 0;
    return ret;
  }

  inline fp64 len( const vec3 &a ) { return sqrt( a.x * a.x + a.y * a.y + a.z * a.z ); }

  inline fp64 len_sqr( const vec3 &a ) { return a.x * a.x + a.y * a.y + a.z * a.z; }

  inline vec3 norm( const vec3 &a ) {
    vec3 ret;
    fp64 b = sqrt( a.x * a.x + a.y * a.y + a.z * a.z );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = 0;
    return ret;
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    vec3 ret;
    ret.x = clamp( a.x, min.x, max.x );
    ret.y = clamp( a.y, min.y, max.y );
    ret.z = clamp( a.z, min.z, max.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 sgn( const vec3 &a ) {
    using std::copysign;
    return vec3( copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {

  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4::vec4( fp64 s ) {
    x = s;
    y = s;
    z = s;
    w = s;
  }
  inline vec4::vec4( const __m128 &d ) {
    x = (fp64)lane( d, 0 );
    y = (fp64)lane( d, 1 );
    z = (fp64)lane( d, 2 );
    w = (fp64)lane( d, 3 );
  }
  inline vec4::vec4( const vec_union &d ) { vec_union::operator=( d ); }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    x = (fp64)lane( o, 0 );
    y = (fp64)lane( o, 1 );
    z = (fp64)lane( o, 2 );
    w = (fp64)lane( o, 3 );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    w += v;
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    w -= v;
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline __m128 vec4::to128() const {
    return _mm_setr_ps( (float)x, (float)y, (float)z, (float)w );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    vec4 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = -v.w;
    return r;
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = a.w + b.w;
    return r;
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = v.z + s;
    r.w = v.w + s;
    return r;
  }

  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = s + v.z;
    r.w = s + v.w;
    return r;
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = a.w - b.w;
    return r;
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = v.z - s;
    r.w = v.w - s;
    return r;
  }

  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = s - v.z;
    r.w = s - v.w;
    return r;
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = a.z * b.z;
    r.w = a.w * b.w;
    return r;
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = v.z * s;
    r.w = v.w * s;
    return r;
  }

  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = s * v.z;
    r.w = s * v.w;
    return r;
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = a.z / b.z;
    r.w = a.w / b.w;
    return r;
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = v.z / s;
    r.w = v.w / s;
    return r;
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = s / v.z;
    r.w = s / v.w;
    return r;
  }

  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  }

  inline fp64 len( const vec4 &a ) { return sqrt( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w ); }

  inline fp64 len_sqr( const vec4 &a ) { return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w; }

  inline vec4 norm( const vec4 &a ) {
    vec4 r;
    fp64 b = sqrt( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w );

    r.x = a.x / b;
    r.y = a.y / b;
    r.z = a.z / b;
    r.w = a.w / b;
    return r;
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    vec4 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = clamp( a.z, min.z, max.z );
    r.w = clamp( a.w, min.w, max.w );
    return r;
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = min_define( a.z, b.z );
    r.w = min_define( a.w, b.w );
    return r;
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = max_define( a.z, b.z );
    r.w = max_define( a.w, b.w );
    return r;
  }

  inline vec4 sgn( const vec4 &a ) {
    using std::copysign;
    return vec4( copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ),
                 copysign( 1.0, a.w ) );
  }

} // namespace styx

#endif

// Explicit conversions shared by every SIMD path:
// - from the float storage (vec_union_f) to every vector/quat type. They only use portable code
//   (.s of vec_union_f is a plain SSE register, cvt_vec_union picks AVX or SSE itself, and copying
//   a whole vec_union stays SSE-only on MSVC). Lanes the target type does not have are zeroed:
//   vec2 keeps x and y, vec3 keeps x, y and z, vec4 and quat keep all four.
// - between the precisions of each matrix size, row by row through the vector conversions.
// The conversions from the double storage (vec_union) live in each path's own files.
// There are no operators that mix precisions: convert one operand first, e.g. vec2( v2f ).

namespace styx {

  // ---- float -> float (change of length) ----------------------------------------------------
  inline vec2f::vec2f( const vec_union_f &d ) {
    s = d.s;
    z = 0;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union_f &d ) {
    s = d.s;
    w = 0;
  }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }

  // ---- float -> double ----------------------------------------------------------------------
  inline vec2::vec2( const vec_union_f &d ) {
    vec_union::operator=( cvt_vec_union( d.s ) );
    z = 0;
    w = 0;
  }
  inline vec3::vec3( const vec_union_f &d ) {
    vec_union::operator=( cvt_vec_union( d.s ) );
    w = 0;
  }
  inline vec4::vec4( const vec_union_f &d ) { vec_union::operator=( cvt_vec_union( d.s ) ); }
  inline quat::quat( const vec_union_f &d ) { vec_union::operator=( cvt_vec_union( d.s ) ); }

  // ---- matrices: change of precision ----------------------------------------------------------
  inline mat2::mat2( const mat2f &m ) : mat2( vec2( m._r[0] ), vec2( m._r[1] ) ) {}
  inline mat2f::mat2f( const mat2 &m ) : mat2f( vec2f( m._r[0] ), vec2f( m._r[1] ) ) {}
  inline mat3::mat3( const mat3f &m ) : mat3( vec3( m._r[0] ), vec3( m._r[1] ), vec3( m._r[2] ) ) {}
  inline mat3f::mat3f( const mat3 &m )
  : mat3f( vec3f( m._r[0] ), vec3f( m._r[1] ), vec3f( m._r[2] ) ) {}
  inline mat4::mat4( const mat4f &m )
  : mat4( vec4( m._r[0] ), vec4( m._r[1] ), vec4( m._r[2] ), vec4( m._r[3] ) ) {}
  inline mat4f::mat4f( const mat4 &m )
  : mat4f( vec4f( m._r[0] ), vec4f( m._r[1] ), vec4f( m._r[2] ), vec4f( m._r[3] ) ) {}

} // namespace styx

namespace styx {
  namespace xor_shift {
    struct Rng32 {
      static constexpr uint32 MAX_XRAND = 0xFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint32 state;

      Rng32( uint32 seed );
      void reseed( uint32 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      static constexpr uint64 MAX_XRAND = 0xFFFFFFFFFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint64 state;

      Rng64( uint64 seed );
      void reseed( uint64 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

  } // namespace xor_shift
} // namespace styx

namespace styx {
  namespace xor_shift {
    inline uint32 xor_shift_rand_32( uint32 state ) {
      state ^= ( state << 3 );
      state ^= ( state >> 13 );
      state ^= ( state << 7 );
      return state * uint32( 0x69069 );
    }

    inline uint64 xor_shift_rand_64( uint64 state ) {
      state ^= state << 12;
      state ^= state << 25;
      state ^= state >> 27;
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    Rng32::Rng32( uint32 seed ) { state = seed; }

    void Rng32::reseed( uint32 seed ) { state = seed; }

    fp32 Rng32::frand() {
      state = xor_shift_rand_32( state );
      return fp32( FACTOR * ( state - 1 ) );
    }
    fp64 Rng32::drand() {
      state = xor_shift_rand_32( state );
      return FACTOR * ( state - 1 );
    }

    fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      fp32 range = upper - lower;
      return frand() * range + lower;
    }
    fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      fp64 range = upper - lower;
      return frand() * range + lower;
    }

    Rng64::Rng64( uint64 seed ) { state = seed; }

    void Rng64::reseed( uint64 seed ) { state = seed; }

    fp32 Rng64::frand() {
      state = xor_shift_rand_64( state );
      return fp32( FACTOR * ( state - 1 ) );
    }

    fp64 Rng64::drand() {
      state = xor_shift_rand_64( state );
      return FACTOR * ( state - 1 );
    }

    fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      fp32 range = upper - lower;
      return frand() * range + lower;
    }

    fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      fp64 range = upper - lower;
      return drand() * range + lower;
    }

  } // namespace xor_shift
} // namespace styx

namespace styx {
  namespace timer {
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };
  } // namespace timer
} // namespace styx

#if( defined( _WIN32 ) || defined( _WIN64 ) )
#include <windows.h>
namespace styx {
  namespace timer {

    Timer::Timer() {
      LARGE_INTEGER c;
      QueryPerformanceFrequency( &c );
      s_freq = 1.0 / double( c.QuadPart );
      QueryPerformanceCounter( &c );
      last = c.QuadPart;
    }

    fp64 Timer::tick() {
      LARGE_INTEGER now;
      QueryPerformanceCounter( &now );
      const int64 elapsed = now.QuadPart - last;
      last               = now.QuadPart;
      return elapsed * s_freq;
    }
  } // namespace timer
} // namespace styx

#else
#include <chrono>
namespace styx {
  namespace timer {

    Timer::Timer() {
      typedef std::chrono::high_resolution_clock Clock;

      s_freq = fp64( Clock::period::num ) / fp64( Clock::period::den );
      last   = int64( Clock::now().time_since_epoch().count() );
    }

    fp64 Timer::tick() {
      typedef std::chrono::high_resolution_clock Clock;

      int64 now     = int64( Clock::now().time_since_epoch().count() );
      int64 elapsed = now - last;
      last         = now;

      return elapsed * s_freq;
    }

  } // namespace timer
} // namespace styx

#endif

#include <cstdio>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <cpuid.h>
#endif

#ifndef _XCR_XFEATURE_ENABLED_MASK
#define _XCR_XFEATURE_ENABLED_MASK 0
#endif

// CPUID and XGETBV for runtime feature detection. MSVC has intrinsics for both. clang and gcc
// use <cpuid.h> and inline asm instead, because their _xgetbv intrinsic only compiles when the
// target already enables xsave (e.g. -march=native), which a generic x86-64 build does not.
// The four registers CPUID returns.
struct cpuid_res {
  int eax, ebx, ecx, edx;
};

#if defined( _MSC_VER ) && !defined( __clang__ )
inline cpuid_res styx_cpuid( int leaf ) {
  int r[4]; // the intrinsic itself writes into an array
  __cpuidex( r, leaf, 0 );
  cpuid_res res = { r[0], r[1], r[2], r[3] };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) { return _xgetbv( xcr ); }
#else
inline cpuid_res styx_cpuid( int leaf ) {
  unsigned int a, b, c, d; // __cpuid_count is a macro that assigns to its last 4 arguments
  __cpuid_count( (unsigned int)leaf, 0, a, b, c, d );
  cpuid_res res = { (int)a, (int)b, (int)c, (int)d };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) {
  unsigned int lo, hi;
  __asm__ volatile( "xgetbv" : "=a"( lo ), "=d"( hi ) : "c"( xcr ) );
  return ( (unsigned long long)hi << 32 ) | lo;
}
#endif

struct cpuinfo {
  //  Misc.
  bool MMX;
  bool x64;
  bool ABM; // Advanced Bit Manipulation
  bool RDRAND;
  bool BMI1;
  bool BMI2;
  bool ADX;
  bool PREFETCHWT1;

  //  SIMD: 128-bit
  bool SSE;
  bool SSE2;
  bool SSE3;
  bool SSSE3;
  bool SSE41;
  bool SSE42;
  bool SSE4a;
  bool AES;
  bool SHA;

  //  SIMD: 256-bit
  bool AVX;
  bool XOP;
  bool FMA3;
  bool FMA4;
  bool AVX2;

  //  SIMD: 512-bit
  bool AVX512F;    //  AVX512 Foundation
  bool AVX512CD;   //  AVX512 Conflict Detection
  bool AVX512PF;   //  AVX512 Prefetch
  bool AVX512ER;   //  AVX512 Exponential + Reciprocal
  bool AVX512VL;   //  AVX512 Vector Length Extensions
  bool AVX512BW;   //  AVX512 Byte + Word
  bool AVX512DQ;   //  AVX512 Doubleword + Quadword
  bool AVX512IFMA; //  AVX512 Integer 52-bit Fused Multiply-Add
  bool AVX512VBMI; //  AVX512 Vector Byte Manipulation Instructions

  cpuinfo() {
    cpuid_res info = styx_cpuid( 0 );
    int       nIds = info.eax;

    info            = styx_cpuid( 0x80000000 );
    unsigned nExIds = info.eax;

    //  Detect Features
    if( nIds >= 0x00000001 ) {
      info = styx_cpuid( 0x00000001 );
      MMX  = ( info.edx & ( (int)1 << 23 ) ) != 0;
      SSE  = ( info.edx & ( (int)1 << 25 ) ) != 0;
      SSE2 = ( info.edx & ( (int)1 << 26 ) ) != 0;
      SSE3 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

      SSSE3 = ( info.ecx & ( (int)1 << 9 ) ) != 0;
      SSE41 = ( info.ecx & ( (int)1 << 19 ) ) != 0;
      SSE42 = ( info.ecx & ( (int)1 << 20 ) ) != 0;
      AES   = ( info.ecx & ( (int)1 << 25 ) ) != 0;

      AVX  = ( info.ecx & ( (int)1 << 28 ) ) != 0;
      FMA3 = ( info.ecx & ( (int)1 << 12 ) ) != 0;

      RDRAND = ( info.ecx & ( (int)1 << 30 ) ) != 0;
    }
    if( nIds >= 0x00000007 ) {
      info = styx_cpuid( 0x00000007 );
      AVX2 = ( info.ebx & ( (int)1 << 5 ) ) != 0;

      BMI1        = ( info.ebx & ( (int)1 << 3 ) ) != 0;
      BMI2        = ( info.ebx & ( (int)1 << 8 ) ) != 0;
      ADX         = ( info.ebx & ( (int)1 << 19 ) ) != 0;
      SHA         = ( info.ebx & ( (int)1 << 29 ) ) != 0;
      PREFETCHWT1 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

      AVX512F    = ( info.ebx & ( (int)1 << 16 ) ) != 0;
      AVX512CD   = ( info.ebx & ( (int)1 << 28 ) ) != 0;
      AVX512PF   = ( info.ebx & ( (int)1 << 26 ) ) != 0;
      AVX512ER   = ( info.ebx & ( (int)1 << 27 ) ) != 0;
      AVX512VL   = ( info.ebx & ( (int)1 << 31 ) ) != 0;
      AVX512BW   = ( info.ebx & ( (int)1 << 30 ) ) != 0;
      AVX512DQ   = ( info.ebx & ( (int)1 << 17 ) ) != 0;
      AVX512IFMA = ( info.ebx & ( (int)1 << 21 ) ) != 0;
      AVX512VBMI = ( info.ecx & ( (int)1 << 1 ) ) != 0;
    }
    if( nExIds >= 0x80000001 ) {
      info  = styx_cpuid( 0x80000001 );
      x64   = ( info.edx & ( (int)1 << 29 ) ) != 0;
      ABM   = ( info.ecx & ( (int)1 << 5 ) ) != 0;
      SSE4a = ( info.ecx & ( (int)1 << 6 ) ) != 0;
      FMA4  = ( info.ecx & ( (int)1 << 16 ) ) != 0;
      XOP   = ( info.ecx & ( (int)1 << 11 ) ) != 0;
    }
    bool avx_256_sup = false;
    bool avx_512_sup = false;

    // Checking for AVX requires 3 things:
    // 1) CPUID indicates that the OS uses XSAVE and XRSTORE
    //     instructions (allowing saving YMM registers on context
    //     switch)
    // 2) CPUID indicates support for AVX
    // 3) XGETBV indicates the AVX registers will be saved and
    //     restored on context switch
    //
    // Note that XGETBV is only available on 686 or later CPUs, so
    // the instruction needs to be conditionally run.
    cpuid_res cpuInfo             = styx_cpuid( 1 );
    bool      osUsesXSAVE_XRSTORE = cpuInfo.ecx & ( 1 << 27 ) || false;
    if( osUsesXSAVE_XRSTORE ) {
      // Check if the OS will save the YMM registers
      unsigned long long xcrFeatureMask = styx_xgetbv( _XCR_XFEATURE_ENABLED_MASK );
      avx_256_sup                       = ( xcrFeatureMask & 0x6 ) || false;
      avx_512_sup                       = ( xcrFeatureMask & 0xe6 ) || false;
    }
    AVX  = AVX && avx_256_sup;
    AVX2 = AVX2 && avx_256_sup;

    AVX512F    = AVX512F && avx_512_sup;
    AVX512CD   = AVX512CD && avx_512_sup;
    AVX512PF   = AVX512PF && avx_512_sup;
    AVX512ER   = AVX512ER && avx_512_sup;
    AVX512VL   = AVX512VL && avx_512_sup;
    AVX512BW   = AVX512BW && avx_512_sup;
    AVX512DQ   = AVX512DQ && avx_512_sup;
    AVX512IFMA = AVX512IFMA && avx_512_sup;
    AVX512VBMI = AVX512VBMI && avx_512_sup;
  }

  void print_support() const {
    printf( "MMX          = %s\n", MMX ? "true" : "false" );
    printf( "x64          = %s\n", x64 ? "true" : "false" );
    printf( "ABM          = %s\n", ABM ? "true" : "false" );
    printf( "RDRAND       = %s\n", RDRAND ? "true" : "false" );
    printf( "BMI1         = %s\n", BMI1 ? "true" : "false" );
    printf( "BMI2         = %s\n", BMI2 ? "true" : "false" );
    printf( "ADX          = %s\n", ADX ? "true" : "false" );
    printf( "PREFETCHWT1  = %s\n", PREFETCHWT1 ? "true" : "false" );

    printf( "\nSIMD: 128-bit operations:\n" );
    printf( "SSE          = %s\n", SSE ? "true" : "false" );
    printf( "SSE2         = %s\n", SSE2 ? "true" : "false" );
    printf( "SSE3         = %s\n", SSE3 ? "true" : "false" );
    printf( "SSSE3        = %s\n", SSSE3 ? "true" : "false" );
    printf( "SSE41        = %s\n", SSE41 ? "true" : "false" );
    printf( "SSE42        = %s\n", SSE42 ? "true" : "false" );
    printf( "SSE4a        = %s\n", SSE4a ? "true" : "false" );
    printf( "AES          = %s\n", AES ? "true" : "false" );
    printf( "SHA          = %s\n", SHA ? "true" : "false" );

    printf( "\nSIMD: 256-bit operations:\n" );
    printf( "AVX          = %s\n", AVX ? "true" : "false" );
    printf( "XOP          = %s\n", XOP ? "true" : "false" );
    printf( "FMA3         = %s\n", FMA3 ? "true" : "false" );
    printf( "FMA4         = %s\n", FMA4 ? "true" : "false" );
    printf( "AVX2         = %s\n", AVX2 ? "true" : "false" );

    printf( "\nSIMD: 512-bit operations:\n" );
    printf( "AVX512F      = %s\n", AVX512F ? "true" : "false" );
    printf( "AVX512CD     = %s\n", AVX512CD ? "true" : "false" );
    printf( "AVX512PF     = %s\n", AVX512PF ? "true" : "false" );
    printf( "AVX512ER     = %s\n", AVX512ER ? "true" : "false" );
    printf( "AVX512VL     = %s\n", AVX512VL ? "true" : "false" );
    printf( "AVX512BW     = %s\n", AVX512BW ? "true" : "false" );
    printf( "AVX512DQ     = %s\n", AVX512DQ ? "true" : "false" );
    printf( "AVX512IFMA   = %s\n", AVX512IFMA ? "true" : "false" );
    printf( "AVX512VBMI   = %s\n", AVX512VBMI ? "true" : "false" );
  }
};

namespace styx {
  namespace util {
    template <class T> void swap( T &a, T &b ) {
      T tmp( std::move( a ) );
      a = std::move( b );
      b = std::move( tmp );
    }
  } // namespace util
} // namespace styx

namespace styx {
  namespace geometric {

    inline vec3 barycentric( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c ) {
      fp64 abc = 1 / dot( a, cross( b, c ) );
      fp64 bcp = dot( b, cross( c, p ) );
      fp64 cap = dot( c, cross( a, p ) );
      fp64 abp = dot( a, cross( b, p ) );
      fp64 u   = bcp * abc;
      fp64 v   = cap * abc;
      fp64 w   = abp * abc;
      return vec3( u, v, w );
    }

    inline vec3 maxsupport( const vec3 &dir, const vec3 &sup1, const vec3 &sup2 ) {
      return dot( dir, sup1 ) > dot( dir, sup2 ) ? sup1 : sup2;
    }

    // Result of line_triangle_test. point and barycentric are only meaningful when hit is true
    // (otherwise they are 0).
    struct line_triangle_res {
      bool hit;         // the line crosses the triangle
      vec3 point;       // the intersection point
      vec3 barycentric; // the point's barycentric coordinates for ( a, b, c )
    };

    // Intersection of the line through p with direction d and the triangle a, b, c.
    inline line_triangle_res line_triangle_test( const vec3 &p, const vec3 &d, const vec3 &a,
                                                 const vec3 &b, const vec3 &c ) {
      line_triangle_res res;
      res.hit         = false;
      res.point       = vec3( 0, 0, 0 );
      res.barycentric = vec3( 0, 0, 0 );

      vec3 ab = b - a;
      vec3 ac = c - a;
      vec3 n  = cross( d, ac );
      fp64 g  = dot( ab, n );
      if( close( g, 0.0 ) ) {
        return res; // line parallel to the triangle
      }
      fp64 f = 1.0 / g;
      vec3 s = p - a;
      fp64 u = f * dot( s, n );
      if( u < 0.0 || u > 1.0 ) {
        return res;
      }
      vec3 q = cross( s, ab );
      fp64 v = f * dot( d, q );
      if( v < 0.0 || ( u + v ) > 1.0 ) {
        return res;
      }
      fp64 t          = f * dot( ac, q );
      res.hit         = true;
      res.point       = p + d * t;
      res.barycentric = vec3( 1 - u - v, u, v );
      return res;
    }
  } // namespace geometric
} // namespace styx

