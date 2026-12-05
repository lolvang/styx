#pragma once
#include <cmath>
#include <cstdint>
#include <immintrin.h>
#include <utility>

// No implicit fusion inside vecmath: only fmadd, fmsub, fnmadd and the FMA intrinsics fuse, so a
// level's results don't depend on what the compiler contracts. clang contracts a * b + c within a
// statement by default; on targets with FMA that is turned off here and restored at the end of
// this file, so user code is unaffected. On targets without FMA there is nothing to contract, and
// the pragma would only change clang's vectorising (slower). MSVC never contracts at -fp:precise.
#if defined( __clang__ ) && defined( __FMA__ )
#pragma float_control( push )
#pragma clang fp contract( off )
#define VECMATH_CONTRACT_OFF
#endif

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

// CPU level. The build may define one of
//   VECMATH_SCALAR  no SIMD: the scalar code (reference build)
//   VECMATH_V1      x86-64 baseline: SSE2
//   VECMATH_V2      x86-64-v2: + SSE3, SSSE3, SSE4.1, SSE4.2
//   VECMATH_AVX     Sandy Bridge / Ivy Bridge: + AVX
//   VECMATH_V3      x86-64-v3: + AVX2, FMA
//   VECMATH_V4      x86-64-v4: + AVX-512 F, BW, CD, DQ, VL
// otherwise the level the compiler targets is used. Each level includes the ones above it.
#if defined( VECMATH_SSE4 ) || defined( VECMATH_SSE2 ) || defined( VECMATH_FLOAT ) || \
  defined( VECMATH_AVX2 ) || defined( VECMATH_DOUBLE )
#error \
  "the per-type SIMD paths are replaced by CPU levels: define one of VECMATH_SCALAR, VECMATH_V1, VECMATH_V2, VECMATH_AVX, VECMATH_V3, VECMATH_V4"
#endif
#if defined( VECMATH_SCALAR ) + defined( VECMATH_V1 ) + defined( VECMATH_V2 ) + \
    defined( VECMATH_AVX ) + defined( VECMATH_V3 ) + defined( VECMATH_V4 ) >    \
  1
#error "define at most one CPU level"
#endif
#if !defined( VECMATH_SCALAR ) && !defined( VECMATH_V1 ) && !defined( VECMATH_V2 ) && \
  !defined( VECMATH_AVX ) && !defined( VECMATH_V3 ) && !defined( VECMATH_V4 )
#if defined( __AVX512F__ ) && defined( __AVX512VL__ ) && defined( __AVX512BW__ ) && \
  defined( __AVX512DQ__ ) && defined( __AVX512CD__ )
#define VECMATH_V4
#elif defined( __AVX2__ )
#define VECMATH_V3
#elif defined( __AVX__ )
#define VECMATH_AVX
#elif defined( __SSE4_1__ )
#define VECMATH_V2
#elif defined( __SSE2__ ) || defined( _M_X64 ) || ( defined( _M_IX86_FP ) && _M_IX86_FP >= 2 )
#define VECMATH_V1
#else
#define VECMATH_SCALAR
#endif
#endif

// Instruction sets the code may use, derived from the level. The code tests these, never the
// level, so a branch for one instruction set serves every level that includes it.
#if defined( VECMATH_V4 )
#define VECMATH_HAS_AVX512 // AVX-512 F, BW, CD, DQ, VL
#endif
#if defined( VECMATH_HAS_AVX512 ) || defined( VECMATH_V3 )
#define VECMATH_HAS_AVX2 // and FMA
#endif
#if defined( VECMATH_HAS_AVX2 ) || defined( VECMATH_AVX )
// The double types use the AVX code, so they may use bare __m256d values and _mm256_*
// intrinsics. Without it no code may hold a bare __m256d value: MSVC moves those with AVX
// instructions even when not building for AVX. Cross-type conversions use vec_union instead (see
// below).
#define VECMATH_HAS_AVX
#endif
#if defined( VECMATH_HAS_AVX ) || defined( VECMATH_V2 )
#define VECMATH_HAS_SSE4 // and SSE3, SSSE3
#endif
#if defined( VECMATH_HAS_SSE4 ) || defined( VECMATH_V1 )
#define VECMATH_HAS_SSE2
#endif
// VECMATH_HAS_FMA: the code fuses multiply-adds (v3 and v4, and the scalar level when its target
// has FMA: __FMA__ on clang and gcc, /arch:AVX2 on MSVC, which defines __AVX2__ but not __FMA__).
// Levels with it give one set of results, levels without it another; within each set every level
// gives the same bits. The library fuses where it says so (fmadd and the FMA intrinsics). clang
// still fuses the plain a * b + c in operations not yet written with fmadd when the target has
// FMA; once every operation is, styx.h will turn that off for the library's code.
#if defined( VECMATH_HAS_AVX2 ) || \
  ( defined( VECMATH_SCALAR ) &&   \
    ( defined( __FMA__ ) ||        \
      ( defined( _MSC_VER ) && !defined( __clang__ ) && defined( __AVX2__ ) ) ) )
#define VECMATH_HAS_FMA
#endif

// Speed options. Each is on when defined empty or non-zero and off when defined as 0, so
// -DVECMATH_FAST_NORM=0 turns fast norm off even with VECMATH_FAST_SIMD. The code tests the
// _ON forms. ( 0 - X - 1 ) is 1 for an empty X and -1 for X = 0.
//   VECMATH_FAST_SIMD: each operation may use its fastest SIMD algorithm, as long as it is as
//     stable and about as precise, even when that changes the order of the computation. Results
//     then differ between levels and from the scalar code in the last bits. Without it the SIMD
//     code follows the scalar formulas bit for bit. The README lists the operations it changes.
//     It turns on VECMATH_FAST_NORM and VECMATH_FAST_TRIG unless they are defined as 0.
//   VECMATH_FAST_NORM: see fast_norm_ok below.
//   VECMATH_FAST_TRIG: see sincos.inl.
#if defined( VECMATH_FAST_SIMD )
#if ( 0 - VECMATH_FAST_SIMD - 1 ) != -1
#define VECMATH_FAST_SIMD_ON
#endif
#endif
#if defined( VECMATH_FAST_NORM )
#if ( 0 - VECMATH_FAST_NORM - 1 ) != -1
#define VECMATH_FAST_NORM_ON
#endif
#elif defined( VECMATH_FAST_SIMD_ON )
#define VECMATH_FAST_NORM_ON
#endif
#if defined( VECMATH_FAST_TRIG )
#if ( 0 - VECMATH_FAST_TRIG - 1 ) != -1
#define VECMATH_FAST_TRIG_ON
#endif
#elif defined( VECMATH_FAST_SIMD_ON )
#define VECMATH_FAST_TRIG_ON
#endif

// clang and gcc compile an intrinsic only when the target CPU has its instructions. MSVC compiles
// any intrinsic for any target, so a level above the /arch switch builds there.
#if defined( __clang__ ) || defined( __GNUC__ )
#if defined( VECMATH_HAS_AVX512 ) &&                                                 \
  !( defined( __AVX512F__ ) && defined( __AVX512VL__ ) && defined( __AVX512BW__ ) && \
     defined( __AVX512DQ__ ) && defined( __AVX512CD__ ) )
#error "VECMATH_V4 needs a target with AVX-512 F, BW, CD, DQ and VL (e.g. -march=x86-64-v4)"
#elif defined( VECMATH_HAS_AVX2 ) && !( defined( __AVX2__ ) && defined( __FMA__ ) )
#error "VECMATH_V3 needs a target with AVX2 and FMA (e.g. -march=x86-64-v3)"
#elif defined( VECMATH_HAS_AVX ) && !defined( __AVX__ )
#error "VECMATH_AVX needs a target with AVX (e.g. -march=sandybridge)"
#elif defined( VECMATH_HAS_SSE4 ) && !( defined( __SSE4_2__ ) && defined( __SSSE3__ ) )
#error "VECMATH_V2 needs a target with SSE4.2 (e.g. -march=x86-64-v2)"
#endif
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

  // a * b + c, a * b - c and c - a * b, fused (one rounding) with VECMATH_HAS_FMA, else a multiply
  // and an add. The scalar code writes every multiply-add it fuses with these. Without FMA the
  // product is its own statement, so clang doesn't fuse it either when the CPU has FMA but the
  // level doesn't (e.g. v2 built for a v3 CPU).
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

  // Read one lane of a SIMD register. MSVC exposes lanes as union members,
  // clang and gcc as vector subscripts.
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp32 lane( const __m128 &v, int i ) { return v.m128_f32[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v.m256d_f64[i]; }
#else
  inline fp32 lane( const __m128 &v, int i ) { return v[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v[i]; }
#endif

#if defined( VECMATH_FAST_NORM_ON ) && defined( VECMATH_HAS_SSE2 )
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

#if defined( VECMATH_HAS_SSE2 )
  // Lane 0: ( ( p0 + p1 ) + p2 ) + p3 of lo = [ p0 p1 ], hi = [ p2 p3 ], the scalar version's
  // order, so dot, len and norm of vec4 and quat are bit for bit the scalar ones.
  inline __m128d sum4_sd( const __m128d &lo, const __m128d &hi ) {
    __m128d s = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
    s         = _mm_add_sd( s, hi );                         // [ ( p0+p1 )+p2 .. ]
    return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) );       // [ ( ( p0+p1 )+p2 )+p3 .. ]
  }
#endif

#if defined( VECMATH_HAS_AVX )
  // sum4_sd on the 128-bit halves of p.
  inline __m128d sum4_sd( const __m256d &p ) {
    return sum4_sd( _mm256_castpd256_pd128( p ), _mm256_extractf128_pd( p, 1 ) );
  }
#endif

#if defined( VECMATH_HAS_AVX )
  // The double types' dot products for the avx code, in lane 0, in the scalar formulas' order and
  // fusion: the first two products added as fmadd( a0, b0, a1 * b1 ) with VECMATH_HAS_FMA (plain
  // without it), the further products added plain. Fusing those too (a chain of FMAs) needs every
  // element of a and b in lane 0 and made dot 40-60% slower at v3 (explorations/fma).

  // a0 b0 + a1 b1, given the products p = [ p0 p1 ] of a = [ a0 a1 ] and b = [ b0 b1 ].
  inline __m128d sum2_sd( const __m128d &a, const __m128d &b, const __m128d &p ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_fmadd_sd( a, b, _mm_unpackhi_pd( p, p ) ); // [ a0 b0 + p1 .. ]
#else
    (void)a; // the factors are only needed for the FMA
    (void)b;
    return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); // [ p0 + p1 .. ]
#endif
  }

  // a0 b0 + a1 b1.
  inline __m128d dot2_sd( const __m128d &a, const __m128d &b ) {
    __m128d x = a, y = b; // see dot3_sd
    return sum2_sd( x, y, _mm_mul_pd( x, y ) );
  }

  // ( a0 b0 + a1 b1 ) + a2 b2 of the first three lanes.
  // a and b are copied first: on the references MSVC loads them again for the FMA, two more loads
  // per dot, which made the bench's dot 40% slower.
  inline __m128d dot3_sd( const __m256d &a, const __m256d &b ) {
    __m256d x = a, y = b;
    __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 0 ]
    __m128d lo = _mm256_castpd256_pd128( p );
    __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
    return _mm_add_sd( s, _mm256_extractf128_pd( p, 1 ) ); // ( p0+p1 ) + p2
  }

  // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3, the order of sum4_sd.
  inline __m128d dot4_sd( const __m256d &a, const __m256d &b ) {
    __m256d x = a, y = b;               // see dot3_sd
    __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 p3 ]
    __m128d lo = _mm256_castpd256_pd128( p );
    __m128d hi = _mm256_extractf128_pd( p, 1 );
    __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
    s          = _mm_add_sd( s, hi );                  // ( p0+p1 )+p2
    return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) ); // ( ( p0+p1 )+p2 )+p3
  }
#endif

#if defined( VECMATH_HAS_FMA ) && defined( VECMATH_HAS_SSE4 )
  // The float types' dot products for the sse code with FMA, in lane 0, fused as the scalar
  // formulas are: each sum of two products as fmadd( a, b, c * d ). Without FMA the sse code
  // computes the same sums unfused. a and b are copied first, as in dot3_sd.

  // fmadd( a0, b0, a1 * b1 ).
  inline __m128 dot2_fma_ss( const __m128 &a, const __m128 &b ) {
    __m128 x = a, y = b;
    __m128 p = _mm_mul_ps( x, y );                     // [ p0 p1 p2 p3 ]
    return _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
  }

  // fmadd( a0, b0, a1 * b1 ) + a2 * b2.
  inline __m128 dot3_fma_ss( const __m128 &a, const __m128 &b ) {
    __m128 x = a, y = b;
    __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
    __m128 s = _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
    return _mm_add_ss( s, _mm_movehl_ps( p, p ) );         // [ .. + p2 .. .. .. ]
  }

  // fmadd( a0, b0, a1 * b1 ) + fmadd( a2, b2, a3 * b3 ): the sse sum ( p0 + p1 ) + ( p2 + p3 ) with
  // each pair fused.
  inline __m128 dot4_fma_ss( const __m128 &a, const __m128 &b ) {
    __m128 x = a, y = b;
    __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
    __m128 s = _mm_fmadd_ps( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. a2 b2 + p3 .. ]
    return _mm_add_ss( s, _mm_movehl_ps( s, s ) );         // [ sum .. .. .. ]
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
#include "sincos.inl"

#include "mat2.h"
#include "mat2f.h"
#include "mat3.h"
#include "mat3f.h"
#include "mat4.h"
#include "mat4f.h"
#include "quat.h"
#include "quatf.h"
#include "vec2.h"
#include "vec2f.h"
#include "vec3.h"
#include "vec3f.h"
#include "vec4.h"
#include "vec4f.h"

// Float types: the sse code (with SSE4 branches from v2) from v1, else the scalar code. mat4f has
// avx code (with AVX2 and AVX-512 branches) from the avx level.
#if defined( VECMATH_HAS_SSE2 )
#include "sse/mat2f_sse.inl"
#include "sse/mat3f_sse.inl"
#if defined( VECMATH_HAS_AVX )
#include "avx/mat4f_avx.inl"
#else
#include "sse/mat4f_sse.inl"
#endif
#include "sse/quatf_sse.inl"
#include "sse/vec2f_sse.inl"
#include "sse/vec3f_sse.inl"
#include "sse/vec4f_sse.inl"
#else
#include "float/mat2_float.inl"
#include "float/mat3_float.inl"
#include "float/mat4_float.inl"
#include "float/quat_float.inl"
#include "float/vec2_float.inl"
#include "float/vec3_float.inl"
#include "float/vec4_float.inl"
#endif

// Double types: the avx code (with AVX2 branches from v3) from the avx level; the sse code at v1
// and v2; else the scalar code.
#if defined( VECMATH_HAS_AVX )
#include "avx/mat2_avx.inl"
#include "avx/mat3_avx.inl"
#include "avx/mat4_avx.inl"
#include "avx/quat_avx.inl"
#include "avx/vec2_avx.inl"
#include "avx/vec3_avx.inl"
#include "avx/vec4_avx.inl"
#else
// Each file is included once: the single header keeps only the first include of a file.
#if defined( VECMATH_HAS_SSE2 )
#include "sse/mat2_sse.inl"
#include "sse/mat3_sse.inl"
#include "sse/mat4_sse.inl"
#include "sse/quat_sse.inl"
#include "sse/vec2_sse.inl"
#include "sse/vec3_sse.inl"
#include "sse/vec4_sse.inl"
#else
#include "double/mat2_double.inl"
#include "double/mat3_double.inl"
#include "double/mat4_double.inl"
#include "double/quat_double.inl"
#include "double/vec2_double.inl"
#include "double/vec3_double.inl"
#include "double/vec4_double.inl"
#endif
#endif

#include "conversions.inl"

#if defined( VECMATH_CONTRACT_OFF )
#pragma float_control( pop )
#undef VECMATH_CONTRACT_OFF
#endif
