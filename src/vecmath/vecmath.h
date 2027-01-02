#pragma once
#include <cmath>
#include <cstdint>
#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#include <immintrin.h>
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#include <arm_neon.h>
#endif

#include "../helpers/compiler.inl"
#include "../types/types.h"

#if defined( VECMATH_ALIGN_CHECK )
#ifndef VECMATH_ALIGN_FAIL
#define VECMATH_ALIGN_FAIL( msg ) ::styx::helpers::align_fail( msg )
#endif
#include "helpers/align_check.inl"
#endif

// No implicit fusion inside vecmath: only fmadd, fmsub, fnmadd and the FMA intrinsics fuse, so a
// level's results don't depend on what the compiler contracts. clang contracts a * b + c within a
// statement by default; on targets with FMA that is turned off here and restored at the end of
// this file, so user code is unaffected. On targets without FMA there is nothing to contract, and
// the pragma would only change clang's vectorising (slower). MSVC never contracts at -fp:precise.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define VECMATH_CONTRACT_OFF
#endif

// Unrolls the next loop completely: the level code's loops over a matrix's rows run a fixed 2 to 4
// times. gcc -O2 keeps such a loop (it unrolls whole loops only at -O3), and then keeps the result
// in memory: the double mat3 a + b at v1 took 5.4 ns back to back against 0.56 unrolled, and the
// chains double skinning, 4 bones at v1 16.0 ns against 7.1. clang and MSVC unroll them anyway
// (clang's own pragma changed none of their code). Any other compiler stops here.
#if defined( __clang__ )
#define VECMATH_UNROLL
#elif defined( __GNUC__ )
#define VECMATH_UNROLL _Pragma( "GCC unroll 4" )
#elif defined( _MSC_VER )
#define VECMATH_UNROLL
#else
#error "vecmath: no loop unrolling for this compiler; add it to VECMATH_UNROLL in vecmath.h"
#endif

namespace styx {
  namespace helpers {
    // Internal: a public one would hide, or be hidden by, a program's own.
    constexpr fp64 pi = 3.14159265358979323846;
  } // namespace helpers
} // namespace styx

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
#define abs_def( a ) ( ( ( a ) > 0 ) ? ( a ) : ( -( a ) ) )
#endif

#include "level.h"

#include "../memory/copy.h" // mem::copy, for the types' own copies

// Speed options. Each is on when defined empty or non-zero and off when defined as 0, so
// -DVECMATH_FAST_TRIG=0 keeps quality trigonometry even with VECMATH_FAST_SIMD. The code tests the
// _ON forms. ( 0 - X - 1 ) is 1 for an empty X and -1 for X = 0.
//   VECMATH_FAST_SIMD: each operation may use its fastest SIMD algorithm, as long as it is as
//     stable and about as precise, even when that changes the order of the computation. Results
//     then differ between levels and from the scalar code in the last bits. Without it the SIMD
//     code follows the scalar formulas bit for bit. README.md here lists the operations it changes.
//     It turns on VECMATH_FAST_TRIG unless that is defined as 0.
//   VECMATH_FAST_TRIG: see sincos.inl.
#if defined( VECMATH_FAST_SIMD )
#if ( 0 - VECMATH_FAST_SIMD - 1 ) != -1
#define VECMATH_FAST_SIMD_ON
#endif
#endif
#if defined( VECMATH_FAST_TRIG )
#if ( 0 - VECMATH_FAST_TRIG - 1 ) != -1
#define VECMATH_FAST_TRIG_ON
#endif
#elif defined( VECMATH_FAST_SIMD_ON )
#define VECMATH_FAST_TRIG_ON
#endif

namespace styx {
  // Read one lane of a SIMD register, at the levels that have it (__m128 from v1, __m256d from
  // avx). MSVC exposes lanes as union members, clang and gcc as vector subscripts.
#if defined( VECMATH_HAS_SSE2 )
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp32 lane( const __m128 &v, int i ) { return v.m128_f32[i]; }
#else
  inline fp32 lane( const __m128 &v, int i ) { return v[i]; }
#endif
#endif
#if defined( VECMATH_HAS_AVX )
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp64 lane( const __m256d &v, int i ) { return v.m256d_f64[i]; }
#else
  inline fp64 lane( const __m256d &v, int i ) { return v[i]; }
#endif
#endif
#if defined( VECMATH_HAS_NEON )
  inline fp32 lane( const float32x4_t &v, int i ) { return v[i]; }
  inline fp64 lane( const float64x2_t &v, int i ) { return v[i]; }
#endif

  inline fp32 reps( fp32 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return e > 0 ? std::ldexp( FEPS, e ) : FEPS;
  }

  inline fp64 reps( fp64 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return e > 0 ? std::ldexp( DEPS, e ) : DEPS;
  }

  // By the larger of the two, so that the order doesn't matter.
  inline bool close( fp32 a, fp32 b ) {
    return abs_def( a - b ) < reps( abs_def( a ) > abs_def( b ) ? a : b );
  }

  inline bool close( fp64 a, fp64 b ) {
    return abs_def( a - b ) < reps( abs_def( a ) > abs_def( b ) ? a : b );
  }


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
  // With VECMATH_ALIGN_CHECK defined before including styx (in any build), styx checks that its
  // objects sit at their type's alignment (16, 32 or 64 bytes): a misaligned one (from a cast into
  // a byte buffer, a packed struct or an allocator that ignores alignas) makes the SIMD code fault
  // with an access violation that names no cause. Checked in every default constructor and copy
  // assignment, and where mat4's zmm code loads and stores. Off by default, also in debug builds:
  // it runs on every vector operation, and debug builds of real-time code must stay fast enough to
  // run. On a misaligned object it calls VECMATH_ALIGN_FAIL( message ), by default
  // helpers::align_fail() (helpers/align_check.inl): the message to stderr, then abort() (without
  // MSVC's debug dialog). Define it before including styx to report it another way, e.g. to a log
  // or a breakpoint.
#if defined( VECMATH_ALIGN_CHECK )
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ::styx::helpers::check_align( ptr, alignof( T ), #T )
#else
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ( (void)0 )
#endif
#define VECMATH_CHECK_ALIGN( T ) VECMATH_CHECK_ALIGN_OF( this, T )

  namespace helpers {
    // p, which the caller knows is N-byte aligned, with that alignment told to clang and gcc. The
    // avx code loads and stores whole matrices with the unaligned intrinsics on such a pointer:
    // clang then keeps its 32-byte accesses whole even under tunings that split unaligned ones
    // (sandybridge, x86-64-v2 + AVX), and MSVC, which unrolls loops around the aligned intrinsics
    // less (mat4f a + b at v4: 0.20 against 0.34 ns), sees plain unaligned ones.
    template <unsigned N, typename T> inline T *assume_aligned( T *p ) {
#if defined( __clang__ ) || defined( __GNUC__ )
      return static_cast<T *>( __builtin_assume_aligned( p, N ) );
#else
      return p;
#endif
    }
  } // namespace helpers

  // The storage types hold only the registers their level may use: a level never sees a register
  // type it doesn't support, in its code or in its types.
  //
  // Storage of the float types, and the type to128() returns. The SSE register .s exists from v1
  // up, with an explicit conversion for code that takes an __m128 ( ext_fn( __m128( v ) ) ). The
  // scalar build has only the elements: with an __m128 member, clang on x86-64 Linux returns these
  // types as { double, double }, and scalar results built element by element then pass through the
  // stack when copied whole (two 4-byte stores read back as one 8-byte load, which can't forward).
  struct vec_union_f {
    union alignas( 16 ) {
#if defined( VECMATH_HAS_SSE2 )
      __m128 s;
#elif defined( VECMATH_HAS_NEON )
      float32x4_t s;
#endif
      fp32 a[4];
      struct {
        fp32 x, y, z, w;
      };
      struct {
        fp32 i, j, k, r;
      };
    };
#if defined( VECMATH_HAS_SSE2 )
    explicit operator __m128() const { return s; }
#elif defined( VECMATH_HAS_NEON )
    explicit operator float32x4_t() const { return s; }
#endif
  };
  // Storage of the double types, and the type the conversion API passes (to256d(), constructors
  // and assignments from it, matN rows), so e.g. vec4( v3 ) and v3 = v4 just work. The SSE halves
  // .h exist from v1 up, the AVX register .s (and the explicit conversion to __m256d) from avx up:
  // MSVC moves a bare __m256d with AVX instructions even when not building for AVX, so below avx
  // no code may hold or convert to one. .a and .h compile to SSE (or scalar) code on every
  // compiler and merge into single AVX instructions where AVX is enabled.
  struct vec_union {
    union alignas( 32 ) {
#if defined( VECMATH_HAS_AVX )
      __m256d s;
#endif
      fp64 a[4];
#if defined( VECMATH_HAS_SSE2 )
      __m128d h[2]; // SSE halves: lanes 0-1 and 2-3
#elif defined( VECMATH_HAS_NEON )
      float64x2_t h[2]; // NEON halves: lanes 0-1 and 2-3
#endif
      struct {
        fp64 x, y, z, w;
      };
      struct {
        fp64 i, j, k, r;
      };
    };
#if defined( VECMATH_HAS_AVX )
    explicit operator __m256d() const { return s; }
#endif
  };

  STYX_FORCE_INLINE fp64 clamp( fp64 a, fp64 lo, fp64 hi ) {
    fp64 t = max_define( lo, a );
    return min_define( t, hi );
  }
  STYX_FORCE_INLINE fp32 clampf( fp32 a, fp32 lo, fp32 hi ) {
    fp32 t = max_define( lo, a );
    return min_define( t, hi );
  }

} // namespace styx

// Internal helpers used by more than one instruction-set folder (namespace styx::helpers).
#include "helpers/arith.inl"
#include "helpers/convert.inl"
#include "helpers/dots_ps.inl"
#include "helpers/fma.inl"
#include "helpers/lanes.inl"
#include "helpers/mat2_blocks.inl"
#include "helpers/mat2f_ops.inl"
#include "helpers/mat3f_ops.inl"

#include "atan2.inl"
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

// Float types: the avx code (with AVX2, FMA and AVX-512 branches) from the avx level; the sse code
// (with SSE4 branches) at v1 and v2; the neon code on ARM64; else the scalar code. quatf and vec4f
// fill one SSE register, so their sse code, with FMA branches too, serves every x86 level (a quatf
// product in two ymm registers has 20-30 % more latency).
#if defined( VECMATH_HAS_AVX )
#include "avx/mat2f_avx.inl"
#include "avx/mat3f_avx.inl"
#include "avx/mat4f_avx.inl"
#include "avx/vec2f_avx.inl"
#include "avx/vec3f_avx.inl"
#elif defined( VECMATH_HAS_SSE2 )
// Each file is included once: the single header generator refuses a second include of a file
// outside the #if it was first inlined in, since that include would get nothing.
#include "sse/mat2f_sse.inl"
#include "sse/mat3f_sse.inl"
#include "sse/mat4f_sse.inl"
#include "sse/vec2f_sse.inl"
#include "sse/vec3f_sse.inl"
#elif defined( VECMATH_HAS_NEON )
#include "neon/helpers/neon_helpers.inl"
#include "neon/vec2f_neon.inl"
#include "neon/vec3f_neon.inl"
#include "neon/vec4f_neon.inl"
#include "neon/quatf_neon.inl"
#include "neon/mat2f_neon.inl"
#include "neon/mat3f_neon.inl"
#include "neon/mat4f_neon.inl"
#else
#include "scalar/mat2_float.inl"
#include "scalar/mat3_float.inl"
#include "scalar/mat4_float.inl"
#include "scalar/quat_float.inl"
#include "scalar/vec2_float.inl"
#include "scalar/vec3_float.inl"
#include "scalar/vec4_float.inl"
#endif

#if defined( VECMATH_HAS_SSE2 )
#include "sse/quatf_sse.inl"
#include "sse/vec4f_sse.inl"
#endif

// Double types: the avx code (with AVX2 branches from v3) from the avx level; the sse code at v1
// and v2; the neon code on ARM64; else the scalar code.
#if defined( VECMATH_HAS_AVX )
#include "avx/mat2_avx.inl"
#include "avx/mat3_avx.inl"
#include "avx/mat4_avx.inl"
#include "avx/quat_avx.inl"
#include "avx/vec2_avx.inl"
#include "avx/vec3_avx.inl"
#include "avx/vec4_avx.inl"
#elif defined( VECMATH_HAS_SSE2 )
#include "sse/mat2_sse.inl"
#include "sse/mat3_sse.inl"
#include "sse/mat4_sse.inl"
#include "sse/quat_sse.inl"
#include "sse/vec2_sse.inl"
#include "sse/vec3_sse.inl"
#include "sse/vec4_sse.inl"
#elif defined( VECMATH_HAS_NEON )
#include "neon/vec2_neon.inl"
#include "neon/vec3_neon.inl"
#include "neon/vec4_neon.inl"
#include "neon/quat_neon.inl"
#include "neon/mat2_neon.inl"
#include "neon/mat3_neon.inl"
#include "neon/mat4_neon.inl"
#else
#include "scalar/mat2_double.inl"
#include "scalar/mat3_double.inl"
#include "scalar/mat4_double.inl"
#include "scalar/quat_double.inl"
#include "scalar/vec2_double.inl"
#include "scalar/vec3_double.inl"
#include "scalar/vec4_double.inl"
#endif

#include "common.inl"
#include "conversions.inl"
#include "rotations.inl"

#if defined( VECMATH_CONTRACT_OFF )
#pragma float_control( pop )
#undef VECMATH_CONTRACT_OFF
#endif
