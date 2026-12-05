#pragma once
#include <cmath>
#include <cstdint>
#include <immintrin.h>
#include <utility>
#if defined( VECMATH_ALIGN_CHECK )
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#ifndef VECMATH_ALIGN_FAIL
#define VECMATH_ALIGN_FAIL( msg ) ::styx::helpers::align_fail( msg )
#endif
#endif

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
// gives the same bits. The library fuses only where it says so (fmadd and the FMA intrinsics);
// clang's own contraction is off for the library's code (pragma at the top of this file).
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

  // Read one lane of a SIMD register. MSVC exposes lanes as union members,
  // clang and gcc as vector subscripts.
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp32 lane( const __m128 &v, int i ) { return v.m128_f32[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v.m256d_f64[i]; }
#else
  inline fp32 lane( const __m128 &v, int i ) { return v[i]; }
  inline fp64 lane( const __m256d &v, int i ) { return v[i]; }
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
  // With VECMATH_ALIGN_CHECK defined before including styx (in any build), styx checks that its
  // objects sit at their type's alignment (16, 32 or 64 bytes): a misaligned one (from a cast into
  // a byte buffer, a packed struct or an allocator that ignores alignas) makes the SIMD code fault
  // with an access violation that names no cause. Checked in every default constructor and copy
  // assignment, and where mat4's zmm code loads and stores. Off by default, also in debug builds:
  // it runs on every vector operation, and debug builds of real-time code must stay fast enough to
  // run. On a misaligned object it calls VECMATH_ALIGN_FAIL( message ), by default align_fail():
  // the message to stderr, then abort() (without MSVC's debug dialog). Define it before including
  // styx to report it another way, e.g. to a log or a breakpoint.
#if defined( VECMATH_ALIGN_CHECK )
  namespace helpers {
    // The default VECMATH_ALIGN_FAIL: the message to stderr, then abort(). MSVC's debug runtime
    // would turn abort() into a "Debug Error" dialog, so that and its crash report are switched
    // off first; the program ends with exit code 3 as on a plain abort().
    [[noreturn]] inline void align_fail( const char *msg ) {
      std::fputs( msg, stderr );
      std::fputc( '\n', stderr );
      std::fflush( stderr );
#if defined( _MSC_VER )
      _set_abort_behavior( 0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT );
#endif
      std::abort();
    }

    inline void check_align( const void *p, std::size_t align, const char *type ) {
      if( reinterpret_cast<std::uintptr_t>( p ) % align != 0 ) {
        char msg[192];
        std::snprintf(
          msg, sizeof msg, "styx: %s at %p is not %u-byte aligned (%s needs alignas(%u) storage)",
          type, p, (unsigned)align, type, (unsigned)align
        );
        VECMATH_ALIGN_FAIL( msg );
      }
    }
  } // namespace helpers
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ::styx::helpers::check_align( ptr, alignof( T ), #T )
#else
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ( (void)0 )
#endif
#define VECMATH_CHECK_ALIGN( T ) VECMATH_CHECK_ALIGN_OF( this, T )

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

  inline fp64 clamp( fp64 a, fp64 lo, fp64 hi ) {
    fp64 t = max_define( lo, a );
    return min_define( t, hi );
  }
  inline fp32 clampf( fp32 a, fp32 lo, fp32 hi ) {
    fp32 t = max_define( lo, a );
    return min_define( t, hi );
  }

} // namespace styx

// Internal helpers used by more than one instruction-set folder (namespace styx::helpers).
#include "helpers/arith.inl"
#include "helpers/convert.inl"
#include "helpers/fma.inl"
#include "helpers/lanes.inl"
#include "helpers/mat2_blocks.inl"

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

// Float types: the sse code (with SSE4 branches from v2) from v1, else the scalar code. mat2f and
// mat4f have avx code (with AVX2 and AVX-512 branches) from the avx level.
#if defined( VECMATH_HAS_SSE2 )
#if defined( VECMATH_HAS_AVX )
#include "avx/mat2f_avx.inl"
#else
#include "sse/mat2f_sse.inl"
#endif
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
#include "scalar/mat2_float.inl"
#include "scalar/mat3_float.inl"
#include "scalar/mat4_float.inl"
#include "scalar/quat_float.inl"
#include "scalar/vec2_float.inl"
#include "scalar/vec3_float.inl"
#include "scalar/vec4_float.inl"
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
#include "scalar/mat2_double.inl"
#include "scalar/mat3_double.inl"
#include "scalar/mat4_double.inl"
#include "scalar/quat_double.inl"
#include "scalar/vec2_double.inl"
#include "scalar/vec3_double.inl"
#include "scalar/vec4_double.inl"
#endif
#endif

#include "conversions.inl"

#if defined( VECMATH_CONTRACT_OFF )
#pragma float_control( pop )
#undef VECMATH_CONTRACT_OFF
#endif
