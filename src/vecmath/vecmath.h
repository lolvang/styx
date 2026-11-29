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

  // sin(x) and cos(x) of one angle, broadcast to every lane. MSVC uses SVML sincos (fastest
  // there); elsewhere one scalar std::sin + std::cos, which measured as fast as SVML for a
  // single angle.
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline void sincos_broadcast( fp32 x, __m128 &s, __m128 &c ) {
    s = _mm_sincos_ps( &c, _mm_set1_ps( x ) );
  }
#if defined( VECMATH_AVX_DOUBLE )
  inline void sincos_broadcast( fp64 x, __m256d &s, __m256d &c ) {
    s = _mm256_sincos_pd( &c, _mm256_set1_pd( x ) );
  }
#endif
#else
  inline void sincos_broadcast( fp32 x, __m128 &s, __m128 &c ) {
    s = _mm_set1_ps( std::sin( x ) );
    c = _mm_set1_ps( std::cos( x ) );
  }
#if defined( VECMATH_AVX_DOUBLE )
  inline void sincos_broadcast( fp64 x, __m256d &s, __m256d &c ) {
    s = _mm256_set1_pd( std::sin( x ) );
    c = _mm256_set1_pd( std::cos( x ) );
  }
#endif
#endif

  inline fp32 reps( fp32 a ) {
    int  e;
    auto b = frexp( a, &e );
    return ( e > 0 ) ? ( FEPS * fp32( 1 << ( e ) ) ) : FEPS;
  }

  inline fp64 reps( fp64 a ) {
    int  e;
    auto b = frexp( a, &e );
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

  // Copy 4 doubles between vec_union / vec_union without creating a bare __m256d value.
  template <class D, class S> inline void copy_d4( D &dst, const S &src ) {
#if defined( __AVX__ )
    dst.s = src.s;
#else
    dst.h[0] = src.h[0];
    dst.h[1] = src.h[1];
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

#if defined( VECMATH_SSE4 )
#include "sse4/mat2_sse4.inl"
#include "sse4/mat3_sse4.inl"
#include "sse4/mat4_sse4.inl"
#include "sse4/quat_sse4.inl"
#include "sse4/vec2_sse4.inl"
#include "sse4/vec3_sse4.inl"
#include "sse4/vec4_sse4.inl"
#elif defined( VECMATH_SSE2 )
#include "sse2/mat2_sse2.inl"
#include "sse2/mat3_sse2.inl"
#include "sse2/mat4_sse2.inl"
#include "sse2/quat_sse2.inl"
#include "sse2/vec2_sse2.inl"
#include "sse2/vec3_sse2.inl"
#include "sse2/vec4_sse2.inl"
#else // VECMATH_FLOAT
#include "float/mat2_float.inl"
#include "float/mat3_float.inl"
#include "float/mat4_float.inl"
#include "float/quat_float.inl"
#include "float/vec2_float.inl"
#include "float/vec3_float.inl"
#include "float/vec4_float.inl"
#endif

#if defined( VECMATH_AVX2 )
#include "avx2/mat2_avx2.inl"
#include "avx2/mat3_avx2.inl"
#include "avx2/mat4_avx2.inl"
#include "avx2/quat_avx2.inl"
#include "avx2/vec2_avx2.inl"
#include "avx2/vec3_avx2.inl"
#include "avx2/vec4_avx2.inl"
#elif defined( VECMATH_AVX )
#include "avx/mat2_avx.inl"
#include "avx/mat3_avx.inl"
#include "avx/mat4_avx.inl"
#include "avx/quat_avx.inl"
#include "avx/vec2_avx.inl"
#include "avx/vec3_avx.inl"
#include "avx/vec4_avx.inl"
#else // defined( VECMATH_DOUBLE )
#include "double/mat2_double.inl"
#include "double/mat3_double.inl"
#include "double/mat4_double.inl"
#include "double/quat_double.inl"
#include "double/vec2_double.inl"
#include "double/vec3_double.inl"
#include "double/vec4_double.inl"
#endif

#include "conversions.inl"
