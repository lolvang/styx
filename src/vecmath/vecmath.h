#pragma once
#include "../math.h"
#include <immintrin.h>
#include <smmintrin.h>
#include <xmmintrin.h>


#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif
namespace styx {
  namespace vecmath {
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
    struct vec_union {
      union alignas( 32 ) {
        __m256d s;
        fp64    a[4];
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
  } // namespace vecmath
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


#if( defined( VECMATH_SSE4 ) || defined( VECMATH_SSE2 ) ) && \
  ( defined( VECMATH_AVX ) || defined( VECMATH_AVX2 ) )
#define VM_CALLCONV __vectorcall
#else
#define VM_CALLCONV __fastcall
#endif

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
