#pragma once
// The code an operation runs at the CPU level this build was compiled for, for the benchmarks'
// output: the family of code files (sse or avx) and the newest instruction set whose branches it
// takes, or the precision's name for the scalar code. Needs styx.h first.
//
// Both precisions use the avx files from the avx level on and the sse files at v1 and v2; only
// mat4 and mat4f have AVX-512 branches. The avx files are named by the level (avx, avx2), the sse
// files by their newest instruction set (sse2, sse4); FMA branches don't change the name.
#include <cstring>

#if defined( VECMATH_HAS_SSE4 )
#define STYX_BENCH_SSE_PATH "sse4"
#elif defined( VECMATH_HAS_SSE2 )
#define STYX_BENCH_SSE_PATH "sse2"
#endif
#if defined( VECMATH_HAS_AVX512 )
#define STYX_BENCH_AVX_PATH "avx2"
#define STYX_BENCH_AVX512_PATH "avx512"
#elif defined( VECMATH_HAS_AVX2 )
#define STYX_BENCH_AVX_PATH "avx2"
#define STYX_BENCH_AVX512_PATH "avx2"
#elif defined( VECMATH_HAS_AVX )
#define STYX_BENCH_AVX_PATH "avx"
#define STYX_BENCH_AVX512_PATH "avx"
#endif

// op is the operation's name, which starts with its type: "vec3 dot", "mat4 inverse". Names
// without a type (the mixed benchmark's fit terms) get the code of the precision's vectors.
inline const char *code_path( bool is_float, const char *op ) {
  const bool mat4 = std::strncmp( op, "mat4", 4 ) == 0;
  (void)mat4;
  if( is_float ) {
#if defined( VECMATH_HAS_AVX )
    if( mat4 ) {
      return STYX_BENCH_AVX512_PATH;
    }
    return STYX_BENCH_AVX_PATH;
#elif defined( VECMATH_HAS_SSE2 )
    return STYX_BENCH_SSE_PATH;
#elif defined( VECMATH_HAS_NEON )
    return "neon";
#else
    return "float";
#endif
  }
#if defined( VECMATH_HAS_AVX )
  if( mat4 ) {
    return STYX_BENCH_AVX512_PATH;
  }
  return STYX_BENCH_AVX_PATH;
#elif defined( VECMATH_HAS_SSE2 )
  return "sse2";
#elif defined( VECMATH_HAS_NEON )
  return "neon";
#else
  return "double";
#endif
}
