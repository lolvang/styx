// Speed of styx's operations on the SIMD paths this build was compiled for.
//
// One build covers one float path (VECMATH_SSE4 / VECMATH_SSE2 / VECMATH_FLOAT) and one double
// path (VECMATH_AVX2 / VECMATH_AVX / VECMATH_DOUBLE). The build scripts build three
// combinations, which together cover all six paths, and compare.cpp puts the results side by
// side. The SIMD paths' builds and the scalar build each get their own CPU (instruction set), so
// a path can be compared with scalar code built for the same CPU or for any other.
//
// Each operation runs PASSES times over N inputs and stores every result; the time is the
// fastest of REPS runs, in ns per operation (throughput over arrays that fit in L2). Every
// operation is timed in two modes:
//  - batch: the compiler may vectorise the loop across elements, as in real batch code. The
//    scalar paths often win here: the compiler processes several elements per instruction,
//    with the widest vectors the target CPU has.
//  - single: loop vectorisation is disabled, so each operation is computed on its own, as in
//    code that transforms one vector or matrix at a time. This compares the implementations.
// Guards against the optimiser removing work:
//  - inputs come from mt19937, so nothing is known at compile time;
//  - the input and output buffers escape through a volatile pointer, and a compiler barrier
//    follows every pass, so as far as the compiler knows the results are read and the inputs
//    changed between passes: every pass must compute and store everything again;
//  - every byte of the results is summed afterwards.
//
// Output, one line per operation and mode:
//   precision (mode) <tab> path <tab> operation <tab> ns per operation
#if !defined( VECMATH_SSE4 ) && !defined( VECMATH_SSE2 ) && !defined( VECMATH_FLOAT )
#define VECMATH_SSE4
#endif
#if !defined( VECMATH_AVX2 ) && !defined( VECMATH_AVX ) && !defined( VECMATH_DOUBLE )
#define VECMATH_AVX2
#endif

#if defined( VECMATH_SSE4 )
#define FLOAT_PATH "sse4"
#elif defined( VECMATH_SSE2 )
#define FLOAT_PATH "sse2"
#else
#define FLOAT_PATH "float"
#endif
#if defined( VECMATH_AVX2 )
#define DOUBLE_PATH "avx2"
#elif defined( VECMATH_AVX )
#define DOUBLE_PATH "avx"
#else
#define DOUBLE_PATH "double"
#endif

#include "../../src/styx.h"

#include <chrono>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace styx;

typedef std::chrono::steady_clock Clock;

static const int N      = 1024; // inputs per operation: all buffers together fit in L2
static const int PASSES = 256;  // passes over the inputs per timed run
static const int REPS   = 15;   // timed runs; the fastest counts

// Compiler barrier: memory may have been read or changed here, so every pass must load the
// inputs and store the results again instead of reusing the previous pass. On clang/gcc it also
// puts "# bench: <mode> <operation>" into the asm right after the timed loop, so the loop is
// easy to find in an asm listing (-S).
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define CLOBBER( LABEL ) _ReadWriteBarrier()
#else
#define CLOBBER( LABEL ) __asm__ __volatile__( "# bench: " LABEL ::: "memory" )
#endif

static void *volatile g_escape    = nullptr;
static volatile uint32 g_checksum = 0;

// Makes p visible outside the function, so the compiler must assume unknown code uses it.
static void escape( void *p ) { g_escape = p; }

// Sums every byte of the results, so no stored result is unused.
static void consume( const void *p, size_t bytes ) {
  const unsigned char *b   = (const unsigned char *)p;
  uint32               sum = 0;
  for( size_t i = 0; i < bytes; ++i ) {
    sum += b[i];
  }
  g_checksum = g_checksum + sum;
}

static void report( const char *precision, const char *path, const char *op, double ns ) {
  printf( "%s\t%s\t%s\t%.3f\n", precision, path, op, ns );
}

// Disables vectorisation of the loop that follows (single mode).
#if defined( _MSC_VER ) && !defined( __clang__ )
#define NO_VECTORIZE __pragma( loop( no_vector ) )
#else
#define NO_VECTORIZE _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#endif

// Times PASSES x `out[i] = EXPR` for i in [0, N), with LOOP_PRAGMA before the inner loop, and
// reports ns per operation under PRECISION_MODE. MODE is the mode as a string literal (asm label).
#define TIME_LOOP( PRECISION_MODE, MODE, OP, OUT_T, EXPR, LOOP_PRAGMA )                         \
  {                                                                                             \
    std::vector<OUT_T> out( N );                                                                \
    escape( out.data() );                                                                       \
    double best = 1e300;                                                                        \
    for( int rep = 0; rep < REPS; ++rep ) {                                                     \
      Clock::time_point t0 = Clock::now();                                                      \
      for( int pass = 0; pass < PASSES; ++pass ) {                                              \
        LOOP_PRAGMA                                                                             \
        for( int i = 0; i < N; ++i ) {                                                          \
          out[i] = EXPR;                                                                        \
        }                                                                                       \
        CLOBBER( MODE " " OP );                                                                 \
      }                                                                                         \
      Clock::time_point t1 = Clock::now();                                                      \
      double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / ( N * PASSES ); \
      if( ns < best ) {                                                                         \
        best = ns;                                                                              \
      }                                                                                         \
    }                                                                                           \
    consume( out.data(), sizeof( OUT_T ) * N );                                                 \
    report( PRECISION_MODE, path, OP, best );                                                   \
  }

// Times `out[i] = EXPR` in both modes.
#define BENCH( OP, OUT_T, EXPR )                        \
  TIME_LOOP( batch.c_str(), "batch", OP, OUT_T, EXPR, ) \
  TIME_LOOP( single.c_str(), "single", OP, OUT_T, EXPR, NO_VECTORIZE )

// The same operations for both precisions: S is the scalar type, V2..M4 the matching types.
template <class S, class V2, class V3, class V4, class Q, class M2, class M3, class M4>
void bench_precision( const char *precision, const char *path ) {
  std::string batch  = std::string( precision ) + " (batch)";
  std::string single = std::string( precision ) + " (single)";

  std::mt19937                     rng( 12345 );
  std::uniform_real_distribution<> any( -1.0, 1.0 );
  std::uniform_real_distribution<> pos( 1.0, 2.0 ); // divisors

  std::vector<S>  s( N );
  std::vector<V2> v2a( N ), v2b( N ), v2c( N );
  std::vector<V3> v3a( N ), v3b( N ), v3c( N );
  std::vector<V4> v4a( N ), v4b( N ), v4c( N );
  std::vector<Q>  qa( N ), qb( N );
  std::vector<M2> m2a( N ), m2b( N );
  std::vector<M3> m3a( N ), m3b( N );
  std::vector<M4> m4a( N ), m4b( N );
  for( int i = 0; i < N; ++i ) {
    s[i]   = S( pos( rng ) );
    v2a[i] = V2( S( any( rng ) ), S( any( rng ) ) );
    v2b[i] = V2( S( any( rng ) ), S( any( rng ) ) );
    v2c[i] = V2( S( pos( rng ) ), S( pos( rng ) ) );
    v3a[i] = V3( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
    v3b[i] = V3( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
    v3c[i] = V3( S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ) );
    v4a[i] = V4( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
    v4b[i] = V4( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) );
    v4c[i] = V4( S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ), S( pos( rng ) ) );
    qa[i]  = norm( Q( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) ) );
    qb[i]  = norm( Q( S( any( rng ) ), S( any( rng ) ), S( any( rng ) ), S( any( rng ) ) ) );
    m2a[i] = M2( v2a[i], v2c[i] );
    m2b[i] = M2( v2b[i], v2a[i] );
    m3a[i] = M3( v3a[i], v3c[i], v3b[i] + v3c[i] );
    m3b[i] = M3( v3b[i], v3a[i], v3c[i] );
    m4a[i] = M4( v4a[i], v4c[i], v4b[i] + v4c[i], v4b[i] );
    m4b[i] = M4( v4b[i], v4a[i], v4c[i], v4a[i] - v4c[i] );
  }
  void *inputs[] = { s.data(),   v2a.data(), v2b.data(), v2c.data(), v3a.data(), v3b.data(),
                     v3c.data(), v4a.data(), v4b.data(), v4c.data(), qa.data(),  qb.data(),
                     m2a.data(), m2b.data(), m3a.data(), m3b.data(), m4a.data(), m4b.data() };
  for( void *p : inputs ) {
    escape( p );
  }

  BENCH( "vec2 a+b", V2, v2a[i] + v2b[i] );
  BENCH( "vec2 a*s", V2, v2a[i] * s[i] );
  BENCH( "vec2 a/b", V2, v2a[i] / v2c[i] );
  BENCH( "vec2 dot", S, dot( v2a[i], v2b[i] ) );
  BENCH( "vec2 len", S, len( v2a[i] ) );
  BENCH( "vec2 norm", V2, norm( v2c[i] ) );
  // clamp( a, b, c ): b is in [-1, 1] and c in [1, 2], so b <= c
  BENCH( "vec2 clamp", V2, clamp( v2a[i], v2b[i], v2c[i] ) );

  BENCH( "vec3 a+b", V3, v3a[i] + v3b[i] );
  BENCH( "vec3 a*s", V3, v3a[i] * s[i] );
  BENCH( "vec3 a/b", V3, v3a[i] / v3c[i] );
  BENCH( "vec3 dot", S, dot( v3a[i], v3b[i] ) );
  BENCH( "vec3 cross", V3, cross( v3a[i], v3b[i] ) );
  BENCH( "vec3 len", S, len( v3a[i] ) );
  BENCH( "vec3 norm", V3, norm( v3c[i] ) );
  BENCH( "vec3 clamp", V3, clamp( v3a[i], v3b[i], v3c[i] ) );

  BENCH( "vec4 a+b", V4, v4a[i] + v4b[i] );
  BENCH( "vec4 a*s", V4, v4a[i] * s[i] );
  BENCH( "vec4 a/b", V4, v4a[i] / v4c[i] );
  BENCH( "vec4 dot", S, dot( v4a[i], v4b[i] ) );
  BENCH( "vec4 len", S, len( v4a[i] ) );
  BENCH( "vec4 norm", V4, norm( v4c[i] ) );
  BENCH( "vec4 clamp", V4, clamp( v4a[i], v4b[i], v4c[i] ) );

  BENCH( "quat a*b", Q, qa[i] * qb[i] );
  BENCH( "quat norm", Q, norm( qa[i] ) );
  BENCH( "quat rotate", V3, rotate( v3a[i], qa[i] ) );

  BENCH( "mat2 a+b", M2, m2a[i] + m2b[i] );
  BENCH( "mat2 a*s", M2, m2a[i] * s[i] );
  BENCH( "mat2 a*b", M2, m2a[i] * m2b[i] );
  BENCH( "mat2 m*v", V2, m2a[i] * v2b[i] );
  BENCH( "mat2 v*m", V2, v2b[i] * m2a[i] );
  BENCH( "mat2 transpose", M2, transpose( m2a[i] ) );
  BENCH( "mat2 determinant", S, determinant( m2a[i] ) );
  BENCH( "mat2 inverse", M2, inverse( m2a[i] ) );

  BENCH( "mat3 a+b", M3, m3a[i] + m3b[i] );
  BENCH( "mat3 a*s", M3, m3a[i] * s[i] );
  BENCH( "mat3 a*b", M3, m3a[i] * m3b[i] );
  BENCH( "mat3 m*v", V3, m3a[i] * v3b[i] );
  BENCH( "mat3 v*m", V3, v3b[i] * m3a[i] );
  BENCH( "mat3 transpose", M3, transpose( m3a[i] ) );
  BENCH( "mat3 determinant", S, determinant( m3a[i] ) );
  BENCH( "mat3 inverse", M3, inverse( m3a[i] ) );

  BENCH( "mat4 a+b", M4, m4a[i] + m4b[i] );
  BENCH( "mat4 a*s", M4, m4a[i] * s[i] );
  BENCH( "mat4 a*b", M4, m4a[i] * m4b[i] );
  BENCH( "mat4 m*v", V4, m4a[i] * v4b[i] );
  BENCH( "mat4 v*m", V4, v4b[i] * m4a[i] );
  BENCH( "mat4 transpose", M4, transpose( m4a[i] ) );
  BENCH( "mat4 determinant", S, determinant( m4a[i] ) );
  BENCH( "mat4 inverse", M4, inverse( m4a[i] ) );
}

int main() {
  bench_precision<fp32, vec2f, vec3f, vec4f, quatf, mat2f, mat3f, mat4f>( "float", FLOAT_PATH );
  bench_precision<fp64, vec2, vec3, vec4, quat, mat2, mat3, mat4>( "double", DOUBLE_PATH );
  return g_checksum == 0xffffffffu ? 1 : 0; // uses the checksum; practically always 0
}
