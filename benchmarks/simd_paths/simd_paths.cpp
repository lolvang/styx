// Speed of styx's operations on the code paths of the CPU level this build was compiled for.
//
// One build covers one CPU level (VECMATH_V3, VECMATH_AVX, ...; see src/vecmath/vecmath.h), and
// each type runs the code its files have for that level (code_path.h names it per operation: sse4,
// avx2, avx512 or the scalar float or double code). The build scripts build every SIMD level, each for the
// oldest CPU it runs on, and next to each a scalar build (VECMATH_SCALAR) for the same CPU, so
// each level is compared with what the compiler makes of the scalar code with the same
// instructions. compare.cpp puts the pairs side by side. The CPUs can also be chosen (see the
// build scripts), e.g. every level and the scalar code for this machine's CPU.
//
// Each operation runs over n inputs, as many as fit with its results in L1_BYTES (so the time is
// the operation's, not the cache's: large types such as mat4 double would otherwise wait on L2),
// and stores every result. It makes N * PASSES / n passes, so every operation computes N * PASSES
// results per timed run whatever its size; the time is the fastest of REPS runs, in ns per
// operation. Every operation is timed in two modes:
//  - batch: the compiler may vectorise the loop across elements, as in real batch code. The
//    scalar paths often win here: the compiler processes several elements per instruction,
//    with the widest vectors the target CPU has.
//  - single: loop vectorisation is disabled, so each operation is computed on its own, as in
//    code that transforms one vector or matrix at a time. This compares the implementations.
//    The loop is unrolled by hand to four operations per iteration (see BODY_4).
// Guards against the optimiser removing work:
//  - inputs come from mt19937, so nothing is known at compile time;
//  - the input and output buffers escape through a volatile pointer, and a compiler barrier
//    follows every pass, so as far as the compiler knows the results are read and the inputs
//    changed between passes: every pass must compute and store everything again;
//  - every byte of the results is summed afterwards.
// Every timed loop is its own out-of-line function (BENCH passes it to run() as a lambda), and
// the loops index raw pointers. In one large function MSVC runs out of inlining budget and timed
// some operations, and even std::vector's operator[], through calls. The input pointers are the
// lambda's parameters, not captures: MSVC keeps the lambda's body out of line, and captured
// pointers live in the lambda object, which the stores to the (escaped) output could alias as far
// as MSVC knows, so it reloaded them for every element of SIMD types.
//
// Output: first the level, then one line per operation and mode:
//   level <tab> v3
//   precision (mode) <tab> path <tab> operation <tab> ns per operation
// A build for a level this CPU lacks prints only "level <tab> v4 <tab> skipped: <reason>".
#include "../../src/styx.h"

#include "code_path.h"
#include "bench_block.h"

#if defined( VECMATH_V4 )
#define LEVEL "v4"
#elif defined( VECMATH_V3 )
#define LEVEL "v3"
#elif defined( VECMATH_AVX )
#define LEVEL "avx"
#elif defined( VECMATH_V2 )
#define LEVEL "v2"
#elif defined( VECMATH_V1 )
#define LEVEL "v1"
#elif defined( VECMATH_NEON )
#define LEVEL "neon"
#else
#define LEVEL "scalar"
#endif

#include <chrono>
#include <cstdio>
#include <memory>
#include <random>

using namespace styx;

typedef std::chrono::steady_clock Clock;

static const int    N        = 1024;      // inputs allocated; an operation uses at most N
static const int    PASSES   = 256;       // N * PASSES results per timed run
static const int    REPS     = 15;        // timed runs; the fastest counts
static const usize L1_BYTES = 16 * 1024; // an operation's inputs and results: half of a 32 KB L1

// Inputs an operation uses: as many as fit in L1_BYTES with bytes per input and result, at least
// 16 (the largest, mat4 double a*b at 384 bytes, gets 42) and at most N.
constexpr int inputs_in_l1( usize bytes ) {
  return L1_BYTES / bytes < 16 ? 16 : L1_BYTES / bytes > usize( N ) ? N : int( L1_BYTES / bytes );
}

// Compiler barrier: memory may have been read or changed here, so every pass must load the
// inputs and store the results again instead of reusing the previous pass. On clang/gcc it also
// puts "# bench: <mode> <operation>" into the asm right after the timed loop, so the loop is
// easy to find in an asm listing (-S).
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define CLOBBER( LABEL ) _ReadWriteBarrier()
#elif defined( __aarch64__ )
#define CLOBBER( LABEL ) __asm__ __volatile__( "// bench: " LABEL ::: "memory" )
#else
#define CLOBBER( LABEL ) __asm__ __volatile__( "# bench: " LABEL ::: "memory" )
#endif

static void *volatile g_escape    = nullptr;
static volatile uint32 g_checksum = 0;

// Makes p visible outside the function, so the compiler must assume unknown code uses it.
static void escape( void *p ) { g_escape = p; }

// Sums every byte of the results, so no stored result is unused.
static void consume( const void *p, usize bytes ) {
  const unsigned char *b   = (const unsigned char *)p;
  uint32               sum = 0;
  for( usize i = 0; i < bytes; ++i ) {
    sum += b[i];
  }
  g_checksum = g_checksum + sum;
}

static void report( const char *precision, const char *path, const char *op, double ns ) {
  printf( "%s\t%s\t%s\t%.3f\n", precision, path, op, ns );
}

// Compiler barrier that emits no instruction: keeps the SLP vectoriser from packing the unrolled
// copies of single mode into one vector operation.
#if defined( _MSC_VER ) && !defined( __clang__ )
#define SEPARATE() _ReadWriteBarrier()
#else
#define SEPARATE() __asm__ __volatile__( "" ::: "memory" )
#endif

// Disables vectorisation of the loop that follows (single mode).
#if defined( _MSC_VER ) && !defined( __clang__ )
#define NO_VECTORIZE __pragma( loop( no_vector ) )
#else
#define NO_VECTORIZE _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#endif

// Keeps a function out of line.
#if defined( _MSC_VER ) && !defined( __clang__ )
#define NOINLINE __declspec( noinline )
#else
#define NOINLINE __attribute__( ( noinline ) )
#endif

// Leaves the timed loop's own code (the indexing of the inputs and of out) out of
// -fsanitize=undefined, which zig's release-safe builds use. clang can't always lift those checks
// out of the loop: with the output in the shared block (bench_block.h) it kept a null, overflow and
// alignment check per element, which cost more than the operation (0.31 -> 0.56 ns for a single
// vec2 dot). styx's own functions, inlined into the loop, keep their checks, since clang adds the
// checks to each function's own code. Optimized builds only, so debug builds time the same code as
// before.
#if defined( __clang__ ) && defined( __OPTIMIZE__ )
#define LOOP_NO_UBSAN __attribute__( ( no_sanitize( "undefined" ) ) )
#else
#define LOOP_NO_UBSAN
#endif

// Runs f( args... ) out of line: every timed loop is a function of its own (one instantiation per
// lambda), with its own inlining budget. Tag is a local struct named for the loop (kit_single_mat4_mul),
// so the function's symbol says which loop it is and the benchmark kit keeps its asm.
template <class Tag, class F, class... A> NOINLINE void run( const F &f, A... args ) { f( args... ); }

// Times `out[i] = EXPR` for i in [0, n), as the loop BODY( EXPR ) with LOOP_PRAGMA before it, and
// reports ns per operation under PRECISION_MODE. IN_BYTES is the size of one element of every input
// EXPR reads; n is inputs_in_l1( IN_BYTES + sizeof( OUT_T ) ) rounded down to a multiple of 4 (for
// BODY_4), and the loop runs N * PASSES / n times. MODE is the mode as a string literal (asm
// label); TAG names the loop's function (see run).
#define TIME_LOOP( TAG, PRECISION_MODE, MODE, OP, OUT_T, EXPR, IN_BYTES, LOOP_PRAGMA, BODY )      \
  struct TAG {};                                                                                  \
  run<TAG>(                                                                                       \
    [=]( BENCH_PARAMS ) LOOP_NO_UBSAN {                                                           \
      constexpr int      n      = inputs_in_l1( IN_BYTES + sizeof( OUT_T ) ) / 4 * 4;             \
      constexpr int      passes = N * PASSES / n;                                                 \
      OUT_T             *out = reinterpret_cast<OUT_T *>( out_area );                             \
      std::uninitialized_default_construct_n( out, n );                                           \
      escape( out );                                                                              \
      double best = 1e300;                                                                        \
      for( int rep = 0; rep < REPS; ++rep ) {                                                     \
        Clock::time_point t0 = Clock::now();                                                      \
        for( int pass = 0; pass < passes; ++pass ) {                                              \
          LOOP_PRAGMA                                                                             \
          BODY( EXPR )                                                                            \
          CLOBBER( MODE " " OP );                                                                 \
        }                                                                                         \
        Clock::time_point t1 = Clock::now();                                                      \
        double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / ( n * passes ); \
        if( ns < best ) {                                                                         \
          best = ns;                                                                              \
        }                                                                                         \
      }                                                                                           \
      consume( out, sizeof( OUT_T ) * n );                                                        \
      report( PRECISION_MODE, code_path( is_float, OP ), OP, best );                              \
    },                                                                                            \
    BENCH_ARGS                                                                                    \
  );

// The loop of batch mode: one operation per iteration, which the compiler may vectorise.
#define BODY_1( EXPR )           \
  for( int i = 0; i < n; ++i ) { \
    out[i] = EXPR;               \
  }

// The loop of single mode: four operations per iteration, so loop overhead and the loop's place in
// the executable weigh little (MSVC unrolls loops of scalar code but not loops of intrinsics, and a
// loop of one cheap operation runs up to 2x slower at some addresses). SEPARATE() between them
// keeps the SLP vectoriser from packing the four into one vector operation. (8 per iteration
// measured no better: the slow addresses just hit other loops.)
#define STEP( EXPR, K ) \
  {                     \
    int i  = i0 + K;    \
    out[i] = EXPR;      \
    SEPARATE();         \
  }
#define BODY_4( EXPR )                 \
  for( int i0 = 0; i0 < n; i0 += 4 ) { \
    STEP( EXPR, 0 )                    \
    STEP( EXPR, 1 )                    \
    STEP( EXPR, 2 )                    \
    STEP( EXPR, 3 )                    \
  }

// Times `out[i] = EXPR` in both modes; IN_BYTES: see TIME_LOOP. ID names the loops' functions:
// kit_batch_ID and kit_single_ID.
#define BENCH( ID, OP, OUT_T, EXPR, IN_BYTES )                                                \
  TIME_LOOP( kit_batch_##ID, batch.data, "batch", OP, OUT_T, EXPR, IN_BYTES, , BODY_1 )       \
  TIME_LOOP( kit_single_##ID, single.data, "single", OP, OUT_T, EXPR, IN_BYTES, NO_VECTORIZE, BODY_4 )

// The input pointers of bench_precision, passed to every timed loop as parameters.
#define BENCH_PARAMS                                                                            \
  S *s, V2 *v2a, V2 *v2b, V2 *v2c, V3 *v3a, V3 *v3b, V3 *v3c, V4 *v4a, V4 *v4b, V4 *v4c, Q *qa, \
    Q *qb, M2 *m2a, M2 *m2b, M3 *m3a, M3 *m3b, M4 *m4a, M4 *m4b
#define BENCH_ARGS \
  s, v2a, v2b, v2c, v3a, v3b, v3c, v4a, v4b, v4c, qa, qb, m2a, m2b, m3a, m3b, m4a, m4b

// The same operations for both precisions: S is the scalar type, V2..M4 the matching types.
template <class S, class V2, class V3, class V4, class Q, class M2, class M3, class M4>
void bench_precision( const char *precision ) {
  const bool is_float = sizeof( S ) == 4;
  // The two labels, in an arena of their own.
  mem::growing_arena  labels( 1 << 12, 1 << 12, 1 << 16 );
  col::string_builder b( labels );
  b.append( precision );
  b.append( " (batch)" );
  const col::str batch = b.finish();
  b.append( precision );
  b.append( " (single)" );
  const col::str single = b.finish();

  std::mt19937                     rng( 12345 );
  std::uniform_real_distribution<> any( -1.0, 1.0 );
  std::uniform_real_distribution<> pos( 1.0, 2.0 ); // divisors

  // Every buffer in one block at fixed offsets (see bench_block.h); out_area holds each loop's
  // results (n * sizeof( OUT_T ) <= L1_BYTES).
  BenchBlock     block;
  S             *s        = block.arena.push_array<S>( N );
  V2            *v2a      = block.arena.push_array<V2>( N );
  V2            *v2b      = block.arena.push_array<V2>( N );
  V2            *v2c      = block.arena.push_array<V2>( N );
  V3            *v3a      = block.arena.push_array<V3>( N );
  V3            *v3b      = block.arena.push_array<V3>( N );
  V3            *v3c      = block.arena.push_array<V3>( N );
  V4            *v4a      = block.arena.push_array<V4>( N );
  V4            *v4b      = block.arena.push_array<V4>( N );
  V4            *v4c      = block.arena.push_array<V4>( N );
  Q             *qa       = block.arena.push_array<Q>( N );
  Q             *qb       = block.arena.push_array<Q>( N );
  M2            *m2a      = block.arena.push_array<M2>( N );
  M2            *m2b      = block.arena.push_array<M2>( N );
  M3            *m3a      = block.arena.push_array<M3>( N );
  M3            *m3b      = block.arena.push_array<M3>( N );
  M4            *m4a      = block.arena.push_array<M4>( N );
  M4            *m4b      = block.arena.push_array<M4>( N );
  unsigned char *out_area = static_cast<unsigned char *>( block.arena.push_bytes( L1_BYTES, 64 ) );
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
  void *inputs[] = { s,   v2a, v2b, v2c, v3a, v3b, v3c, v4a, v4b,
                     v4c, qa,  qb,  m2a, m2b, m3a, m3b, m4a, m4b };
  for( void *p : inputs ) {
    escape( p );
  }

  BENCH( vec2_add, "vec2 a+b", V2, v2a[i] + v2b[i], 2 * sizeof( V2 ) );
  BENCH( vec2_scale, "vec2 a*s", V2, v2a[i] * s[i], sizeof( V2 ) + sizeof( S ) );
  BENCH( vec2_div, "vec2 a/b", V2, v2a[i] / v2c[i], 2 * sizeof( V2 ) );
  BENCH( vec2_dot, "vec2 dot", S, dot( v2a[i], v2b[i] ), 2 * sizeof( V2 ) );
  BENCH( vec2_len, "vec2 len", S, len( v2a[i] ), sizeof( V2 ) );
  BENCH( vec2_norm, "vec2 norm", V2, norm( v2c[i] ), sizeof( V2 ) );
  // clamp( a, b, c ): b is in [-1, 1] and c in [1, 2], so b <= c
  BENCH( vec2_clamp, "vec2 clamp", V2, clamp( v2a[i], v2b[i], v2c[i] ), 3 * sizeof( V2 ) );

  BENCH( vec3_add, "vec3 a+b", V3, v3a[i] + v3b[i], 2 * sizeof( V3 ) );
  BENCH( vec3_scale, "vec3 a*s", V3, v3a[i] * s[i], sizeof( V3 ) + sizeof( S ) );
  BENCH( vec3_div, "vec3 a/b", V3, v3a[i] / v3c[i], 2 * sizeof( V3 ) );
  BENCH( vec3_dot, "vec3 dot", S, dot( v3a[i], v3b[i] ), 2 * sizeof( V3 ) );
  BENCH( vec3_cross, "vec3 cross", V3, cross( v3a[i], v3b[i] ), 2 * sizeof( V3 ) );
  BENCH( vec3_len, "vec3 len", S, len( v3a[i] ), sizeof( V3 ) );
  BENCH( vec3_norm, "vec3 norm", V3, norm( v3c[i] ), sizeof( V3 ) );
  BENCH( vec3_clamp, "vec3 clamp", V3, clamp( v3a[i], v3b[i], v3c[i] ), 3 * sizeof( V3 ) );

  BENCH( vec4_add, "vec4 a+b", V4, v4a[i] + v4b[i], 2 * sizeof( V4 ) );
  BENCH( vec4_scale, "vec4 a*s", V4, v4a[i] * s[i], sizeof( V4 ) + sizeof( S ) );
  BENCH( vec4_div, "vec4 a/b", V4, v4a[i] / v4c[i], 2 * sizeof( V4 ) );
  BENCH( vec4_dot, "vec4 dot", S, dot( v4a[i], v4b[i] ), 2 * sizeof( V4 ) );
  BENCH( vec4_len, "vec4 len", S, len( v4a[i] ), sizeof( V4 ) );
  BENCH( vec4_norm, "vec4 norm", V4, norm( v4c[i] ), sizeof( V4 ) );
  BENCH( vec4_clamp, "vec4 clamp", V4, clamp( v4a[i], v4b[i], v4c[i] ), 3 * sizeof( V4 ) );

  BENCH( quat_mul, "quat a*b", Q, qa[i] * qb[i], 2 * sizeof( Q ) );
  BENCH( quat_norm, "quat norm", Q, norm( qa[i] ), sizeof( Q ) );
  BENCH( quat_rotate, "quat rotate", V3, rotate( v3a[i], qa[i] ), sizeof( V3 ) + sizeof( Q ) );
  BENCH( quat_rotate_fast, "quat rotate_fast", V3, rotate_fast( v3a[i], qa[i] ), sizeof( V3 ) + sizeof( Q ) );

  BENCH( mat2_add, "mat2 a+b", M2, m2a[i] + m2b[i], 2 * sizeof( M2 ) );
  BENCH( mat2_scale, "mat2 a*s", M2, m2a[i] * s[i], sizeof( M2 ) + sizeof( S ) );
  BENCH( mat2_mul, "mat2 a*b", M2, m2a[i] * m2b[i], 2 * sizeof( M2 ) );
  BENCH( mat2_mul_vec, "mat2 m*v", V2, m2a[i] * v2b[i], sizeof( M2 ) + sizeof( V2 ) );
  BENCH( mat2_vec_mul, "mat2 v*m", V2, v2b[i] * m2a[i], sizeof( V2 ) + sizeof( M2 ) );
  BENCH( mat2_transpose, "mat2 transpose", M2, transpose( m2a[i] ), sizeof( M2 ) );
  BENCH( mat2_determinant, "mat2 determinant", S, determinant( m2a[i] ), sizeof( M2 ) );
  BENCH( mat2_inverse, "mat2 inverse", M2, inverse( m2a[i] ), sizeof( M2 ) );

  BENCH( mat3_add, "mat3 a+b", M3, m3a[i] + m3b[i], 2 * sizeof( M3 ) );
  BENCH( mat3_scale, "mat3 a*s", M3, m3a[i] * s[i], sizeof( M3 ) + sizeof( S ) );
  BENCH( mat3_mul, "mat3 a*b", M3, m3a[i] * m3b[i], 2 * sizeof( M3 ) );
  BENCH( mat3_mul_vec, "mat3 m*v", V3, m3a[i] * v3b[i], sizeof( M3 ) + sizeof( V3 ) );
  BENCH( mat3_vec_mul, "mat3 v*m", V3, v3b[i] * m3a[i], sizeof( V3 ) + sizeof( M3 ) );
  BENCH( mat3_transpose, "mat3 transpose", M3, transpose( m3a[i] ), sizeof( M3 ) );
  BENCH( mat3_determinant, "mat3 determinant", S, determinant( m3a[i] ), sizeof( M3 ) );
  BENCH( mat3_inverse, "mat3 inverse", M3, inverse( m3a[i] ), sizeof( M3 ) );

  BENCH( mat4_add, "mat4 a+b", M4, m4a[i] + m4b[i], 2 * sizeof( M4 ) );
  BENCH( mat4_scale, "mat4 a*s", M4, m4a[i] * s[i], sizeof( M4 ) + sizeof( S ) );
  BENCH( mat4_mul, "mat4 a*b", M4, m4a[i] * m4b[i], 2 * sizeof( M4 ) );
  BENCH( mat4_mul_vec, "mat4 m*v", V4, m4a[i] * v4b[i], sizeof( M4 ) + sizeof( V4 ) );
  BENCH( mat4_vec_mul, "mat4 v*m", V4, v4b[i] * m4a[i], sizeof( V4 ) + sizeof( M4 ) );
  BENCH( mat4_transpose, "mat4 transpose", M4, transpose( m4a[i] ), sizeof( M4 ) );
  BENCH( mat4_determinant, "mat4 determinant", S, determinant( m4a[i] ), sizeof( M4 ) );
  BENCH( mat4_inverse, "mat4 inverse", M4, inverse( m4a[i] ), sizeof( M4 ) );
}

// The instruction sets the level uses that this CPU lacks, or 0 when it has them all.
static const char *missing_instructions() {
  cpuinfo d;
#if defined( VECMATH_HAS_SSE2 )
  if( !d.SSE2 ) {
    return "SSE2";
  }
#endif
#if defined( VECMATH_HAS_SSE4 )
  if( !d.SSE3 || !d.SSSE3 || !d.SSE41 || !d.SSE42 ) {
    return "SSE4.2";
  }
#endif
#if defined( VECMATH_HAS_AVX )
  if( !d.AVX ) {
    return "AVX";
  }
#endif
#if defined( VECMATH_HAS_AVX2 )
  if( !d.AVX2 || !d.FMA3 ) {
    return "AVX2 / FMA";
  }
#endif
#if defined( VECMATH_HAS_AVX512 )
  if( !d.AVX512F || !d.AVX512BW || !d.AVX512CD || !d.AVX512DQ || !d.AVX512VL ) {
    return "AVX-512";
  }
#endif
#if defined( VECMATH_HAS_NEON )
  if( !d.NEON ) {
    return "NEON";
  }
#endif
  return 0;
}

int main() {
  bench_prefer_perf_core();
  const char *missing = missing_instructions();
  if( missing ) {
    printf( "level\t%s\tskipped: this CPU lacks %s\n", LEVEL, missing );
    return 0;
  }
  printf( "level\t%s\n", LEVEL );
  bench_precision<fp32, vec2f, vec3f, vec4f, quatf, mat2f, mat3f, mat4f>( "float" );
  bench_precision<fp64, vec2, vec3, vec4, quat, mat2, mat3, mat4>( "double" );
  return g_checksum == 0xffffffffu ? 1 : 0; // uses the checksum; practically always 0
}
