// Times the library's mat4 and mat4f inverse against the shortened versions of variants.h, in
// three modes, over 128 matrices in L1:
//   batch:    one inverse per iteration, so the compiler may overlap them
//   single:   four per iteration with a compiler barrier between them, as benchmarks/simd_paths
//   chained:  each inverse takes the previous one's result, so the time is the latency
// Each time is the fastest of 15 samples, and the whole set runs twice. See README.md.
#include "../compiler.h"
#include "variants.h"
#include <chrono>
#include <cstdio>
#include <random>

using styx::mat4;
using styx::mat4f;

const int N      = 128;
const int PASSES = 2000;

// clang-format off
#define LOOPS( NAME, T, F )                                                                        \
  NOINL void kit_batch_##NAME( const T *a, T *out ) {                                                  \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = F( a[i] );                                                                          \
    }                                                                                              \
  }                                                                                                \
  NOINL void kit_single_##NAME( const T *a, T *out ) {                                                 \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      out[i] = F( a[i] );                                                                          \
      MEMORY_BARRIER();                                                                            \
      out[i + 1] = F( a[i + 1] );                                                                  \
      MEMORY_BARRIER();                                                                            \
      out[i + 2] = F( a[i + 2] );                                                                  \
      MEMORY_BARRIER();                                                                            \
      out[i + 3] = F( a[i + 3] );                                                                  \
      MEMORY_BARRIER();                                                                            \
    }                                                                                              \
  }                                                                                                \
  NOINL void kit_chained_##NAME( const T *a, T *out ) {                                                \
    T x = a[0];                                                                                    \
    for( int i = 0; i < N; ++i ) {                                                                 \
      x = F( x );                                                                                  \
    }                                                                                              \
    out[0] = x;                                                                                    \
  }
LOOPS( d_lib, mat4, styx::inverse )
LOOPS( f_lib, mat4f, styx::inverse )
#if defined( VECMATH_HAS_AVX2 )
LOOPS( d_ymm, mat4, path::inverse_ymm )
#endif
#if defined( VECMATH_HAS_AVX ) && !defined( VECMATH_HAS_AVX2 )
LOOPS( d_avp, mat4, path::inverse_avx_d<false> )
LOOPS( d_avb, mat4, path::inverse_avx_d<true> )
#endif
#if defined( VECMATH_HAS_SSE2 ) && !defined( VECMATH_HAS_AVX )
LOOPS( d_sse, mat4, path::inverse_sse_d<false> )
LOOPS( d_s2d, mat4, path::inverse_sse_d<true> )
#endif
#if defined( VECMATH_HAS_AVX512 )
LOOPS( f_zmm, mat4f, path::inverse_zmm_f )
#endif
#if defined( VECMATH_HAS_SSE2 )
LOOPS( f_xmm, mat4f, path::inverse_xmm_f<false> )
LOOPS( f_pck, mat4f, path::inverse_xmm_f<true> )
#endif
// clang-format on

template <class T> static double ns_per_op( void ( *f )( const T *, T * ), const T *a, T *out ) {
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < PASSES; ++k ) {
      f( a, out );
    }
    std::chrono::duration<double, std::nano> t  = std::chrono::steady_clock::now() - t0;
    double                                   ns = t.count() / ( double( PASSES ) * N );
    best                                        = ns < best ? ns : best;
  }
  return best;
}

template <class T> struct variant {
  const char *name;
  void ( *f[3] )( const T *, T * ); // batch, single, chained
};

template <class T>
static void run( const char *type, const variant<T> *v, int count, const T *in, T *out ) {
  double t[2][3][4];
  for( int run = 0; run < 2; ++run ) {
    for( int mode = 0; mode < 3; ++mode ) {
      for( int j = 0; j < count; ++j ) {
        t[run][mode][j] = ns_per_op( v[j].f[mode], in, out );
      }
    }
  }
  std::printf( "\n%s inverse\n\n", type );
  std::printf( "| variant | batch | single | chained |\n|---|---:|---:|---:|\n" );
  for( int j = 0; j < count; ++j ) {
    std::printf( "| %s |", v[j].name );
    for( int mode = 0; mode < 3; ++mode ) {
      std::printf( " %.2f / %.2f |", t[0][mode][j], t[1][mode][j] );
    }
    std::printf( "\n" );
  }
}

static mat4  in_d[N], out_d[N];
static mat4f in_f[N], out_f[N];

int main() {
  // Diagonally dominant, so a chain of inverses stays finite: it alternates between M and M^-1.
  std::mt19937                           rng( 12345 );
  std::uniform_real_distribution<double> any( -1.0, 1.0 );
  for( int i = 0; i < N; ++i ) {
    double x[16];
    for( int k = 0; k < 16; ++k ) {
      x[k] = any( rng ) + ( k % 5 == 0 ? 4.0 : 0.0 );
    }
    // clang-format off
    in_d[i] = mat4(
      x[0],  x[1],  x[2],  x[3],
      x[4],  x[5],  x[6],  x[7],
      x[8],  x[9],  x[10], x[11],
      x[12], x[13], x[14], x[15]
    );
    in_f[i] = mat4f(
      float( x[0] ),  float( x[1] ),  float( x[2] ),  float( x[3] ),
      float( x[4] ),  float( x[5] ),  float( x[6] ),  float( x[7] ),
      float( x[8] ),  float( x[9] ),  float( x[10] ), float( x[11] ),
      float( x[12] ), float( x[13] ), float( x[14] ), float( x[15] )
    );
    // clang-format on
  }

  std::printf(
    "level %s. ns per inverse, fastest of 15 samples, run 1 / run 2; lower is better. batch and\n"
    "single: throughput of independent inverses; chained: latency, each inverse waits for the "
    "last.\n",
    path::level_name()
  );
  variant<mat4> d[3] = { { "library", { kit_batch_d_lib, kit_single_d_lib, kit_chained_d_lib } } };
  int           nd   = 1;
#if defined( VECMATH_HAS_AVX2 )
  d[nd++] = { "ymm, short", { kit_batch_d_ymm, kit_single_d_ymm, kit_chained_d_ymm } };
#endif
#if defined( VECMATH_HAS_AVX ) && !defined( VECMATH_HAS_AVX2 )
  d[nd++] = { "avx, short", { kit_batch_d_avp, kit_single_d_avp, kit_chained_d_avp } };
  d[nd++] = { "avx, short bcast", { kit_batch_d_avb, kit_single_d_avb, kit_chained_d_avb } };
#endif
#if defined( VECMATH_HAS_SSE2 ) && !defined( VECMATH_HAS_AVX )
  d[nd++] = { "sse, short", { kit_batch_d_sse, kit_single_d_sse, kit_chained_d_sse } };
  d[nd++] = { "sse, short 2div", { kit_batch_d_s2d, kit_single_d_s2d, kit_chained_d_s2d } };
#endif
  variant<mat4f> f[4] = { { "library", { kit_batch_f_lib, kit_single_f_lib, kit_chained_f_lib } } };
  int            nf   = 1;
#if defined( VECMATH_HAS_AVX512 )
  f[nf++] = { "zmm, short", { kit_batch_f_zmm, kit_single_f_zmm, kit_chained_f_zmm } };
#endif
#if defined( VECMATH_HAS_SSE2 )
  f[nf++] = { "xmm, short", { kit_batch_f_xmm, kit_single_f_xmm, kit_chained_f_xmm } };
  f[nf++] = { "xmm, packed", { kit_batch_f_pck, kit_single_f_pck, kit_chained_f_pck } };
#endif
  run( "mat4 (double)", d, nd, in_d, out_d );
  run( "mat4f", f, nf, in_f, out_f );
  keep_value( out_d[0]._r[0].a[0] + out_f[0]._r[0].a[0] );
  return 0;
}
