// Times the mat4 (double) determinant and inverse variants of variants.h, plus the scalar formula
// as the compiler builds it, in the bench's two modes, over 128 matrices (16 KB, in L1):
//   batch:  one operation per iteration, so the compiler may overlap them
//   single: four per iteration with a compiler barrier between them
// The matrices are 32-byte aligned like styx's avx mat4. Each time is the fastest of 15 runs;
// the whole set runs twice, so a time that moves between runs shows up as such. See README.md.
#include "variants.h"
#include <chrono>
#include <cstdio>
#include <random>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define SEPARATE() _ReadWriteBarrier()
#define NOINLINE __declspec( noinline )
#else
#define SEPARATE() __asm__ __volatile__( "" ::: "memory" )
#define NOINLINE __attribute__( ( noinline ) )
#endif

struct alignas( 32 ) P {
  double a[16];
};

static inline double det_s( const P &m ) { return det_scalar( m.a ); }
static inline P      inv_s( const P &m ) {
  P r;
  inv_scalar( m.a, r.a );
  return r;
}

static inline M ld( const P &p ) {
  M m;
  for( int i = 0; i < 4; ++i ) {
    m.r[i] = _mm256_load_pd( p.a + 4 * i );
  }
  return m;
}

static inline P st( const M &m ) {
  P p;
  for( int i = 0; i < 4; ++i ) {
    _mm256_store_pd( p.a + 4 * i, m.r[i] );
  }
  return p;
}

static inline double det_b( const P &m ) { return det_block( ld( m ) ); }
static inline double det_2( const P &m ) { return det_x2( ld( m ) ); }
static inline double det_4( const P &m ) { return det_y( ld( m ) ); }
static inline P      inv_b( const P &m ) { return st( inv_block( ld( m ) ) ); }
static inline P      inv_2( const P &m ) { return st( inv_x2( ld( m ) ) ); }
static inline P      inv_4( const P &m ) { return st( inv_y( ld( m ) ) ); }

const int N = 128;
// clang-format off
#define LOOPS( NAME, F, T )                                                                        \
  NOINLINE void kit_batch_##NAME( const P *a, T *out ) {                                               \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = F( a[i] );                                                                          \
    }                                                                                              \
  }                                                                                                \
  NOINLINE void kit_single_##NAME( const P *a, T *out ) {                                              \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      out[i] = F( a[i] );                                                                          \
      SEPARATE();                                                                                  \
      out[i + 1] = F( a[i + 1] );                                                                  \
      SEPARATE();                                                                                  \
      out[i + 2] = F( a[i + 2] );                                                                  \
      SEPARATE();                                                                                  \
      out[i + 3] = F( a[i + 3] );                                                                  \
      SEPARATE();                                                                                  \
    }                                                                                              \
  }
LOOPS( det_s, det_s, double )
LOOPS( det_b, det_b, double )
LOOPS( det_2, det_2, double )
LOOPS( det_4, det_4, double )
LOOPS( inv_s, inv_s, P )
LOOPS( inv_b, inv_b, P )
LOOPS( inv_2, inv_2, P )
LOOPS( inv_4, inv_4, P )
// clang-format on

template <typename T> static double ns_per_op( void ( *f )( const P *, T * ), const P *a, T *out ) {
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < 2000; ++k ) {
      f( a, out );
    }
    std::chrono::duration<double, std::nano> t  = std::chrono::steady_clock::now() - t0;
    double                                   ns = t.count() / ( 2000.0 * N );
    best                                        = ns < best ? ns : best;
  }
  return best;
}

static P      in[N];
static P      out_m[N];
static double out_d[N];

int main() {
  std::mt19937                           rng( 12345 );
  std::uniform_real_distribution<double> any( -1.0, 1.0 );
  for( int i = 0; i < N; ++i ) {
    for( int k = 0; k < 16; ++k ) {
      in[i].a[k] = any( rng );
    }
  }
  const int   count                              = 4;
  const char *names[count]                       = { "scalar", "block ", "x2    ", "y     " };
  void ( *det[2][count] )( const P *, double * ) = {
    { kit_batch_det_s, kit_batch_det_b, kit_batch_det_2, kit_batch_det_4 },
    { kit_single_det_s, kit_single_det_b, kit_single_det_2, kit_single_det_4 },
  };
  void ( *inv[2][count] )( const P *, P * ) = {
    { kit_batch_inv_s, kit_batch_inv_b, kit_batch_inv_2, kit_batch_inv_4 },
    { kit_single_inv_s, kit_single_inv_b, kit_single_inv_2, kit_single_inv_4 },
  };
  double td[2][2][count], ti[2][2][count];
  for( int run = 0; run < 2; ++run ) {
    for( int mode = 0; mode < 2; ++mode ) {
      for( int j = 0; j < count; ++j ) {
        td[run][mode][j] = ns_per_op( det[mode][j], in, out_d );
        ti[run][mode][j] = ns_per_op( inv[mode][j], in, out_m );
      }
    }
  }
  std::printf(
    "ns per operation   determinant batch, single (runs 1, 2)   inverse batch, single "
    "(runs 1, 2)\n"
  );
  for( int j = 0; j < count; ++j ) {
    std::printf(
      "%s             %5.2f %5.2f   %5.2f %5.2f                %5.2f %5.2f   %5.2f %5.2f\n",
      names[j], td[0][0][j], td[1][0][j], td[0][1][j], td[1][1][j], ti[0][0][j], ti[1][0][j],
      ti[0][1][j], ti[1][1][j]
    );
  }
  return out_d[N - 1] == 12345.0 && out_m[N - 1].a[3] == 12345.0; // uses the results
}
