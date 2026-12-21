// Times mat4 (double) a + b, a * b and transpose with the three arrays (a, b, out) at chosen
// offsets from a 64-byte boundary, in the bench's single mode (a compiler barrier after each
// operation), 64 matrices per array (in L1), fastest of 15 runs. Build it for the v4 level (zig
// build mat4-align). mat4 is 64-byte aligned since this measurement; offset 32 puts matrices where
// the type no longer allows them, through casts, to show what the alignment saves. That works only
// at v3, whose code reads rows with aligned 32-byte loads: the v4 code loads and stores whole
// matrices with aligned 64-byte zmm moves, which fault at offset 32 with clang (MSVC emits
// unaligned moves), so v4 leaves those cases out. Offsets that are not a multiple of 32 crash at
// both levels. Release builds only: a debug build stops at the first misaligned matrix (styx's
// alignment check).
#define NOMINMAX
#include "../../src/styx.h"

using styx::usize;
#include <chrono>
#include <cstdio>
#include <cstring>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define SEPARATE() _ReadWriteBarrier()
#define NOINLINE __declspec( noinline )
#else
#define SEPARATE() __asm__ __volatile__( "" ::: "memory" )
#define NOINLINE __attribute__( ( noinline ) )
#endif
using styx::mat4;
const int N = 64; // 8 KB per array, in L1

// clang-format off
#define LOOP( NAME, EXPR )                                                                         \
  NOINLINE void NAME( const mat4 *a, const mat4 *b, mat4 *out ) {                                  \
    ( void )b; /* transpose reads only a */                                                        \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      for( int k = 0; k < 4; ++k ) {                                                               \
        out[i + k] = EXPR;                                                                         \
        SEPARATE();                                                                                \
      }                                                                                            \
    }                                                                                              \
  }
LOOP( kit_add, a[i + k] + b[i + k] )
LOOP( kit_mul, a[i + k] * b[i + k] )
LOOP( kit_tra, styx::transpose( a[i + k] ) )
// clang-format on
typedef void ( *fn )( const mat4 *, const mat4 *, mat4 * );

static double time( fn f, const mat4 *a, const mat4 *b, mat4 *out ) {
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < 20000; ++k ) {
      f( a, b, out );
    }
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count() /
      ( 20000.0 * N );
    best = ns < best ? ns : best;
  }
  return best;
}

static unsigned char buf[3][N * 128 + 128];

int main() {
  // a, b and out offsets.
  // clang-format off
  int cases[][3] = {
    {  0,  0,  0 },
    { 32, 32, 32 },
    {  0,  0, 32 },
    { 32, 32,  0 },
    { 32,  0,  0 },
    {  0, 32,  0 }
  };
  // clang-format on
  printf( "offsets a b out   a+b    a*b    transpose  (ns, single mode)\n" );
  for( int c = 0; c < 6; ++c ) {
#if defined( VECMATH_HAS_AVX512 )
    if( cases[c][0] != 0 || cases[c][1] != 0 || cases[c][2] != 0 ) {
      printf(
        "        %2d %2d %2d   n/a: the v4 code needs mat4's 64-byte alignment\n", cases[c][0],
        cases[c][1], cases[c][2]
      );
      continue;
    }
#endif
    mat4 *p[3];
    for( int j = 0; j < 3; ++j ) {
      usize base = ( 64 - (usize)buf[j] % 64 ) % 64 + cases[c][j];
      p[j]       = (mat4 *)( buf[j] + base );
    }
    for( int i = 0; i < N; ++i ) {
      p[0][i] = mat4( 1.0 + i, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 );
      p[1][i] = mat4( 0.5, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1.0 + i );
    }
    printf(
      "        %2d %2d %2d   %.2f   %.2f   %.2f\n", cases[c][0], cases[c][1], cases[c][2],
      time( kit_add, p[0], p[1], p[2] ), time( kit_mul, p[0], p[1], p[2] ),
      time( kit_tra, p[0], p[1], p[2] )
    );
  }
  return 0;
}
