// Times mat4f a + b, a * b and transpose with the three arrays (a, b, out) at chosen offsets from a
// 64-byte boundary, in the bench's single mode (a compiler barrier after each operation), 64
// matrices per array (in L1), fastest of 15 runs. Build it for the v4 level (zig build
// mat4f-avx-align). mat4f is 64-byte aligned since this measurement; the offsets other than 0 put
// matrices where the type no longer allows them, through casts, to show what the alignment
// saves (the code's loads and stores are unaligned ones, so they still work).
#define NOMINMAX
#include "../../src/styx.h"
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
using styx::mat4f;
const int N = 64; // 4 KB per array, in L1

// clang-format off
#define LOOP( NAME, EXPR )                                                                         \
  NOINLINE void NAME( const mat4f *a, const mat4f *b, mat4f *out ) {                               \
    ( void )b; /* transpose reads only a */                                                        \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      for( int k = 0; k < 4; ++k ) {                                                               \
        out[i + k] = EXPR;                                                                         \
        SEPARATE();                                                                                \
      }                                                                                            \
    }                                                                                              \
  }
LOOP( add, a[i + k] + b[i + k] )
LOOP( mul, a[i + k] * b[i + k] )
LOOP( tra, styx::transpose( a[i + k] ) )
// clang-format on
typedef void ( *fn )( const mat4f *, const mat4f *, mat4f * );

static double time( fn f, const mat4f *a, const mat4f *b, mat4f *out ) {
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

static unsigned char buf[3][N * 64 + 128];

int main() {
  // a, b and out offsets; 32 48 0 and 32 32 32 are where the bench's buffers landed with clang and
  // MSVC before mat4f was aligned.
  // clang-format off
  int cases[][3] = {
    {  0,  0,  0 },
    { 32, 48,  0 },
    { 32, 32, 32 },
    { 16, 16, 16 },
    {  0,  0, 32 },
    { 32, 32,  0 }
  };
  // clang-format on
  printf( "offsets a b out   a+b    a*b    transpose  (ns, single mode)\n" );
  for( int c = 0; c < 6; ++c ) {
    mat4f *p[3];
    for( int j = 0; j < 3; ++j ) {
      size_t base = ( 64 - (size_t)buf[j] % 64 ) % 64 + cases[c][j];
      p[j]        = (mat4f *)( buf[j] + base );
    }
    for( int i = 0; i < N; ++i ) {
      p[0][i] = mat4f( 1.f + i, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 );
      p[1][i] = mat4f( 0.5f, 1, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1.f + i );
    }
    printf(
      "        %2d %2d %2d   %.2f   %.2f   %.2f\n", cases[c][0], cases[c][1], cases[c][2],
      time( add, p[0], p[1], p[2] ), time( mul, p[0], p[1], p[2] ), time( tra, p[0], p[1], p[2] )
    );
  }
  return 0;
}
