// Time of mat2 (double) a + b per matrix for the two loop shapes: the scalar build's (per row an
// xmm add, an xmm store of x y and a store of zeros for z w) and the avx paths' whole-row ymm add.
// With 64 matrices the data stays in L1; with 1024 (the size benchmarks/simd_paths uses) the three
// buffers are 192 KB and both shapes wait on L2 bandwidth.
//
// Built for x86_64_v3 by zig build mat2-add-l1 (clang loop pragmas keep the loops as written).
#include <chrono>
#include <cstdio>
#include <immintrin.h>

// Keeps the loop that follows as written: no vectorisation across matrices, no unrolling.
#define AS_WRITTEN _Pragma( "clang loop vectorize(disable) interleave(disable) unroll(disable)" )

struct alignas( 32 ) M2 {
  __m256d r[2];
};

__attribute__( ( noinline ) ) void halves( const M2 *a, const M2 *b, M2 *o, int n ) {
  AS_WRITTEN
  for( int i = 0; i < n; ++i ) {
    for( int k = 0; k < 2; ++k ) {
      __m128d s = _mm_add_pd( _mm256_castpd256_pd128( a[i].r[k] ),
                              _mm256_castpd256_pd128( b[i].r[k] ) ); // [ x y ]
      _mm_store_pd( (double *)&o[i].r[k], s );
      _mm_store_pd( (double *)&o[i].r[k] + 2, _mm_setzero_pd() ); // [ 0 0 ]
    }
  }
}

__attribute__( ( noinline ) ) void rows( const M2 *a, const M2 *b, M2 *o, int n ) {
  AS_WRITTEN
  for( int i = 0; i < n; ++i ) {
    o[i].r[0] = _mm256_add_pd( a[i].r[0], b[i].r[0] ); // [ x y 0 0 ]
    o[i].r[1] = _mm256_add_pd( a[i].r[1], b[i].r[1] );
  }
}

template <class F> static double time( F f, const M2 *a, const M2 *b, M2 *o, int n ) {
  double best = 1e300;
  long   reps = 4000000 / n;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( long p = 0; p < reps; ++p ) {
      f( a, b, o, n );
      __asm__ __volatile__( "" ::: "memory" );
    }
    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / ( double( reps ) * n );
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

static M2 a[1024], b[1024], o[1024];

int main() {
  for( int i = 0; i < 1024; ++i ) {
    for( int k = 0; k < 2; ++k ) {
      a[i].r[k] = _mm256_setr_pd( i * 0.5, k + 1.0, 0, 0 );
      b[i].r[k] = _mm256_setr_pd( k - 2.0, i * 0.25, 0, 0 );
    }
  }
  const int sizes[] = { 64, 1024 };
  for( int n : sizes ) {
    std::printf( "%4d matrices: xmm add + zero stores %.3f ns, whole-row ymm add %.3f ns\n", n,
                 time( halves, a, b, o, n ), time( rows, a, b, o, n ) );
  }
  return 0;
}
