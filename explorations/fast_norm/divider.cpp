// Throughput (independent iterations over 1024 inputs) and latency (dependent chain) of the
// divider instructions, in ns.
// For an AVX2 + FMA CPU: python zig.py explore fast-norm-divider, or msvc.py explore fast-norm-divider (MSVC).
#if defined( __clang__ )
#pragma clang fp contract( off ) // the variants are written out op by op; keep them that way
#endif
#include <chrono>
#include <cstdio>
#include <immintrin.h>
#include <vector>

#include "../compiler.h"

static const int N = 1024, PASSES = 256;

template <class T, class F> NOINL double kit_thr( const T *in, T *out, F f ) {
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int p = 0; p < PASSES; ++p ) {
      NO_VECTORIZE
      for( int i = 0; i < N; ++i ) {
        out[i] = f( in[i] );
      }
      MEMORY_BARRIER();
    }
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}

template <class T, class F> NOINL double kit_lat( T start, F f ) {
  T x = start; // a local: MSVC keeps an __m128 / __m256d parameter in memory (passed by reference)
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int i = 0; i < N * PASSES; ++i ) {
      x = f( x );
    }
    keep_value( x );
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}

int main() {
  std::vector<__m128>  f4( N, _mm_set1_ps( 1.7f ) ), o4( N );
  std::vector<__m256d> d4( N, _mm256_set1_pd( 1.7 ) ), od( N );
  // latency chains keep the value near 1 so it never under- or overflows
  auto sqrtss  = []( __m128 x ) { return _mm_sqrt_ss( x ); };
  auto sqrtps  = []( __m128 x ) { return _mm_sqrt_ps( x ); };
  auto divps   = []( __m128 x ) { return _mm_div_ps( x, _mm_set1_ps( 1.0000001f ) ); };
  auto sqdiv   = []( __m128 x ) { return _mm_div_ps( x, _mm_sqrt_ps( x ) ); };
  auto rsqrtps = []( __m128 x ) { return _mm_rsqrt_ps( x ); };
  auto mulps   = []( __m128 x ) { return _mm_mul_ps( x, _mm_set1_ps( 1.0000001f ) ); };
  auto sqrtpd  = []( __m256d x ) { return _mm256_sqrt_pd( x ); };
  auto divpd   = []( __m256d x ) { return _mm256_div_pd( x, _mm256_set1_pd( 1.0000000001 ) ); };
  auto sqdivd  = []( __m256d x ) { return _mm256_div_pd( x, _mm256_sqrt_pd( x ) ); };
  auto sqrtpdx = []( __m256d x ) { // two 128-bit halves
    __m128d lo = _mm_sqrt_pd( _mm256_castpd256_pd128( x ) ),
            hi = _mm_sqrt_pd( _mm256_extractf128_pd( x, 1 ) );
    return _mm256_insertf128_pd( _mm256_castpd128_pd256( lo ), hi, 1 );
  };
  std::printf(
    "float  thr/lat ns: sqrtss %.2f/%.2f  sqrtps %.2f/%.2f  divps %.2f/%.2f  sqrt+div "
    "%.2f/%.2f  rsqrtps %.2f/%.2f  mulps %.2f/%.2f\n",
    kit_thr( f4.data(), o4.data(), sqrtss ), kit_lat( _mm_set1_ps( 1.7f ), sqrtss ),
    kit_thr( f4.data(), o4.data(), sqrtps ), kit_lat( _mm_set1_ps( 1.7f ), sqrtps ),
    kit_thr( f4.data(), o4.data(), divps ), kit_lat( _mm_set1_ps( 1.7f ), divps ),
    kit_thr( f4.data(), o4.data(), sqdiv ), kit_lat( _mm_set1_ps( 1.7f ), sqdiv ),
    kit_thr( f4.data(), o4.data(), rsqrtps ), kit_lat( _mm_set1_ps( 1.7f ), rsqrtps ),
    kit_thr( f4.data(), o4.data(), mulps ), kit_lat( _mm_set1_ps( 1.7f ), mulps )
  );
  std::printf(
    "double thr/lat ns: sqrtpd ymm %.2f/%.2f  2x128 %.2f/%.2f  divpd ymm %.2f/%.2f  "
    "sqrt+div %.2f/%.2f\n",
    kit_thr( d4.data(), od.data(), sqrtpd ), kit_lat( _mm256_set1_pd( 1.7 ), sqrtpd ),
    kit_thr( d4.data(), od.data(), sqrtpdx ), kit_lat( _mm256_set1_pd( 1.7 ), sqrtpdx ),
    kit_thr( d4.data(), od.data(), divpd ), kit_lat( _mm256_set1_pd( 1.7 ), divpd ),
    kit_thr( d4.data(), od.data(), sqdivd ), kit_lat( _mm256_set1_pd( 1.7 ), sqdivd )
  );
}
