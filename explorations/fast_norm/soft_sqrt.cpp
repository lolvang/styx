// Divider-free, correctly rounded sqrt (rsqrt + Newton-Raphson + Markstein's FMA correction),
// best case: FMA available, positive normal inputs only (no zero / inf / NaN / denormal /
// out-of-float-range handling). Checks it against sqrt and times it against sqrt alone and in
// the norm shape a / sqrt( s ).
// clang/gcc only (GCC-style asm barriers), for an AVX2 + FMA CPU: zig build fast-norm-soft-sqrt.
#if defined( __clang__ )
#pragma clang fp contract( off ) // the variants are written out op by op; keep them that way
#endif
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <immintrin.h>
#include <random>
#include <vector>

#define NOINL __attribute__( ( noinline ) )
static const int N = 1024, PASSES = 256;

static inline __m128 soft_sqrt_ps( __m128 x ) {
  __m128 y = _mm_rsqrt_ps( x );                    // 1 / sqrt( x ), 12 bits
  __m128 h = _mm_mul_ps( y, _mm_set1_ps( 0.5f ) ); // 1 / ( 2 sqrt( x ) )
  __m128 g = _mm_mul_ps( x, y );                   // sqrt( x )
  __m128 r = _mm_fnmadd_ps( g, h, _mm_set1_ps( 0.5f ) );
  g        = _mm_fmadd_ps( g, r, g ); // 24 bits
  h        = _mm_fmadd_ps( h, r, h );
  __m128 e = _mm_fnmadd_ps( g, g, x ); // x - g^2, exact
  return _mm_fmadd_ps( e, h, g );      // correctly rounded (Markstein)
}

static inline __m256d soft_sqrt_pd( __m256d x ) {
  __m256d y = _mm256_cvtps_pd( _mm_rsqrt_ps( _mm256_cvtpd_ps( x ) ) );
  __m256d h = _mm256_mul_pd( y, _mm256_set1_pd( 0.5 ) );
  __m256d g = _mm256_mul_pd( x, y );
  for( int i = 0; i < 3; ++i ) { // 12 -> 24 -> 48 -> full
    __m256d r = _mm256_fnmadd_pd( g, h, _mm256_set1_pd( 0.5 ) );
    g         = _mm256_fmadd_pd( g, r, g );
    h         = _mm256_fmadd_pd( h, r, h );
  }
  __m256d e = _mm256_fnmadd_pd( g, g, x );
  return _mm256_fmadd_pd( e, h, g );
}

template <class T, class F> NOINL double thr( const T *in, T *out, F f ) {
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int p = 0; p < PASSES; ++p ) {
#pragma clang loop vectorize( disable ) interleave( disable )
      for( int i = 0; i < N; ++i ) out[i] = f( in[i] );
      asm volatile( "" ::: "memory" );
    }
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}
template <class T, class F> NOINL double lat( T x, F f ) {
  double best = 1e300;
  for( int rep = 0; rep < 15; ++rep ) {
    auto t0 = std::chrono::steady_clock::now();
    for( int i = 0; i < N * PASSES; ++i ) x = f( x );
    asm volatile( "" ::"x"( x ) );
    double ns =
      std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count();
    best = ns / ( N * PASSES ) < best ? ns / ( N * PASSES ) : best;
  }
  return best;
}

int main() {
  // float: every float in [1, 4) (rsqrt's table repeats with the exponent's parity), plus random
  // normal floats
  long bad_f = 0, n_f = 0;
  for( uint32_t b = 0x3f800000u; b < 0x40800000u; b += 4 ) {
    float v[4];
    for( int k = 0; k < 4; ++k ) {
      uint32_t bb = b + k;
      std::memcpy( &v[k], &bb, 4 );
    }
    __m128 x = _mm_loadu_ps( v ), s = soft_sqrt_ps( x ), t = _mm_sqrt_ps( x );
    bad_f += __builtin_popcount( _mm_movemask_ps( _mm_cmpneq_ps( s, t ) ) );
    n_f += 4;
  }
  std::mt19937_64 rng( 9 );
  for( int i = 0; i < 4000000; ++i ) {
    float v[4];
    for( int k = 0; k < 4; ++k ) {
      uint32_t bb = 0x00800000u + uint32_t( rng() % ( 0x7f000000u - 0x00800000u ) );
      std::memcpy( &v[k], &bb, 4 );
    }
    __m128 x = _mm_loadu_ps( v );
    bad_f +=
      __builtin_popcount( _mm_movemask_ps( _mm_cmpneq_ps( soft_sqrt_ps( x ), _mm_sqrt_ps( x ) ) ) );
    n_f += 4;
  }
  // double: random doubles within float range (the rsqrt seed's range)
  long                                   bad_d = 0, n_d = 0;
  std::uniform_real_distribution<double> m( 1, 2 );
  std::uniform_int_distribution<int>     ex( -120, 120 );
  for( int i = 0; i < 4000000; ++i ) {
    __m256d x =
      _mm256_setr_pd( std::ldexp( m( rng ), ex( rng ) ), std::ldexp( m( rng ), ex( rng ) ),
                      std::ldexp( m( rng ), ex( rng ) ), std::ldexp( m( rng ), ex( rng ) ) );
    bad_d += __builtin_popcount(
      _mm256_movemask_pd( _mm256_cmp_pd( soft_sqrt_pd( x ), _mm256_sqrt_pd( x ), _CMP_NEQ_OQ ) ) );
    n_d += 4;
  }
  std::printf( "differing from sqrt: float %ld of %ld, double %ld of %ld\n", bad_f, n_f, bad_d, n_d );

  std::vector<__m128>  f4( N, _mm_set1_ps( 1.7f ) ), o4( N );
  std::vector<__m256d> d4( N, _mm256_set1_pd( 1.7 ) ), od( N );
  auto                 hw_f  = []( __m128 x ) { return _mm_sqrt_ps( x ); };
  auto                 sw_f  = []( __m128 x ) { return soft_sqrt_ps( x ); };
  auto                 hwn_f = []( __m128 x ) { return _mm_div_ps( x, _mm_sqrt_ps( x ) ); };
  auto                 swn_f = []( __m128 x ) { return _mm_div_ps( x, soft_sqrt_ps( x ) ); };
  auto                 hw_d  = []( __m256d x ) { return _mm256_sqrt_pd( x ); };
  auto                 sw_d  = []( __m256d x ) { return soft_sqrt_pd( x ); };
  auto                 hwn_d = []( __m256d x ) { return _mm256_div_pd( x, _mm256_sqrt_pd( x ) ); };
  auto                 swn_d = []( __m256d x ) { return _mm256_div_pd( x, soft_sqrt_pd( x ) ); };
  std::printf( "float  thr/lat ns: sqrt hw %.2f/%.2f sw %.2f/%.2f | norm hw %.2f/%.2f sw "
               "%.2f/%.2f\n",
               thr( f4.data(), o4.data(), hw_f ), lat( _mm_set1_ps( 1.7f ), hw_f ),
               thr( f4.data(), o4.data(), sw_f ), lat( _mm_set1_ps( 1.7f ), sw_f ),
               thr( f4.data(), o4.data(), hwn_f ), lat( _mm_set1_ps( 1.7f ), hwn_f ),
               thr( f4.data(), o4.data(), swn_f ), lat( _mm_set1_ps( 1.7f ), swn_f ) );
  std::printf( "double thr/lat ns: sqrt hw %.2f/%.2f sw %.2f/%.2f | norm hw %.2f/%.2f sw "
               "%.2f/%.2f\n",
               thr( d4.data(), od.data(), hw_d ), lat( _mm256_set1_pd( 1.7 ), hw_d ),
               thr( d4.data(), od.data(), sw_d ), lat( _mm256_set1_pd( 1.7 ), sw_d ),
               thr( d4.data(), od.data(), hwn_d ), lat( _mm256_set1_pd( 1.7 ), hwn_d ),
               thr( d4.data(), od.data(), swn_d ), lat( _mm256_set1_pd( 1.7 ), swn_d ) );
}
