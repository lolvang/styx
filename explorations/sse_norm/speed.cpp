// Three ways to compute a float vec4 norm, timed in one executable:
//   dpps:     a / sqrt( _mm_dp_ps( a, a, 0xff ) )                (the old sse4 code)
//   sqrt_ps:  dot sum, sqrt_ps, broadcast, divide               (the old sse2 code)
//   sqrt_ss:  dot sum, sqrt_ss, broadcast, divide               (both paths now)
// All three give the same bits. Each loop is there twice (copy 1 and 2) and the whole set runs
// twice, so a time that moves between copies or runs shows up as such.
//
// The loops look like the bench's single mode: 512 unit vectors (8 KB in, 8 KB out, in L1),
// four norms per iteration with a compiler barrier between them, fastest of 15 runs.
#include <chrono>
#include <cstdio>
#include <immintrin.h>
#include <random>
#include <vector>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define SEPARATE() _ReadWriteBarrier()
#define NOINLINE __declspec( noinline )
#else
#define SEPARATE() __asm__ __volatile__( "" ::: "memory" )
#define NOINLINE __attribute__( ( noinline ) )
#endif

static inline __m128 norm_dpps( __m128 a ) {
  return _mm_div_ps( a, _mm_sqrt_ps( _mm_dp_ps( a, a, 0xff ) ) );
}
static inline __m128 dot_sum( __m128 a ) {
  __m128 p = _mm_mul_ps( a, a );                    // [ p0 p1 p2 p3 ]
  __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) ); // [ p0+p1 .. p2+p3 .. ]
  return _mm_add_ss( s, _mm_movehl_ps( s, s ) );    // [ s .. .. .. ]
}
static inline __m128 norm_sqrt_ps( __m128 a ) {
  __m128 l = _mm_sqrt_ps( dot_sum( a ) );
  return _mm_div_ps( a, _mm_shuffle_ps( l, l, 0 ) );
}
static inline __m128 norm_sqrt_ss( __m128 a ) {
  __m128 l = _mm_sqrt_ss( dot_sum( a ) );
  return _mm_div_ps( a, _mm_shuffle_ps( l, l, 0 ) );
}

const int N = 512;
// clang-format off
#define LOOP( NAME, F )                                                                            \
  NOINLINE void NAME( const __m128 *in, __m128 *out ) {                                            \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      out[i] = F( in[i] );                                                                         \
      SEPARATE();                                                                                  \
      out[i + 1] = F( in[i + 1] );                                                                 \
      SEPARATE();                                                                                  \
      out[i + 2] = F( in[i + 2] );                                                                 \
      SEPARATE();                                                                                  \
      out[i + 3] = F( in[i + 3] );                                                                 \
      SEPARATE();                                                                                  \
    }                                                                                              \
  }
LOOP( kit_dpps_1, norm_dpps )
LOOP( kit_sqrt_ps_1, norm_sqrt_ps )
LOOP( kit_sqrt_ss_1, norm_sqrt_ss )
LOOP( kit_dpps_2, norm_dpps )
LOOP( kit_sqrt_ps_2, norm_sqrt_ps )
LOOP( kit_sqrt_ss_2, norm_sqrt_ss )
// clang-format on

typedef void ( *loop_fn )( const __m128 *, __m128 * );

static double ns_per_norm( loop_fn f, const __m128 *in, __m128 *out ) {
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < 2000; ++k ) {
      f( in, out );
    }
    std::chrono::duration<double, std::nano> t  = std::chrono::steady_clock::now() - t0;
    double                                   ns = t.count() / ( 2000.0 * N );
    best                                        = ns < best ? ns : best;
  }
  return best;
}

int main() {
  std::vector<__m128>                   in( N ), out( N );
  std::mt19937                          rng( 12345 );
  std::uniform_real_distribution<float> any( -1.f, 1.f );
  for( int i = 0; i < N; ++i ) {
    in[i] = norm_dpps( _mm_setr_ps( any( rng ), any( rng ), any( rng ), any( rng ) ) );
  }
  const char *names[] = { "dpps    1", "sqrt_ps 1", "sqrt_ss 1",
                          "dpps    2", "sqrt_ps 2", "sqrt_ss 2" };
  loop_fn     loops[] = { kit_dpps_1, kit_sqrt_ps_1, kit_sqrt_ss_1,
                          kit_dpps_2, kit_sqrt_ps_2, kit_sqrt_ss_2 };
  std::printf( "ns per norm      run 1  run 2\n" );
  double t[2][6];
  for( int run = 0; run < 2; ++run ) {
    for( int j = 0; j < 6; ++j ) {
      t[run][j] = ns_per_norm( loops[j], in.data(), out.data() );
    }
  }
  for( int j = 0; j < 6; ++j ) {
    std::printf( "%s       %.3f  %.3f\n", names[j], t[0][j], t[1][j] );
  }
  float x[4];
  _mm_storeu_ps( x, out[5] );
  return x[0] > 2.f; // uses the results
}
