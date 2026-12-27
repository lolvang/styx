// Checks the avx / avx2 path's dot( vec3 ) and len_sqr( vec3 ) against the scalar formula
// ( ax bx + ay by ) + az bz, bit for bit (NaN matches NaN, the sign of zero must match), and
// counts how often the old version (256-bit hadds, ( p0 + p1 ) + ( p2 + 0 )) differed from it.
// With VECMATH_HAS_FMA (v3) the first pair is fused as the library writes it since 2026-12-04,
// fmadd( ax, bx, ay by ) + az bz; the old version is still compared with the plain formula.
//
// Build it with -DVECMATH_V3 or -DVECMATH_AVX (python build.py explore avx-vec3-dot-exact does both).
// Inputs: 4 000 000 random pairs, elements in [-100, 100] scaled by 2^-500 .. 2^500, with zeros
// of both signs, infinities, NaN, a denormal and a large value mixed in.
// Contraction to FMA is off: clang would fuse a * b + c in the scalar formula on an FMA CPU and
// compare the compiler instead of the method. MSVC doesn't contract by default. The fused
// formula uses std::fma.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#if !defined( VECMATH_HAS_AVX )
#error "build with VECMATH_AVX or a higher CPU level"
#endif
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

#if defined( VECMATH_HAS_AVX2 )
static const char *double_path = "avx2";
#else
static const char *double_path = "avx";
#endif

// The version before this change.
static double old_dot( const styx::vec3 &a, const styx::vec3 &b ) {
  __m256d ab = _mm256_mul_pd( a.s, b.s );
  __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 );
  ab         = _mm256_hadd_pd( ab, t );
  t          = _mm256_hadd_pd( ab, ab );
  return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
}

// a * b + c as the library computes it: fused (one rounding) with VECMATH_HAS_FMA, at v3 and v4.
static double mul_add( double a, double b, double c ) {
#if defined( VECMATH_HAS_FMA )
  return std::fma( a, b, c );
#else
  return a * b + c;
#endif
}

static bool same_bits( double a, double b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

int main() {
  const int                              count = 4000000;
  const double                           inf   = std::numeric_limits<double>::infinity();
  const double                           nan   = std::numeric_limits<double>::quiet_NaN();
  std::mt19937_64                        rng( 3 );
  std::uniform_real_distribution<double> u( -100, 100 );
  std::uniform_int_distribution<int>     e( -500, 500 );
  const double                           special[] = { 0.0, -0.0, inf, -inf, nan, 1e-310, 1e300 };
  long                                   bad_dot = 0, bad_sqr = 0, old_diff = 0;
  for( int n = 0; n < count; ++n ) {
    double a[3], b[3];
    for( int i = 0; i < 3; ++i ) {
      a[i] = std::ldexp( u( rng ), e( rng ) );
      b[i] = std::ldexp( u( rng ), e( rng ) );
    }
    if( n % 3 == 0 ) {
      a[n % 3] = special[( n / 3 ) % 7];
    }
    if( n % 5 == 0 ) {
      b[( n / 5 ) % 3] = special[( n / 5 ) % 7];
    }
    if( n % 11 == 0 ) { // all products -0: the scalar sum is -0, the old one +0 ( -0 + ( -0 + 0 ) )
      for( int i = 0; i < 3; ++i ) {
        a[i] = -0.0;
        b[i] = u( rng ) + 101;
      }
    }
    styx::vec3 va( a[0], a[1], a[2] ), vb( b[0], b[1], b[2] );
    double     scalar = mul_add( a[0], b[0], a[1] * b[1] ) + a[2] * b[2];
    double     square = mul_add( a[0], a[0], a[1] * a[1] ) + a[2] * a[2];
    double     plain  = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    bad_dot += !same_bits( styx::dot( va, vb ), scalar );
    bad_sqr += !same_bits( styx::len_sqr( va ), square );
    old_diff += !same_bits( old_dot( va, vb ), plain );
  }
  std::printf(
    "double path %s: dot differing from the scalar formula %ld, len_sqr %ld (of %d); "
    "the old dot differed in %ld\n",
    double_path, bad_dot, bad_sqr, count, old_diff
  );
  return bad_dot != 0 || bad_sqr != 0;
}
