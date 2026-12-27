// Checks the avx / avx2 path's dot, len_sqr, len and norm of vec4 and quat against the scalar
// formulas ( ( p0 + p1 ) + p2 ) + p3, sqrt of that, and each element divided by the sqrt, bit for
// bit (NaN matches NaN, the sign of zero must match). Also counts how often the old version
// (256-bit hadds, ( p0 + p1 ) + ( p2 + p3 )) differed from the scalar dot.
// With VECMATH_HAS_FMA (v3) the first pair is fused as the library writes it since 2026-12-04,
// ( fmadd( a0, b0, a1 b1 ) + p2 ) + p3; the old version is still compared with the plain dot.
//
// Build it with -DVECMATH_V3 or -DVECMATH_AVX (python build.py explore avx-vec4-dot-exact does both).
// Inputs: 4 000 000 random pairs, elements in [-100, 100] (every odd pair scaled by 2^-500 ..
// 2^500, where one product usually dominates and the order rarely matters), with zeros
// of both signs, infinities, NaN, a denormal and a large value mixed in, and every 11th pair with
// all products -0.
// Contraction to FMA is off: clang would fuse a * b + c in the scalar formula on an FMA CPU and
// compare the compiler instead of the method. MSVC doesn't contract by default. The fused
// formulas use std::fma.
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

// The dot before this change.
static double old_dot( const __m256d &a, const __m256d &b ) {
  __m256d ab = _mm256_mul_pd( a, b );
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

struct counts {
  long dot = 0, len_sqr = 0, len = 0, norm = 0;
};

// T is vec4 or quat; a and b hold the elements in storage order (x y z w, or i j k r).
template <class T> static void check( const double a[4], const double b[4], counts &c ) {
  T      va( a[0], a[1], a[2], a[3] ), vb( b[0], b[1], b[2], b[3] );
  double dot    = ( mul_add( a[0], b[0], a[1] * b[1] ) + a[2] * b[2] ) + a[3] * b[3];
  double square = ( mul_add( a[0], a[0], a[1] * a[1] ) + a[2] * a[2] ) + a[3] * a[3];
  double l      = std::sqrt( square );
  c.dot += !same_bits( styx::dot( va, vb ), dot );
  c.len_sqr += !same_bits( styx::len_sqr( va ), square );
  c.len += !same_bits( styx::len( va ), l );
  T n = styx::norm( va );
  for( int i = 0; i < 4; ++i ) {
    c.norm += !same_bits( n.a[i], a[i] / l );
  }
}

int main() {
  const int                              count = 4000000;
  const double                           inf   = std::numeric_limits<double>::infinity();
  const double                           nan   = std::numeric_limits<double>::quiet_NaN();
  std::mt19937_64                        rng( 3 );
  std::uniform_real_distribution<double> u( -100, 100 );
  std::uniform_int_distribution<int>     e( -500, 500 );
  const double                           special[] = { 0.0, -0.0, inf, -inf, nan, 1e-310, 1e300 };
  counts                                 v4, q;
  long                                   old_diff = 0;
  for( int n = 0; n < count; ++n ) {
    double a[4], b[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = ( n & 1 ) ? std::ldexp( u( rng ), e( rng ) ) : u( rng );
      b[i] = ( n & 1 ) ? std::ldexp( u( rng ), e( rng ) ) : u( rng );
    }
    if( n % 3 == 0 ) {
      a[n % 4] = special[( n / 3 ) % 7];
    }
    if( n % 5 == 0 ) {
      b[( n / 5 ) % 4] = special[( n / 5 ) % 7];
    }
    if( n % 11 == 0 ) { // all products -0: the sum is -0 in either order
      for( int i = 0; i < 4; ++i ) {
        a[i] = -0.0;
        b[i] = u( rng ) + 101;
      }
    }
    check<styx::vec4>( a, b, v4 );
    check<styx::quat>( a, b, q );
    styx::vec4 va( a[0], a[1], a[2], a[3] ), vb( b[0], b[1], b[2], b[3] );
    old_diff +=
      !same_bits( old_dot( va.s, vb.s ), a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3] );
  }
  std::printf(
    "double path %s, differing from the scalar formulas (of %d; norm: of %d "
    "elements):\n",
    double_path, count, 4 * count
  );
  std::printf(
    "  vec4: dot %ld, len_sqr %ld, len %ld, norm %ld\n", v4.dot, v4.len_sqr, v4.len, v4.norm
  );
  std::printf(
    "  quat: dot %ld, len_sqr %ld, len %ld, norm %ld\n", q.dot, q.len_sqr, q.len, q.norm
  );
  std::printf( "the old dot differed in %ld\n", old_diff );
  return ( v4.dot | v4.len_sqr | v4.len | v4.norm | q.dot | q.len_sqr | q.len | q.norm ) != 0;
}
