// Checks the sse4 / sse2 path's mat2f a + b, a - b, += and -= against the scalar formulas, bit for
// bit (any NaN counts as equal to any NaN), and that z and w stay +0. The SIMD versions add and
// subtract whole rows; z and w are +0 in both inputs, and +0 + +0 = +0 - +0 = +0.
//
// Build it with -DVECMATH_SSE4 and with -DVECMATH_SSE2 (zig build mat2-add-exact does both).
// Inputs: 2 000 000 random pairs (elements in [-10, 10]); every 5th has one zero or -0 element in
// each, every 7th equal elements in a and b (x - x = +0), every 13th an infinity in one of them.
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

#if defined( VECMATH_SSE4 )
static const char *float_path = "sse4";
#elif defined( VECMATH_SSE2 )
static const char *float_path = "sse2";
#else
static const char *float_path = "float";
#endif

static bool same( float a, float b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// Elements of r differing from o; bad_zw counts results whose z or w is not +0.
static long check( const styx::mat2f &r, const float o[4], long &bad_zw ) {
  long bad = 0;
  for( int i = 0; i < 2; ++i ) {
    for( int j = 0; j < 2; ++j ) {
      bad += !same( r._r[i].a[j], o[i * 2 + j] );
    }
    bad_zw += !same( r._r[i].a[2], 0.0f ) || !same( r._r[i].a[3], 0.0f );
  }
  return bad;
}

int main() {
  const int                             count = 2000000;
  std::mt19937_64                       rng( 7 );
  std::uniform_real_distribution<float> u( -10, 10 );
  const float                           inf = std::numeric_limits<float>::infinity();
  long                                  bad = 0, bad_zw = 0;
  for( int n = 0; n < count; ++n ) {
    float a[4], b[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = u( rng );
      b[i] = u( rng );
    }
    if( n % 5 == 0 ) {
      a[n % 4]         = ( n & 1 ) ? -0.0f : 0.0f;
      b[( n / 5 ) % 4] = ( n & 2 ) ? -0.0f : 0.0f;
    }
    if( n % 7 == 0 ) {
      b[n % 4] = a[n % 4];
    }
    if( n % 13 == 0 ) {
      float s = ( n & 2 ) ? -inf : inf;
      if( n & 4 ) {
        a[n % 4] = s;
      } else {
        b[n % 4] = s;
      }
    }
    styx::mat2f A( a[0], a[1], a[2], a[3] ), B( b[0], b[1], b[2], b[3] );
    float       sum[4], diff[4];
    for( int i = 0; i < 4; ++i ) {
      sum[i]  = a[i] + b[i];
      diff[i] = a[i] - b[i];
    }
    styx::mat2f C = A, D = A;
    C += B;
    D -= B;
    bad += check( A + B, sum, bad_zw );
    bad += check( A - B, diff, bad_zw );
    bad += check( C, sum, bad_zw );
    bad += check( D, diff, bad_zw );
  }
  std::printf( "SIMD path: float=%s\n", float_path );
  std::printf( "elements of a+b, a-b, += and -= differing from the scalar formulas: %ld (of %d)\n",
               bad, 16 * count );
  std::printf( "rows with z or w != +0: %ld (of %d)\n", bad_zw, 8 * count );
  return bad != 0 || bad_zw != 0;
}
