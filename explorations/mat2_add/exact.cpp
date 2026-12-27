// Checks the SIMD paths' mat2f and mat2 a + b, a - b, += and -= against the scalar formulas, bit
// for bit (any NaN counts as equal to any NaN), and that z and w stay +0. The SIMD versions add
// and subtract whole rows; z and w are +0 in both inputs, and +0 + +0 = +0 - +0 = +0.
//
// Build it once per CPU level that has its own code: -DVECMATH_V3 (sse4 + avx2), -DVECMATH_AVX
// (sse4 + avx) and -DVECMATH_V1 (sse2; double types scalar) (python build.py explore mat2-add-exact does all
// three). Inputs: 2 000 000 random pairs per type (elements in [-10, 10]); every 5th has one zero
// or -0 element in each, every 7th equal elements in a and b (x - x = +0), every 13th an infinity
// in one of them.
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>

#if defined( VECMATH_HAS_SSE4 )
static const char *float_path = "sse4";
#elif defined( VECMATH_HAS_SSE2 )
static const char *float_path = "sse2";
#else
static const char *float_path = "float";
#endif
#if defined( VECMATH_HAS_AVX2 )
static const char *double_path = "avx2";
#elif defined( VECMATH_HAS_AVX )
static const char *double_path = "avx";
#else
static const char *double_path = "double";
#endif

template <class T> static bool same( T a, T b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// Elements of r differing from o; bad_zw counts rows whose z or w is not +0.
template <class M, class T> static long check( const M &r, const T o[4], long &bad_zw ) {
  long bad = 0;
  for( int i = 0; i < 2; ++i ) {
    for( int j = 0; j < 2; ++j ) {
      bad += !same( r( styx::uint32( i ), styx::uint32( j ) ), o[i * 2 + j] );
    }
    bad_zw +=
      !same( r( styx::uint32( i ) ).a[2], T( 0 ) ) || !same( r( styx::uint32( i ) ).a[3], T( 0 ) );
  }
  return bad;
}

// M is mat2f or mat2, T its element type; returns the differing elements.
template <class M, class T> static long run( int count, long &bad_zw ) {
  std::mt19937_64                   rng( 7 );
  std::uniform_real_distribution<T> u( -10, 10 );
  const T                           inf = std::numeric_limits<T>::infinity();
  long                              bad = 0;
  for( int n = 0; n < count; ++n ) {
    T a[4], b[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = u( rng );
      b[i] = u( rng );
    }
    if( n % 5 == 0 ) {
      a[n % 4]         = ( n & 1 ) ? T( -0.0 ) : T( 0 );
      b[( n / 5 ) % 4] = ( n & 2 ) ? T( -0.0 ) : T( 0 );
    }
    if( n % 7 == 0 ) {
      b[n % 4] = a[n % 4];
    }
    if( n % 13 == 0 ) {
      T s = ( n & 2 ) ? -inf : inf;
      if( n & 4 ) {
        a[n % 4] = s;
      } else {
        b[n % 4] = s;
      }
    }
    M A( a[0], a[1], a[2], a[3] ), B( b[0], b[1], b[2], b[3] );
    T sum[4], diff[4];
    for( int i = 0; i < 4; ++i ) {
      sum[i]  = a[i] + b[i];
      diff[i] = a[i] - b[i];
    }
    M C = A, D = A;
    C += B;
    D -= B;
    bad += check( A + B, sum, bad_zw );
    bad += check( A - B, diff, bad_zw );
    bad += check( C, sum, bad_zw );
    bad += check( D, diff, bad_zw );
  }
  return bad;
}

int main() {
  const int count = 2000000;
  long      zw_f = 0, zw_d = 0;
  long      bad_f = run<styx::mat2f, float>( count, zw_f );
  long      bad_d = run<styx::mat2, double>( count, zw_d );
  std::printf( "SIMD paths: float=%s double=%s\n", float_path, double_path );
  std::printf(
    "elements of a+b, a-b, += and -= differing from the scalar formulas: float %ld, "
    "double %ld (of %d each)\n",
    bad_f, bad_d, 16 * count
  );
  std::printf(
    "rows with z or w != +0: float %ld, double %ld (of %d each)\n", zw_f, zw_d, 8 * count
  );
  return bad_f != 0 || bad_d != 0 || zw_f != 0 || zw_d != 0;
}
