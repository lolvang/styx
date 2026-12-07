// Checks each candidate of variants.h against the library's result bit for bit (every element of
// the result, the unused w lanes included, the padding not; two NaNs count as equal), on random
// inputs with zeros of both signs, denormals, infinities and NaNs mixed in. See README.md.
#include "variants.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

using namespace styx;

static std::mt19937 rng( 4242 );

static double any_value() {
  std::uniform_int_distribution<int>     kind( 0, 99 );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  std::uniform_int_distribution<int>     e( -20, 20 );
  int                                    k = kind( rng );
  if( k < 2 ) {
    return 0.0;
  }
  if( k < 4 ) {
    return -0.0;
  }
  if( k < 5 ) {
    return 1e-40 * u( rng ); // denormal as a float
  }
  if( k < 6 ) {
    return u( rng ) < 0 ? -INFINITY : INFINITY;
  }
  if( k < 7 ) {
    return NAN;
  }
  return std::ldexp( u( rng ), e( rng ) );
}

template <class F> static bool same( const F *a, const F *b, int n ) {
  for( int i = 0; i < n; ++i ) {
    if( a[i] != a[i] && b[i] != b[i] ) {
      continue;
    }
    if( std::memcmp( &a[i], &b[i], sizeof( F ) ) != 0 ) {
      return false;
    }
  }
  return true;
}

template <class M, class F> static M any_mat3() {
  F x[9];
  for( int k = 0; k < 9; ++k ) {
    x[k] = (F)any_value();
  }
  return M( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
}

static mat4f any_mat4f() {
  float x[16];
  for( int k = 0; k < 16; ++k ) {
    x[k] = (float)any_value();
  }
  return mat4f(
    x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8], x[9], x[10], x[11], x[12], x[13], x[14],
    x[15]
  );
}

static mat4 any_mat4() {
  double x[16];
  for( int k = 0; k < 16; ++k ) {
    x[k] = any_value();
  }
  return mat4(
    x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8], x[9], x[10], x[11], x[12], x[13], x[14],
    x[15]
  );
}

static long        bad[16];
static const char *names[16];
static int         count = 0;

static void check( int k, const char *name, bool ok ) {
  names[k] = name;
  count    = k + 1 > count ? k + 1 : count;
  if( !ok ) {
    ++bad[k];
  }
}

int main() {
  const int N = 1000000;
  for( int i = 0; i < N; ++i ) {
    mat4f m4f = any_mat4f();
    float d1 = determinant( m4f ), d2 = cand::det4f_extract( m4f );
    check( 0, "mat4f determinant, rows extracted", same( &d1, &d2, 1 ) );
    mat3f a = any_mat3<mat3f, float>(), b = any_mat3<mat3f, float>();
    float e1 = determinant( a ), e2 = cand::det3f_extract( a );
    check( 1, "mat3f determinant, rows 0-1 out of the ymm", same( &e1, &e2, 1 ) );
#if defined( VECMATH_HAS_AVX512 )
    float e3 = cand::det3f_extract_zmm( a );
    check( 2, "mat3f determinant, rows out of a zmm", same( &e1, &e3, 1 ) );
    mat3f r1 = a + b, r2;
    cand::add3f_zmm( r2, a, b );
    check( 3, "mat3f a + b, one zmm", same( r1._r[0].a, r2._r[0].a, 12 ) );
    r1 = a * b;
    cand::mul3f_zmm( r2, a, b );
    check( 4, "mat3f a * b, one zmm", same( r1._r[0].a, r2._r[0].a, 12 ) );
    r1 = inverse( a );
    cand::inv3f_zmm<false>( r2, a );
    check( 5, "mat3f inverse, zmm division", same( r1._r[0].a, r2._r[0].a, 12 ) );
    cand::inv3f_zmm<true>( r2, a );
    check( 6, "mat3f inverse, zmm division, rows from a zmm", same( r1._r[0].a, r2._r[0].a, 12 ) );
    r1 = -a;
    cand::neg3f_zmm( r2, a );
    check( 7, "mat3f negation, one zmm", same( r1._r[0].a, r2._r[0].a, 12 ) );
    mat2 p( any_value(), any_value(), any_value(), any_value() );
    mat2 q( any_value(), any_value(), any_value(), any_value() );
    mat2 s1 = p + q, s2;
    cand::add2_zmm( s2, p, q );
    check( 8, "mat2 a + b, one zmm", same( s1._r[0].a, s2._r[0].a, 8 ) );
    s1 = -p;
    cand::neg2_zmm( s2, p );
    check( 9, "mat2 negation, one zmm", same( s1._r[0].a, s2._r[0].a, 8 ) );
    mat3 g = any_mat3<mat3, double>(), h = any_mat3<mat3, double>();
    mat3 t1 = g + h, t2;
    cand::add3_zy( t2, g, h );
    check( 10, "mat3 a + b, zmm + ymm", same( t1._r[0].a, t2._r[0].a, 12 ) );
    cand::add3_zz( t2, g, h );
    check( 11, "mat3 a + b, two zmm", same( t1._r[0].a, t2._r[0].a, 12 ) );
    t1 = -g;
    cand::neg3_zy( t2, g );
    check( 12, "mat3 negation, zmm + ymm", same( t1._r[0].a, t2._r[0].a, 12 ) );
    cand::neg3_zz( t2, g );
    check( 13, "mat3 negation, two zmm", same( t1._r[0].a, t2._r[0].a, 12 ) );
    mat4   m4 = any_mat4();
    double f1 = determinant( m4 ), f2 = cand::det4_extract( m4 );
    check( 14, "mat4 determinant, rows out of two zmm", same( &f1, &f2, 1 ) );
#endif
  }
  std::printf( "%d inputs each; results that differ from the library in any bit:\n", N );
  for( int k = 0; k < count; ++k ) {
    std::printf( "  %-48s %ld\n", names[k], bad[k] );
  }
  return 0;
}
