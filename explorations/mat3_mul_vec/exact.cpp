// Checks the library's SIMD mat3 * vec3 and vec3 * mat3 against the scalar library formulas, bit
// for bit. The SIMD versions compute the same products and add them in the same order, so every
// element must have the same bits (any NaN counts as equal to any NaN), and w must be +0.
//
// Build it once per CPU level that has its own code: -DVECMATH_V3 (sse4 + avx2), -DVECMATH_AVX
// (sse4 + avx) and -DVECMATH_V1 (sse2; double types scalar) (python build.py explore mat3-mul-vec-exact does all
// three).
//
// Inputs: 2 000 000 random matrices and vectors (elements in [-10, 10]); every 5th has one zero
// or -0 element in the vector and in the matrix, every 13th an infinity in one of them.
// Contraction to FMA is off: the reference fuses exactly where the library does (mul_add), and
// clang would fuse other a * b + c on an FMA CPU. MSVC doesn't contract by default.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#include <cmath>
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

// a * b + c as the library computes it (fmadd): fused with VECMATH_HAS_FMA (v3, v4). a * b - c is
// mul_add( a, b, -c ), the same bits fused or not.
template <class T> static T mul_add( T a, T b, T c ) {
#if defined( VECMATH_HAS_FMA )
  return std::fma( a, b, c );
#else
  return a * b + c;
#endif
}

// The scalar library formulas (src/vecmath/scalar/mat3_double.inl), m row-major.
template <class T> static void scalar_mv( const T m[9], const T v[3], T o[3] ) {
  for( int i = 0; i < 3; ++i ) {
    o[i] = mul_add( m[i * 3 + 2], v[2], mul_add( m[i * 3], v[0], m[i * 3 + 1] * v[1] ) );
  }
}
template <class T> static void scalar_vm( const T v[3], const T m[9], T o[3] ) {
  for( int j = 0; j < 3; ++j ) {
    o[j] = mul_add( v[2], m[6 + j], mul_add( v[0], m[j], v[1] * m[3 + j] ) );
  }
}

template <class T> static bool same( T a, T b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// Elements of r differing from o, plus 1 if w is not +0.
template <class V, class T> static long check( const V &r, const T o[3], long &bad_w ) {
  long bad = 0;
  for( int i = 0; i < 3; ++i ) {
    bad += !same( r.a[i], o[i] );
  }
  bad_w += !same( r.a[3], T( 0 ) );
  return bad;
}

int main() {
  const int                              count = 2000000;
  std::mt19937_64                        rng( 5 );
  std::uniform_real_distribution<double> u( -10, 10 );
  const double                           inf   = std::numeric_limits<double>::infinity();
  long                                   bad_f = 0, bad_d = 0, bad_w = 0;
  for( int n = 0; n < count; ++n ) {
    double md[9], vd[3];
    float  mf[9], vf[3];
    for( int i = 0; i < 9; ++i ) {
      md[i] = u( rng );
      mf[i] = static_cast<float>( u( rng ) );
    }
    for( int i = 0; i < 3; ++i ) {
      vd[i] = u( rng );
      vf[i] = static_cast<float>( u( rng ) );
    }
    if( n % 5 == 0 ) {
      double z  = ( n & 1 ) ? -0.0 : 0.0;
      vd[n % 3] = z;
      vf[n % 3] = static_cast<float>( z );
      md[n % 9] = z;
      mf[n % 9] = static_cast<float>( z );
    }
    if( n % 13 == 0 ) {
      double s = ( n & 2 ) ? -inf : inf;
      if( n & 4 ) {
        vd[n % 3] = s;
        vf[n % 3] = static_cast<float>( s );
      } else {
        md[n % 9] = s;
        mf[n % 9] = static_cast<float>( s );
      }
    }
    styx::mat3f Mf( mf[0], mf[1], mf[2], mf[3], mf[4], mf[5], mf[6], mf[7], mf[8] );
    styx::mat3  Md( md[0], md[1], md[2], md[3], md[4], md[5], md[6], md[7], md[8] );
    styx::vec3f Vf( vf[0], vf[1], vf[2] );
    styx::vec3  Vd( vd[0], vd[1], vd[2] );
    float       of[3];
    double      od[3];
    scalar_mv( mf, vf, of );
    scalar_mv( md, vd, od );
    bad_f += check( Mf * Vf, of, bad_w );
    bad_d += check( Md * Vd, od, bad_w );
    scalar_vm( vf, mf, of );
    scalar_vm( vd, md, od );
    bad_f += check( Vf * Mf, of, bad_w );
    bad_d += check( Vd * Md, od, bad_w );
  }
  std::printf( "SIMD paths: float=%s double=%s\n", float_path, double_path );
  std::printf(
    "elements of m*v and v*m differing from the scalar formulas: float %ld, double %ld "
    "(of %d each)\n",
    bad_f, bad_d, 6 * count
  );
  std::printf( "results with w != +0: %ld (of %d)\n", bad_w, 4 * count );
  return bad_f != 0 || bad_d != 0 || bad_w != 0;
}
