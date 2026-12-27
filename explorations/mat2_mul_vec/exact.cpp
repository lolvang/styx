// Checks the library's SIMD mat2 * vec2 and vec2 * mat2 against the scalar library formulas, bit
// for bit. The SIMD versions compute the same products and add them in the same order, so every
// element must have the same bits (any NaN counts as equal to any NaN), and z and w must be +0.
//
// Build it once per CPU level that has its own code: -DVECMATH_V3 (sse4 + avx2), -DVECMATH_AVX
// (sse4 + avx) and -DVECMATH_V1 (sse2; double types scalar) (python build.py explore mat2-mul-vec-exact does all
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

// The scalar library formulas (src/vecmath/scalar/mat2_double.inl), m row-major.
template <class T> static void scalar_mv( const T m[4], const T v[2], T o[2] ) {
  for( int i = 0; i < 2; ++i ) {
    o[i] = mul_add( m[i * 2], v[0], m[i * 2 + 1] * v[1] );
  }
}
template <class T> static void scalar_vm( const T v[2], const T m[4], T o[2] ) {
  for( int j = 0; j < 2; ++j ) {
    o[j] = mul_add( v[0], m[j], v[1] * m[2 + j] );
  }
}

template <class T> static bool same( T a, T b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// Elements of r differing from o; bad_zw counts results whose z or w is not +0.
template <class V, class T> static long check( const V &r, const T o[2], long &bad_zw ) {
  long bad = 0;
  for( int i = 0; i < 2; ++i ) {
    bad += !same( r.a[i], o[i] );
  }
  bad_zw += !same( r.a[2], T( 0 ) ) || !same( r.a[3], T( 0 ) );
  return bad;
}

int main() {
  const int                              count = 2000000;
  std::mt19937_64                        rng( 5 );
  std::uniform_real_distribution<double> u( -10, 10 );
  const double                           inf   = std::numeric_limits<double>::infinity();
  long                                   bad_f = 0, bad_d = 0, bad_zw = 0;
  for( int n = 0; n < count; ++n ) {
    double md[4], vd[2];
    float  mf[4], vf[2];
    for( int i = 0; i < 4; ++i ) {
      md[i] = u( rng );
      mf[i] = static_cast<float>( u( rng ) );
    }
    for( int i = 0; i < 2; ++i ) {
      vd[i] = u( rng );
      vf[i] = static_cast<float>( u( rng ) );
    }
    if( n % 5 == 0 ) {
      double z  = ( n & 1 ) ? -0.0 : 0.0;
      vd[n % 2] = z;
      vf[n % 2] = static_cast<float>( z );
      md[n % 4] = z;
      mf[n % 4] = static_cast<float>( z );
    }
    if( n % 13 == 0 ) {
      double s = ( n & 2 ) ? -inf : inf;
      if( n & 4 ) {
        vd[n % 2] = s;
        vf[n % 2] = static_cast<float>( s );
      } else {
        md[n % 4] = s;
        mf[n % 4] = static_cast<float>( s );
      }
    }
    styx::mat2f Mf( mf[0], mf[1], mf[2], mf[3] );
    styx::mat2  Md( md[0], md[1], md[2], md[3] );
    styx::vec2f Vf( vf[0], vf[1] );
    styx::vec2  Vd( vd[0], vd[1] );
    float       of[2];
    double      od[2];
    scalar_mv( mf, vf, of );
    scalar_mv( md, vd, od );
    bad_f += check( Mf * Vf, of, bad_zw );
    bad_d += check( Md * Vd, od, bad_zw );
    scalar_vm( vf, mf, of );
    scalar_vm( vd, md, od );
    bad_f += check( Vf * Mf, of, bad_zw );
    bad_d += check( Vd * Md, od, bad_zw );
  }
  std::printf( "SIMD paths: float=%s double=%s\n", float_path, double_path );
  std::printf(
    "elements of m*v and v*m differing from the scalar formulas: float %ld, double %ld "
    "(of %d each)\n",
    bad_f, bad_d, 4 * count
  );
  std::printf( "results with z or w != +0: %ld (of %d)\n", bad_zw, 4 * count );
  return bad_f != 0 || bad_d != 0 || bad_zw != 0;
}
