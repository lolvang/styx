// Checks the library's SIMD inverse( mat3f ) / inverse( mat3 ) against the scalar library formula,
// bit for bit. The SIMD version computes the scalar formula's products, sums and divisions in the
// same order, so every element must be equal (NaN matches NaN for singular matrices), and w must
// be +0 in every row.
//
// Build it once per CPU level that has its own code: -DVECMATH_V3 (sse4 + avx2), -DVECMATH_AVX
// (sse4 + avx) and -DVECMATH_V1 (sse2; double types scalar) (python build.py explore mat3-inverse-exact does all
// three).
//
// Inputs: 2 000 000 random matrices (elements in [-10, 10]), every 5th with a zero element, every
// 1000th singular (row 2 = row 0).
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

// The scalar library formula (src/vecmath/scalar/mat3_double.inl), m row-major: with columns x0,
// x1, x2, rows of the inverse are cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) over
// det = dot( x0, cross( x1, x2 ) ), fused as the library's cross and dot.
template <class T> static void scalar_inverse( const T m[9], T o[9] ) {
  // clang-format off
  T x[3][3] = { { m[0], m[3], m[6] },
                { m[1], m[4], m[7] },
                { m[2], m[5], m[8] } };
  // clang-format on
  T c[3][3];
  for( int r = 0; r < 3; ++r ) {
    const T *a = x[( r + 1 ) % 3];
    const T *b = x[( r + 2 ) % 3];
    c[r][0]    = mul_add( a[1], b[2], -( a[2] * b[1] ) );
    c[r][1]    = mul_add( a[2], b[0], -( a[0] * b[2] ) );
    c[r][2]    = mul_add( a[0], b[1], -( a[1] * b[0] ) );
  }
  T det = mul_add( x[0][0], c[0][0], x[0][1] * c[0][1] ) + x[0][2] * c[0][2];
  for( int r = 0; r < 3; ++r ) {
    for( int k = 0; k < 3; ++k ) {
      o[r * 3 + k] = c[r][k] / det;
    }
  }
}

template <class T> static bool same( T a, T b ) { return a == b || ( a != a && b != b ); }

int main() {
  const int                              count = 2000000;
  std::mt19937_64                        rng( 7 );
  std::uniform_real_distribution<double> u( -10, 10 );
  long                                   bad_f = 0, bad_d = 0, bad_w = 0;
  for( int n = 0; n < count; ++n ) {
    float  mf[9], of[9];
    double md[9], od[9];
    for( int i = 0; i < 9; ++i ) {
      md[i] = u( rng );
      mf[i] = static_cast<float>( u( rng ) );
    }
    if( n % 5 == 0 ) {
      md[n % 9] = 0;
      mf[n % 9] = 0;
    }
    if( n % 1000 == 0 ) {
      for( int i = 0; i < 3; ++i ) {
        md[6 + i] = md[i];
        mf[6 + i] = mf[i];
      }
    }
    styx::mat3f fm( mf[0], mf[1], mf[2], mf[3], mf[4], mf[5], mf[6], mf[7], mf[8] );
    styx::mat3  dm( md[0], md[1], md[2], md[3], md[4], md[5], md[6], md[7], md[8] );
    styx::mat3f fi = styx::inverse( fm );
    styx::mat3  di = styx::inverse( dm );
    scalar_inverse( mf, of );
    scalar_inverse( md, od );
    for( int r = 0; r < 3; ++r ) {
      for( int k = 0; k < 3; ++k ) {
        bad_f += !same( fi._r[r].a[k], of[r * 3 + k] );
        bad_d += !same( di._r[r].a[k], od[r * 3 + k] );
      }
      float  wf = fi._r[r].a[3];
      double wd = di._r[r].a[3];
      float  zf = 0.f;
      double zd = 0.0;
      bool   w_bad =
        std::memcmp( &wf, &zf, sizeof( wf ) ) != 0 || std::memcmp( &wd, &zd, sizeof( wd ) ) != 0;
      bad_w += w_bad;
    }
  }
  std::printf( "SIMD paths: float=%s double=%s\n", float_path, double_path );
  std::printf(
    "elements differing from the scalar formula: float %ld, double %ld (of %d each)\n", bad_f,
    bad_d, 9 * count
  );
  std::printf( "rows with w != +0: %ld (of %d)\n", bad_w, 3 * count );
  return bad_f != 0 || bad_d != 0 || bad_w != 0;
}
