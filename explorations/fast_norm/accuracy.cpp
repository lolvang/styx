// Accuracy of VECMATH_FAST_NORM: the float norm of the sse4 or sse2 path (built with the macro)
// against the exact version (square root and division, what the library does without the macro),
// for vec2f, vec3f, vec4f and quatf.
//
// The reference is computed in double from the same sum of squares s = len_sqr( v ) (its rounding
// is common to both versions): v[i] / sqrt( s ) per element, error in ulps of that element; and
// |len( norm ) - 1|, the length of the result computed in double, in units of float epsilon.
// Inputs: 2 000 000 random vectors per type, elements in [-1, 1] scaled by 2^-30 .. 2^30.
// Edge cases (the fast version must give exactly the exact version's bits): zero vectors, tiny
// vectors (s denormal or 0), huge ones (s overflows), inf and NaN elements.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#if !defined( VECMATH_FAST_NORM )
#error "build with VECMATH_FAST_NORM"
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
#error "VECMATH_FAST_NORM only changes the sse4 and sse2 paths"
#endif

struct Errors {
  double elem_max = 0, elem_sum = 0, unit_max = 0, unit_sum = 0;
  long   elem_n = 0, unit_n = 0;
  long   elem_same = 0; // elements equal to the exact version's
};

static double ulp( double x ) { // ulp of the float nearest x
  return std::ldexp( 1.0, std::ilogb( static_cast<float>( x ) ) - 23 );
}

static bool same_bits( float a, float b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// One vector of n elements (2, 3 or 4) through norm of type T, against the exact version (sqrt
// and division of the same s) and the double reference.
template <class T> static void measure( const float *e, int n, const T &v, Errors &r ) {
  float  s     = styx::len_sqr( v );
  double root  = std::sqrt( static_cast<double>( s ) );
  float  exact = std::sqrt( s );
  T      u     = styx::norm( v );
  double len2  = 0;
  for( int i = 0; i < n; ++i ) {
    double ref = e[i] / root;
    len2 += static_cast<double>( u.a[i] ) * u.a[i];
    if( e[i] == 0 ) {
      continue;
    }
    double err = std::fabs( u.a[i] - ref ) / ulp( ref );
    r.elem_max = err > r.elem_max ? err : r.elem_max;
    r.elem_sum += err;
    r.elem_n++;
    r.elem_same += same_bits( u.a[i], e[i] / exact );
  }
  double unit = std::fabs( std::sqrt( len2 ) - 1 ) / std::ldexp( 1.0, -23 );
  r.unit_max  = unit > r.unit_max ? unit : r.unit_max;
  r.unit_sum += unit;
  r.unit_n++;
}

// Whether the fast code handles s (a positive, normal, finite float: fast_norm_ok's range).
static bool fast_range( float s ) {
  unsigned bits;
  std::memcpy( &bits, &s, sizeof( bits ) );
  return bits - 0x00800000u < 0x7f800000u - 0x00800000u;
}

// On an edge case (s outside the fast code's range) the fast version must give the exact
// version's bits. Combinations whose s is in range (e.g. 0.5 with zeros) are ordinary inputs,
// covered by the statistics above, and skipped here.
static long                    edge_checked = 0;
template <class T> static long edge( const float *e, int n, const T &v ) {
  float s     = styx::len_sqr( v );
  float exact = std::sqrt( s );
  if( fast_range( s ) ) {
    return 0;
  }
  ++edge_checked;
  T    u   = styx::norm( v );
  long bad = 0;
  for( int i = 0; i < n; ++i ) {
    bad += !same_bits( u.a[i], e[i] / exact );
  }
  return bad;
}

static void print( const char *name, const Errors &r ) {
  std::printf(
    "  %-6s element ulp max %4.2f mean %.3f, same as exact %.1f%%;  |len(norm) - 1| eps "
    "max %4.2f mean %.3f\n",
    name, r.elem_max, r.elem_sum / r.elem_n, 100.0 * r.elem_same / r.elem_n, r.unit_max,
    r.unit_sum / r.unit_n
  );
}

int main() {
  const int                             count = 2000000;
  std::mt19937_64                       rng( 17 );
  std::uniform_real_distribution<float> u( -1, 1 );
  std::uniform_int_distribution<int>    ex( -30, 30 );
  Errors                                e2, e3, e4, eq;
  for( int k = 0; k < count; ++k ) {
    int   x = ex( rng );
    float e[4];
    for( float &c : e ) {
      c = std::ldexp( u( rng ), x );
    }
    measure( e, 2, styx::vec2f( e[0], e[1] ), e2 );
    measure( e, 3, styx::vec3f( e[0], e[1], e[2] ), e3 );
    measure( e, 4, styx::vec4f( e[0], e[1], e[2], e[3] ), e4 );
    measure( e, 4, styx::quatf( e[0], e[1], e[2], e[3] ), eq );
  }
  std::printf( "float path %s, VECMATH_FAST_NORM norm against a / sqrt( s )\n", float_path );
  print( "vec2f", e2 );
  print( "vec3f", e3 );
  print( "vec4f", e4 );
  print( "quatf", eq );

  const float inf       = std::numeric_limits<float>::infinity();
  const float special[] = { 0.f,   -0.f,  1e-20f, -3e-25f, 1e-45f,
                            2e19f, 3e38f, inf,    -inf,    std::numeric_limits<float>::quiet_NaN(),
                            0.5f };
  const int   ns        = sizeof( special ) / sizeof( special[0] );
  long        bad = 0, cases = 0;
  for( int i = 0; i < ns; ++i ) {
    for( int j = 0; j < ns; ++j ) {
      for( int k = 0; k < ns; ++k ) {
        float e[4] = { special[i], special[j], special[k], special[( i + j + k ) % ns] };
        bad += edge( e, 2, styx::vec2f( e[0], e[1] ) );
        bad += edge( e, 3, styx::vec3f( e[0], e[1], e[2] ) );
        bad += edge( e, 4, styx::vec4f( e[0], e[1], e[2], e[3] ) );
        bad += edge( e, 4, styx::quatf( e[0], e[1], e[2], e[3] ) );
        cases += 4;
      }
    }
  }
  std::printf(
    "edge cases (zero, tiny, huge, inf, NaN): %ld elements differing from the exact "
    "version (%ld of %ld vectors outside the fast range)\n",
    bad, edge_checked, cases
  );
  return bad != 0;
}
