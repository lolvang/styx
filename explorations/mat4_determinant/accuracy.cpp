// Accuracy of mat4 determinant variants: the scalar library formula, styx's old SIMD version
// (old_simd_determinant.h) and the library's current SIMD version (sse2 / avx paths), which is the
// Laplace expansion along rows 0 and 1.
//
// Matrices (generated in double, rounded to the tested precision):
//  - generic:   entries uniform in [-1, 1];
//  - affine:    rotation * per-axis scale (0.01 .. 100) plus a translation up to 1000, last row
//               0 0 0 1, as in transform code;
//  - cond 1eK:  U * diag( 1 .. 10^-K ) * V^T with random orthogonal U, V: condition number 10^K;
//  - integer:   entries in -8 .. 8, every product and sum is exact: every result must be exact;
//  - singular:  integer rows with row 3 = row 0 + row 1 - row 2: every result must be exactly 0.
// The reference is the same expansion in double-double arithmetic (about 106 bits).
// Errors, in units of the precision's epsilon (median, 99th percentile and max over the matrices):
//  - rel:    |d - ref| / |ref|. Grows with the condition number for every method;
//  - scaled: |d - ref| / perm( |M| ), the permanent of the absolute values (the sum of the 24
//            products' magnitudes), so the error relative to the size of the terms. A stable
//            method stays at a few eps on every set.
// "sign" counts results whose sign differs from the reference's (0 counts as a sign).
// Contraction to FMA is off: clang fuses a * b - c * d in the scalar formula when the CPU has FMA,
// which makes it more accurate (rel about 25% lower on the cond sets) but compares the compiler
// rather than the methods. MSVC doesn't contract by default.
#if defined( VECMATH_SCALAR ) || defined( VECMATH_V1 ) || defined( VECMATH_V2 ) || \
  defined( VECMATH_V3 ) || defined( VECMATH_V4 )
#error "built with the avx CPU level only (old_simd_determinant.h uses its vec3f / vec3)"
#endif
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#define VECMATH_AVX
#include "../../src/styx.h"
#include "old_simd_determinant.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

static std::mt19937_64 rng( 12345 );

static double uni( double lo, double hi ) {
  return std::uniform_real_distribution<double>( lo, hi )( rng );
}
static double gauss() { return std::normal_distribution<double>( 0, 1 )( rng ); }

static void mul4( const double *a, const double *b, double *r ) {
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      double s = 0;
      for( int k = 0; k < 4; ++k ) {
        s += a[i * 4 + k] * b[k * 4 + j];
      }
      r[i * 4 + j] = s;
    }
  }
}

static void random_orthogonal( double *q ) {
  for( int i = 0; i < 16; ++i ) {
    q[i] = gauss();
  }
  for( int i = 0; i < 4; ++i ) { // Gram-Schmidt on rows, twice for accuracy
    for( int pass = 0; pass < 2; ++pass ) {
      for( int j = 0; j < i; ++j ) {
        double d = 0;
        for( int k = 0; k < 4; ++k ) {
          d += q[i * 4 + k] * q[j * 4 + k];
        }
        for( int k = 0; k < 4; ++k ) {
          q[i * 4 + k] -= d * q[j * 4 + k];
        }
      }
    }
    double n = 0;
    for( int k = 0; k < 4; ++k ) {
      n += q[i * 4 + k] * q[i * 4 + k];
    }
    n = std::sqrt( n );
    for( int k = 0; k < 4; ++k ) {
      q[i * 4 + k] /= n;
    }
  }
}

enum Set { GENERIC, AFFINE, COND3, COND6, COND12, SET_COUNT };
static const char *set_name[] = { "generic", "affine", "cond 1e3", "cond 1e6", "cond 1e12" };

static void make( Set s, double *m ) {
  if( s == GENERIC ) {
    for( int i = 0; i < 16; ++i ) {
      m[i] = uni( -1, 1 );
    }
  } else if( s == AFFINE ) {
    double q[4], n = 0;
    for( int i = 0; i < 4; ++i ) {
      q[i] = gauss(), n += q[i] * q[i];
    }
    n        = std::sqrt( n );
    double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
    // clang-format off
    double R[9] = {
      1 - 2 * ( y * y + z * z ), 2 * ( x * y - w * z ),     2 * ( x * z + w * y ),
      2 * ( x * y + w * z ),     1 - 2 * ( x * x + z * z ), 2 * ( y * z - w * x ),
      2 * ( x * z - w * y ),     2 * ( y * z + w * x ),     1 - 2 * ( x * x + y * y )
    };
    // clang-format on
    double sc[3];
    for( int i = 0; i < 3; ++i ) {
      sc[i] = std::pow( 10.0, uni( -2, 2 ) );
    }
    for( int i = 0; i < 3; ++i ) {
      for( int j = 0; j < 3; ++j ) {
        m[i * 4 + j] = R[i * 3 + j] * sc[j];
      }
      m[i * 4 + 3] = uni( -1000, 1000 );
    }
    m[12] = m[13] = m[14] = 0, m[15] = 1;
  } else {
    int    k = s == COND3 ? 3 : s == COND6 ? 6 : 12;
    double u[16], v[16], d[16] = { 0 }, t[16];
    random_orthogonal( u ), random_orthogonal( v );
    for( int i = 0; i < 4; ++i ) {
      d[i * 5] = std::pow( 10.0, -k * i / 3.0 );
    }
    mul4( u, d, t );
    double vt[16];
    for( int i = 0; i < 4; ++i ) {
      for( int j = 0; j < 4; ++j ) {
        vt[i * 4 + j] = v[j * 4 + i];
      }
    }
    mul4( t, vt, m );
  }
}

// Double-double arithmetic (hi + lo, |lo| <= ulp( hi ) / 2), enough for a reference.
struct dd {
  double hi, lo;
};
static dd two_sum( double a, double b ) {
  double s = a + b, bb = s - a;
  return { s, ( a - ( s - bb ) ) + ( b - bb ) };
}
static dd dd_add( dd a, dd b ) {
  dd s = two_sum( a.hi, b.hi );
  s.lo += a.lo + b.lo;
  return two_sum( s.hi, s.lo );
}
static dd dd_neg( dd a ) { return { -a.hi, -a.lo }; }
static dd dd_mul( dd a, dd b ) {
  double p = a.hi * b.hi;
  double e = std::fma( a.hi, b.hi, -p ) + ( a.hi * b.lo + a.lo * b.hi );
  return two_sum( p, e );
}
static dd prod( double a, double b ) { return { a * b, std::fma( a, b, -( a * b ) ) }; }

// Laplace expansion along rows 0 and 1 in double-double.
static double reference( const double *m ) {
  dd a[4][4], b[4][4];
  for( int i = 0; i < 4; ++i ) {
    for( int j = i + 1; j < 4; ++j ) {
      a[i][j] = dd_add( prod( m[i], m[4 + j] ), dd_neg( prod( m[j], m[4 + i] ) ) );
      b[i][j] = dd_add( prod( m[8 + i], m[12 + j] ), dd_neg( prod( m[8 + j], m[12 + i] ) ) );
    }
  }
  dd s = dd_mul( a[0][1], b[2][3] );
  s    = dd_add( s, dd_neg( dd_mul( a[0][2], b[1][3] ) ) );
  s    = dd_add( s, dd_mul( a[0][3], b[1][2] ) );
  s    = dd_add( s, dd_mul( a[1][2], b[0][3] ) );
  s    = dd_add( s, dd_neg( dd_mul( a[1][3], b[0][2] ) ) );
  s    = dd_add( s, dd_mul( a[2][3], b[0][1] ) );
  return s.hi + s.lo;
}

// Sum of the 24 products' magnitudes.
static double permanent_abs( const double *m ) {
  int    p[4] = { 0, 1, 2, 3 };
  double s    = 0;
  do {
    s += std::fabs( m[p[0]] * m[4 + p[1]] * m[8 + p[2]] * m[12 + p[3]] );
  } while( std::next_permutation( p, p + 4 ) );
  return s;
}

// The scalar library formula (scalar/mat4_float.inl, scalar/mat4_double.inl).
template <typename T> static T scalar_determinant( const T *mm ) {
  T a = mm[0], e = mm[1], i = mm[2], m = mm[3];
  T b = mm[4], f = mm[5], j = mm[6], n = mm[7];
  T c = mm[8], g = mm[9], k = mm[10], o = mm[11];
  T d = mm[12], h = mm[13], l = mm[14], p = mm[15];
  T t0 = ( ( k * d ) - ( c * l ) );
  T t1 = ( ( o * h ) - ( g * p ) );
  T t2 = ( ( b * k ) - ( j * c ) );
  T t3 = ( ( f * o ) - ( n * g ) );
  T t4 = ( ( j * d ) - ( b * l ) );
  T t5 = ( ( n * h ) - ( f * p ) );
  T dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
  T dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
  T dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
  T dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
  return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
}

static styx::mat4f to_mat4f( const float *m ) {
  return styx::mat4f(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
}
static styx::mat4 to_mat4( const double *m ) {
  return styx::mat4(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
}

typedef float ( *DetF )( const float * );
typedef double ( *DetD )( const double * );
static float  old_f( const float *m ) { return styx::old_simd_determinant( to_mat4f( m ) ); }
static float  lib_f( const float *m ) { return styx::determinant( to_mat4f( m ) ); }
static double old_d( const double *m ) { return styx::old_simd_determinant( to_mat4( m ) ); }
static double lib_d( const double *m ) { return styx::determinant( to_mat4( m ) ); }

static const int   NV        = 3;
static const char *names[NV] = { "cofactor (scalar)", "old SIMD (cross/dot)", "library now" };
static DetF        fns_f[NV] = { scalar_determinant<float>, old_f, lib_f };
static DetD        fns_d[NV] = { scalar_determinant<double>, old_d, lib_d };

struct Stats {
  std::vector<double> v;
  void                add( double x ) { v.push_back( x ); }
  void                print() {
    std::sort( v.begin(), v.end() );
    double med = v[v.size() / 2], p99 = v[v.size() * 99 / 100], mx = v.back();
    std::printf( " %9.3g %9.3g %9.3g", med, p99, mx );
  }
};

static int sgn( double x ) { return x > 0 ? 1 : x < 0 ? -1 : 0; }

template <typename T, typename Fn>
static void run_sets( const char *title, double eps, const Fn *fns ) {
  const int N = 200000;
  std::printf(
    "\n%s\n%-10s %-22s %29s   %30s %8s\n", title, "set", "variant", "rel: median p99 max",
    "scaled: median p99 max", "sign"
  );
  for( int s = 0; s < SET_COUNT; ++s ) {
    std::vector<T>      mats( N * 16 );
    std::vector<double> ref( N ), perm( N );
    for( int n = 0; n < N; ++n ) {
      double m[16], md[16];
      make( (Set)s, m );
      for( int i = 0; i < 16; ++i ) {
        mats[n * 16 + i] = (T)m[i], md[i] = (double)mats[n * 16 + i];
      }
      ref[n] = reference( md ), perm[n] = permanent_abs( md );
    }
    for( int v = 0; v < NV; ++v ) {
      Stats rel, scaled;
      long  wrong = 0;
      for( int n = 0; n < N; ++n ) {
        double d   = (double)fns[v]( &mats[n * 16] );
        double err = std::fabs( d - ref[n] );
        rel.add( err / std::fabs( ref[n] ) / eps );
        scaled.add( err / perm[n] / eps );
        wrong += sgn( d ) != sgn( ref[n] );
      }
      std::printf( "%-10s %-22s", v == 0 ? set_name[s] : "", names[v] );
      rel.print(), std::printf( "   " ), scaled.print(), std::printf( " %8ld\n", wrong );
    }
  }
}

int main() {
  run_sets<float>( "float (eps = 2^-23)", std::ldexp( 1.0, -23 ), fns_f );
  run_sets<double>( "double (eps = 2^-52)", std::ldexp( 1.0, -52 ), fns_d );

  // Integer matrices: every intermediate is exact, so every variant must return the exact value.
  const int N        = 100000;
  int       ok_f[NV] = { 0 }, ok_d[NV] = { 0 }, zero_f[NV] = { 0 }, zero_d[NV] = { 0 };
  for( int n = 0; n < N; ++n ) {
    double m[16], z[16];
    for( int i = 0; i < 16; ++i ) {
      m[i] = std::floor( uni( -8, 9 ) );
    }
    for( int i = 0; i < 12; ++i ) {
      z[i] = m[i];
    }
    for( int j = 0; j < 4; ++j ) {
      z[12 + j] = z[j] + z[4 + j] - z[8 + j];
    }
    double exact = reference( m );
    float  mf[16], zf[16];
    for( int i = 0; i < 16; ++i ) {
      mf[i] = (float)m[i], zf[i] = (float)z[i];
    }
    for( int v = 0; v < NV; ++v ) {
      ok_f[v] += fns_f[v]( mf ) == exact, ok_d[v] += fns_d[v]( m ) == exact;
      zero_f[v] += fns_f[v]( zf ) == 0, zero_d[v] += fns_d[v]( z ) == 0;
    }
  }
  std::printf( "\ninteger matrices (entries -8 .. 8), exact results out of %d:\n", N );
  for( int v = 0; v < NV; ++v ) {
    std::printf( "  %-22s float %d, double %d\n", names[v], ok_f[v], ok_d[v] );
  }
  std::printf(
    "\nsingular integer matrices (row 3 = row 0 + row 1 - row 2), exactly 0 out of %d:\n", N
  );
  for( int v = 0; v < NV; ++v ) {
    std::printf( "  %-22s float %d, double %d\n", names[v], zero_f[v], zero_d[v] );
  }
  return 0;
}
