// Checks the double vec2, vec3, vec4, quat, mat2, mat3 and mat4 operations of the library against
// the scalar formulas (src/vecmath/double/), bit for bit, on all four lanes: the lanes a type does
// not use must stay +0. Any NaN counts as equal to any NaN. Comparisons (==, !=) must give the
// scalar result.
//
// Build it once per CPU level (zig build double-sse-exact runs v2, v1 and the scalar level; the
// SSE code is the one at v1 and v2, the scalar level checks the check).
//
// Inputs: 1 000 000 random triples (elements in [-10, 10]); every 5th has a zero or -0 element,
// every 13th an infinity, every 17th a NaN.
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

using namespace styx;

#if defined( VECMATH_HAS_AVX )
static const char *path = "avx";
#elif defined( VECMATH_HAS_SSE2 )
static const char *path = "sse";
#else
static const char *path = "double";
#endif

static long long g_bad     = 0;
static long long g_checked = 0;

static bool same( double a, double b ) {
  if( a != a && b != b ) {
    return true;
  }
  return std::memcmp( &a, &b, sizeof( a ) ) == 0;
}

// r: the library's four lanes; e: the expected ones (n used lanes, the rest +0).
static void check( const char *op, const vec_union &r, const double *e, int n ) {
  ++g_checked;
  for( int i = 0; i < 4; ++i ) {
    double want = i < n ? e[i] : 0.0;
    if( !same( r.a[i], want ) ) {
      if( g_bad < 10 ) {
        printf( "  %s lane %d: %.17g, expected %.17g\n", op, i, r.a[i], want );
      }
      ++g_bad;
      return;
    }
  }
}
static void check_s( const char *op, double r, double e ) {
  vec_union u = make_vec_union( r, 0, 0, 0 );
  check( op, u, &e, 1 );
}
static void check_b( const char *op, bool r, bool e ) {
  ++g_checked;
  if( r != e ) {
    if( g_bad < 10 ) {
      printf( "  %s: %d, expected %d\n", op, (int)r, (int)e );
    }
    ++g_bad;
  }
}

static double mn( double a, double b ) { return a < b ? a : b; }
static double mx( double a, double b ) { return a > b ? a : b; }
static double cl( double a, double lo, double hi ) { return mn( mx( lo, a ), hi ); }

// The checks of one vector type with n lanes; V is vec2, vec3 or vec4, made from the first n of
// four doubles.
template <typename V> V make( const double *p, int n );
template <> vec2        make<vec2>( const double *p, int ) { return vec2( p[0], p[1] ); }
template <> vec3        make<vec3>( const double *p, int ) { return vec3( p[0], p[1], p[2] ); }
template <> vec4 make<vec4>( const double *p, int ) { return vec4( p[0], p[1], p[2], p[3] ); }

template <typename V>
void check_type(
  const char *name, int n, const double *pa, const double *pb, const double *pc, double s
) {
  V      a = make<V>( pa, n ), b = make<V>( pb, n ), c = make<V>( pc, n );
  double e[4];
  char   op[64];
  // clang-format off
#define CHECK( OPNAME, LIB, EXPR )                                                                 \
  for( int i = 0; i < n; ++i ) {                                                                   \
    e[i] = EXPR;                                                                                   \
  }                                                                                                \
  snprintf( op, sizeof( op ), "%s %s", name, OPNAME );                                             \
  check( op, ( LIB ).to256d(), e, n );
  // clang-format on
  CHECK( "ctor", a, pa[i] )
  CHECK( "ctor(s)", V( s ), s )
  CHECK( "-a", -a, -pa[i] )
  CHECK( "a+b", a + b, pa[i] + pb[i] )
  CHECK( "a+s", a + s, pa[i] + s )
  CHECK( "s+a", s + a, s + pa[i] )
  CHECK( "a-b", a - b, pa[i] - pb[i] )
  CHECK( "a-s", a - s, pa[i] - s )
  CHECK( "s-a", s - a, s - pa[i] )
  CHECK( "a*b", a * b, pa[i] * pb[i] )
  CHECK( "a*s", a * s, pa[i] * s )
  CHECK( "s*a", s * a, s * pa[i] )
  CHECK( "a/b", a / b, pa[i] / pb[i] )
  CHECK( "a/s", a / s, pa[i] / s )
  CHECK( "s/a", s / a, s / pa[i] )
  CHECK( "emin", emin( a, b ), mn( pa[i], pb[i] ) )
  CHECK( "emax", emax( a, b ), mx( pa[i], pb[i] ) )
  CHECK( "clamp", clamp( a, b, c ), cl( pa[i], pb[i], pc[i] ) )
  CHECK( "sgn", sgn( a ), std::copysign( 1.0, pa[i] ) ) {
    V t = a;
    t += b;
    CHECK( "+=", t, pa[i] + pb[i] )
    t = a;
    t += s;
    CHECK( "+=s", t, pa[i] + s )
    t = a;
    t -= b;
    CHECK( "-=", t, pa[i] - pb[i] )
    t = a;
    t -= s;
    CHECK( "-=s", t, pa[i] - s )
    t = a;
    t *= b;
    CHECK( "*=", t, pa[i] * pb[i] )
    t = a;
    t *= s;
    CHECK( "*=s", t, pa[i] * s )
    t = a;
    t /= b;
    CHECK( "/=", t, pa[i] / pb[i] )
    t = a;
    t /= s;
    CHECK( "/=s", t, pa[i] / s )
  }
  // Sums in the scalar order.
  double d = 0, l = 0;
  for( int i = 0; i < n; ++i ) {
    d = i == 0 ? pa[0] * pb[0] : d + pa[i] * pb[i];
    l = i == 0 ? pa[0] * pa[0] : l + pa[i] * pa[i];
  }
  double ln = std::sqrt( l );
  snprintf( op, sizeof( op ), "%s dot", name );
  check_s( op, dot( a, b ), d );
  snprintf( op, sizeof( op ), "%s len_sqr", name );
  check_s( op, len_sqr( a ), l );
  snprintf( op, sizeof( op ), "%s len", name );
  check_s( op, len( a ), ln );
  CHECK( "norm", norm( a ), pa[i] / ln )
  bool eq = true, ne = false;
  for( int i = 0; i < n; ++i ) {
    eq = eq && pa[i] == pb[i];
    ne = ne || pa[i] != pb[i];
  }
  snprintf( op, sizeof( op ), "%s ==", name );
  check_b( op, a == b, eq );
  bool self = true; // a == a: false when a has a NaN
  for( int i = 0; i < n; ++i ) {
    self = self && pa[i] == pa[i];
  }
  check_b( op, a == a, self );
  snprintf( op, sizeof( op ), "%s !=", name );
  check_b( op, a != b, ne );
#undef CHECK
}

// The quat checks: the element-wise operations, the product, conj, rotate and the sums.
static void check_quat( const double *pa, const double *pb, const double *pc, double s ) {
  quat   a( pa[0], pa[1], pa[2], pa[3] ), b( pb[0], pb[1], pb[2], pb[3] );
  quat   c( pc[0], pc[1], pc[2], pc[3] );
  double e[4];
  // clang-format off
#define QCHECK( OPNAME, LIB, EXPR )                                                                  for( int i = 0; i < 4; ++i ) {                                                                       e[i] = EXPR;                                                                                     }                                                                                                  check( "quat " OPNAME, ( LIB ).to256d(), e, 4 );
  // clang-format on
  QCHECK( "ctor", a, pa[i] )
  QCHECK( "ctor(s)", quat( s ), s )
  QCHECK( "-a", -a, -pa[i] )
  QCHECK( "a+b", a + b, pa[i] + pb[i] )
  QCHECK( "a-b", a - b, pa[i] - pb[i] )
  QCHECK( "a*s", a * s, pa[i] * s )
  QCHECK( "s*a", s * a, s * pa[i] )
  QCHECK( "a/s", a / s, pa[i] / s )
  QCHECK( "emin", emin( a, b ), mn( pa[i], pb[i] ) )
  QCHECK( "emax", emax( a, b ), mx( pa[i], pb[i] ) )
  QCHECK( "clamp", clamp( a, b, c ), cl( pa[i], pb[i], pc[i] ) )
  QCHECK( "sgn", sgn( a ), std::copysign( 1.0, pa[i] ) )
  QCHECK( "conj", conj( a ), i < 3 ? -pa[i] : pa[i] ) {
    quat t = a;
    t += b;
    QCHECK( "+=", t, pa[i] + pb[i] )
    t = a;
    t -= b;
    QCHECK( "-=", t, pa[i] - pb[i] )
    t = a;
    t *= s;
    QCHECK( "*=s", t, pa[i] * s )
    t = a;
    t /= b;
    QCHECK( "/=", t, pa[i] / pb[i] )
    t = a;
    t /= s;
    QCHECK( "/=s", t, pa[i] / s )
  }
#undef QCHECK
  // The product, as the scalar code writes it ([ i j k r ]).
  double ai = pa[0], aj = pa[1], ak = pa[2], ar = pa[3];
  double bi = pb[0], bj = pb[1], bk = pb[2], br = pb[3];
  e[0] = ( ( ar * bi ) + ( ai * br ) ) + ( ( aj * bk ) - ( ak * bj ) );
  e[1] = ( ( ar * bj ) - ( ai * bk ) ) + ( ( aj * br ) + ( ak * bi ) );
  e[2] = ( ( ar * bk ) + ( ai * bj ) ) + ( ( ak * br ) - ( aj * bi ) );
  e[3] = ( ( ar * br ) - ( ai * bi ) ) - ( ( aj * bj ) + ( ak * bk ) );
  check( "quat a*b", ( a * b ).to256d(), e, 4 );
  quat t = a;
  t *= b;
  check( "quat *=", t.to256d(), e, 4 );
  // rotate( v, r ) with v = the first three of b and r = a.
  vec3   v( bi, bj, bk );
  double ti = ( ar * bi ) + ( aj * bk ) - ( ak * bj );
  double tj = ( ar * bj ) + ( ak * bi ) - ( ai * bk );
  double tk = ( ar * bk ) + ( ai * bj ) - ( aj * bi );
  double tr = -( ai * bi ) - ( aj * bj ) - ( ak * bk );
  e[0]      = ( ( ti * ar ) - ( tr * ai ) - ( tj * ak ) + ( tk * aj ) );
  e[1]      = ( ( tj * ar ) - ( tr * aj ) - ( tk * ai ) + ( ti * ak ) );
  e[2]      = ( ( tk * ar ) - ( tr * ak ) - ( ti * aj ) + ( tj * ai ) );
  check( "quat rotate", rotate( v, a ).to256d(), e, 3 );
  e[0] = bi;
  e[1] = bj;
  e[2] = bk;
  e[3] = s;
  check( "quat ctor(v,s)", quat( v, s ).to256d(), e, 4 );
  // Sums in the scalar order.
  double d  = ai * bi + aj * bj + ak * bk + ar * br;
  double l  = ai * ai + aj * aj + ak * ak + ar * ar;
  double ln = std::sqrt( l );
  check_s( "quat dot", dot( a, b ), d );
  check_s( "quat len_sqr", len_sqr( a ), l );
  check_s( "quat len", len( a ), ln );
  for( int i = 0; i < 4; ++i ) {
    e[i] = pa[i] / ln;
  }
  check( "quat norm", norm( a ).to256d(), e, 4 );
  bool eq = true, ne = false, self = true;
  for( int i = 0; i < 4; ++i ) {
    eq   = eq && pa[i] == pb[i];
    ne   = ne || pa[i] != pb[i];
    self = self && pa[i] == pa[i];
  }
  check_b( "quat ==", a == b, eq );
  check_b( "quat ==", a == a, self );
  check_b( "quat !=", a != b, ne );
  // Conversions from and to float.
  __m128 f = _mm_setr_ps( (float)pa[0], (float)pa[1], (float)pa[2], (float)pa[3] );
  for( int i = 0; i < 4; ++i ) {
    e[i] = (double)(float)pa[i];
  }
  check( "quat from float", quat( f ).to256d(), e, 4 );
  float back[4];
  _mm_storeu_ps( back, a.to128() );
  for( int i = 0; i < 4; ++i ) {
    check_s( "quat to128", (double)back[i], (double)(float)pa[i] );
  }
}

// The mat2 and mat3 checks: every row's four lanes (the unused ones must be +0) against the
// scalar formulas, with the elements in row-major order.
static mat2 make_m( const double *e, mat2 * ) { return mat2( e[0], e[1], e[2], e[3] ); }
static mat4 make_m( const double *e, mat4 * ) {
  return mat4(
    e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9], e[10], e[11], e[12], e[13], e[14],
    e[15]
  );
}
static mat3 make_m( const double *e, mat3 * ) {
  return mat3( e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8] );
}
template <int N, typename M>
static void check_m( const char *name, const char *op, const M &m, const double *e ) {
  char full[64];
  snprintf( full, sizeof( full ), "%s %s", name, op );
  for( int i = 0; i < N; ++i ) {
    check( full, m._r[i], e + i * N, N );
  }
}
static double det2( const double *m ) { return m[0] * m[3] - m[1] * m[2]; }
static double det3( const double *m ) {
  double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
  return a * e * i + b * f * g + c * d * h - c * e * g - b * d * i - a * f * h;
}
// The scalar version's formulas (src/vecmath/double/mat4_double.inl), letters as there.
static double det4( const double *M ) {
  double a = M[0], e = M[1], i = M[2], m = M[3], b = M[4], f = M[5], j = M[6], n = M[7];
  double c = M[8], g = M[9], k = M[10], o = M[11], d = M[12], h = M[13], l = M[14], p = M[15];
  double t0 = ( ( k * d ) - ( c * l ) ), t1 = ( ( o * h ) - ( g * p ) );
  double t2 = ( ( b * k ) - ( j * c ) ), t3 = ( ( f * o ) - ( n * g ) );
  double t4 = ( ( j * d ) - ( b * l ) ), t5 = ( ( n * h ) - ( f * p ) );
  double dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
  double dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
  double dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
  double dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
  return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
}
static void inverse4( const double *M, double *r ) {
  double mA = M[0], mE = M[1], mI = M[2], mM = M[3], mB = M[4], mF = M[5], mJ = M[6], mN = M[7];
  double mC = M[8], mG = M[9], mK = M[10], mO = M[11], mD = M[12], mH = M[13], mL = M[14];
  double mP   = M[15];
  double tmp0 = ( ( mK * mD ) - ( mC * mL ) ), tmp1 = ( ( mO * mH ) - ( mG * mP ) );
  double tmp2 = ( ( mB * mK ) - ( mJ * mC ) ), tmp3 = ( ( mF * mO ) - ( mN * mG ) );
  double tmp4 = ( ( mJ * mD ) - ( mB * mL ) ), tmp5 = ( ( mN * mH ) - ( mF * mP ) );
  double c0x = ( ( ( mJ * tmp1 ) - ( mL * tmp3 ) ) - ( mK * tmp5 ) );
  double c0y = ( ( ( mN * tmp0 ) - ( mP * tmp2 ) ) - ( mO * tmp4 ) );
  double c0z = ( ( ( mD * tmp3 ) + ( mC * tmp5 ) ) - ( mB * tmp1 ) );
  double c0w = ( ( ( mH * tmp2 ) + ( mG * tmp4 ) ) - ( mF * tmp0 ) );
  double di  = ( 1.0 / ( ( ( ( mA * c0x ) + ( mE * c0y ) ) + ( mI * c0z ) ) + ( mM * c0w ) ) );
  double c1x = mI * tmp1, c1y = mM * tmp0, c1z = mA * tmp1, c1w = mE * tmp0;
  double c2x = mI * tmp5, c2y = mM * tmp4, c2z = mA * tmp5, c2w = mE * tmp4;
  double c3x = mI * tmp3, c3y = mM * tmp2, c3z = mA * tmp3, c3w = mE * tmp2;
  tmp0           = ( ( mI * mB ) - ( mA * mJ ) );
  tmp1           = ( ( mM * mF ) - ( mE * mN ) );
  tmp2           = ( ( mI * mD ) - ( mA * mL ) );
  tmp3           = ( ( mM * mH ) - ( mE * mP ) );
  tmp4           = ( ( mI * mC ) - ( mA * mK ) );
  tmp5           = ( ( mM * mG ) - ( mE * mO ) );
  c2x            = ( ( ( mL * tmp1 ) - ( mJ * tmp3 ) ) + c2x );
  c2y            = ( ( ( mP * tmp0 ) - ( mN * tmp2 ) ) + c2y );
  c2z            = ( ( ( mB * tmp3 ) - ( mD * tmp1 ) ) - c2z );
  c2w            = ( ( ( mF * tmp2 ) - ( mH * tmp0 ) ) - c2w );
  c3x            = ( ( ( mJ * tmp5 ) - ( mK * tmp1 ) ) + c3x );
  c3y            = ( ( ( mN * tmp4 ) - ( mO * tmp0 ) ) + c3y );
  c3z            = ( ( ( mC * tmp1 ) - ( mB * tmp5 ) ) - c3z );
  c3w            = ( ( ( mG * tmp0 ) - ( mF * tmp4 ) ) - c3w );
  c1x            = ( ( ( mK * tmp3 ) - ( mL * tmp5 ) ) - c1x );
  c1y            = ( ( ( mO * tmp2 ) - ( mP * tmp4 ) ) - c1y );
  c1z            = ( ( ( mD * tmp5 ) - ( mC * tmp3 ) ) + c1z );
  c1w            = ( ( ( mH * tmp4 ) - ( mG * tmp2 ) ) + c1w );
  double out[16] = { c0x, c1x, c2x, c3x, c0y, c1y, c2y, c3y,
                     c0z, c1z, c2z, c3z, c0w, c1w, c2w, c3w };
  for( int q = 0; q < 16; ++q ) {
    r[q] = out[q] * di;
  }
}
static void inverse2( const double *m, double *r ) {
  double det = m[0] * m[3] - m[1] * m[2];
  r[0]       = m[3] / det;
  r[1]       = -m[1] / det;
  r[2]       = -m[2] / det;
  r[3]       = m[0] / det;
}
// The scalar version: the crosses of the columns over det = dot( x0, cross( x1, x2 ) ).
static void inverse3( const double *m, double *r ) {
  double x[3][3], c[3][3];
  for( int j = 0; j < 3; ++j ) {
    for( int i = 0; i < 3; ++i ) {
      x[j][i] = m[i * 3 + j];
    }
  }
  for( int k = 0; k < 3; ++k ) {
    const double *a = x[( k + 1 ) % 3], *b = x[( k + 2 ) % 3];
    c[k][0] = a[1] * b[2] - a[2] * b[1];
    c[k][1] = a[2] * b[0] - a[0] * b[2];
    c[k][2] = a[0] * b[1] - a[1] * b[0];
  }
  double det = x[0][0] * c[0][0] + x[0][1] * c[0][1] + x[0][2] * c[0][2];
  for( int k = 0; k < 3; ++k ) {
    for( int i = 0; i < 3; ++i ) {
      r[k * 3 + i] = c[k][i] / det;
    }
  }
}

template <int N, typename M, typename V>
static void check_mat(
  const char *name, const double *ea, const double *eb, const double *ev, double s
) {
  M      a = make_m( ea, (M *)nullptr ), b = make_m( eb, (M *)nullptr );
  V      v = make<V>( ev, N );
  double e[16];
  // clang-format off
#define MCHECK( OPNAME, LIB, EXPR )                                                                  for( int k = 0; k < N * N; ++k ) {                                                                   e[k] = EXPR;                                                                                     }                                                                                                  check_m<N>( name, OPNAME, LIB, e );
  // clang-format on
  MCHECK( "ctor", a, ea[k] )
  MCHECK( "ctor(s)", M( s ), s )
  MCHECK( "-a", -a, -ea[k] )
  MCHECK( "a+b", a + b, ea[k] + eb[k] )
  MCHECK( "a-b", a - b, ea[k] - eb[k] )
  MCHECK( "a*s", a * s, ea[k] * s )
  MCHECK( "s*a", s * a, ea[k] * s )
  MCHECK( "a/s", a / s, N == 4 ? ea[k] * ( 1 / s ) : ea[k] / s )
  MCHECK( "per_elem_mul", per_elem_mul( a, b ), ea[k] * eb[k] )
  MCHECK( "transpose", transpose( a ), ea[( k % N ) * N + k / N] ) {
    M t = a;
    t += b;
    MCHECK( "+=", t, ea[k] + eb[k] )
    t = a;
    t -= b;
    MCHECK( "-=", t, ea[k] - eb[k] )
    t = a;
    t *= s;
    MCHECK( "*=s", t, ea[k] * s )
    t = a;
    t /= s;
    MCHECK( "/=s", t, N == 4 ? ea[k] * ( 1 / s ) : ea[k] / s )
  }
#undef MCHECK
  // a * b, row by row in the scalar order
  for( int i = 0; i < N; ++i ) {
    for( int j = 0; j < N; ++j ) {
      double acc = ea[i * N] * eb[j];
      for( int k = 1; k < N; ++k ) {
        acc = acc + ea[i * N + k] * eb[k * N + j];
      }
      e[i * N + j] = acc;
    }
  }
  check_m<N>( name, "a*b", a * b, e );
  M t = a;
  t *= b;
  check_m<N>( name, "*=", t, e );
  // v * m and m * v
  double ve[4];
  for( int j = 0; j < N; ++j ) {
    double acc = ev[0] * ea[j];
    for( int k = 1; k < N; ++k ) {
      acc = acc + ev[k] * ea[k * N + j];
    }
    ve[j] = acc;
  }
  char op[64];
  snprintf( op, sizeof( op ), "%s v*m", name );
  check( op, ( v * a ).to256d(), ve, N );
  for( int i = 0; i < N; ++i ) {
    double acc = ea[i * N] * ev[0];
    for( int k = 1; k < N; ++k ) {
      acc = acc + ea[i * N + k] * ev[k];
    }
    ve[i] = acc;
  }
  snprintf( op, sizeof( op ), "%s m*v", name );
  check( op, ( a * v ).to256d(), ve, N );
  snprintf( op, sizeof( op ), "%s determinant", name );
  check_s( op, determinant( a ), N == 2 ? det2( ea ) : N == 3 ? det3( ea ) : det4( ea ) );
  if( N == 2 ) {
    inverse2( ea, e );
  } else if( N == 3 ) {
    inverse3( ea, e );
  } else {
    inverse4( ea, e );
  }
  check_m<N>( name, "inverse", inverse( a ), e );
  bool eq = true, ne = false, self = true;
  for( int k = 0; k < N * N; ++k ) {
    eq   = eq && ea[k] == eb[k];
    ne   = ne || ea[k] != eb[k];
    self = self && ea[k] == ea[k];
  }
  snprintf( op, sizeof( op ), "%s ==", name );
  check_b( op, a == b, eq );
  check_b( op, a == a, self );
  snprintf( op, sizeof( op ), "%s !=", name );
  check_b( op, a != b, ne );
  // Conversions from float rows and from vec_union rows whose unused lanes hold other values.
  __m128    f[4];
  vec_union u[4];
  for( int i = 0; i < N; ++i ) {
    float fl[4] =
      { (float)ea[i * N], (float)ea[i * N + 1], (float)ea[( i * N + 2 ) % ( N * N )], 7.0f };
    f[i] = _mm_loadu_ps( fl );
    for( int j = 0; j < N; ++j ) {
      e[i * N + j] = (double)fl[j];
    }
    u[i] = N == 4 ? make_vec_union( ea[i * 4], ea[i * 4 + 1], ea[i * 4 + 2], ea[i * 4 + 3] ) :
                    make_vec_union( ea[i * N], ea[i * N + 1], N == 3 ? ea[i * N + 2] : -0.0, s );
  }
  if( N == 2 ) {
    check_m<N>( name, "from float", mat2( f[0], f[1] ), e );
    check_m<N>( name, "from vec_union", mat2( u[0], u[1] ), ea );
  } else if( N == 3 ) {
    check_m<N>( name, "from float", mat3( f[0], f[1], f[2] ), e );
    check_m<N>( name, "from vec_union", mat3( u[0], u[1], u[2] ), ea );
  } else {
    check_m<N>( name, "from float", mat4( f[0], f[1], f[2], f[3] ), e );
    check_m<N>( name, "from vec_union", mat4( u[0], u[1], u[2], u[3] ), ea );
  }
  for( int k = 0; k < N * N; ++k ) {
    e[k] = k % ( N + 1 ) == 0 ? 1.0 : 0.0;
  }
  check_m<N>( name, "identity", M::identity(), e );
}

static void check_extra( const double *pa, const double *pb ) {
  vec2   a2( pa[0], pa[1] );
  double e[3];
  e[0] = -pa[1];
  e[1] = pa[0];
  check( "vec2 rot_90", rot_90( a2 ).to256d(), e, 2 );
  e[0] = pa[1];
  e[1] = -pa[0];
  check( "vec2 rot_n90", rot_n90( a2 ).to256d(), e, 2 );
  vec3 a3( pa[0], pa[1], pa[2] ), b3( pb[0], pb[1], pb[2] );
  e[0] = pa[1] * pb[2] - pa[2] * pb[1];
  e[1] = pa[2] * pb[0] - pa[0] * pb[2];
  e[2] = pa[0] * pb[1] - pa[1] * pb[0];
  check( "vec3 cross", cross( a3, b3 ).to256d(), e, 3 );
  // Conversions from and to float and vec_union.
  __m128 f = _mm_setr_ps( (float)pa[0], (float)pa[1], (float)pa[2], (float)pa[3] );
  double ef[4];
  for( int i = 0; i < 4; ++i ) {
    ef[i] = (double)(float)pa[i];
  }
  check( "vec2 from float", vec2( f ).to256d(), ef, 2 );
  check( "vec3 from float", vec3( f ).to256d(), ef, 3 );
  check( "vec4 from float", vec4( f ).to256d(), ef, 4 );
  vec_union u = make_vec_union( pa[0], pa[1], pa[2], pa[3] );
  check( "vec2 from vec_union", vec2( u ).to256d(), pa, 2 );
  check( "vec3 from vec_union", vec3( u ).to256d(), pa, 3 );
  check( "vec4 from vec_union", vec4( u ).to256d(), pa, 4 );
  float back[4];
  _mm_storeu_ps( back, vec4( pa[0], pa[1], pa[2], pa[3] ).to128() );
  for( int i = 0; i < 4; ++i ) {
    check_s( "vec4 to128", (double)back[i], (double)(float)pa[i] );
  }
}

int main() {
  std::mt19937_64                        rng( 12345 );
  std::uniform_real_distribution<double> dist( -10.0, 10.0 );
  const double                           inf = std::numeric_limits<double>::infinity();
  const double                           nan = std::numeric_limits<double>::quiet_NaN();
  for( int k = 0; k < 1000000; ++k ) {
    double p[3][4];
    for( int j = 0; j < 3; ++j ) {
      for( int i = 0; i < 4; ++i ) {
        p[j][i] = dist( rng );
      }
    }
    if( k % 5 == 0 ) {
      p[0][k % 4]         = ( k / 5 ) % 2 ? 0.0 : -0.0;
      p[1][( k + 1 ) % 4] = ( k / 5 ) % 2 ? -0.0 : 0.0;
    }
    if( k % 13 == 0 ) {
      p[k % 2][k % 4] = ( k / 13 ) % 2 ? inf : -inf;
    }
    if( k % 17 == 0 ) {
      p[k % 3][( k + 2 ) % 4] = nan;
    }
    if( k % 7 == 0 ) {
      p[1][k % 4] = p[0][k % 4]; // some equal lanes for == and !=
    }
    if( k % 11 == 0 ) {
      for( int i = 0; i < 4; ++i ) {
        p[1][i] = p[0][i];
      }
    }
    double s = k % 9 == 0 ? ( k % 2 ? 0.0 : -0.0 ) : dist( rng );
    check_type<vec2>( "vec2", 2, p[0], p[1], p[2], s );
    check_type<vec3>( "vec3", 3, p[0], p[1], p[2], s );
    check_type<vec4>( "vec4", 4, p[0], p[1], p[2], s );
    check_quat( p[0], p[1], p[2], s );
    double m[3][9];
    for( int j = 0; j < 3; ++j ) {
      for( int i = 0; i < 9; ++i ) {
        int q   = j * 4 + i;
        m[j][i] = p[( q / 4 ) % 3][q % 4];
      }
    }
    double m2b[4] = { p[1][0], p[1][1], p[1][2], p[1][3] };
    check_mat<2, mat2, vec2>( "mat2", p[0], m2b, p[2], s );
    check_mat<3, mat3, vec3>( "mat3", m[0], m[1], m[2], s );
    double m4[3][16];
    for( int j = 0; j < 3; ++j ) {
      for( int i = 0; i < 16; ++i ) {
        m4[j][i] = p[( j + i / 4 ) % 3][i % 4];
      }
    }
    check_mat<4, mat4, vec4>( "mat4", m4[0], m4[1], m4[2], s );
    check_extra( p[0], p[1] );
  }
  printf( "%s: %lld checks, %lld differ\n", path, g_checked, g_bad );
  return g_bad == 0 ? 0 : 1;
}
