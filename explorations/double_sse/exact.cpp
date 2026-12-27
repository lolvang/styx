// Checks the double vec2, vec3, vec4, quat, mat2, mat3 and mat4 operations of the library against
// the scalar formulas (src/vecmath/scalar/), bit for bit, on all four lanes: the lanes a type does
// not use must stay +0. Any NaN counts as equal to any NaN. Comparisons (==, !=) must give the
// scalar result.
//
// Build it once per CPU level (python build.py explore double-sse-exact runs v2, v1 and the scalar level; the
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

// a * b + c and a * b - c as the library computes them (fmadd, fmsub): fused with
// VECMATH_HAS_FMA, at v3 and v4. The library fuses the vector operations' dot, len, norm and cross
// since 2026-12-04, the quat product and rotate and the mat2, mat3 and mat4 operations since
// 2026-12-05.
static double mul_add( double a, double b, double c ) {
#if defined( VECMATH_HAS_FMA )
  return std::fma( a, b, c );
#else
  return a * b + c;
#endif
}
static double mul_sub( double a, double b, double c ) {
#if defined( VECMATH_HAS_FMA )
  return std::fma( a, b, -c );
#else
  return a * b - c;
#endif
}
// c - a * b (fnmadd)
static double nmul_add( double a, double b, double c ) {
#if defined( VECMATH_HAS_FMA )
  return std::fma( -a, b, c );
#else
  return c - a * b;
#endif
}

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
  vec_union u = helpers::make_vec_union( r, 0, 0, 0 );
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
  // Sums in the scalar order and fusion.
  double d = mul_add( pa[0], pb[0], pa[1] * pb[1] );
  double l = mul_add( pa[0], pa[0], pa[1] * pa[1] );
  for( int i = 2; i < n; ++i ) {
    d = d + pa[i] * pb[i];
    l = l + pa[i] * pa[i];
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
  // The product, as the scalar code writes it ([ i j k r ]): each pair fused on its first product
  // with VECMATH_HAS_FMA.
  double ai = pa[0], aj = pa[1], ak = pa[2], ar = pa[3];
  double bi = pb[0], bj = pb[1], bk = pb[2], br = pb[3];
  e[0] = mul_add( ar, bi, ai * br ) + mul_add( aj, bk, -ak * bj );
  e[1] = mul_add( ar, bj, -ai * bk ) + mul_add( aj, br, ak * bi );
  e[2] = mul_add( ar, bk, ai * bj ) + mul_add( -aj, bi, ak * br );
  e[3] = mul_add( ar, br, -ai * bi ) + mul_add( -aj, bj, -ak * bk );
  check( "quat a*b", ( a * b ).to256d(), e, 4 );
  quat t = a;
  t *= b;
  check( "quat *=", t.to256d(), e, 4 );
  // rotate( v, r ) with v = the first three of b and r = a.
  vec3 v( bi, bj, bk );
  // with VECMATH_HAS_FMA every product of t and of the result fused into its sum (c - x y is
  // mul_add( -x, y, c ), the same bits fused or not), tr as vec3's dot
  double ti = mul_add( -ak, bj, mul_add( ar, bi, aj * bk ) );
  double tj = mul_add( -ai, bk, mul_add( ar, bj, ak * bi ) );
  double tk = mul_add( -aj, bi, mul_add( ar, bk, ai * bj ) );
  double tr = -( mul_add( ai, bi, aj * bj ) + ak * bk );
  e[0]      = mul_add( tk, aj, mul_add( -tj, ak, mul_sub( ti, ar, tr * ai ) ) );
  e[1]      = mul_add( ti, ak, mul_add( -tk, ai, mul_sub( tj, ar, tr * aj ) ) );
  e[2]      = mul_add( tj, ai, mul_add( -ti, aj, mul_sub( tk, ar, tr * ak ) ) );
  check( "quat rotate", rotate( v, a ).to256d(), e, 3 );
  e[0] = bi;
  e[1] = bj;
  e[2] = bk;
  e[3] = s;
  check( "quat ctor(v,s)", quat( v, s ).to256d(), e, 4 );
  // Sums in the scalar order and fusion.
  double d  = ( mul_add( ai, bi, aj * bj ) + ak * bk ) + ar * br;
  double l  = ( mul_add( ai, ai, aj * aj ) + ak * ak ) + ar * ar;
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
  vec_union_f f;
  for( int i = 0; i < 4; ++i ) {
    f.a[i] = (float)pa[i];
  }
  for( int i = 0; i < 4; ++i ) {
    e[i] = (double)(float)pa[i];
  }
  check( "quat from float", quat( f ).to256d(), e, 4 );
  const vec_union_f back = a.to128();
  for( int i = 0; i < 4; ++i ) {
    check_s( "quat to128", (double)back.a[i], (double)(float)pa[i] );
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
    check( full, m( uint32( i ) ), e + i * N, N );
  }
}
static double det2( const double *m ) { return mul_sub( m[0], m[3], m[1] * m[2] ); }
static double det3( const double *m ) {
  double a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
  double s = mul_add( a * e, i, b * f * g );
  s        = mul_add( c * d, h, s );
  s        = nmul_add( c * e, g, s );
  s        = nmul_add( b * d, i, s );
  return nmul_add( a * f, h, s );
}
// The scalar determinant: Laplace expansion along rows 0 and 1
// (src/vecmath/scalar/mat4_double.inl).
static double det4( const double *M ) {
  double m00 = M[0], m01 = M[1], m02 = M[2], m03 = M[3], m10 = M[4], m11 = M[5], m12 = M[6];
  double m13 = M[7], m20 = M[8], m21 = M[9], m22 = M[10], m23 = M[11], m30 = M[12], m31 = M[13];
  double m32 = M[14], m33 = M[15];
  double a01 = mul_sub( m00, m11, m01 * m10 ), a12 = mul_sub( m01, m12, m02 * m11 );
  double a23 = mul_sub( m02, m13, m03 * m12 ), a30 = mul_sub( m03, m10, m00 * m13 );
  double a02 = mul_sub( m00, m12, m02 * m10 ), a13 = mul_sub( m01, m13, m03 * m11 );
  double b01 = mul_sub( m20, m31, m21 * m30 ), b12 = mul_sub( m21, m32, m22 * m31 );
  double b23 = mul_sub( m22, m33, m23 * m32 ), b30 = mul_sub( m23, m30, m20 * m33 );
  double b02 = mul_sub( m20, m32, m22 * m30 ), b13 = mul_sub( m21, m33, m23 * m31 );
  double s0 = mul_sub( a01, b23, a02 * b13 ), s1 = mul_sub( a12, -b30, a13 * b02 );
  return mul_add( a23, b01, s0 ) + mul_add( a30, -b12, s1 );
}
// The scalar inverse: the 2x2 block method (src/vecmath/scalar/mat4_double.inl).
static void inverse4( const double *M, double *r ) {
  double a0 = M[0], a1 = M[1], b0 = M[2], b1 = M[3], a2 = M[4], a3 = M[5], b2 = M[6], b3 = M[7];
  double c0 = M[8], c1 = M[9], d0 = M[10], d1 = M[11], c2 = M[12], c3 = M[13], d2 = M[14];
  double d3    = M[15];
  double det_a = mul_sub( a0, a3, a1 * a2 ), det_b = mul_sub( b0, b3, b1 * b2 );
  double det_c = mul_sub( c0, c3, c1 * c2 ), det_d = mul_sub( d0, d3, d1 * d2 );
  double dc0 = mul_sub( d3, c0, d1 * c2 ), dc1 = mul_sub( d3, c1, d1 * c3 );
  double dc2 = mul_sub( d0, c2, d2 * c0 ), dc3 = mul_sub( d0, c3, d2 * c1 );
  double ab0 = mul_sub( a3, b0, a1 * b2 ), ab1 = mul_sub( a3, b1, a1 * b3 );
  double ab2 = mul_sub( a0, b2, a2 * b0 ), ab3 = mul_sub( a0, b3, a2 * b1 );
  double x0 = mul_sub( det_d, a0, mul_add( b0, dc0, b1 * dc2 ) );
  double x1 = mul_sub( det_d, a1, mul_add( b1, dc3, b0 * dc1 ) );
  double x2 = mul_sub( det_d, a2, mul_add( b2, dc0, b3 * dc2 ) );
  double x3 = mul_sub( det_d, a3, mul_add( b3, dc3, b2 * dc1 ) );
  double y0 = mul_sub( det_b, c0, mul_sub( d0, ab3, d1 * ab2 ) );
  double y1 = mul_sub( det_b, c1, mul_sub( d1, ab0, d0 * ab1 ) );
  double y2 = mul_sub( det_b, c2, mul_sub( d2, ab3, d3 * ab2 ) );
  double y3 = mul_sub( det_b, c3, mul_sub( d3, ab0, d2 * ab1 ) );
  double z0 = mul_sub( det_c, b0, mul_sub( a0, dc3, a1 * dc2 ) );
  double z1 = mul_sub( det_c, b1, mul_sub( a1, dc0, a0 * dc1 ) );
  double z2 = mul_sub( det_c, b2, mul_sub( a2, dc3, a3 * dc2 ) );
  double z3 = mul_sub( det_c, b3, mul_sub( a3, dc0, a2 * dc1 ) );
  double w0 = mul_sub( det_a, d0, mul_add( c0, ab0, c1 * ab2 ) );
  double w1 = mul_sub( det_a, d1, mul_add( c1, ab3, c0 * ab1 ) );
  double w2 = mul_sub( det_a, d2, mul_add( c2, ab0, c3 * ab2 ) );
  double w3 = mul_sub( det_a, d3, mul_add( c3, ab3, c2 * ab1 ) );
  double s  = 1.0 / ( mul_sub( a0, x3, a1 * x2 ) + mul_sub( b0, z3, b1 * z2 ) );
  // clang-format off
  double o[16] = {  x3 * s, -x1 * s,  y3 * s, -y1 * s,
               -x2 * s,  x0 * s, -y2 * s,  y0 * s,
                z3 * s, -z1 * s,  w3 * s, -w1 * s,
               -z2 * s,  z0 * s, -w2 * s,  w0 * s };
  // clang-format on
  for( int q = 0; q < 16; ++q ) {
    r[q] = o[q];
  }
}

static void inverse2( const double *m, double *r ) {
  double det = mul_sub( m[0], m[3], m[1] * m[2] );
  r[0]       = m[3] / det;
  r[1]       = -m[1] / det;
  r[2]       = -m[2] / det;
  r[3]       = m[0] / det;
}
// The scalar version: the crosses of the columns over det = dot( x0, cross( x1, x2 ) ), fused as
// the library's cross and dot.
static void inverse3( const double *m, double *r ) {
  double x[3][3], c[3][3];
  for( int j = 0; j < 3; ++j ) {
    for( int i = 0; i < 3; ++i ) {
      x[j][i] = m[i * 3 + j];
    }
  }
  for( int k = 0; k < 3; ++k ) {
    const double *a = x[( k + 1 ) % 3], *b = x[( k + 2 ) % 3];
    c[k][0] = mul_sub( a[1], b[2], a[2] * b[1] );
    c[k][1] = mul_sub( a[2], b[0], a[0] * b[2] );
    c[k][2] = mul_sub( a[0], b[1], a[1] * b[0] );
  }
  double det = mul_add( x[0][0], c[0][0], x[0][1] * c[0][1] ) + x[0][2] * c[0][2];
  for( int k = 0; k < 3; ++k ) {
    for( int i = 0; i < 3; ++i ) {
      r[k * 3 + i] = c[k][i] / det;
    }
  }
}

// x0 y0 + x1 y1 + .. in the scalar order: fmadd( x0, y0, x1 y1 ), then each further product
// fused into the sum.
static double sum_products( const double *x, const double *y, int n ) {
  double acc = mul_add( x[0], y[0], x[1] * y[1] );
  for( int k = 2; k < n; ++k ) {
    acc = mul_add( x[k], y[k], acc );
  }
  return acc;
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
  double x[4], y[4];
  for( int i = 0; i < N; ++i ) {
    for( int j = 0; j < N; ++j ) {
      for( int k = 0; k < N; ++k ) {
        x[k] = ea[i * N + k];
        y[k] = eb[k * N + j];
      }
      e[i * N + j] = sum_products( x, y, N );
    }
  }
  check_m<N>( name, "a*b", a * b, e );
  M t = a;
  t *= b;
  check_m<N>( name, "*=", t, e );
  // v * m and m * v
  double ve[4];
  for( int j = 0; j < N; ++j ) {
    for( int k = 0; k < N; ++k ) {
      y[k] = ea[k * N + j];
    }
    ve[j] = sum_products( ev, y, N );
  }
  char op[64];
  snprintf( op, sizeof( op ), "%s v*m", name );
  check( op, ( v * a ).to256d(), ve, N );
  for( int i = 0; i < N; ++i ) {
    ve[i] = sum_products( ea + i * N, ev, N );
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
  // Conversions from float rows (only with SSE2, where the matrices take __m128 rows) and from
  // vec_union rows whose unused lanes hold other values.
#if defined( VECMATH_HAS_SSE2 )
  __m128 f[4];
#endif
  vec_union u[4];
  for( int i = 0; i < N; ++i ) {
    float fl[4] =
      { (float)ea[i * N], (float)ea[i * N + 1], (float)ea[( i * N + 2 ) % ( N * N )], 7.0f };
#if defined( VECMATH_HAS_SSE2 )
    f[i] = _mm_loadu_ps( fl );
#endif
    for( int j = 0; j < N; ++j ) {
      e[i * N + j] = (double)fl[j];
    }
    u[i] = N == 4 ?
             helpers::make_vec_union( ea[i * 4], ea[i * 4 + 1], ea[i * 4 + 2], ea[i * 4 + 3] ) :
             helpers::make_vec_union( ea[i * N], ea[i * N + 1], N == 3 ? ea[i * N + 2] : -0.0, s );
  }
  if( N == 2 ) {
#if defined( VECMATH_HAS_SSE2 )
    check_m<N>( name, "from float", mat2( f[0], f[1] ), e );
#endif
    check_m<N>( name, "from vec_union", mat2( u[0], u[1] ), ea );
  } else if( N == 3 ) {
#if defined( VECMATH_HAS_SSE2 )
    check_m<N>( name, "from float", mat3( f[0], f[1], f[2] ), e );
#endif
    check_m<N>( name, "from vec_union", mat3( u[0], u[1], u[2] ), ea );
  } else {
#if defined( VECMATH_HAS_SSE2 )
    check_m<N>( name, "from float", mat4( f[0], f[1], f[2], f[3] ), e );
#endif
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
  e[0] = mul_sub( pa[1], pb[2], pa[2] * pb[1] );
  e[1] = mul_sub( pa[2], pb[0], pa[0] * pb[2] );
  e[2] = mul_sub( pa[0], pb[1], pa[1] * pb[0] );
  check( "vec3 cross", cross( a3, b3 ).to256d(), e, 3 );
  // Conversions from and to float and vec_union.
  vec_union_f f;
  for( int i = 0; i < 4; ++i ) {
    f.a[i] = (float)pa[i];
  }
  double ef[4];
  for( int i = 0; i < 4; ++i ) {
    ef[i] = (double)(float)pa[i];
  }
  check( "vec2 from float", vec2( f ).to256d(), ef, 2 );
  check( "vec3 from float", vec3( f ).to256d(), ef, 3 );
  check( "vec4 from float", vec4( f ).to256d(), ef, 4 );
  vec_union u = helpers::make_vec_union( pa[0], pa[1], pa[2], pa[3] );
  check( "vec2 from vec_union", vec2( u ).to256d(), pa, 2 );
  check( "vec3 from vec_union", vec3( u ).to256d(), pa, 3 );
  check( "vec4 from vec_union", vec4( u ).to256d(), pa, 4 );
  const vec_union_f back = vec4( pa[0], pa[1], pa[2], pa[3] ).to128();
  for( int i = 0; i < 4; ++i ) {
    check_s( "vec4 to128", (double)back.a[i], (double)(float)pa[i] );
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
