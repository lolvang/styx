// Checks the double vec2, vec3, vec4 and quat operations of the library against the scalar formulas
// (src/vecmath/double/), bit for bit, on all four lanes: the lanes a type does not use must stay
// +0. Any NaN counts as equal to any NaN. Comparisons (==, !=) must give the scalar result.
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
  e[0] = ( ( ar * bi ) + ( ai * br ) + ( aj * bk ) - ( ak * bj ) );
  e[1] = ( ( ar * bj ) + ( aj * br ) + ( ak * bi ) - ( ai * bk ) );
  e[2] = ( ( ar * bk ) + ( ak * br ) + ( ai * bj ) - ( aj * bi ) );
  e[3] = ( ( ar * br ) - ( ai * bi ) - ( aj * bj ) - ( ak * bk ) );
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
    check_extra( p[0], p[1] );
  }
  printf( "%s: %lld checks, %lld differ\n", path, g_checked, g_bad );
  return g_bad == 0 ? 0 : 1;
}
