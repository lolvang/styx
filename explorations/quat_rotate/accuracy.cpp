// Accuracy of two rotate formulas against the exact rotation, for unit quaternions and for
// quaternions whose length has drifted from 1. See README.md.
//
// sandwich: q * quat( v, 0 ) * conj( q ), the vector part (styx's rotate):
//   t   = r v + u x v               (each element a sum of three products)
//   tr  = -dot( u, v )
//   out = r t - tr u - t x u
// cross: the sandwich multiplied out with |q| = 1 (styx's rotate_fast, since 2026-12-08):
//   t   = 2 cross( u, v )
//   out = v + r t + cross( u, t )
// with q = ( u, r ). Both are computed plain and fused (the library's order with and without
// VECMATH_HAS_FMA).
//
// The reference is the exact rotation by q / |q| in double-double: the exact sandwich divided by
// |q|^2. For a unit q both formulas are a rotation; for |q|^2 = 1 + d the sandwich gives the
// rotation scaled by 1 + d, and the cross form gives R v + d ( R v - v ). The error is printed in
// ulps of |v| (2^-23 |v| for float, 2^-52 |v| for double), per element.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#include <cmath>
#include <cstdio>
#include <random>

struct dd {
  double hi, lo;
};

static dd two_sum( double a, double b ) {
  double s  = a + b;
  double bb = s - a;
  double e  = ( a - ( s - bb ) ) + ( b - bb );
  return dd{ s, e };
}

static dd add( const dd &a, const dd &b ) {
  dd s = two_sum( a.hi, b.hi );
  dd t = two_sum( a.lo, b.lo );
  s.lo += t.hi;
  s = two_sum( s.hi, s.lo );
  s.lo += t.lo;
  return two_sum( s.hi, s.lo );
}

static dd neg( const dd &a ) { return dd{ -a.hi, -a.lo }; }

static dd prod( double a, double b ) {
  double p = a * b;
  return dd{ p, std::fma( a, b, -p ) };
}

// a * b for a double-double a and a double b, to about 100 bits.
static dd mul( const dd &a, double b ) {
  dd p = prod( a.hi, b );
  p.lo += a.lo * b;
  return two_sum( p.hi, p.lo );
}

static dd mul( const dd &a, const dd &b ) {
  dd p = prod( a.hi, b.hi );
  p.lo += a.hi * b.lo + a.lo * b.hi;
  return two_sum( p.hi, p.lo );
}

// a / b, to about 100 bits.
static dd div( const dd &a, const dd &b ) {
  double q1 = a.hi / b.hi;
  dd     r  = add( a, neg( mul( b, q1 ) ) );
  double q2 = r.hi / b.hi;
  r         = add( r, neg( mul( b, q2 ) ) );
  double q3 = r.hi / b.hi;
  dd     q  = two_sum( q1, q2 );
  return add( q, dd{ q3, 0 } );
}

template <typename T> T fmadd( bool fused, T a, T b, T c ) {
  return fused ? T( std::fma( a, b, c ) ) : T( a * b + c );
}
template <typename T> T fmsub( bool fused, T a, T b, T c ) {
  return fused ? T( std::fma( a, b, -c ) ) : T( a * b - c );
}
template <typename T> T fnmadd( bool fused, T a, T b, T c ) {
  return fused ? T( std::fma( -a, b, c ) ) : T( c - a * b );
}

// styx's sandwich formula (scalar/quat_float.inl until 2026-12-08), r = [ i j k r ].
template <typename T> void rotate_sandwich( bool f, const T *v, const T *q, T *o ) {
  T i = q[0], j = q[1], k = q[2], r = q[3];
  T ti = fnmadd( f, k, v[1], fmadd( f, r, v[0], j * v[2] ) );
  T tj = fnmadd( f, i, v[2], fmadd( f, r, v[1], k * v[0] ) );
  T tk = fnmadd( f, j, v[0], fmadd( f, r, v[2], i * v[1] ) );
  T kk = k * v[2];
  T tr = -( fmadd( f, i, v[0], j * v[1] ) + kk );
  o[0] = fmadd( f, tk, j, fnmadd( f, tj, k, fmsub( f, ti, r, tr * i ) ) );
  o[1] = fmadd( f, ti, k, fnmadd( f, tk, i, fmsub( f, tj, r, tr * j ) ) );
  o[2] = fmadd( f, tj, i, fnmadd( f, ti, j, fmsub( f, tk, r, tr * k ) ) );
}

// vec3's cross: each element fmsub( a, b, c d ).
template <typename T> void cross( bool f, const T *a, const T *b, T *o ) {
  o[0] = fmsub( f, a[1], b[2], a[2] * b[1] );
  o[1] = fmsub( f, a[2], b[0], a[0] * b[2] );
  o[2] = fmsub( f, a[0], b[1], a[1] * b[0] );
}

// The cross form: t = cross( u, v ) doubled (exact), out = fmadd( r, t, v ) + cross( u, t ).
template <typename T> void rotate_cross( bool f, const T *v, const T *q, T *o ) {
  T t[3], c[3];
  cross( f, q, v, t );
  for( int e = 0; e < 3; ++e ) {
    t[e] = t[e] + t[e];
  }
  cross( f, q, t, c );
  for( int e = 0; e < 3; ++e ) {
    o[e] = fmadd( f, q[3], t[e], v[e] ) + c[e];
  }
}

struct Stat {
  double sum = 0, max = 0;
  long   n = 0;
  void   add_value( double c, const dd &e, double unit ) {
    double err = std::fabs( ( c - e.hi ) - e.lo ) / unit;
    sum += err;
    if( err > max ) {
      max = err;
    }
    ++n;
  }
};

// drift: |q|^2 = 1 + drift ulps of 1 (0: q normalised in double, then rounded to T); compose: q is
// the product of 64 random unit quaternions in T, never renormalised, as an orientation that is
// updated every frame.
template <typename T> void run( const char *type, const char *name, int drift, bool compose ) {
  std::mt19937_64                        rng( 777 + drift + ( compose ? 1000 : 0 ) );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  const double                           ulp   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int                              count = 400000;
  Stat                                   st[4];
  double                                 len_err_sum = 0;
  auto                                   unit_quat   = [&]( T *q ) {
    double d[4], l = 0;
    for( int e = 0; e < 4; ++e ) {
      d[e] = u( rng );
      l += d[e] * d[e];
    }
    l = std::sqrt( l );
    for( int e = 0; e < 4; ++e ) {
      q[e] = T( d[e] / l );
    }
  };
  for( int n = 0; n < count; ++n ) {
    T q[4], v[3];
    unit_quat( q );
    if( compose ) {
      for( int s = 0; s < 63; ++s ) {
        T p[4], a[4] = { q[0], q[1], q[2], q[3] };
        unit_quat( p );
        // a * p, styx's pairwise order, plain
        q[0] = ( a[3] * p[0] + a[0] * p[3] ) + ( a[1] * p[2] - a[2] * p[1] );
        q[1] = ( a[3] * p[1] + a[1] * p[3] ) + ( a[2] * p[0] - a[0] * p[2] );
        q[2] = ( a[3] * p[2] + a[2] * p[3] ) + ( a[0] * p[1] - a[1] * p[0] );
        q[3] = ( a[3] * p[3] - a[0] * p[0] ) - ( a[1] * p[1] + a[2] * p[2] );
      }
    } else if( drift != 0 ) {
      // scale so |q|^2 = 1 + drift ulps: each element times 1 + drift ulps / 2
      double s = 1 + drift * ulp / 2;
      for( int e = 0; e < 4; ++e ) {
        q[e] = T( q[e] * s );
      }
    }
    for( int e = 0; e < 3; ++e ) {
      v[e] = T( u( rng ) );
    }

    // reference: the exact sandwich in double-double, divided by |q|^2
    const double i = q[0], j = q[1], k = q[2], r = q[3];
    const double vi = v[0], vj = v[1], vk = v[2];
    dd           ti = add( add( prod( r, vi ), prod( j, vk ) ), prod( -k, vj ) );
    dd           tj = add( add( prod( r, vj ), prod( k, vi ) ), prod( -i, vk ) );
    dd           tk = add( add( prod( r, vk ), prod( i, vj ) ), prod( -j, vi ) );
    dd           tr = neg( add( add( prod( i, vi ), prod( j, vj ) ), prod( k, vk ) ) );
    dd           n2 = add( add( prod( i, i ), prod( j, j ) ), add( prod( k, k ), prod( r, r ) ) );
    const dd     tt[3] = { ti, tj, tk };
    const double qq[3] = { i, j, k };
    len_err_sum += std::fabs( n2.hi - 1 ) / ulp;
    const double vlen = std::sqrt( vi * vi + vj * vj + vk * vk );

    T o[4][3];
    rotate_sandwich( false, v, q, o[0] );
    rotate_sandwich( true, v, q, o[1] );
    rotate_cross( false, v, q, o[2] );
    rotate_cross( true, v, q, o[3] );
    for( int e = 0; e < 3; ++e ) {
      const int e1 = ( e + 1 ) % 3, e2 = ( e + 2 ) % 3;
      dd        s = add(
        add( mul( tt[e], r ), neg( mul( tr, qq[e] ) ) ),
        add( neg( mul( tt[e1], qq[e2] ) ), mul( tt[e2], qq[e1] ) )
      );
      dd ref = div( s, n2 );
      for( int f = 0; f < 4; ++f ) {
        st[f].add_value( o[f][e], ref, ulp * vlen );
      }
    }
  }
  printf(
    "  %-6s %-22s | |q|^2-1 %7.1f | %6.2f %7.2f | %6.2f %7.2f | %6.2f %7.2f | %6.2f %7.2f\n", type,
    name, len_err_sum / count, st[0].sum / st[0].n, st[0].max, st[1].sum / st[1].n, st[1].max,
    st[2].sum / st[2].n, st[2].max, st[3].sum / st[3].n, st[3].max
  );
}

template <typename T> void run_all( const char *type ) {
  run<T>( type, "unit", 0, false );
  run<T>( type, "drift 4 ulps", 4, false );
  run<T>( type, "drift 16 ulps", 16, false );
  run<T>( type, "drift 64 ulps", 64, false );
  run<T>( type, "drift 256 ulps", 256, false );
  run<T>( type, "64 products, no norm", 0, true );
}

int main() {
  printf( "rotate error against the exact rotation by q / |q|, ulps of |v| per element\n" );
  printf( "(mean, max; |q|^2-1 is the mean drift in ulps of 1)\n\n" );
  printf(
    "  %-6s %-22s | %-16s | %-14s | %-14s | %-14s | %-14s\n", "type", "quaternions", "",
    "sandwich plain", "sandwich fused", "cross plain", "cross fused"
  );
  run_all<float>( "float" );
  run_all<double>( "double" );
  return 0;
}
