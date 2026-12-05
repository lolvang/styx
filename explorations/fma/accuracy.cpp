// Accuracy of the plain and fused forms of the vector and quaternion operations, against a
// double-double reference. See README.md.
//
// dot (2, 3 and 4 elements, float and double):
// - plain:         the unfused sum, ( ( p0 + p1 ) + p2 ) + p3, or for 4 floats
//                  ( p0 + p1 ) + ( p2 + p3 )
// - first pair:    ( fmadd( a0, b0, a1 b1 ) + p2 ) + p3
// - fused chain:   fmadd( a3, b3, fmadd( a2, b2, fmadd( a0, b0, a1 b1 ) ) )
// - fused pairs:   fmadd( a0, b0, a1 b1 ) + fmadd( a2, b2, a3 b3 )   (4 elements)
// With 2 elements all three fused forms are fmadd( a0, b0, a1 b1 ).
// cross (float and double), each element a b - c d:
// - plain:         a b - c d
// - fused:         fmsub( a, b, c d ) = fma( a, b, -( c d ) )
// quat a * b, each lane ( x0 y0 + x1 y1 ) + ( x2 y2 + x3 y3 ): plain, or each pair fused.
// rotate: plain, the first product of each sum fused, or every product fused (a chain).
// mat3 determinant, the six products aei + bfg + cdh - ceg - bdi - afh: plain, each product's
// last multiply fused into the sum (a chain, styx), or the cofactor form
// a ( ei - fh ) + b ( fg - di ) + c ( dh - eg ) (plain, or fused as vec3's cross and dot).
// mat2 and mat3 a * b, m * v and v * m are the 2- and 3-element dots above, the mat2 determinant
// and the mat3 inverse's crosses are cross's a b - c d.
// mat4 determinant (float and double), the Laplace expansion along rows 0 and 1 with the 2x2
// minors aij, bij: plain; the minors and s0, s1 fused (fmsub( a01, b23, a02 b13 ) ..); or also
// s2, s3 fused into them, fmadd( a23, b01, s0 ) + fmadd( a03, b12, s1 ).
// mat4f inverse, the 2x2 block method: plain, or each a b - c d, a b + c d and |D| A - B (D#C)
// fused on its first product (styx).
//
// styx uses the first pair for dot, except for 4 floats (vec4f, quatf), which use the fused pairs:
// the order of their sse code. The chain was tried first and made dot 40-60% slower at v3. The
// quat product fuses each pair, rotate the chain. The fused forms are computed with std::fma
// here, so this runs on any CPU.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#include <cmath>
#include <cstdio>
#include <random>

// Double-double: hi + lo, |lo| <= half an ulp of hi.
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

// The exact product of two doubles as a double-double.
static dd prod( double a, double b ) {
  double p = a * b;
  return dd{ p, std::fma( a, b, -p ) };
}

template <typename T> T fma_t( T a, T b, T c ) { return std::fma( a, b, c ); }

template <typename T> T dot_plain( const T *a, const T *b, int n ) {
  if( n == 4 && sizeof( T ) == 4 ) {
    return ( a[0] * b[0] + a[1] * b[1] ) + ( a[2] * b[2] + a[3] * b[3] );
  }
  T s = a[0] * b[0] + a[1] * b[1];
  for( int i = 2; i < n; ++i ) {
    s = s + a[i] * b[i];
  }
  return s;
}

template <typename T> T dot_first( const T *a, const T *b, int n ) {
  T s = fma_t( a[0], b[0], a[1] * b[1] );
  for( int i = 2; i < n; ++i ) {
    s = s + a[i] * b[i];
  }
  return s;
}

template <typename T> T dot_chain( const T *a, const T *b, int n ) {
  T s = fma_t( a[0], b[0], a[1] * b[1] );
  for( int i = 2; i < n; ++i ) {
    s = fma_t( a[i], b[i], s );
  }
  return s;
}

template <typename T> T dot_pairs( const T *a, const T *b ) {
  return fma_t( a[0], b[0], a[1] * b[1] ) + fma_t( a[2], b[2], a[3] * b[3] );
}

struct Stat {
  double sum = 0, max = 0;
  long   rounded = 0, n = 0;

  // c: the computed value, e: the reference, scale: the sum of the products' magnitudes, eps: the
  // type's unit roundoff times 2.
  void add_value( double c, const dd &e, double scale, double eps ) {
    double err = std::fabs( ( c - e.hi ) - e.lo );
    double nw  = scale > 0 ? err / ( eps * scale ) : 0;
    sum += nw;
    if( nw > max ) {
      max = nw;
    }
    // eps = 2^-23: float, whose correctly rounded value is e.hi rounded to float.
    if( c == ( eps > 0x1p-30 ? double( float( e.hi ) ) : e.hi ) ) {
      ++rounded;
    }
    ++n;
  }
  void print( const char *name ) const {
    printf(
      "    %-12s  error mean %.4f  max %.3f  correctly rounded %6.2f%%\n", name, sum / n, max,
      100.0 * rounded / n
    );
  }
};

// set 0: elements in [-1, 1]; 1: b nearly orthogonal to a, so the dot cancels to about 1e-3 of
// the products' size.
template <typename T> void fill( std::mt19937_64 &rng, int set, int n, T *a, T *b ) {
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  double                                 da[4], db[4];
  for( int i = 0; i < n; ++i ) {
    da[i] = u( rng );
    db[i] = u( rng );
  }
  if( set == 1 ) {
    double ab = 0, aa = 0;
    for( int i = 0; i < n; ++i ) {
      ab += da[i] * db[i];
      aa += da[i] * da[i];
    }
    for( int i = 0; i < n; ++i ) {
      db[i] = db[i] - ab / aa * da[i] + 1e-3 * u( rng );
    }
  }
  for( int i = 0; i < n; ++i ) {
    a[i] = T( da[i] );
    b[i] = T( db[i] );
  }
}

template <typename T> void run_dot( const char *type, int n, int set ) {
  std::mt19937_64 rng( 777 + n );
  const double    eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int       count = 2000000;
  Stat            plain, first, chain, pairs;
  for( int t = 0; t < count; ++t ) {
    T a[4], b[4];
    fill( rng, set, n, a, b );
    dd     e     = prod( a[0], b[0] );
    double scale = std::fabs( double( a[0] ) * b[0] );
    for( int i = 1; i < n; ++i ) {
      e = add( e, prod( a[i], b[i] ) );
      scale += std::fabs( double( a[i] ) * b[i] );
    }
    plain.add_value( dot_plain( a, b, n ), e, scale, eps );
    first.add_value( dot_first( a, b, n ), e, scale, eps );
    chain.add_value( dot_chain( a, b, n ), e, scale, eps );
    if( n == 4 ) {
      pairs.add_value( dot_pairs( a, b ), e, scale, eps );
    }
  }
  printf( "  %s dot, %d elements\n", type, n );
  plain.print( "plain" );
  if( n > 2 ) {
    first.print( "first pair" );
  }
  chain.print( n > 2 ? "fused chain" : "fused" );
  if( n == 4 ) {
    pairs.print( "fused pairs" );
  }
}

template <typename T> void run_cross( const char *type, int set ) {
  std::mt19937_64 rng( 999 );
  const double    eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int       count = 2000000;
  Stat            plain, fused;
  for( int t = 0; t < count; ++t ) {
    T a[4], b[4];
    fill( rng, set, 3, a, b );
    if( set == 1 ) { // b nearly parallel to a: the elements cancel
      std::uniform_real_distribution<double> u( -1.0, 1.0 );
      for( int i = 0; i < 3; ++i ) {
        b[i] = T( a[i] * 1.5 + 1e-3 * u( rng ) );
      }
    }
    const int i0[3] = { 1, 2, 0 }, i1[3] = { 2, 0, 1 };
    for( int k = 0; k < 3; ++k ) {
      T      x = a[i0[k]], y = b[i1[k]], z = a[i1[k]], w = b[i0[k]];
      dd     e     = add( prod( x, y ), prod( -z, w ) );
      double scale = std::fabs( double( x ) * y ) + std::fabs( double( z ) * w );
      plain.add_value( x * y - z * w, e, scale, eps );
      fused.add_value( fma_t( x, y, -( z * w ) ), e, scale, eps );
    }
  }
  printf( "  %s cross\n", type );
  plain.print( "plain" );
  fused.print( "fused" );
}

// a double-double times a double.
static dd mul( const dd &a, double b ) {
  dd p = prod( a.hi, b );
  p.lo += a.lo * b;
  return two_sum( p.hi, p.lo );
}
static dd neg( const dd &a ) { return dd{ -a.hi, -a.lo }; }

// The quaternion product a * b, [ i j k r ]: lane l is ( x0 y0 + x1 y1 ) + ( x2 y2 + x3 y3 ), the
// styx order ( ro + io ) + ( jo + ko ) with the formula's signs on the a factor.
template <typename T> void quat_terms( const T *a, const T *b, T x[4][4], T y[4][4] ) {
  const T ai = a[0], aj = a[1], ak = a[2], ar = a[3];
  const T bi = b[0], bj = b[1], bk = b[2], br = b[3];
  const T xs[4][4] =
    { { ar, ai, aj, -ak }, { ar, -ai, aj, ak }, { ar, ai, -aj, ak }, { ar, -ai, -aj, -ak } };
  const T ys[4][4] =
    { { bi, br, bk, bj }, { bj, bk, br, bi }, { bk, bj, bi, br }, { br, bi, bj, bk } };
  for( int l = 0; l < 4; ++l ) {
    for( int i = 0; i < 4; ++i ) {
      x[l][i] = xs[l][i];
      y[l][i] = ys[l][i];
    }
  }
}

// plain, or each pair fused on its first product.
template <typename T> void quat_mul_form( const T *a, const T *b, T *o, bool fused ) {
  T x[4][4], y[4][4];
  quat_terms( a, b, x, y );
  for( int l = 0; l < 4; ++l ) {
    if( fused ) {
      o[l] =
        fma_t( x[l][0], y[l][0], x[l][1] * y[l][1] ) + fma_t( x[l][2], y[l][2], x[l][3] * y[l][3] );
    } else {
      o[l] = ( x[l][0] * y[l][0] + x[l][1] * y[l][1] ) + ( x[l][2] * y[l][2] + x[l][3] * y[l][3] );
    }
  }
}

// rotate( v, r ) = r * quat( v, 0 ) * conj( r ), r = [ ri rj rk rr ]. form 0: plain, 1: the first
// product of each sum fused, 2: every product fused (a chain); tr as fmadd( ri, vi, rj vj ) + rk vk
// in 1 and 2.
template <typename T> void rotate_form( const T *v, const T *r, T *o, int form ) {
  const T ri = r[0], rj = r[1], rk = r[2], rr = r[3];
  T       ti, tj, tk, tr;
  if( form == 0 ) {
    ti = ( rr * v[0] + rj * v[2] ) - rk * v[1];
    tj = ( rr * v[1] + rk * v[0] ) - ri * v[2];
    tk = ( rr * v[2] + ri * v[1] ) - rj * v[0];
    tr = -( ( ri * v[0] + rj * v[1] ) + rk * v[2] );
  } else if( form == 1 ) {
    ti = fma_t( rr, v[0], rj * v[2] ) - rk * v[1];
    tj = fma_t( rr, v[1], rk * v[0] ) - ri * v[2];
    tk = fma_t( rr, v[2], ri * v[1] ) - rj * v[0];
    tr = -( fma_t( ri, v[0], rj * v[1] ) + rk * v[2] );
  } else {
    ti = fma_t( -rk, v[1], fma_t( rr, v[0], rj * v[2] ) );
    tj = fma_t( -ri, v[2], fma_t( rr, v[1], rk * v[0] ) );
    tk = fma_t( -rj, v[0], fma_t( rr, v[2], ri * v[1] ) );
    tr = -( fma_t( ri, v[0], rj * v[1] ) + rk * v[2] );
  }
  const T t[3] = { ti, tj, tk }, q[3] = { ri, rj, rk };
  for( int l = 0; l < 3; ++l ) {
    const int l1 = ( l + 1 ) % 3, l2 = ( l + 2 ) % 3;
    // ( ( t_l rr - tr q_l ) - t_l1 q_l2 ) + t_l2 q_l1
    if( form == 0 ) {
      o[l] = ( ( t[l] * rr - tr * q[l] ) - t[l1] * q[l2] ) + t[l2] * q[l1];
    } else if( form == 1 ) {
      o[l] = ( fma_t( t[l], rr, -( tr * q[l] ) ) - t[l1] * q[l2] ) + t[l2] * q[l1];
    } else {
      o[l] = fma_t( t[l2], q[l1], fma_t( -t[l1], q[l2], fma_t( t[l], rr, -( tr * q[l] ) ) ) );
    }
  }
}

template <typename T> void run_quat_mul( const char *type, int set ) {
  std::mt19937_64                        rng( 555 + set );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  const double                           eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int                              count = 500000;
  Stat                                   plain, fused;
  for( int t = 0; t < count; ++t ) {
    T a[4], b[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = T( u( rng ) );
      b[i] = T( u( rng ) );
    }
    if( set == 1 ) { // a near conj( b ) / |b|^2: the product near 1, the vector lanes cancel
      double l = 0;
      for( int i = 0; i < 4; ++i ) {
        l += double( b[i] ) * b[i];
      }
      for( int i = 0; i < 4; ++i ) {
        a[i] = T( ( i < 3 ? -b[i] : b[i] ) / l + 1e-3 * u( rng ) );
      }
    }
    T op[4], of[4];
    quat_mul_form( a, b, op, false );
    quat_mul_form( a, b, of, true );
    T x[4][4], y[4][4];
    quat_terms( a, b, x, y );
    for( int l = 0; l < 4; ++l ) {
      dd     e     = prod( x[l][0], y[l][0] );
      double scale = std::fabs( double( x[l][0] ) * y[l][0] );
      for( int i = 1; i < 4; ++i ) {
        e = add( e, prod( x[l][i], y[l][i] ) );
        scale += std::fabs( double( x[l][i] ) * y[l][i] );
      }
      plain.add_value( op[l], e, scale, eps );
      fused.add_value( of[l], e, scale, eps );
    }
  }
  printf( "  %s quat a * b (per lane)\n", type );
  plain.print( "plain pairs" );
  fused.print( "fused pairs" );
}

template <typename T> void run_rotate( const char *type, int set ) {
  std::mt19937_64                        rng( 333 + set );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  const double                           eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int                              count = 500000;
  Stat                                   st[3];
  for( int t = 0; t < count; ++t ) {
    T      v[3], r[4];
    double l = 0;
    for( int i = 0; i < 4; ++i ) {
      r[i] = T( u( rng ) );
      l += double( r[i] ) * r[i];
    }
    if( set == 1 ) { // unit quaternions
      for( int i = 0; i < 4; ++i ) {
        r[i] = T( r[i] / std::sqrt( l ) );
      }
    }
    for( int i = 0; i < 3; ++i ) {
      v[i] = T( u( rng ) );
    }
    // reference: t and tr as exact sums of the exact products, out in double-double
    const double ri = r[0], rj = r[1], rk = r[2], rr = r[3];
    const double vi = v[0], vj = v[1], vk = v[2];
    dd           ti    = add( add( prod( rr, vi ), prod( rj, vk ) ), prod( -rk, vj ) );
    dd           tj    = add( add( prod( rr, vj ), prod( rk, vi ) ), prod( -ri, vk ) );
    dd           tk    = add( add( prod( rr, vk ), prod( ri, vj ) ), prod( -rj, vi ) );
    dd           tr    = neg( add( add( prod( ri, vi ), prod( rj, vj ) ), prod( rk, vk ) ) );
    const dd     tt[3] = { ti, tj, tk };
    const double q[3]  = { ri, rj, rk };
    double       rn = 0, vn = 0;
    for( int i = 0; i < 4; ++i ) {
      rn += double( r[i] ) * r[i];
    }
    for( int i = 0; i < 3; ++i ) {
      vn += double( v[i] ) * v[i];
    }
    const double scale = rn * std::sqrt( vn ); // |r|^2 |v|, the size of the result
    T            o[3][3];
    for( int f = 0; f < 3; ++f ) {
      rotate_form( v, r, o[f], f );
    }
    for( int k = 0; k < 3; ++k ) {
      const int k1 = ( k + 1 ) % 3, k2 = ( k + 2 ) % 3;
      dd        e = add(
        add( mul( tt[k], rr ), neg( mul( tr, q[k] ) ) ),
        add( neg( mul( tt[k1], q[k2] ) ), mul( tt[k2], q[k1] ) )
      );
      for( int f = 0; f < 3; ++f ) {
        st[f].add_value( o[f][k], e, scale, eps );
      }
    }
  }
  printf( "  %s rotate (per element)\n", type );
  st[0].print( "plain" );
  st[1].print( "first pair" );
  st[2].print( "fused chain" );
}

// The mat3 determinant of m = [ a b c ; d e f ; g h i ]: form 0 plain, 1 the fused chain (styx),
// 2 the cofactor form plain, 3 the cofactor form fused.
template <typename T> T det3_form( const T *m, int form ) {
  T a = m[0], b = m[1], c = m[2], d = m[3], e = m[4], f = m[5], g = m[6], h = m[7], i = m[8];
  if( form == 0 ) {
    return a * e * i + b * f * g + c * d * h - c * e * g - b * d * i - a * f * h;
  }
  if( form == 1 ) {
    T s = fma_t( a * e, i, b * f * g );
    s   = fma_t( c * d, h, s );
    s   = fma_t( -( c * e ), g, s );
    s   = fma_t( -( b * d ), i, s );
    return fma_t( -( a * f ), h, s );
  }
  if( form == 2 ) {
    return ( a * ( e * i - f * h ) + b * ( f * g - d * i ) ) + c * ( d * h - e * g );
  }
  T x0 = fma_t( e, i, -( f * h ) ), x1 = fma_t( f, g, -( d * i ) ), x2 = fma_t( d, h, -( e * g ) );
  return fma_t( a, x0, b * x1 ) + c * x2;
}

// set 0: elements in [-1, 1]; 1: nearly singular, row 2 = row 0 + row 1 plus 1e-3 noise.
template <typename T> void run_det3( const char *type, int set ) {
  std::mt19937_64                        rng( 555 + set );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  const double                           eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int                              count = 2000000;
  Stat                                   st[4];
  for( int t = 0; t < count; ++t ) {
    T m[9];
    for( int k = 0; k < 9; ++k ) {
      m[k] = T( u( rng ) );
    }
    if( set == 1 ) {
      for( int k = 0; k < 3; ++k ) {
        m[6 + k] = T( double( m[k] ) + m[3 + k] + 1e-3 * u( rng ) );
      }
    }
    // the six products, exact in double-double, and their magnitudes
    const int p[6][3] = { { 0, 4, 8 }, { 1, 5, 6 }, { 2, 3, 7 },
                          { 2, 4, 6 }, { 1, 3, 8 }, { 0, 5, 7 } };
    dd        e       = { 0, 0 };
    double    scale   = 0;
    for( int k = 0; k < 6; ++k ) {
      dd q = mul( prod( m[p[k][0]], m[p[k][1]] ), m[p[k][2]] );
      e    = add( e, k < 3 ? q : neg( q ) );
      scale += std::fabs( q.hi );
    }
    for( int f = 0; f < 4; ++f ) {
      st[f].add_value( det3_form( m, f ), e, scale, eps );
    }
  }
  printf( "  %s mat3 determinant\n", type );
  st[0].print( "plain" );
  st[1].print( "fused chain" );
  st[2].print( "cofactor" );
  st[3].print( "cof. fused" );
}

// A double-double times a double-double (to about 2^-100 relative).
static dd mul_dd( const dd &a, const dd &b ) { return add( mul( a, b.hi ), dd{ a.hi * b.lo, 0 } ); }

template <typename T> T fmsub_t( T a, T b, T c ) { return std::fma( a, b, -c ); }

// The mat4 determinant of row-major m: form 0 plain (the scalar code before FMA), 1 the minors and
// s0, s1 fused, 2 also s2 and s3 fused into s0 and s1.
template <typename T> T det4_form( const T *m, int form ) {
  // clang-format off
  T m00 = m[0],  m01 = m[1],  m02 = m[2],  m03 = m[3];
  T m10 = m[4],  m11 = m[5],  m12 = m[6],  m13 = m[7];
  T m20 = m[8],  m21 = m[9],  m22 = m[10], m23 = m[11];
  T m30 = m[12], m31 = m[13], m32 = m[14], m33 = m[15];
  // clang-format on
  if( form == 0 ) {
    T a01 = m00 * m11 - m01 * m10, a12 = m01 * m12 - m02 * m11, a23 = m02 * m13 - m03 * m12;
    T a30 = m03 * m10 - m00 * m13, a02 = m00 * m12 - m02 * m10, a13 = m01 * m13 - m03 * m11;
    T b01 = m20 * m31 - m21 * m30, b12 = m21 * m32 - m22 * m31, b23 = m22 * m33 - m23 * m32;
    T b30 = m23 * m30 - m20 * m33, b02 = m20 * m32 - m22 * m30, b13 = m21 * m33 - m23 * m31;
    T s0 = a01 * b23 - a02 * b13, s1 = a12 * -b30 - a13 * b02;
    T s2 = a23 * b01, s3 = a30 * -b12;
    return ( s0 + s2 ) + ( s1 + s3 );
  }
  T a01 = fmsub_t( m00, m11, m01 * m10 ), a12 = fmsub_t( m01, m12, m02 * m11 );
  T a23 = fmsub_t( m02, m13, m03 * m12 ), a30 = fmsub_t( m03, m10, m00 * m13 );
  T a02 = fmsub_t( m00, m12, m02 * m10 ), a13 = fmsub_t( m01, m13, m03 * m11 );
  T b01 = fmsub_t( m20, m31, m21 * m30 ), b12 = fmsub_t( m21, m32, m22 * m31 );
  T b23 = fmsub_t( m22, m33, m23 * m32 ), b30 = fmsub_t( m23, m30, m20 * m33 );
  T b02 = fmsub_t( m20, m32, m22 * m30 ), b13 = fmsub_t( m21, m33, m23 * m31 );
  T s0 = fmsub_t( a01, b23, a02 * b13 ), s1 = fmsub_t( a12, -b30, a13 * b02 );
  if( form == 1 ) {
    return ( s0 + a23 * b01 ) + ( s1 + a30 * -b12 );
  }
  return fma_t( a23, b01, s0 ) + fma_t( a30, -b12, s1 );
}

// set 0: elements in [-1, 1]; 1: nearly singular, row 3 = row 0 + row 1 + row 2 plus 1e-3 noise.
template <typename T> void random_mat4( std::mt19937_64 &rng, int set, T *m ) {
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  for( int k = 0; k < 16; ++k ) {
    m[k] = T( u( rng ) );
  }
  if( set == 1 ) {
    for( int k = 0; k < 4; ++k ) {
      m[12 + k] = T( double( m[k] ) + m[4 + k] + m[8 + k] + 1e-3 * u( rng ) );
    }
  }
}

template <typename T> void run_det4( const char *type, int set ) {
  std::mt19937_64 rng( 777 + set );
  const double    eps   = sizeof( T ) == 4 ? 0x1p-23 : 0x1p-52;
  const int       count = 1000000;
  Stat            st[3];
  for( int t = 0; t < count; ++t ) {
    T m[16];
    random_mat4( rng, set, m );
    // the minors in double-double ( a01 a12 a23 a30 a02 a13 ), then the six products of minors
    const int pa[6][2] = { { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 }, { 0, 2 }, { 1, 3 } };
    dd        a[6], b[6];
    for( int k = 0; k < 6; ++k ) {
      int i = pa[k][0], j = pa[k][1];
      a[k] = add( prod( m[i], m[4 + j] ), neg( prod( m[j], m[4 + i] ) ) );
      b[k] = add( prod( m[8 + i], m[12 + j] ), neg( prod( m[8 + j], m[12 + i] ) ) );
    }
    // |M| = a01 b23 - a02 b13 - a30 b12 - a12 b30 - a13 b02 + a23 b01
    // clang-format off
    dd q[6] = { mul_dd( a[0], b[2] ),        neg( mul_dd( a[4], b[5] ) ),
                neg( mul_dd( a[3], b[1] ) ), neg( mul_dd( a[1], b[3] ) ),
                neg( mul_dd( a[5], b[4] ) ), mul_dd( a[2], b[0] ) };
    // clang-format on
    dd     e     = { 0, 0 };
    double scale = 0;
    for( int k = 0; k < 6; ++k ) {
      e = add( e, q[k] );
      scale += std::fabs( q[k].hi );
    }
    for( int f = 0; f < 3; ++f ) {
      st[f].add_value( det4_form( m, f ), e, scale, eps );
    }
  }
  printf( "  %s mat4 determinant\n", type );
  st[0].print( "plain" );
  st[1].print( "minors s0 s1" );
  st[2].print( "+ s2 s3" );
}

// a b - c d, a b + c d and a b - c, fused on the first product or plain.
static float ms( bool f, float a, float b, float c, float d ) {
  return f ? std::fma( a, b, -( c * d ) ) : a * b - c * d;
}
static float ma( bool f, float a, float b, float c, float d ) {
  return f ? std::fma( a, b, c * d ) : a * b + c * d;
}
static float mx( bool f, float a, float b, float c ) {
  return f ? std::fma( a, b, -c ) : a * b - c;
}

// The mat4f inverse by the block method (the scalar code's formula), plain or fused as styx.
static void inv4_form( const float *m, float *o, bool f ) {
  // clang-format off
  float a0 = m[0],  a1 = m[1],  b0 = m[2],  b1 = m[3];
  float a2 = m[4],  a3 = m[5],  b2 = m[6],  b3 = m[7];
  float c0 = m[8],  c1 = m[9],  d0 = m[10], d1 = m[11];
  float c2 = m[12], c3 = m[13], d2 = m[14], d3 = m[15];
  // clang-format on
  float det_a = ms( f, a0, a3, a1, a2 ), det_b = ms( f, b0, b3, b1, b2 );
  float det_c = ms( f, c0, c3, c1, c2 ), det_d = ms( f, d0, d3, d1, d2 );
  float dc0 = ms( f, d3, c0, d1, c2 ), dc1 = ms( f, d3, c1, d1, c3 );
  float dc2 = ms( f, d0, c2, d2, c0 ), dc3 = ms( f, d0, c3, d2, c1 );
  float ab0 = ms( f, a3, b0, a1, b2 ), ab1 = ms( f, a3, b1, a1, b3 );
  float ab2 = ms( f, a0, b2, a2, b0 ), ab3 = ms( f, a0, b3, a2, b1 );
  float x0 = mx( f, det_d, a0, ma( f, b0, dc0, b1, dc2 ) );
  float x1 = mx( f, det_d, a1, ma( f, b1, dc3, b0, dc1 ) );
  float x2 = mx( f, det_d, a2, ma( f, b2, dc0, b3, dc2 ) );
  float x3 = mx( f, det_d, a3, ma( f, b3, dc3, b2, dc1 ) );
  float y0 = mx( f, det_b, c0, ms( f, d0, ab3, d1, ab2 ) );
  float y1 = mx( f, det_b, c1, ms( f, d1, ab0, d0, ab1 ) );
  float y2 = mx( f, det_b, c2, ms( f, d2, ab3, d3, ab2 ) );
  float y3 = mx( f, det_b, c3, ms( f, d3, ab0, d2, ab1 ) );
  float z0 = mx( f, det_c, b0, ms( f, a0, dc3, a1, dc2 ) );
  float z1 = mx( f, det_c, b1, ms( f, a1, dc0, a0, dc1 ) );
  float z2 = mx( f, det_c, b2, ms( f, a2, dc3, a3, dc2 ) );
  float z3 = mx( f, det_c, b3, ms( f, a3, dc0, a2, dc1 ) );
  float w0 = mx( f, det_a, d0, ma( f, c0, ab0, c1, ab2 ) );
  float w1 = mx( f, det_a, d1, ma( f, c1, ab3, c0, ab1 ) );
  float w2 = mx( f, det_a, d2, ma( f, c2, ab0, c3, ab2 ) );
  float w3 = mx( f, det_a, d3, ma( f, c3, ab3, c2, ab1 ) );
  float r  = 1.0f / ( ms( f, a0, x3, a1, x2 ) + ms( f, b0, z3, b1, z2 ) );
  // clang-format off
  float res[16] = {
     x3 * r, -x1 * r,  y3 * r, -y1 * r,
    -x2 * r,  x0 * r, -y2 * r,  y0 * r,
     z3 * r, -z1 * r,  w3 * r, -w1 * r,
    -z2 * r,  z0 * r, -w2 * r,  w0 * r };
  // clang-format on
  for( int k = 0; k < 16; ++k ) {
    o[k] = res[k];
  }
}

// The inverse in double by Gauss-Jordan elimination with partial pivoting.
static void inv4_double( const float *m, double *o ) {
  double a[4][8];
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      a[i][j]     = m[4 * i + j];
      a[i][4 + j] = i == j ? 1 : 0;
    }
  }
  for( int c = 0; c < 4; ++c ) {
    int p = c;
    for( int i = c + 1; i < 4; ++i ) {
      if( std::fabs( a[i][c] ) > std::fabs( a[p][c] ) ) {
        p = i;
      }
    }
    for( int j = 0; j < 8; ++j ) {
      double t = a[c][j];
      a[c][j]  = a[p][j];
      a[p][j]  = t;
    }
    double d = a[c][c];
    for( int j = 0; j < 8; ++j ) {
      a[c][j] /= d;
    }
    for( int i = 0; i < 4; ++i ) {
      if( i != c ) {
        double g = a[i][c];
        for( int j = 0; j < 8; ++j ) {
          a[i][j] -= g * a[c][j];
        }
      }
    }
  }
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      o[4 * i + j] = a[i][4 + j];
    }
  }
}

// Error of each element in units of eps times the largest element of the double inverse; set 0
// well conditioned (4 added to the diagonal), 1 elements in [-1, 1].
static void run_inv4( int set ) {
  std::mt19937_64                        rng( 999 + set );
  std::uniform_real_distribution<double> u( -1.0, 1.0 );
  const int                              count = 500000;
  Stat                                   st[2];
  for( int t = 0; t < count; ++t ) {
    float m[16];
    for( int k = 0; k < 16; ++k ) {
      m[k] = float( u( rng ) );
    }
    if( set == 0 ) {
      for( int i = 0; i < 4; ++i ) {
        m[5 * i] += m[5 * i] < 0 ? -4.0f : 4.0f;
      }
    }
    double e[16], big = 0;
    inv4_double( m, e );
    for( int k = 0; k < 16; ++k ) {
      big = std::fabs( e[k] ) > big ? std::fabs( e[k] ) : big;
    }
    for( int f = 0; f < 2; ++f ) {
      float o[16];
      inv4_form( m, o, f == 1 );
      for( int k = 0; k < 16; ++k ) {
        st[f].add_value( o[k], dd{ e[k], 0 }, big, 0x1p-23 );
      }
    }
  }
  st[0].print( "plain" );
  st[1].print( "fused" );
}

int main() {
  printf(
    "Error in units of eps times the sum of the products' magnitudes (eps = 2^-23 float, 2^-52 "
    "double; lower is better), 2 000 000 inputs per line.\n"
  );
  const char *sets[2] =
    { "elements in [-1, 1]", "cancelling (dot: b nearly orthogonal to a; "
                             "cross: b nearly parallel to a)" };
  for( int set = 0; set < 2; ++set ) {
    printf( "%s\n", sets[set] );
    for( int n = 2; n <= 4; ++n ) {
      run_dot<float>( "float", n, set );
    }
    for( int n = 2; n <= 4; ++n ) {
      run_dot<double>( "double", n, set );
    }
    run_cross<float>( "float", set );
    run_cross<double>( "double", set );
  }
  const char *qsets[2] = { "elements in [-1, 1]", "a near conj( b ) / |b|^2 (product near 1)" };
  for( int set = 0; set < 2; ++set ) {
    printf( "quat a * b, %s, 500 000 products\n", qsets[set] );
    run_quat_mul<float>( "float", set );
    run_quat_mul<double>( "double", set );
  }
  const char *rsets[2] = { "r elements in [-1, 1]", "r unit" };
  for( int set = 0; set < 2; ++set ) {
    printf(
      "rotate, %s, v elements in [-1, 1], 500 000 rotations; error in units of eps times "
      "|r|^2 |v|\n",
      rsets[set]
    );
    run_rotate<float>( "float", set );
    run_rotate<double>( "double", set );
  }
  const char *dsets[2] =
    { "elements in [-1, 1]", "nearly singular (row 2 = row 0 + row 1 + 1e-3)" };
  for( int set = 0; set < 2; ++set ) {
    printf( "mat3 determinant, %s, 2 000 000 matrices\n", dsets[set] );
    run_det3<float>( "float", set );
    run_det3<double>( "double", set );
  }
  const char *d4sets[2] =
    { "elements in [-1, 1]", "nearly singular (row 3 = rows 0 + 1 + 2 + 1e-3)" };
  for( int set = 0; set < 2; ++set ) {
    printf(
      "mat4 determinant, %s, 1 000 000 matrices; error in units of eps times the sum of the six "
      "minor products' magnitudes\n",
      d4sets[set]
    );
    run_det4<float>( "float", set );
    run_det4<double>( "double", set );
  }
  const char *i4sets[2] = { "well conditioned (4 added to the diagonal)", "elements in [-1, 1]" };
  for( int set = 0; set < 2; ++set ) {
    printf(
      "mat4f inverse, %s, 500 000 matrices; error per element in units of eps times the largest "
      "element of the inverse (double reference)\n",
      i4sets[set]
    );
    run_inv4( set );
  }
  return 0;
}
