// Accuracy of three summation orders for the quaternion product a * b (double), against a
// double-double reference. See README.md.
//
// - scalar order: the order the scalar code used before, ( ( ro + io ) + jo ) - ko by role.
// - chain: ro + ( ko + ( jo + io ) ), the order of the old avx code.
// - pairwise: ( ro + io ) + ( jo + ko ), the order every level uses now.
//
// ro is ar times an element of b; io, jo and ko are ai, aj and ak times one, with the formula's
// signs.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#include <cmath>
#include <cstdio>
#include <random>

struct Q {
  double i, j, k, r;
};

static Q scalar_order( const Q &a, const Q &b ) {
  Q o;
  o.i = ( ( a.r * b.i ) + ( a.i * b.r ) + ( a.j * b.k ) - ( a.k * b.j ) );
  o.j = ( ( a.r * b.j ) + ( a.j * b.r ) + ( a.k * b.i ) - ( a.i * b.k ) );
  o.k = ( ( a.r * b.k ) + ( a.k * b.r ) + ( a.i * b.j ) - ( a.j * b.i ) );
  o.r = ( ( a.r * b.r ) - ( a.i * b.i ) - ( a.j * b.j ) - ( a.k * b.k ) );
  return o;
}

static Q chain( const Q &a, const Q &b ) {
  double ai = a.i, aj = a.j, ak = a.k, ar = a.r, bi = b.i, bj = b.j, bk = b.k, br = b.r;
  Q      o;
  o.i = ar * bi + ( -ak * bj + ( aj * bk + ai * br ) );
  o.j = ar * bj + ( ak * bi + ( aj * br + -ai * bk ) );
  o.k = ar * bk + ( ak * br + ( -aj * bi + ai * bj ) );
  o.r = ar * br + ( -ak * bk + ( -aj * bj + -ai * bi ) );
  return o;
}

static Q pairwise( const Q &a, const Q &b ) {
  double ai = a.i, aj = a.j, ak = a.k, ar = a.r, bi = b.i, bj = b.j, bk = b.k, br = b.r;
  Q      o;
  o.i = ( ar * bi + ai * br ) + ( aj * bk + -ak * bj );
  o.j = ( ar * bj + -ai * bk ) + ( aj * br + ak * bi );
  o.k = ( ar * bk + ai * bj ) + ( -aj * bi + ak * br );
  o.r = ( ar * br + -ai * bi ) + ( -aj * bj + -ak * bk );
  return o;
}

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

// The exact product as a double-double.
static dd prod( double a, double b ) {
  double p = a * b;
  return dd{ p, std::fma( a, b, -p ) };
}

static dd sum4( dd a, dd b, dd c, dd d ) { return add( add( a, b ), add( c, d ) ); }

static dd neg( const dd &a ) { return dd{ -a.hi, -a.lo }; }

static void reference( const Q &a, const Q &b, dd *e ) {
  e[0] = sum4( prod( a.r, b.i ), prod( a.i, b.r ), prod( a.j, b.k ), neg( prod( a.k, b.j ) ) );
  e[1] = sum4( prod( a.r, b.j ), prod( a.j, b.r ), prod( a.k, b.i ), neg( prod( a.i, b.k ) ) );
  e[2] = sum4( prod( a.r, b.k ), prod( a.k, b.r ), prod( a.i, b.j ), neg( prod( a.j, b.i ) ) );
  e[3] = sum4(
    prod( a.r, b.r ), neg( prod( a.i, b.i ) ), neg( prod( a.j, b.j ) ), neg( prod( a.k, b.k ) )
  );
}

struct Stat {
  double sum = 0, max = 0;
  long   rounded = 0, n = 0;

  // c: the computed lane, e: the reference, scale: |a| |b|, the size of the products.
  void add_lane( double c, const dd &e, double scale ) {
    double err = std::fabs( ( c - e.hi ) - e.lo );
    double nw  = err / ( 0x1p-52 * scale );
    sum += nw;
    if( nw > max ) {
      max = nw;
    }
    if( c == e.hi ) {
      ++rounded;
    }
    ++n;
  }
};

static double norm( const Q &q ) {
  return std::sqrt( q.i * q.i + q.j * q.j + q.k * q.k + q.r * q.r );
}

static Q scaled( const Q &q, double s ) { return Q{ q.i * s, q.j * s, q.k * s, q.r * s }; }

// set 0: elements in [-1, 1]; 1: unit quaternions; 2: unit a and b near conj( a ), so the
// product is near 1 and the i, j, k lanes cancel.
static void run( const char *name, int set ) {
  std::mt19937_64                  rng( 777 );
  std::uniform_real_distribution<> u( -1.0, 1.0 );
  Stat                             st[3];
  const int                        n = 2000000;
  for( int t = 0; t < n; ++t ) {
    Q a = { u( rng ), u( rng ), u( rng ), u( rng ) };
    Q b = { u( rng ), u( rng ), u( rng ), u( rng ) };
    if( set >= 1 ) {
      a = scaled( a, 1.0 / norm( a ) );
      b = scaled( b, 1.0 / norm( b ) );
    }
    if( set == 2 ) {
      double d = 1e-3;
      b        = { -a.i + d * u( rng ), -a.j + d * u( rng ), -a.k + d * u( rng ), a.r };
    }
    double scale = norm( a ) * norm( b );
    dd     e[4];
    reference( a, b, e );
    Q r[3] = { scalar_order( a, b ), chain( a, b ), pairwise( a, b ) };
    for( int v = 0; v < 3; ++v ) {
      const double *c = &r[v].i;
      for( int l = 0; l < 4; ++l ) {
        st[v].add_lane( c[l], e[l], scale );
      }
    }
  }
  const char *names[3] = { "scalar order", "chain", "pairwise" };
  printf( "%s\n", name );
  for( int v = 0; v < 3; ++v ) {
    printf(
      "  %-12s  error mean %.4f  max %.3f  correctly rounded %5.2f%%\n", names[v],
      st[v].sum / st[v].n, st[v].max, 100.0 * st[v].rounded / st[v].n
    );
  }
}

int main() {
  printf( "Error in units of 2^-52 |a| |b| (lower is better), 2 000 000 products per set.\n" );
  run( "elements in [-1, 1]", 0 );
  run( "unit quaternions", 1 );
  run( "unit a, b near conj( a ) (product near 1, lanes cancel)", 2 );
  return 0;
}
