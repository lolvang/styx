// Accuracy of the plain and fused forms of the vector operations, against a double-double
// reference. See README.md.
//
// dot (2, 3 and 4 elements, float and double):
// - plain:         the unfused sum, ( ( p0 + p1 ) + p2 ) + p3, or for 4 floats ( p0 + p1 ) + ( p2 +
// p3 )
// - first pair:    ( fmadd( a0, b0, a1 b1 ) + p2 ) + p3
// - fused chain:   fmadd( a3, b3, fmadd( a2, b2, fmadd( a0, b0, a1 b1 ) ) )
// - fused pairs:   fmadd( a0, b0, a1 b1 ) + fmadd( a2, b2, a3 b3 )   (4 elements)
// With 2 elements all three fused forms are fmadd( a0, b0, a1 b1 ).
// cross (float and double), each element a b - c d:
// - plain:         a b - c d
// - fused:         fmsub( a, b, c d ) = fma( a, b, -( c d ) )
//
// styx uses the first pair, except for 4 floats (vec4f, quatf), which use the fused pairs: the
// order of their sse code. The chain was tried first and made dot 40-60% slower at v3. The fused
// forms are computed with std::fma here, so this runs on any CPU.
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
  return 0;
}
