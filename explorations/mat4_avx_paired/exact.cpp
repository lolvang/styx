// Checks the x2 and y determinant and inverse (variants.h) against the former scalar (cofactor)
// formulas, bit for bit, over 1 000 000 random matrices: every 5th with a zero or -0 element,
// every 13th with an infinity. Also counts how often the library's block method differs from
// them. See README.md.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#include "variants.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

// Equal bits, or both NaN.
static bool same( double x, double y ) {
  if( std::isnan( x ) && std::isnan( y ) ) {
    return true;
  }
  return std::memcmp( &x, &y, sizeof( double ) ) == 0;
}

static M load( const double *x ) {
  M m;
  for( int i = 0; i < 4; ++i ) {
    m.r[i] = _mm256_loadu_pd( x + 4 * i );
  }
  return m;
}

static void store( const M &m, double *x ) {
  for( int i = 0; i < 4; ++i ) {
    _mm256_storeu_pd( x + 4 * i, m.r[i] );
  }
}

int main() {
  std::mt19937_64                        rng( 2026 );
  std::uniform_real_distribution<double> any( -1.0, 1.0 );
  std::uniform_int_distribution<int>     pos( 0, 15 );
  const int                              n = 1000000;
  long det_diff[3] = { 0, 0, 0 }, inv_diff[3] = { 0, 0, 0 }; // block, x2, y
  for( int t = 0; t < n; ++t ) {
    double x[16];
    for( int q = 0; q < 16; ++q ) {
      x[q] = any( rng );
    }
    if( t % 5 == 0 ) {
      x[pos( rng )] = ( t % 10 == 0 ) ? 0.0 : -0.0;
    }
    if( t % 13 == 0 ) {
      x[pos( rng )] = ( t % 26 == 0 ) ? INFINITY : -INFINITY;
    }
    M      m     = load( x );
    double ds    = det_scalar( x );
    double dv[3] = { det_block( m ), det_x2( m ), det_y( m ) };
    double is[16];
    inv_scalar( x, is );
    double iv[3][16];
    store( inv_block( m ), iv[0] );
    store( inv_x2( m ), iv[1] );
    store( inv_y( m ), iv[2] );
    for( int v = 0; v < 3; ++v ) {
      if( !same( dv[v], ds ) ) {
        ++det_diff[v];
      }
      for( int q = 0; q < 16; ++q ) {
        if( !same( iv[v][q], is[q] ) ) {
          ++inv_diff[v];
          break;
        }
      }
    }
  }
  const char *names[3] = { "block", "x2   ", "y    " };
  std::printf( "matrices whose result differs from the scalar formula's, of %d\n", n );
  for( int v = 0; v < 3; ++v ) {
    std::printf( "  %s  determinant %7ld  inverse %7ld\n", names[v], det_diff[v], inv_diff[v] );
  }
  return ( det_diff[1] | det_diff[2] | inv_diff[1] | inv_diff[2] ) != 0;
}
