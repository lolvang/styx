// Checks the shortened inverses of variants.h against the library's inverse, bit for bit, over
// 1 000 000 random matrices per type: every 5th with a zero or -0 element, every 13th with an
// infinity, every 17th singular (two equal rows). Also the exact cases: identity, a diagonal, a
// translation and a permutation. Each variant the level has is checked. See README.md.
#include "variants.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

template <class F> static bool same( F x, F y ) {
  if( std::isnan( x ) && std::isnan( y ) ) {
    return true;
  }
  return std::memcmp( &x, &y, sizeof( F ) ) == 0;
}

template <class M> static int differences( const M &a, const M &b ) {
  int n = 0;
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      n += same( a._r[i].a[j], b._r[i].a[j] ) ? 0 : 1;
    }
  }
  return n;
}

template <class M, class F> static M make( const F *x ) {
  // clang-format off
  return M(
    x[0],  x[1],  x[2],  x[3],
    x[4],  x[5],  x[6],  x[7],
    x[8],  x[9],  x[10], x[11],
    x[12], x[13], x[14], x[15]
  );
  // clang-format on
}

struct counts {
  long matrices = 0, differ = 0, elements = 0;
};

template <class M, class F>
static void check( M ( *variant )( const M & ), const F *x, counts &c ) {
  M   m = make<M, F>( x );
  int d = differences( styx::inverse( m ), variant( m ) );
  c.matrices += 1;
  c.differ += d != 0 ? 1 : 0;
  c.elements += d;
}

template <class M, class F> static void run( const char *name, M ( *variant )( const M & ) ) {
  counts                             c;
  std::mt19937_64                    rng( 2026 );
  std::uniform_real_distribution<F>  any( F( -1 ), F( 1 ) );
  std::uniform_int_distribution<int> pos( 0, 15 );
  for( int t = 0; t < 1000000; ++t ) {
    F x[16];
    for( int q = 0; q < 16; ++q ) {
      x[q] = any( rng );
    }
    if( t % 5 == 0 ) {
      x[pos( rng )] = ( t % 10 == 0 ) ? F( 0 ) : -F( 0 );
    }
    if( t % 13 == 0 ) {
      x[pos( rng )] = ( t % 26 == 0 ) ? F( INFINITY ) : -F( INFINITY );
    }
    if( t % 17 == 0 ) {
      for( int q = 0; q < 4; ++q ) {
        x[8 + q] = x[q];
      }
    }
    check<M, F>( variant, x, c );
  }

  // clang-format off
  const F exact[4][16] = {
    { 1, 0, 0, 0,   0, 1, 0, 0,   0, 0, 1, 0,   0, 0, 0, 1 },
    { 2, 0, 0, 0,   0, 4, 0, 0,   0, 0, 0.5, 0, 0, 0, 0, 8 },
    { 1, 0, 0, 3,   0, 1, 0, -5,  0, 0, 1, 7,   0, 0, 0, 1 },
    { 0, 1, 0, 0,   0, 0, 0, 1,   1, 0, 0, 0,   0, 0, 1, 0 },
  };
  // clang-format on
  for( int e = 0; e < 4; ++e ) {
    check<M, F>( variant, exact[e], c );
  }
  std::printf(
    "%-14s %8ld matrices, %ld differ from the library (%ld elements)\n", name, c.matrices, c.differ,
    c.elements
  );
}

int main() {
  std::printf( "level: %s\n", path::level_name() );
#if defined( VECMATH_HAS_AVX2 )
  run<styx::mat4, double>( "mat4 ymm", path::inverse_ymm );
#endif
#if defined( VECMATH_HAS_AVX ) && !defined( VECMATH_HAS_AVX2 )
  run<styx::mat4, double>( "mat4 avx perm", path::inverse_avx_d<false> );
  run<styx::mat4, double>( "mat4 avx bcast", path::inverse_avx_d<true> );
#endif
#if defined( VECMATH_HAS_SSE2 ) && !defined( VECMATH_HAS_AVX )
  run<styx::mat4, double>( "mat4 sse swap", path::inverse_sse_d<false> );
  run<styx::mat4, double>( "mat4 sse 2div", path::inverse_sse_d<true> );
#endif
#if defined( VECMATH_HAS_AVX512 )
  run<styx::mat4f, float>( "mat4f zmm", path::inverse_zmm_f );
#endif
#if defined( VECMATH_HAS_SSE2 )
  run<styx::mat4f, float>( "mat4f xmm", path::inverse_xmm_f<false> );
  run<styx::mat4f, float>( "mat4f packed", path::inverse_xmm_f<true> );
#endif
  return 0;
}
