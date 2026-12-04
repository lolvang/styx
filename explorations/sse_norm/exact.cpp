// Checks norm( vec4f ) and norm( quatf ) on the sse4 or sse2 code (whichever the CPU level uses)
// against the formula the old code computed, bit for bit (NaN matches NaN):
//   s = ( p0 + p1 ) + ( p2 + p3 ), pi = ai * ai, each step rounded to float
//   norm = a / sqrt( s ), element by element
// That is the order of _mm_dp_ps( a, a, 0xff ) (the old sse4 code) and of the old sse2 shuffles.
//
// Inputs: 4 000 000 random vectors, elements in [-100, 100] scaled by 2^-15 .. 2^15, with zeros of
// both signs, infinities, NaN, a denormal and a large value mixed in.
// Contraction to FMA is off: clang would fuse the reference's a * a + b on an FMA CPU.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#if !defined( VECMATH_HAS_SSE2 )
#error "built with VECMATH_V1 (sse2) or a higher CPU level (sse4)"
#endif
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

static bool same_bits( float a, float b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

// The old norm, element by element
static bool same_norm( const float a[4], const __m128 &n ) {
  volatile float p0 = a[0] * a[0], p1 = a[1] * a[1], p2 = a[2] * a[2], p3 = a[3] * a[3];
  volatile float s0 = p0 + p1, s1 = p2 + p3;
  volatile float s = s0 + s1;
  float          l = std::sqrt( s );
  float          now[4];
  _mm_storeu_ps( now, n );
  for( int i = 0; i < 4; ++i ) {
    if( !same_bits( a[i] / l, now[i] ) ) {
      return false;
    }
  }
  return true;
}

int main() {
  const int                             count = 4000000;
  std::mt19937_64                       rng( 3 );
  std::uniform_real_distribution<float> u( -100, 100 );
  std::uniform_int_distribution<int>    e( -15, 15 );
  const float special[] = { 0.f, -0.f, INFINITY, -INFINITY, NAN, 1e-40f, 3e38f };
  long        bad4 = 0, badq = 0;
  for( int n = 0; n < count; ++n ) {
    float a[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = std::ldexp( u( rng ), e( rng ) );
    }
    a[n % 4]         = n % 11 == 0 ? special[n % 7] : a[n % 4];
    a[( n + 1 ) % 4] = n % 13 == 0 ? special[( n / 13 ) % 7] : a[( n + 1 ) % 4];
    bad4 += !same_norm( a, styx::norm( styx::vec4f( a[0], a[1], a[2], a[3] ) ).s );
    badq += !same_norm( a, styx::norm( styx::quatf( a[0], a[1], a[2], a[3] ) ).s );
  }
#if defined( VECMATH_HAS_SSE4 )
  const char *path = "sse4";
#else
  const char *path = "sse2";
#endif
  std::printf( "%s: norm differing from a / sqrt( ( p0 + p1 ) + ( p2 + p3 ) ): vec4 %ld, quat %ld "
               "(of %d each)\n",
               path, bad4, badq, count );
  return bad4 != 0 || badq != 0;
}
