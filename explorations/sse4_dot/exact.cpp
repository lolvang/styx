// Checks the sse4 path's dot( vec3f ), dot( vec4f ), dot( quatf ) and len_sqr against
// _mm_dp_ps( a, b, 0xff ), the instruction they used before, bit for bit (NaN matches NaN), and
// dot( vec3f ) against the scalar formula ( ax bx + ay by ) + az bz.
//
// Inputs: 4 000 000 random pairs, elements in [-100, 100] scaled by 2^-15 .. 2^15, with zeros of
// both signs, infinities, NaN, a denormal and a large value mixed in.
// Contraction to FMA is off: clang would fuse a * b + c in the scalar formula on an FMA CPU and
// compare the compiler instead of the method. MSVC doesn't contract by default.
#if defined( VECMATH_SSE2 ) || defined( VECMATH_FLOAT )
#error "built with the sse4 path only"
#endif
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#ifndef VECMATH_SSE4
#define VECMATH_SSE4
#endif
#include "../../src/styx.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

static float dpps( const __m128 &a, const __m128 &b ) {
  return _mm_cvtss_f32( _mm_dp_ps( a, b, 0xff ) );
}

static bool same_bits( float a, float b ) {
  return std::memcmp( &a, &b, sizeof( a ) ) == 0 || ( a != a && b != b );
}

int main() {
  const int                             count = 4000000;
  std::mt19937_64                       rng( 3 );
  std::uniform_real_distribution<float> u( -100, 100 );
  std::uniform_int_distribution<int>    e( -15, 15 );
  const float special[] = { 0.f, -0.f, INFINITY, -INFINITY, NAN, 1e-40f, 3e38f };
  long        bad3 = 0, bad4 = 0, badq = 0, badl = 0, bad_scalar = 0;
  for( int n = 0; n < count; ++n ) {
    float a[4], b[4];
    for( int i = 0; i < 4; ++i ) {
      a[i] = std::ldexp( u( rng ), e( rng ) );
      b[i] = std::ldexp( u( rng ), e( rng ) );
    }
    a[n % 4]         = n % 11 == 0 ? special[n % 7] : a[n % 4];
    b[( n + 1 ) % 4] = n % 13 == 0 ? special[( n / 13 ) % 7] : b[( n + 1 ) % 4];
    styx::vec3f a3( a[0], a[1], a[2] );
    styx::vec3f b3( b[0], b[1], b[2] );
    styx::vec4f a4( a[0], a[1], a[2], a[3] );
    styx::vec4f b4( b[0], b[1], b[2], b[3] );
    styx::quatf qa( a[0], a[1], a[2], a[3] );
    styx::quatf qb( b[0], b[1], b[2], b[3] );
    bad3 += !same_bits( styx::dot( a3, b3 ), dpps( a3.s, b3.s ) );
    bad4 += !same_bits( styx::dot( a4, b4 ), dpps( a4.s, b4.s ) );
    badq += !same_bits( styx::dot( qa, qb ), dpps( qa.s, qb.s ) );
    badl += !same_bits( styx::len_sqr( a4 ), dpps( a4.s, a4.s ) );
    badl += !same_bits( styx::len_sqr( a3 ), dpps( a3.s, a3.s ) );
    badl += !same_bits( styx::len_sqr( qa ), dpps( qa.s, qa.s ) );
    float scalar = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    float d3     = styx::dot( a3, b3 );
    bad_scalar += !( d3 == scalar || ( d3 != d3 && scalar != scalar ) );
  }
  std::printf( "differing from _mm_dp_ps: dot vec3 %ld, vec4 %ld, quat %ld (of %d each)\n", bad3,
               bad4, badq, count );
  std::printf( "len_sqr differing from _mm_dp_ps: %ld (of %d)\n", badl, 3 * count );
  std::printf( "dot( vec3f ) differing from the scalar formula: %ld (of %d)\n", bad_scalar, count );
  return bad3 != 0 || bad4 != 0 || badq != 0 || badl != 0 || bad_scalar != 0;
}
