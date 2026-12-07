// Checks each candidate of variants.h against the library's result bit for bit (every float of
// the result, the unused lanes included; two NaNs count as equal), on random inputs with zeros of
// both signs, denormals, infinities and NaNs mixed in. See README.md.
#include "variants.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

using styx::mat3f;
using styx::quatf;
using styx::vec3f;

static std::mt19937 rng( 4242 );

static float any_float() {
  std::uniform_int_distribution<int>    kind( 0, 99 );
  std::uniform_real_distribution<float> u( -1.f, 1.f );
  std::uniform_int_distribution<int>    e( -20, 20 );
  int                                   k = kind( rng );
  if( k < 2 ) {
    return 0.f;
  }
  if( k < 4 ) {
    return -0.f;
  }
  if( k < 5 ) {
    return 1e-40f * u( rng ); // denormal
  }
  if( k < 6 ) {
    return u( rng ) < 0 ? -INFINITY : INFINITY;
  }
  if( k < 7 ) {
    return NAN;
  }
  return std::ldexp( u( rng ), e( rng ) );
}

static bool same( const float *a, const float *b, int n ) {
  for( int i = 0; i < n; ++i ) {
    if( a[i] != a[i] && b[i] != b[i] ) {
      continue;
    }
    if( std::memcmp( &a[i], &b[i], 4 ) != 0 ) {
      return false;
    }
  }
  return true;
}

static mat3f any_mat3f() {
  return mat3f(
    any_float(), any_float(), any_float(), any_float(), any_float(), any_float(), any_float(),
    any_float(), any_float()
  );
}

int main() {
  const int N       = 2000000;
  long      bad_add = 0, bad_mul_load = 0, bad_mul_ins = 0, bad_inv2 = 0, bad_pair = 0;
  long      bad_inv_zmm = 0, bad_q_ymm = 0, bad_q_bc = 0, bad_scale = 0, bad_sgn = 0;
  for( int n = 0; n < N; ++n ) {
    mat3f a = any_mat3f(), b = any_mat3f();
    // Every fourth matrix well conditioned, so the inverse is mostly finite numbers.
    if( n % 4 == 0 ) {
      a._r[0].x += 4.f;
      a._r[1].y += 4.f;
      a._r[2].z += 4.f;
    }
    mat3f lib, c;

    lib = a + b;
    c   = cand::add_ymm( a, b );
    bad_add += !same( lib._r[0].a, c._r[0].a, 12 );

    lib = a * b;
    c   = cand::mul_ymm_load( a, b );
    bad_mul_load += !same( lib._r[0].a, c._r[0].a, 12 );
    c = cand::mul_ymm_insert( a, b );
    bad_mul_ins += !same( lib._r[0].a, c._r[0].a, 12 );

    lib = inverse( a );
    c   = cand::inverse_div2( a );
    bad_inv2 += !same( lib._r[0].a, c._r[0].a, 12 );
    c = cand::inverse_pair( a );
    bad_pair += !same( lib._r[0].a, c._r[0].a, 12 );
#if defined( VECMATH_HAS_AVX512 )
    c = cand::inverse_zmm( a );
    bad_inv_zmm += !same( lib._r[0].a, c._r[0].a, 12 );
#endif

    quatf p( any_float(), any_float(), any_float(), any_float() );
    quatf q( any_float(), any_float(), any_float(), any_float() );
    quatf ql = p * q;
    quatf qc = cand::quat_mul_ymm_q( p, q );
    bad_q_ymm += !same( ql.a, qc.a, 4 );
    qc = cand::quat_mul_bcast( p, q );
    bad_q_bc += !same( ql.a, qc.a, 4 );

#if defined( VECMATH_HAS_AVX512 )
    vec3f v( any_float(), any_float(), any_float() );
    float s  = any_float();
    vec3f vl = cand::scale_lib( v, s );
    vec3f vc = cand::scale_mask( v, s );
    bad_scale += !same( vl.a, vc.a, 4 );
    vl = sgn( v );
    vc = cand::sgn_ternary( v );
    bad_sgn += !same( vl.a, vc.a, 4 );
#endif
  }
#if defined( VECMATH_V4 )
  const char *level = "v4";
#elif defined( VECMATH_V3 )
  const char *level = "v3";
#else
  const char *level = "avx";
#endif
  std::printf( "level %s: results differing from the library's bits, of %d each\n", level, N );
  std::printf( "  mat3f a + b, rows 0-1 in ymm         %ld\n", bad_add );
  std::printf( "  mat3f a * b, ymm, 32-byte load       %ld\n", bad_mul_load );
  std::printf( "  mat3f a * b, ymm, insert             %ld\n", bad_mul_ins );
  std::printf( "  mat3f inverse, 2 divisions           %ld\n", bad_inv2 );
  std::printf( "  mat3f inverse, paired crosses        %ld\n", bad_pair );
#if defined( VECMATH_HAS_AVX512 )
  std::printf( "  mat3f inverse, zmm division          %ld\n", bad_inv_zmm );
#endif
  std::printf( "  quatf a * b, two ymm                 %ld\n", bad_q_ymm );
  std::printf( "  quatf a * b, broadcast from memory   %ld\n", bad_q_bc );
#if defined( VECMATH_HAS_AVX512 )
  std::printf( "  vec3f v * s, write mask              %ld\n", bad_scale );
  std::printf( "  vec3f sgn, ternary logic             %ld\n", bad_sgn );
#endif
  long total = bad_add + bad_mul_load + bad_mul_ins + bad_inv2 + bad_pair + bad_inv_zmm +
               bad_q_ymm + bad_q_bc + bad_scale + bad_sgn;
  return total == 0 ? 0 : 1;
}
