// Checks the library's SIMD rotate( vec3, quat ) against the scalar library formula, bit for bit.
// The SIMD version computes the scalar formula's operations in the same order, so every element
// must be equal (+0 and -0 count as equal: the SIMD version negates a sum for tr and adds the
// unused lane's rr * 0, which can turn a zero's sign),
// and w must be +0.
//
// Build it once per CPU level that has its own code: -DVECMATH_V3 (sse4 + avx2), -DVECMATH_AVX
// (sse4 + avx) and -DVECMATH_V1 (sse2; double types scalar) (zig build quat-rotate-exact does all
// three).
//
// Inputs: 2 000 000 random vectors (elements in [-10, 10]) and quaternions, half of them
// normalised, every 7th with one zero element in each.
// Contraction to FMA is off: clang would fuse a * b + c in the scalar formula on an FMA CPU and
// compare the compiler instead of the method. MSVC doesn't contract by default.
#if defined( __clang__ )
#pragma clang fp contract( off )
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#include "../../src/styx.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

#if defined( VECMATH_HAS_SSE4 )
static const char *float_path = "sse4";
#elif defined( VECMATH_HAS_SSE2 )
static const char *float_path = "sse2";
#else
static const char *float_path = "float";
#endif
#if defined( VECMATH_HAS_AVX2 )
static const char *double_path = "avx2";
#elif defined( VECMATH_HAS_AVX )
static const char *double_path = "avx";
#else
static const char *double_path = "double";
#endif

// The scalar library formula (src/vecmath/double/quat_double.inl), q = [ i j k r ].
template <class T> static void scalar_rotate( const T v[3], const T q[4], T o[3] ) {
  T ti = ( q[3] * v[0] ) + ( q[1] * v[2] ) - ( q[2] * v[1] );
  T tj = ( q[3] * v[1] ) + ( q[2] * v[0] ) - ( q[0] * v[2] );
  T tk = ( q[3] * v[2] ) + ( q[0] * v[1] ) - ( q[1] * v[0] );
  T tr = -( q[0] * v[0] ) - ( q[1] * v[1] ) - ( q[2] * v[2] );
  o[0] = ( ( ti * q[3] ) - ( tr * q[0] ) - ( tj * q[2] ) + ( tk * q[1] ) );
  o[1] = ( ( tj * q[3] ) - ( tr * q[1] ) - ( tk * q[0] ) + ( ti * q[2] ) );
  o[2] = ( ( tk * q[3] ) - ( tr * q[2] ) - ( ti * q[1] ) + ( tj * q[0] ) );
}

int main() {
  const int                              count = 2000000;
  std::mt19937_64                        rng( 7 );
  std::uniform_real_distribution<double> u( -10, 10 );
  long                                   bad_f = 0, bad_d = 0, bad_w = 0;
  for( int n = 0; n < count; ++n ) {
    float  vf[3], qf[4], of[3];
    double vd[3], qd[4], od[3];
    for( int i = 0; i < 3; ++i ) {
      vd[i] = u( rng );
      vf[i] = static_cast<float>( u( rng ) );
    }
    for( int i = 0; i < 4; ++i ) {
      qd[i] = u( rng );
      qf[i] = static_cast<float>( u( rng ) );
    }
    if( n & 1 ) {
      double ld = std::sqrt( qd[0] * qd[0] + qd[1] * qd[1] + qd[2] * qd[2] + qd[3] * qd[3] );
      float  lf = std::sqrt( qf[0] * qf[0] + qf[1] * qf[1] + qf[2] * qf[2] + qf[3] * qf[3] );
      for( int i = 0; i < 4; ++i ) {
        qd[i] /= ld;
        qf[i] /= lf;
      }
    }
    if( n % 7 == 0 ) {
      vf[n % 3] = 0;
      vd[n % 3] = 0;
      qf[n % 4] = 0;
      qd[n % 4] = 0;
    }
    styx::vec3f vec_f( vf[0], vf[1], vf[2] );
    styx::quatf rot_f( qf[0], qf[1], qf[2], qf[3] );
    styx::vec3  vec_d( vd[0], vd[1], vd[2] );
    styx::quat  rot_d( qd[0], qd[1], qd[2], qd[3] );
    styx::vec3f rf = styx::rotate( vec_f, rot_f );
    styx::vec3  rd = styx::rotate( vec_d, rot_d );
    scalar_rotate( vf, qf, of );
    scalar_rotate( vd, qd, od );
    for( int i = 0; i < 3; ++i ) {
      bad_f += rf.a[i] != of[i];
      bad_d += rd.a[i] != od[i];
    }
    float  wf = rf.a[3];
    double wd = rd.a[3];
    float  zf = 0.f;
    double zd = 0.0;
    bool   w_bad =
      std::memcmp( &wf, &zf, sizeof( wf ) ) != 0 || std::memcmp( &wd, &zd, sizeof( wd ) ) != 0;
    bad_w += w_bad;
  }
  std::printf( "SIMD paths: float=%s double=%s\n", float_path, double_path );
  std::printf( "elements differing from the scalar formula: float %ld, double %ld (of %d each)\n",
               bad_f, bad_d, 3 * count );
  std::printf( "results with w != +0: %ld (of %d)\n", bad_w, count );
  return bad_f != 0 || bad_d != 0 || bad_w != 0;
}
