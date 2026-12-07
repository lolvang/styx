// Times the candidates of variants.h against the library over 128 inputs (in L1), in four modes:
//   batch:    one operation per iteration, so the compiler may overlap them (throughput)
//   single:   four per iteration with a compiler barrier between them, as benchmarks/simd_paths
//   chained:  each operation takes the previous one's result (latency; not for determinants)
//   fresh:    the input was just written by a negation, then the operation reads it. The library
//             variants get the library's negation, the candidates one that stores the matrix the
//             way they load it (a wide load waits when narrower stores wrote its data). The time
//             includes the negation.
// Each time is the fastest of 15 samples, and the whole set runs twice, so a time that moves
// between runs shows up as such. See README.md.
#include "../compiler.h"
#include "variants.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

using namespace styx;

const int N      = 128;
const int PASSES = 2000;

// --- the operations: determinants as R f( const T &x, const T &y ), the others as
// void f( T &out, const T &x, const T &y ), so the candidates store straight into the output -----

inline void neg4f_lib( mat4f &r, const mat4f &m ) { r = -m; }
inline void neg4_lib( mat4 &r, const mat4 &m ) { r = -m; }
inline fp32 det4f_lib( const mat4f &a, const mat4f & ) { return determinant( a ); }
inline fp32 det4f_ext( const mat4f &a, const mat4f & ) { return cand::det4f_extract( a ); }
inline fp32 det3f_lib( const mat3f &a, const mat3f & ) { return determinant( a ); }
inline fp32 det3f_ext( const mat3f &a, const mat3f & ) { return cand::det3f_extract( a ); }
#if defined( VECMATH_HAS_AVX512 )
inline fp32 det3f_extz( const mat3f &a, const mat3f & ) { return cand::det3f_extract_zmm( a ); }
inline void add3f_lib( mat3f &r, const mat3f &a, const mat3f &b ) { r = a + b; }
inline void mul3f_lib( mat3f &r, const mat3f &a, const mat3f &b ) { r = a * b; }
inline void inv3f_lib( mat3f &r, const mat3f &a, const mat3f & ) { r = inverse( a ); }
inline void inv3f_zl( mat3f &r, const mat3f &a, const mat3f & ) { cand::inv3f_zmm<false>( r, a ); }
inline void inv3f_zz( mat3f &r, const mat3f &a, const mat3f & ) { cand::inv3f_zmm<true>( r, a ); }
inline void add2_lib( mat2 &r, const mat2 &a, const mat2 &b ) { r = a + b; }
inline void add3_lib( mat3 &r, const mat3 &a, const mat3 &b ) { r = a + b; }
inline fp64 det4_lib( const mat4 &a, const mat4 & ) { return determinant( a ); }
inline fp64 det4_ext( const mat4 &a, const mat4 & ) { return cand::det4_extract( a ); }
#endif

// clang-format off
#define CALL_S( F, OUT, X, Y ) OUT = F( X, Y )
#define CALL_M( F, OUT, X, Y ) F( OUT, X, Y )
#define LOOPS_COMMON( NAME, T, R, F, NEG, CALL )                                                   \
  NOINL void batch_##NAME( const T *a, const T *b, R *out ) {                                      \
    for( int i = 0; i < N; ++i ) {                                                                 \
      CALL( F, out[i], a[i], b[i] );                                                               \
    }                                                                                              \
  }                                                                                                \
  NOINL void single_##NAME( const T *a, const T *b, R *out ) {                                     \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      CALL( F, out[i], a[i], b[i] );                                                               \
      MEMORY_BARRIER();                                                                            \
      CALL( F, out[i + 1], a[i + 1], b[i + 1] );                                                   \
      MEMORY_BARRIER();                                                                            \
      CALL( F, out[i + 2], a[i + 2], b[i + 2] );                                                   \
      MEMORY_BARRIER();                                                                            \
      CALL( F, out[i + 3], a[i + 3], b[i + 3] );                                                   \
      MEMORY_BARRIER();                                                                            \
    }                                                                                              \
  }                                                                                                \
  NOINL void fresh_##NAME( const T *a, const T *b, R *out ) {                                      \
    static T tmp[N];                                                                               \
    for( int i = 0; i < N; ++i ) {                                                                 \
      NEG( tmp[i], a[i] );                                                                         \
      MEMORY_BARRIER();                                                                            \
      CALL( F, out[i], tmp[i], b[i] );                                                             \
      MEMORY_BARRIER();                                                                            \
    }                                                                                              \
  }
// Operations that give a matrix, with a latency chain through x.
#define LOOPS( NAME, T, F, NEG )                                                                   \
  LOOPS_COMMON( NAME, T, T, F, NEG, CALL_M )                                                       \
  NOINL void chained_##NAME( const T *a, const T *b, T *out ) {                                    \
    T x = a[0];                                                                                    \
    for( int i = 0; i < N; ++i ) {                                                                 \
      F( x, x, b[i] );                                                                             \
    }                                                                                              \
    out[0] = x;                                                                                    \
  }
#define V4( NAME ) { batch_##NAME, single_##NAME, chained_##NAME, fresh_##NAME }
#define V3( NAME ) { batch_##NAME, single_##NAME, nullptr, fresh_##NAME }

LOOPS_COMMON( det4f_lib, mat4f, fp32, det4f_lib, neg4f_lib, CALL_S )
LOOPS_COMMON( det4f_ext, mat4f, fp32, det4f_ext, neg4f_lib, CALL_S )
LOOPS_COMMON( det3f_lib, mat3f, fp32, det3f_lib, cand::neg3f_lib, CALL_S )
LOOPS_COMMON( det3f_ext, mat3f, fp32, det3f_ext, cand::neg3f_lib, CALL_S )
#if defined( VECMATH_HAS_AVX512 )
LOOPS_COMMON( det3f_libz, mat3f, fp32, det3f_lib, cand::neg3f_zmm, CALL_S )
LOOPS_COMMON( det3f_extz, mat3f, fp32, det3f_extz, cand::neg3f_zmm, CALL_S )
LOOPS( add3f_lib, mat3f, add3f_lib, cand::neg3f_lib )
LOOPS( add3f_zmm, mat3f, cand::add3f_zmm, cand::neg3f_zmm )
LOOPS( mul3f_lib, mat3f, mul3f_lib, cand::neg3f_lib )
LOOPS( mul3f_zmm, mat3f, cand::mul3f_zmm, cand::neg3f_zmm )
LOOPS( inv3f_lib, mat3f, inv3f_lib, cand::neg3f_lib )
LOOPS( inv3f_zl, mat3f, inv3f_zl, cand::neg3f_zmm )
LOOPS( inv3f_zz, mat3f, inv3f_zz, cand::neg3f_zmm )
LOOPS( add2_lib, mat2, add2_lib, cand::neg2_lib )
LOOPS( add2_zmm, mat2, cand::add2_zmm, cand::neg2_zmm )
LOOPS( add3_lib, mat3, add3_lib, cand::neg3_lib )
LOOPS( add3_zy, mat3, cand::add3_zy, cand::neg3_zy )
LOOPS( add3_zz, mat3, cand::add3_zz, cand::neg3_zz )
LOOPS_COMMON( det4_lib, mat4, fp64, det4_lib, neg4_lib, CALL_S )
LOOPS_COMMON( det4_ext, mat4, fp64, det4_ext, neg4_lib, CALL_S )
#endif
// clang-format on

template <class T, class R> struct variant {
  const char *name;
  void ( *f[4] )( const T *, const T *, R * ); // batch, single, chained, fresh
};

template <class T, class R>
static double ns_per_op(
  void ( *f )( const T *, const T *, R * ), const T *a, const T *b, R *out
) {
  if( !f ) {
    return -1;
  }
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < PASSES; ++k ) {
      f( a, b, out );
    }
    std::chrono::duration<double, std::nano> t  = std::chrono::steady_clock::now() - t0;
    double                                   ns = t.count() / ( double( PASSES ) * N );
    best                                        = ns < best ? ns : best;
  }
  return best;
}

template <class T, class R>
static void run(
  const char *title, const variant<T, R> *v, int count, const T *a, const T *b, R *out
) {
  double t[2][4][4];
  for( int r = 0; r < 2; ++r ) {
    for( int mode = 0; mode < 4; ++mode ) {
      for( int j = 0; j < count; ++j ) {
        t[r][mode][j] = ns_per_op( v[j].f[mode], a, b, out );
      }
    }
  }
  std::printf( "\n%s\n\n", title );
  std::printf( "| variant | batch | single | chained | fresh |\n|---|---:|---:|---:|---:|\n" );
  for( int j = 0; j < count; ++j ) {
    std::printf( "| %s |", v[j].name );
    for( int mode = 0; mode < 4; ++mode ) {
      if( t[0][mode][j] < 0 ) {
        std::printf( " - |" );
      } else {
        std::printf( " %.2f / %.2f |", t[0][mode][j], t[1][mode][j] );
      }
    }
    std::printf( "\n" );
  }
}

static mat4f m4f_a[N], m4f_out[N];
static mat3f m3f_a[N], m3f_b[N], m3f_rot[N], m3f_out[N];
static mat2  m2_a[N], m2_b[N], m2_out[N];
static mat3  m3_a[N], m3_b[N], m3_out[N];
static mat4  m4_a[N], m4_out[N];
static fp32  f_out[N];
static fp64  d_out[N];

static mat3f rotation( float i, float j, float k, float r ) {
  float n = 1 / std::sqrt( i * i + j * j + k * k + r * r );
  i *= n, j *= n, k *= n, r *= n;
  // clang-format off
  return mat3f(
    1 - 2 * ( j * j + k * k ), 2 * ( i * j - k * r ),     2 * ( i * k + j * r ),
    2 * ( i * j + k * r ),     1 - 2 * ( i * i + k * k ), 2 * ( j * k - i * r ),
    2 * ( i * k - j * r ),     2 * ( j * k + i * r ),     1 - 2 * ( i * i + j * j )
  );
  // clang-format on
}

int main() {
  std::mt19937                          rng( 12345 );
  std::uniform_real_distribution<float> any( -1.f, 1.f );
  for( int i = 0; i < N; ++i ) {
    float x[16];
    for( int k = 0; k < 16; ++k ) {
      x[k] = any( rng ) + ( k % 5 == 0 ? 4.f : 0.f ); // diagonally dominant (4x4)
    }
    // clang-format off
    m4f_a[i] = mat4f( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7],
                      x[8], x[9], x[10], x[11], x[12], x[13], x[14], x[15] );
    m4_a[i]  = mat4( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7],
                     x[8], x[9], x[10], x[11], x[12], x[13], x[14], x[15] );
    // clang-format on
    for( int k = 0; k < 9; ++k ) {
      x[k] = any( rng ) + ( k % 4 == 0 ? 4.f : 0.f ); // diagonally dominant (3x3)
    }
    m3f_a[i] = mat3f( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    m3_a[i]  = mat3( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    m2_a[i]  = mat2( x[0], x[1], x[2], x[3] );
    for( int k = 0; k < 9; ++k ) {
      x[k] = any( rng ) * 1e-3f; // small, so chains of sums stay bounded
    }
    m3f_b[i]   = mat3f( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    m3_b[i]    = mat3( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    m2_b[i]    = mat2( x[0], x[1], x[2], x[3] );
    m3f_rot[i] = rotation( any( rng ), any( rng ), any( rng ), any( rng ) );
  }

  std::printf(
    "ns per operation, fastest of 15 samples, run 1 / run 2; lower is better. batch and single:\n"
    "throughput; chained: latency; fresh: a negation stores the input first (included).\n"
  );
#if defined( VECMATH_V4 )
  std::printf( "\nlevel v4\n" );
#elif defined( VECMATH_V3 )
  std::printf( "\nlevel v3\n" );
#else
  std::printf( "\nlevel avx\n" );
#endif
  // clang-format off
  const variant<mat4f, fp32> d4f[2] = {
    { "library (16-byte row loads)", V3( det4f_lib ) },
#if defined( VECMATH_HAS_AVX512 )
    { "zmm load, rows extracted", V3( det4f_ext ) },
#else
    { "two ymm loads, rows extracted", V3( det4f_ext ) },
#endif
  };
  run( "mat4f determinant", d4f, 2, m4f_a, m4f_a, f_out );
#if defined( VECMATH_HAS_AVX512 )
  const variant<mat3f, fp32> d3f[4] = {
    { "library (16-byte row loads)", V3( det3f_lib ) },
    { "rows 0-1 out of the ymm", V3( det3f_ext ) },
    { "library, after a zmm store", V3( det3f_libz ) },
    { "rows out of a zmm", V3( det3f_extz ) },
  };
  run( "mat3f determinant", d3f, 4, m3f_a, m3f_a, f_out );
  const variant<mat3f, mat3f> a3f[2] = {
    { "library (ymm + xmm)", V4( add3f_lib ) },
    { "one zmm", V4( add3f_zmm ) },
  };
  run( "mat3f a + b", a3f, 2, m3f_a, m3f_b, m3f_out );
  const variant<mat3f, mat3f> mu3f[2] = {
    { "library (ymm + xmm)", V4( mul3f_lib ) },
    { "one zmm", V4( mul3f_zmm ) },
  };
  run( "mat3f a * b (b a rotation)", mu3f, 2, m3f_a, m3f_rot, m3f_out );
  const variant<mat3f, mat3f> i3f[3] = {
    { "library (ymm + xmm division)", V4( inv3f_lib ) },
    { "zmm division, 16-byte row loads", V4( inv3f_zl ) },
    { "zmm division, rows out of a zmm", V4( inv3f_zz ) },
  };
  run( "mat3f inverse", i3f, 3, m3f_a, m3f_b, m3f_out );
  const variant<mat2, mat2> a2[2] = {
    { "library (two ymm)", V4( add2_lib ) },
    { "one zmm", V4( add2_zmm ) },
  };
  run( "mat2 a + b", a2, 2, m2_a, m2_b, m2_out );
  const variant<mat3, mat3> a3[3] = {
    { "library (three ymm)", V4( add3_lib ) },
    { "zmm + ymm", V4( add3_zy ) },
    { "two zmm (with the padding)", V4( add3_zz ) },
  };
  run( "mat3 a + b", a3, 3, m3_a, m3_b, m3_out );
  const variant<mat4, fp64> d4[2] = {
    { "library (ymm row loads)", V3( det4_lib ) },
    { "two zmm loads, rows extracted", V3( det4_ext ) },
  };
  run( "mat4 determinant", d4, 2, m4_a, m4_a, d_out );
#else
  const variant<mat3f, fp32> d3f[2] = {
    { "library (16-byte row loads)", V3( det3f_lib ) },
    { "rows 0-1 out of the ymm", V3( det3f_ext ) },
  };
  run( "mat3f determinant", d3f, 2, m3f_a, m3f_a, f_out );
#endif
  // clang-format on
  keep_value(
    f_out[0] + d_out[0] + m3f_out[0]._r[0].a[0] + m2_out[0]._r[0].a[0] + m3_out[0]._r[0].a[0] +
    m4f_out[0]._r[0].a[0] + m4_out[0]._r[0].a[0]
  );
  return 0;
}
