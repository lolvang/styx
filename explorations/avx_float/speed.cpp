// Times the candidates of variants.h against the library over 128 inputs (in L1), in four modes:
//   batch:    one operation per iteration, so the compiler may overlap them (throughput)
//   single:   four per iteration with a compiler barrier between them, as benchmarks/simd_paths
//   chained:  each operation takes the previous one's result (latency)
//   fresh:    the input was just stored by the library's negation (16-byte row stores for mat3f),
//             then the operation reads it: a 32-byte load of rows 0-1 cannot take the data from
//             two 16-byte stores and waits (store forwarding). The time includes the negation.
// Each time is the fastest of 15 samples, and the whole set runs twice, so a time that moves
// between runs shows up as such. See README.md.
#include "../compiler.h"
#include "variants.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>

using styx::mat3f;
using styx::quatf;
using styx::vec3f;

const int N      = 128;
const int PASSES = 2000;

// --- the operations as functions of ( const T &x, const U &y )
// ------------------------------------

inline mat3f add_lib( const mat3f &a, const mat3f &b ) { return a + b; }
inline mat3f mul_lib( const mat3f &a, const mat3f &b ) { return a * b; }
inline mat3f inv_lib( const mat3f &a, const mat3f & ) { return inverse( a ); }
inline mat3f inv_div2( const mat3f &a, const mat3f & ) { return cand::inverse_div2( a ); }
inline mat3f inv_pair( const mat3f &a, const mat3f & ) { return cand::inverse_pair( a ); }
#if defined( VECMATH_HAS_AVX512 )
inline mat3f inv_zmm( const mat3f &a, const mat3f & ) { return cand::inverse_zmm( a ); }
#endif
inline quatf qmul_lib( const quatf &a, const quatf &b ) { return a * b; }
inline vec3f scale_lib( const vec3f &v, const float &s ) { return cand::scale_lib( v, s ); }
inline vec3f sgn_lib( const vec3f &v, const float & ) { return sgn( v ); }
#if defined( VECMATH_HAS_AVX512 )
inline vec3f scale_mask( const vec3f &v, const float &s ) { return cand::scale_mask( v, s ); }
inline vec3f scale_keep( const vec3f &v, const float &s ) { return cand::scale_keep( v, s ); }
inline vec3f sgn_tern( const vec3f &v, const float & ) { return cand::sgn_ternary( v ); }
#endif

// clang-format off
#define LOOPS( NAME, T, U, F )                                                                     \
  NOINL void kit_batch_##NAME( const T *a, const U *b, T *out ) {                                      \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = F( a[i], b[i] );                                                                    \
    }                                                                                              \
  }                                                                                                \
  NOINL void kit_single_##NAME( const T *a, const U *b, T *out ) {                                     \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      out[i] = F( a[i], b[i] );                                                                    \
      MEMORY_BARRIER();                                                                            \
      out[i + 1] = F( a[i + 1], b[i + 1] );                                                        \
      MEMORY_BARRIER();                                                                            \
      out[i + 2] = F( a[i + 2], b[i + 2] );                                                        \
      MEMORY_BARRIER();                                                                            \
      out[i + 3] = F( a[i + 3], b[i + 3] );                                                        \
      MEMORY_BARRIER();                                                                            \
    }                                                                                              \
  }                                                                                                \
  NOINL void kit_chained_##NAME( const T *a, const U *b, T *out ) {                                    \
    T x = a[0];                                                                                    \
    for( int i = 0; i < N; ++i ) {                                                                 \
      x = F( x, b[i] );                                                                            \
    }                                                                                              \
    out[0] = x;                                                                                    \
  }                                                                                                \
  NOINL void kit_fresh_##NAME( const T *a, const U *b, T *out ) {                                      \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = -a[i];                                                                              \
      MEMORY_BARRIER();                                                                            \
      out[i] = F( out[i], b[i] );                                                                  \
      MEMORY_BARRIER();                                                                            \
    }                                                                                              \
  }
LOOPS( add_lib, mat3f, mat3f, add_lib )
LOOPS( add_ymm, mat3f, mat3f, cand::add_ymm )
LOOPS( mul_lib, mat3f, mat3f, mul_lib )
LOOPS( mul_load, mat3f, mat3f, cand::mul_ymm_load )
LOOPS( mul_ins, mat3f, mat3f, cand::mul_ymm_insert )
LOOPS( inv_lib, mat3f, mat3f, inv_lib )
LOOPS( inv_div2, mat3f, mat3f, inv_div2 )
LOOPS( inv_pair, mat3f, mat3f, inv_pair )
LOOPS( q_lib, quatf, quatf, qmul_lib )
LOOPS( q_ymm, quatf, quatf, cand::quat_mul_ymm_q )
LOOPS( q_bc, quatf, quatf, cand::quat_mul_bcast )
LOOPS( sc_lib, vec3f, float, scale_lib )
LOOPS( sg_lib, vec3f, float, sgn_lib )
#if defined( VECMATH_HAS_AVX512 )
LOOPS( inv_zmm, mat3f, mat3f, inv_zmm )
LOOPS( sc_mask, vec3f, float, scale_mask )
LOOPS( sc_keep, vec3f, float, scale_keep )
LOOPS( sg_tern, vec3f, float, sgn_tern )
#endif
// clang-format on

template <class T, class U> struct variant {
  const char *name;
  void ( *f[4] )( const T *, const U *, T * ); // batch, single, chained, fresh
};

template <class T, class U>
static double ns_per_op(
  void ( *f )( const T *, const U *, T * ), const T *a, const U *b, T *out
) {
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

template <class T, class U>
static void run(
  const char *title, const variant<T, U> *v, int count, const T *a, const U *b, T *out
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
      std::printf( " %.2f / %.2f |", t[0][mode][j], t[1][mode][j] );
    }
    std::printf( "\n" );
  }
}

static mat3f m_a[N], m_b[N], m_rot[N], m_out[N];
static quatf q_a[N], q_b[N], q_out[N];
static vec3f v_a[N], v_out[N];
static float s_b[N];

static mat3f rotation( const quatf &q ) {
  float i = q.i, j = q.j, k = q.k, r = q.r;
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
    float x[9];
    for( int k = 0; k < 9; ++k ) {
      x[k] = any( rng ) + ( k % 4 == 0 ? 4.f : 0.f ); // diagonally dominant
    }
    m_a[i] = mat3f( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    for( int k = 0; k < 9; ++k ) {
      x[k] = any( rng );
    }
    m_b[i] = mat3f( x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8] );
    // Unit quaternions and rotations, so chains of products stay bounded (no denormals).
    quatf qa( any( rng ), any( rng ), any( rng ), any( rng ) );
    quatf qb( any( rng ), any( rng ), any( rng ), any( rng ) );
    q_a[i]   = norm( qa );
    q_b[i]   = norm( qb );
    m_rot[i] = rotation( q_b[i] );
    v_a[i]   = vec3f( any( rng ), any( rng ), any( rng ) );
    s_b[i]   = ( i & 1 ) ? 1.0001f : -0.9999f;
  }

  std::printf(
    "ns per operation, fastest of 15 samples, run 1 / run 2; lower is better. batch and single:\n"
    "throughput; chained: latency; fresh: a library negation stores the input first (included).\n"
  );
  // clang-format off
  const variant<mat3f, mat3f> add[2] = {
    { "library", { kit_batch_add_lib, kit_single_add_lib, kit_chained_add_lib, kit_fresh_add_lib } },
    { "rows 0-1 in ymm", { kit_batch_add_ymm, kit_single_add_ymm, kit_chained_add_ymm, kit_fresh_add_ymm } },
  };
  const variant<mat3f, mat3f> mul[3] = {
    { "library", { kit_batch_mul_lib, kit_single_mul_lib, kit_chained_mul_lib, kit_fresh_mul_lib } },
    { "ymm, 32-byte load", { kit_batch_mul_load, kit_single_mul_load, kit_chained_mul_load, kit_fresh_mul_load } },
    { "ymm, insert", { kit_batch_mul_ins, kit_single_mul_ins, kit_chained_mul_ins, kit_fresh_mul_ins } },
  };
#if defined( VECMATH_HAS_AVX512 )
  const variant<mat3f, mat3f> inv[4] = {
    { "library", { kit_batch_inv_lib, kit_single_inv_lib, kit_chained_inv_lib, kit_fresh_inv_lib } },
    { "2 divisions", { kit_batch_inv_div2, kit_single_inv_div2, kit_chained_inv_div2, kit_fresh_inv_div2 } },
    { "paired crosses, 2 divisions", { kit_batch_inv_pair, kit_single_inv_pair, kit_chained_inv_pair, kit_fresh_inv_pair } },
    { "zmm division", { kit_batch_inv_zmm, kit_single_inv_zmm, kit_chained_inv_zmm, kit_fresh_inv_zmm } },
  };
  const int inv_count = 4;
#else
  const variant<mat3f, mat3f> inv[3] = {
    { "library", { kit_batch_inv_lib, kit_single_inv_lib, kit_chained_inv_lib, kit_fresh_inv_lib } },
    { "2 divisions", { kit_batch_inv_div2, kit_single_inv_div2, kit_chained_inv_div2, kit_fresh_inv_div2 } },
    { "paired crosses, 2 divisions", { kit_batch_inv_pair, kit_single_inv_pair, kit_chained_inv_pair, kit_fresh_inv_pair } },
  };
  const int inv_count = 3;
#endif
  const variant<quatf, quatf> qm[3] = {
    { "library", { kit_batch_q_lib, kit_single_q_lib, kit_chained_q_lib, kit_fresh_q_lib } },
    { "two ymm", { kit_batch_q_ymm, kit_single_q_ymm, kit_chained_q_ymm, kit_fresh_q_ymm } },
    { "broadcast from memory", { kit_batch_q_bc, kit_single_q_bc, kit_chained_q_bc, kit_fresh_q_bc } },
  };
#if defined( VECMATH_HAS_AVX512 )
  const variant<vec3f, float> sc[3] = {
    { "library", { kit_batch_sc_lib, kit_single_sc_lib, kit_chained_sc_lib, kit_fresh_sc_lib } },
    { "write mask", { kit_batch_sc_mask, kit_single_sc_mask, kit_chained_sc_mask, kit_fresh_sc_mask } },
    { "op, then masked move", { kit_batch_sc_keep, kit_single_sc_keep, kit_chained_sc_keep, kit_fresh_sc_keep } },
  };
  const variant<vec3f, float> sg[2] = {
    { "library", { kit_batch_sg_lib, kit_single_sg_lib, kit_chained_sg_lib, kit_fresh_sg_lib } },
    { "ternary logic", { kit_batch_sg_tern, kit_single_sg_tern, kit_chained_sg_tern, kit_fresh_sg_tern } },
  };
#endif
  // clang-format on
#if defined( VECMATH_V4 )
  std::printf( "\nlevel v4\n" );
#elif defined( VECMATH_V3 )
  std::printf( "\nlevel v3\n" );
#else
  std::printf( "\nlevel avx\n" );
#endif
  run( "mat3f a + b", add, 2, m_a, m_b, m_out );
  run( "mat3f a * b (b a rotation)", mul, 3, m_a, m_rot, m_out );
  run( "mat3f inverse", inv, inv_count, m_a, m_b, m_out );
  run( "quatf a * b", qm, 3, q_a, q_b, q_out );
#if defined( VECMATH_HAS_AVX512 )
  run( "vec3f v * s", sc, 3, v_a, s_b, v_out );
  run( "vec3f sgn", sg, 2, v_a, s_b, v_out );
#endif
  keep_value( m_out[0]._r[0].a[0] + q_out[0].a[0] + v_out[0].a[0] );
  return 0;
}
