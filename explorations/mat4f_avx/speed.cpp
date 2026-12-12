// Six ways to compute a mat4f product a * b, timed in one executable built for AVX-512:
//   scalar:     the scalar library formula, r[i][j] = a[i][0] * b[0][j] + ... + a[i][3] * b[3][j],
//               as the compiler builds it for this CPU (clang fuses it into FMAs and holds a
//               whole matrix in one zmm register; MSVC keeps it scalar)
//   sse4:       the sse4 code: per row of a, four broadcasts and four products of rows of b
//   zmm:        the whole of a in one zmm register (one 64-byte load), each row of b broadcast to
//               all four 128-bit lanes from memory (16-byte loads), the elements of a broadcast
//               within their lanes, one mul and three adds
//   zmm fma:    the same with one mul and three FMAs, in the order clang fuses the scalar formula
//   zmm fma 4x: zmm fma with a read as four rows (16-byte loads) put together with inserts (an
//               empty asm statement per row stops clang from merging the loads)
//   zmm fma wb: zmm fma with b read whole too (one 64-byte load), its rows spread to all lanes
//               by lane shuffles: what the library does at v4
//
// Four modes, each a loop over 128 products (8 KB per array, 24 KB in all, in L1):
//   batch:           one product per iteration, so the compiler may overlap them (like the bench)
//   single:          four products per iteration with a compiler barrier between them (like the
//                    bench)
//   chained:         per iteration, a + b with the sse4 code (four 16-byte stores) to out, a
//                    compiler barrier, then out * out. The time includes the add.
//   zmm add chained: the same with a + b in one zmm (one 64-byte store).
// A load takes its data straight from a pending store only when that store wrote all of it, so a
// 64-byte load after four 16-byte stores, or 16-byte loads after one 64-byte store, wait until
// the stores reach the cache; the chained modes show what that costs.
// The matrices are 16-byte aligned like styx's (offset 16 bytes from a 64-byte boundary, so every
// 64-byte load crosses a cache line). Each time is the fastest of 15 runs; the whole set runs
// twice, so a time that moves between runs shows up as such.
#include <chrono>
#include <cstdio>
#include <immintrin.h>
#include <random>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#define SEPARATE() _ReadWriteBarrier()
#define NOINLINE __declspec( noinline )
#else
#define SEPARATE() __asm__ __volatile__( "" ::: "memory" )
#define NOINLINE __attribute__( ( noinline ) )
#endif

struct M {
  float a[16]; // row-major, row i at a + 4 * i
};

static inline M mul_scalar( const M &a, const M &b ) {
  M r;
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r.a[i * 4 + j] = a.a[i * 4] * b.a[j] + a.a[i * 4 + 1] * b.a[4 + j] +
                       a.a[i * 4 + 2] * b.a[8 + j] + a.a[i * 4 + 3] * b.a[12 + j];
    }
  }
  return r;
}

static inline M mul_sse4( const M &a, const M &b ) {
  __m128 b0 = _mm_loadu_ps( b.a );
  __m128 b1 = _mm_loadu_ps( b.a + 4 );
  __m128 b2 = _mm_loadu_ps( b.a + 8 );
  __m128 b3 = _mm_loadu_ps( b.a + 12 );
  M      r;
  for( int i = 0; i < 4; ++i ) {
    __m128 row = _mm_loadu_ps( a.a + 4 * i );
    __m128 x   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 y   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 z   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 2, 2, 2, 2 ) );
    __m128 w   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 3, 3, 3, 3 ) );
    __m128 sum = _mm_mul_ps( x, b0 );
    sum        = _mm_add_ps( sum, _mm_mul_ps( y, b1 ) );
    sum        = _mm_add_ps( sum, _mm_mul_ps( z, b2 ) );
    sum        = _mm_add_ps( sum, _mm_mul_ps( w, b3 ) );
    _mm_storeu_ps( r.a + 4 * i, sum );
  }
  return r;
}

static inline M zmm_product( __m512 rows, const M &b, bool fma ) {
  __m512 b0  = _mm512_broadcast_f32x4( _mm_loadu_ps( b.a ) );
  __m512 b1  = _mm512_broadcast_f32x4( _mm_loadu_ps( b.a + 4 ) );
  __m512 b2  = _mm512_broadcast_f32x4( _mm_loadu_ps( b.a + 8 ) );
  __m512 b3  = _mm512_broadcast_f32x4( _mm_loadu_ps( b.a + 12 ) );
  __m512 x   = _mm512_permute_ps( rows, _MM_SHUFFLE( 0, 0, 0, 0 ) );
  __m512 y   = _mm512_permute_ps( rows, _MM_SHUFFLE( 1, 1, 1, 1 ) );
  __m512 z   = _mm512_permute_ps( rows, _MM_SHUFFLE( 2, 2, 2, 2 ) );
  __m512 w   = _mm512_permute_ps( rows, _MM_SHUFFLE( 3, 3, 3, 3 ) );
  __m512 sum = _mm512_mul_ps( y, b1 );
  if( fma ) {
    sum = _mm512_fmadd_ps( x, b0, sum );
    sum = _mm512_fmadd_ps( z, b2, sum );
    sum = _mm512_fmadd_ps( w, b3, sum );
  } else {
    sum = _mm512_add_ps( _mm512_mul_ps( x, b0 ), sum );
    sum = _mm512_add_ps( sum, _mm512_mul_ps( z, b2 ) );
    sum = _mm512_add_ps( sum, _mm512_mul_ps( w, b3 ) );
  }
  M r;
  _mm512_storeu_ps( r.a, sum );
  return r;
}

static inline M mul_zmm( const M &a, const M &b ) {
  return zmm_product( _mm512_loadu_ps( a.a ), b, false );
}

static inline M mul_zmm_fma( const M &a, const M &b ) {
  return zmm_product( _mm512_loadu_ps( a.a ), b, true );
}

// clang merges four adjacent 16-byte loads into one 64-byte load; an empty asm statement that
// "changes" each loaded row stops it. MSVC keeps the loads as written.
#if defined( _MSC_VER ) && !defined( __clang__ )
#define OPAQUE( r )
#else
#define OPAQUE( r ) __asm__( "" : "+x"( r ) )
#endif
static inline M mul_zmm_fma_4x( const M &a, const M &b ) {
  __m128 r0 = _mm_loadu_ps( a.a );
  __m128 r1 = _mm_loadu_ps( a.a + 4 );
  __m128 r2 = _mm_loadu_ps( a.a + 8 );
  __m128 r3 = _mm_loadu_ps( a.a + 12 );
  OPAQUE( r0 );
  OPAQUE( r1 );
  OPAQUE( r2 );
  OPAQUE( r3 );
  __m256 lo   = _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
  __m256 hi   = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r3, 1 );
  __m512 rows = _mm512_insertf32x8( _mm512_castps256_ps512( lo ), hi, 1 );
  return zmm_product( rows, b, true );
}

static inline M mul_zmm_fma_wb( const M &a, const M &b ) {
  __m512 rows = _mm512_loadu_ps( a.a );
  __m512 bb   = _mm512_loadu_ps( b.a ); // b whole, its rows spread by lane shuffles
  __m512 b0   = _mm512_shuffle_f32x4( bb, bb, _MM_SHUFFLE( 0, 0, 0, 0 ) );
  __m512 b1   = _mm512_shuffle_f32x4( bb, bb, _MM_SHUFFLE( 1, 1, 1, 1 ) );
  __m512 b2   = _mm512_shuffle_f32x4( bb, bb, _MM_SHUFFLE( 2, 2, 2, 2 ) );
  __m512 b3   = _mm512_shuffle_f32x4( bb, bb, _MM_SHUFFLE( 3, 3, 3, 3 ) );
  __m512 x    = _mm512_permute_ps( rows, _MM_SHUFFLE( 0, 0, 0, 0 ) );
  __m512 y    = _mm512_permute_ps( rows, _MM_SHUFFLE( 1, 1, 1, 1 ) );
  __m512 z    = _mm512_permute_ps( rows, _MM_SHUFFLE( 2, 2, 2, 2 ) );
  __m512 w    = _mm512_permute_ps( rows, _MM_SHUFFLE( 3, 3, 3, 3 ) );
  __m512 sum  = _mm512_fmadd_ps( x, b0, _mm512_mul_ps( y, b1 ) );
  sum         = _mm512_fmadd_ps( z, b2, sum );
  sum         = _mm512_fmadd_ps( w, b3, sum );
  M r;
  _mm512_storeu_ps( r.a, sum );
  return r;
}

// a + b with the sse4 code: four 16-byte rows.
static inline M add_sse4( const M &a, const M &b ) {
  M r;
  for( int i = 0; i < 4; ++i ) {
    _mm_storeu_ps(
      r.a + 4 * i, _mm_add_ps( _mm_loadu_ps( a.a + 4 * i ), _mm_loadu_ps( b.a + 4 * i ) )
    );
  }
  return r;
}

// a + b in one zmm: one 64-byte store.
static inline M add_zmm( const M &a, const M &b ) {
  M r;
  _mm512_storeu_ps( r.a, _mm512_add_ps( _mm512_loadu_ps( a.a ), _mm512_loadu_ps( b.a ) ) );
  return r;
}

const int N = 128;
// clang-format off
#define LOOPS( NAME, F )                                                                           \
  NOINLINE void kit_batch_##NAME( const M *a, const M *b, M *out ) {                                   \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = F( a[i], b[i] );                                                                    \
    }                                                                                              \
  }                                                                                                \
  NOINLINE void kit_single_##NAME( const M *a, const M *b, M *out ) {                                  \
    for( int i = 0; i < N; i += 4 ) {                                                              \
      out[i] = F( a[i], b[i] );                                                                    \
      SEPARATE();                                                                                  \
      out[i + 1] = F( a[i + 1], b[i + 1] );                                                        \
      SEPARATE();                                                                                  \
      out[i + 2] = F( a[i + 2], b[i + 2] );                                                        \
      SEPARATE();                                                                                  \
      out[i + 3] = F( a[i + 3], b[i + 3] );                                                        \
      SEPARATE();                                                                                  \
    }                                                                                              \
  }                                                                                                \
  NOINLINE void kit_chained_##NAME( const M *a, const M *b, M *out ) {                                 \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = add_sse4( a[i], b[i] );                                                             \
      SEPARATE();                                                                                  \
      out[i] = F( out[i], out[i] );                                                                \
      SEPARATE();                                                                                  \
    }                                                                                              \
  }                                                                                                \
  NOINLINE void kit_chained_zmm_add_##NAME( const M *a, const M *b, M *out ) {                         \
    for( int i = 0; i < N; ++i ) {                                                                 \
      out[i] = add_zmm( a[i], b[i] );                                                              \
      SEPARATE();                                                                                  \
      out[i] = F( out[i], out[i] );                                                                \
      SEPARATE();                                                                                  \
    }                                                                                              \
  }
LOOPS( scalar, mul_scalar )
LOOPS( sse4, mul_sse4 )
LOOPS( zmm, mul_zmm )
LOOPS( zmm_fma, mul_zmm_fma )
LOOPS( zmm_fma_4x, mul_zmm_fma_4x )
LOOPS( zmm_fma_wb, mul_zmm_fma_wb )
// clang-format on

typedef void ( *loop_fn )( const M *, const M *, M * );

static double ns_per_product( loop_fn f, const M *a, const M *b, M *out ) {
  double best = 1e30;
  for( int r = 0; r < 15; ++r ) {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    for( int k = 0; k < 4000; ++k ) {
      f( a, b, out );
    }
    std::chrono::duration<double, std::nano> t  = std::chrono::steady_clock::now() - t0;
    double                                   ns = t.count() / ( 4000.0 * N );
    best                                        = ns < best ? ns : best;
  }
  return best;
}

// Three arrays of N matrices, 16 bytes past a 64-byte boundary.
static unsigned char buffer[3 * N * sizeof( M ) + 128];

int main() {
  const int count = 6;
  // clang-format off
  const char *names[count] = { "scalar    ", "sse4      ", "zmm       ", "zmm fma   ", "zmm fma 4x", "zmm fma wb" };
  loop_fn     loops[4][count] = {
    { kit_batch_scalar, kit_batch_sse4, kit_batch_zmm, kit_batch_zmm_fma, kit_batch_zmm_fma_4x, kit_batch_zmm_fma_wb },
    { kit_single_scalar, kit_single_sse4, kit_single_zmm, kit_single_zmm_fma, kit_single_zmm_fma_4x, kit_single_zmm_fma_wb },
    { kit_chained_scalar, kit_chained_sse4, kit_chained_zmm, kit_chained_zmm_fma, kit_chained_zmm_fma_4x, kit_chained_zmm_fma_wb },
    { kit_chained_zmm_add_scalar, kit_chained_zmm_add_sse4, kit_chained_zmm_add_zmm, kit_chained_zmm_add_zmm_fma,
      kit_chained_zmm_add_zmm_fma_4x, kit_chained_zmm_add_zmm_fma_wb },
  };
  // clang-format on
  size_t       base = ( 64 - reinterpret_cast<size_t>( buffer ) % 64 ) % 64 + 16;
  M           *a    = reinterpret_cast<M *>( buffer + base );
  M           *b    = a + N;
  M           *out  = b + N;
  std::mt19937 rng( 12345 );
  std::uniform_real_distribution<float> any( -1.f, 1.f );
  for( int i = 0; i < N; ++i ) {
    for( int k = 0; k < 16; ++k ) {
      a[i].a[k] = any( rng );
      b[i].a[k] = any( rng );
    }
  }
  double t[2][4][count];
  for( int run = 0; run < 2; ++run ) {
    for( int m = 0; m < 4; ++m ) {
      for( int j = 0; j < count; ++j ) {
        t[run][m][j] = ns_per_product( loops[m][j], a, b, out );
      }
    }
  }
  std::printf(
    "ns per product   batch (run 1, 2)   single (run 1, 2)   chained (run 1, 2)   zmm add chained\n"
  );
  for( int j = 0; j < count; ++j ) {
    std::printf(
      "%s         %5.2f  %5.2f        %5.2f  %5.2f         %5.2f  %5.2f    %5.2f  %5.2f\n",
      names[j], t[0][0][j], t[1][0][j], t[0][1][j], t[1][1][j], t[0][2][j], t[1][2][j], t[0][3][j],
      t[1][3][j]
    );
  }
  return out[N - 1].a[5] == 12345.f; // uses the results
}
