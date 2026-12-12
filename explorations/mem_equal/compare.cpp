// Ways to order n bytes known only at run time, as memcmp does (negative, 0 or positive by the
// first differing byte, read as unsigned), timed from 0 bytes to 64 KiB: whether a styx compare
// (a mem::compare next to mem::equal) competes with the C runtime's memcmp.
//
//   memcmp    the C runtime's memcmp( a, b, n )
//   quad      as mem::equal: one branch per factor of 4 in n. Below 4 bytes the first, middle and
//             last byte as one big-endian number; 4 to 15 bytes two overlapping words read
//             big-endian (byte-swapped) and compared as numbers, so the first differing byte
//             decides; 16 to 255 bytes four overlapping blocks of 16 or 64 bytes in ascending
//             order, each giving a mask of differing bytes; the first block with a difference
//             holds the first differing byte, picked by conditional moves. From 256 bytes a loop
//             of four registers per step that stops at the first difference.
//   masked    v4 only: 64 bytes per step with masked loads (the bytes past n neither read nor
//             compared, so no class branches below 64 bytes); quad from 256 bytes
//   hybrid    v4 only: one masked compare below 64 bytes, quad from there
//   styx      styx::mem::compare as it is (hybrid at v4, quad below)
//
// Each returns -1, 0 or 1. The timing is as in speed.cpp: random lengths with equal bytes and
// with one difference at a random position (a's byte the greater or the smaller at random), then
// fixed sizes of equal bytes, then large compares with one bit flipped at a random position (see
// flip_table). With the argument "short" the program runs only the random lengths, with "flip"
// only the flipped bits.
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <new>

#include "../../src/styx.h"
#include "../compiler.h"

namespace mem = styx::mem;
using uchar   = unsigned char;
using u32     = unsigned int;
using u64     = unsigned long long;

typedef int ( *compare_fn )( const uchar *, const uchar *, std::size_t );

#if defined( VECMATH_HAS_AVX512 )
constexpr std::size_t cmp_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
constexpr std::size_t cmp_width = 32;
#else
constexpr std::size_t cmp_width = 16;
#endif

inline u32 load_be32( const uchar *p ) {
  u32 x;
  mem::copy<4>( &x, p );
#if defined( _MSC_VER ) && !defined( __clang__ )
  return _byteswap_ulong( x );
#else
  return __builtin_bswap32( x );
#endif
}
inline u64 load_be64( const uchar *p ) {
  u64 x;
  mem::copy<8>( &x, p );
#if defined( _MSC_VER ) && !defined( __clang__ )
  return _byteswap_uint64( x );
#else
  return __builtin_bswap64( x );
#endif
}
inline unsigned ctz64( u64 x ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
  unsigned long i;
  _BitScanForward64( &i, x );
  return unsigned( i );
#else
  return unsigned( __builtin_ctzll( x ) );
#endif
}
inline int order( u64 x, u64 y ) { return ( x > y ) - ( x < y ); }

// The mask of the bytes that differ in the W bytes at a and b, bit i for byte i.
template <std::size_t W> inline u64 neq( const uchar *a, const uchar *b );
template <> inline u64              neq<16>( const uchar *a, const uchar *b ) {
  __m128i x = _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) );
  __m128i y = _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) );
  return u64( unsigned( _mm_movemask_epi8( _mm_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFu );
}
#if defined( VECMATH_HAS_AVX2 )
template <> inline u64 neq<32>( const uchar *a, const uchar *b ) {
  __m256i x = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) );
  __m256i y = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) );
  return u64( unsigned( _mm256_movemask_epi8( _mm256_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFFFFFu );
}
#endif
#if defined( VECMATH_HAS_AVX512 )
template <> inline u64 neq<64>( const uchar *a, const uchar *b ) {
  return _mm512_cmpneq_epi8_mask( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
}
#endif

// The mask of the V <= 64 differing bytes, in registers of W.
template <std::size_t V, std::size_t W> inline u64 block_neq( const uchar *a, const uchar *b ) {
  if constexpr( V == W ) {
    return neq<W>( a, b );
  } else {
    return block_neq<V / 2, W>( a, b ) |
           ( block_neq<V / 2, W>( a + V / 2, b + V / 2 ) << ( V / 2 ) );
  }
}

// The order of a[i] and b[i] with no branch; i == n (no difference) reads byte 0, which then
// agrees.
inline int order_at( const uchar *a, const uchar *b, std::size_t i, std::size_t n ) {
  std::size_t j = i == n ? 0 : i;
  return ( a[j] > b[j] ) - ( a[j] < b[j] );
}

// The first differing byte of the V bytes at a and b, plus at, or first when they agree (a
// conditional move, not a branch: the top bit keeps ctz defined for a zero mask).
template <std::size_t V, std::size_t W>
inline std::size_t first_at( const uchar *a, const uchar *b, std::size_t at, std::size_t first ) {
  u64         d = block_neq<V, W>( a + at, b + at );
  std::size_t i = at + ctz64( d | ( u64( 1 ) << 63 ) );
  return d != 0 ? i : first;
}

// n from V to 4 V: four blocks of V at 0, q, 2 q and n - V, with q = ( n - V ) / 3 rounded up
// (2 q no further than n - V), so they are in ascending order and no gap is wider than V. The first
// block, in that order, with a difference holds the first differing byte (every byte before it lies
// in an earlier block or before it in this one), so a chain of conditional moves from the last
// block to the first finds it with no branch.
template <std::size_t V> inline int quad_order( const uchar *a, const uchar *b, std::size_t n ) {
  constexpr std::size_t w     = V < cmp_width ? V : cmp_width;
  std::size_t           last  = n - V;
  std::size_t           q     = ( last + 2 ) / 3;
  std::size_t           q2    = 2 * q < last ? 2 * q : last;
  std::size_t           first = n;
  first                       = first_at<V, w>( a, b, last, first );
  first                       = first_at<V, w>( a, b, q2, first );
  first                       = first_at<V, w>( a, b, q, first );
  first                       = first_at<V, w>( a, b, 0, first );
  return order_at( a, b, first, n );
}

// Below 16 bytes, branch-free within each class: the bytes as big-endian numbers.
inline int short_order( const uchar *a, const uchar *b, std::size_t n ) {
  if( n < 4 ) {
    if( n == 0 ) {
      return 0;
    }
    u32 x = ( u32( a[0] ) << 16 ) | ( u32( a[n / 2] ) << 8 ) | a[n - 1];
    u32 y = ( u32( b[0] ) << 16 ) | ( u32( b[n / 2] ) << 8 ) | b[n - 1];
    return order( x, y );
  }
  if( n < 8 ) {
    u64 x = ( u64( load_be32( a ) ) << 32 ) | load_be32( a + n - 4 );
    u64 y = ( u64( load_be32( b ) ) << 32 ) | load_be32( b + n - 4 );
    return order( x, y );
  }
  u64 x0 = load_be64( a ), y0 = load_be64( b );
  u64 x1 = load_be64( a + n - 8 ), y1 = load_be64( b + n - 8 );
  return x0 != y0 ? order( x0, y0 ) : order( x1, y1 );
}

// From 4 registers up: four per step, stopping at the first difference, then four ending at n.
inline int long_order( const uchar *a, const uchar *b, std::size_t n ) {
  constexpr std::size_t W = cmp_width;
  std::size_t           i = 0;
  for( ; i + 4 * W <= n; i += 4 * W ) {
    for( std::size_t k = 0; k < 4; ++k ) {
      u64 d = neq<W>( a + i + k * W, b + i + k * W );
      if( d != 0 ) {
        std::size_t j = i + k * W + ctz64( d );
        return a[j] < b[j] ? -1 : 1;
      }
    }
  }
  for( std::size_t k = 0; k < 4; ++k ) {
    std::size_t at = n - 4 * W + k * W;
    u64         d  = neq<W>( a + at, b + at );
    if( d != 0 ) {
      std::size_t j = at + ctz64( d );
      return a[j] < b[j] ? -1 : 1;
    }
  }
  return 0;
}

NOINL int kit_v_memcmp( const uchar *a, const uchar *b, std::size_t n ) {
  int c = std::memcmp( a, b, n );
  return ( c > 0 ) - ( c < 0 );
}

NOINL int kit_v_quad( const uchar *a, const uchar *b, std::size_t n ) {
  if( n < 16 ) {
    return short_order( a, b, n );
  }
  if( n < 64 ) {
    return quad_order<16>( a, b, n );
  }
  if( n < 256 ) {
    return quad_order<64>( a, b, n );
  }
  return long_order( a, b, n );
}

#if defined( VECMATH_HAS_AVX512 )
// Below 64 bytes one masked compare of the n bytes; quad from there.
NOINL int kit_v_hybrid( const uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~u64( 0 ), unsigned( n ) );
    u64       d = _mm512_mask_cmpneq_epi8_mask(
      k, _mm512_maskz_loadu_epi8( k, a ), _mm512_maskz_loadu_epi8( k, b )
    );
    return order_at( a, b, d != 0 ? ctz64( d ) : n, n );
  }
  if( n < 256 ) {
    return quad_order<64>( a, b, n );
  }
  return long_order( a, b, n );
}
NOINL int kit_v_masked( const uchar *a, const uchar *b, std::size_t n ) {
  if( n >= 256 ) {
    return long_order( a, b, n );
  }
  for( std::size_t i = 0;; i += 64 ) {
    std::size_t left = n - i;
    __mmask64   k    = left >= 64 ? ~__mmask64( 0 ) : _bzhi_u64( ~u64( 0 ), unsigned( left ) );
    u64         d    = _mm512_mask_cmpneq_epi8_mask(
      k, _mm512_maskz_loadu_epi8( k, a + i ), _mm512_maskz_loadu_epi8( k, b + i )
    );
    if( d != 0 ) {
      std::size_t j = i + ctz64( d );
      return a[j] < b[j] ? -1 : 1;
    }
    if( left <= 64 ) {
      return 0;
    }
  }
}
#endif

NOINL int kit_v_styx( const uchar *a, const uchar *b, std::size_t n ) {
  return mem::compare( a, b, n );
}

struct variant {
  const char *name;
  compare_fn  fn;
};
// clang-format off
const variant variants[] = {
  { "memcmp", kit_v_memcmp },
  { "quad", kit_v_quad },
#if defined( VECMATH_HAS_AVX512 )
  { "masked", kit_v_masked },
  { "hybrid", kit_v_hybrid },
#endif
  { "styx", kit_v_styx },
};
// clang-format on
constexpr std::size_t n_variants = sizeof( variants ) / sizeof( variants[0] );

// 64 Ki compares: a length of one byte, an offset of two and which b to compare with.
constexpr std::size_t n_tests = 65536;
unsigned char         g_lengths[n_tests];
unsigned short        g_offsets[n_tests];
unsigned char         g_which[n_tests];

// ns per compare against b[0] or b[1] as g_which says, fastest of five samples; *sum is the sum
// of the results, which must match.
double time_tests( compare_fn fn, const uchar *a, const uchar *const b[2], long long *sum ) {
  constexpr std::size_t rounds = 16;
  double                best   = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    long long s  = 0;
    auto      t0 = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < rounds; ++r ) {
      for( std::size_t i = 0; i < n_tests; ++i ) {
        s += fn( a + g_offsets[i], b[g_which[i]] + g_offsets[i], g_lengths[i] );
      }
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns =
      std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( rounds * n_tests );
    if( ns < best ) {
      best = ns;
    }
    *sum = s;
  }
  return best;
}

volatile std::size_t g_n; // the size, read at run time so no call sees a constant

// ns per compare of n equal bytes, fastest of five samples.
double time_size( compare_fn fn, const uchar *a, const uchar *b, std::size_t n ) {
  std::size_t reps = ( std::size_t( 256 ) << 20 ) / ( n ? n : 1 );
  if( reps < 64 ) {
    reps = 64;
  }
  if( reps > 2000000 ) {
    reps = 2000000;
  }
  double best = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    long long s = 0;
    g_n         = n;
    auto t0     = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < reps; ++r ) {
      s += fn( a, b, g_n );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( reps );
    if( s != 0 ) {
      std::printf( "error: %zu equal bytes compared unequal\n", n );
    }
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

// Every variant gives memcmp's sign at every length up to 600 and every position of one
// difference, both ways round, with bytes above 0x7F (an unsigned compare).
bool check() {
  static uchar a[1024], b[1024];
  for( std::size_t i = 0; i < sizeof( a ); ++i ) {
    a[i] = b[i] = uchar( i * 37 + 11 );
  }
  for( std::size_t n = 0; n <= 600; ++n ) {
    for( std::size_t p = 0; p <= n; ++p ) {
      uchar keep = b[3 + p];
      if( p < n ) {
        b[3 + p] = uchar( a[3 + p] ^ 0x80 );
      }
      for( int swap = 0; swap < 2; ++swap ) {
        const uchar *x    = swap ? b + 3 : a + 3;
        const uchar *y    = swap ? a + 3 : b + 3;
        int          want = kit_v_memcmp( x, y, n );
        for( auto &v : variants ) {
          int got = v.fn( x, y, n );
          if( got != want ) {
            std::printf(
              "error: %s: %zu bytes, difference at %zu: %d, memcmp %d\n", v.name, n, p, got, want
            );
            return false;
          }
        }
      }
      b[3 + p] = keep;
    }
  }
  return true;
}

// Large compares that stop at a difference: two copies of 16 MiB of random bytes, one bit of b
// flipped at a random position, the time of one compare against how far in the flip is. The
// positions fall in buckets of a power of 2 each (64 B to 16 MiB), drawn at random within the
// bucket so no compare can learn where it stops; a batch of trials is timed together (the
// clock's own cost swamps a short compare), the fastest of five batches counting. Prints ns per
// compare and the GB/s scanned up to the flip.
void flip_table() {
  constexpr std::size_t size = std::size_t( 16 ) << 20;
  uchar *a = static_cast<uchar *>( ::operator new( size + 8192, std::align_val_t( 4096 ) ) ) + 7;
  uchar *b =
    static_cast<uchar *>( ::operator new( size + 8192, std::align_val_t( 4096 ) ) ) + 2048 + 13;
  unsigned int rng = 98765;
  for( std::size_t i = 0; i < size; ++i ) {
    rng  = rng * 1664525u + 1013904223u;
    a[i] = b[i] = uchar( rng >> 24 );
  }
  const compare_fn fns[]   = { kit_v_memcmp, kit_v_styx };
  const char      *names[] = { "memcmp", "styx" };
  std::printf(
    "\none bit flipped at a random position in 16 MiB (a +7, b +13 bytes, b 2 KiB further into "
    "its page): ns per compare and GB/s up to the flip, higher GB/s is better\n"
  );
  std::printf(
    "%20s %12s %12s %9s %9s %8s\n", "flip at bytes", "memcmp ns", "styx ns", "memcmp GB/s",
    "styx GB/s", "speedup"
  );
  for( std::size_t lo = 64; lo < size; lo *= 2 ) {
    std::size_t hi     = 2 * lo < size ? 2 * lo : size;
    std::size_t trials = ( std::size_t( 256 ) << 20 ) / lo; // about 256 MiB scanned per batch
    trials             = trials < 32 ? 32 : trials > 65536 ? 65536 : trials;
    static std::size_t at[65536];
    static uchar       bit[65536];
    double             sum_at = 0;
    for( std::size_t t = 0; t < trials; ++t ) {
      rng    = rng * 1664525u + 1013904223u;
      at[t]  = lo + std::size_t( ( u64( rng ) * u64( hi - lo ) ) >> 32 );
      rng    = rng * 1664525u + 1013904223u;
      bit[t] = uchar( 1u << ( rng >> 29 ) );
      sum_at += double( at[t] );
    }
    double mean_at = sum_at / double( trials );
    double ns[2];
    for( int f = 0; f < 2; ++f ) {
      double best = 1e30;
      for( int sample = 0; sample < 5; ++sample ) {
        long long check = 0;
        auto      t0    = std::chrono::steady_clock::now();
        for( std::size_t t = 0; t < trials; ++t ) {
          b[at[t]] ^= bit[t];
          check += fns[f]( a, b, size ) != 0;
          b[at[t]] ^= bit[t];
        }
        auto   t1 = std::chrono::steady_clock::now();
        double x  = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( trials );
        if( check != (long long)trials ) {
          std::printf( "error: %s missed a flipped bit\n", names[f] );
        }
        best = x < best ? x : best;
      }
      ns[f] = best;
    }
    char label[48];
    std::snprintf( label, sizeof( label ), "%zu-%zu", lo, hi - 1 );
    std::printf(
      "%20s %12.1f %12.1f %9.2f %9.2f %8.2f\n", label, ns[0], ns[1], mean_at / ns[0],
      mean_at / ns[1], ns[0] / ns[1]
    );
  }
}

int main( int argc, char **argv ) {
  bool only_short = argc > 1 && std::strcmp( argv[1], "short" ) == 0;
  if( argc > 1 && std::strcmp( argv[1], "flip" ) == 0 ) {
    flip_table();
    return 0;
  }
  if( !check() ) {
    return 1;
  }
  constexpr std::size_t max_n = std::size_t( 64 ) << 10;
  constexpr std::size_t alloc = max_n + 8192;
  uchar *a  = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar *b  = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar *lo = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar *hi = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  for( std::size_t i = 0; i < alloc; ++i ) {
    a[i] = b[i] = lo[i] = hi[i] = uchar( i * 37 );
  }

  std::printf(
    "mem_compare speed, level %s, register %d bytes\n",
#if defined( VECMATH_HAS_AVX512 )
    "v4",
#elif defined( VECMATH_HAS_AVX2 )
    "v3",
#elif defined( VECMATH_HAS_SSE4 )
    "v2",
#else
    "v1 or below",
#endif
    int( cmp_width )
  );

  // lo and hi differ from a at diff_at, lo with a smaller byte, hi with a greater one; each
  // differ test starts p bytes before it (p random below the length) and compares against lo or
  // hi at random.
  constexpr std::size_t diff_at = 4096 + 256;
  lo[diff_at]                   = uchar( a[diff_at] - 1 );
  hi[diff_at]                   = uchar( a[diff_at] + 1 );
  struct range {
    std::size_t lo, hi;
  } ranges[] = { { 0, 8 }, { 0, 16 }, { 6, 20 }, { 16, 32 }, { 16, 64 }, { 0, 128 }, { 0, 255 } };
  for( int differ = 0; differ < 2; ++differ ) {
    std::printf(
      "\nrandom lengths, %s: ns per compare, lower is better\n",
      differ ? "one difference at a random position" : "equal bytes"
    );
    std::printf( "%10s", "bytes" );
    for( auto &v : variants ) {
      std::printf( " %9s", v.name );
    }
    std::printf( "\n" );
    unsigned int rng = 12345;
    for( auto &rg : ranges ) {
      std::size_t first = differ && rg.lo == 0 ? 1 : rg.lo; // a difference needs a byte
      for( std::size_t i = 0; i < n_tests; ++i ) {
        rng           = rng * 1664525u + 1013904223u;
        std::size_t n = first + ( rng >> 8 ) % ( rg.hi - first + 1 );
        rng           = rng * 1664525u + 1013904223u;
        std::size_t p = n != 0 ? ( rng >> 8 ) % n : 0;
        g_lengths[i]  = uchar( n );
        g_offsets[i]  = (unsigned short)( diff_at - p );
        g_which[i]    = uchar( ( rng >> 30 ) & 1 );
      }
      char label[32];
      std::snprintf( label, sizeof( label ), "%zu-%zu", first, rg.hi );
      std::printf( "%10s", label );
      long long expected = 0;
      for( std::size_t v = 0; v < n_variants; ++v ) {
        const uchar *const equal_b[2]  = { b, b };
        const uchar *const differ_b[2] = { lo, hi };
        long long          sum         = 0;
        double             ns = time_tests( variants[v].fn, a, differ ? differ_b : equal_b, &sum );
        if( v == 0 ) {
          expected = sum;
        } else if( sum != expected ) {
          std::printf( " (error: %s sum %lld, memcmp %lld)", variants[v].name, sum, expected );
        }
        std::printf( " %9.2f", ns );
      }
      std::printf( "\n" );
    }
  }
  if( only_short ) {
    return 0;
  }

  // clang-format off
  const std::size_t sizes[] = {
    0, 1, 2, 3, 4, 7, 8, 12, 15, 16, 24, 31, 32, 33, 48, 63, 64, 96, 128, 192, 255,
    256, 384, 512, 1024, 2048, 4096, 8192, 16384, 32768, 65536,
  };
  // clang-format on
  std::memcpy( b + 2048 + 13, a + 7, max_n ); // the same bytes at both placements
  std::printf(
    "\nfixed sizes, equal bytes (a +7, b +13 bytes, b 2 KiB further into its page): ns per "
    "compare, lower is better\n"
  );
  std::printf( "%10s", "bytes" );
  for( auto &v : variants ) {
    std::printf( " %9s", v.name );
  }
  std::printf( "\n" );
  for( std::size_t n : sizes ) {
    std::printf( "%10zu", n );
    for( auto &v : variants ) {
      std::printf( " %9.2f", time_size( v.fn, a + 7, b + 2048 + 13, n ) );
    }
    std::printf( "\n" );
  }
  flip_table();
  return 0;
}
