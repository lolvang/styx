// Ways to tell whether n bytes known only at run time are equal, timed from 0 bytes to 64 KiB:
// whether a styx compare (a mem::equal next to mem::copy) competes with the C runtime's memcmp,
// and where str_slice's == should stop comparing words itself.
//
//   memcmp    the C runtime's memcmp( a, b, n ) == 0 (clang may call bcmp for it)
//   words     str_slice's == before mem::equal: up to 32 bytes two or four overlapping 8-byte
//   words,
//             two overlapping 4-byte words or three bytes (same_short), memcmp above
//   quad      as mem::copy's short copy: one branch per factor of 4 in n picks blocks of 4, 16 or
//             64 bytes, four overlapping blocks are XORed and ORed together and tested once (a
//             block wider than the level's register is a run of pieces); below 4 bytes the
//             last, middle and first byte. From 256 bytes a loop of four registers per step that
//             stops at the first difference, and four registers ending at the end.
//   masked    v4 only: below 64 bytes one AVX-512 masked compare, no branch on the length; quad
//             from there
//   styx      styx::mem::equal as it is
//
// Each variant is an out-of-line function, so every one pays the same call. Two tables of short
// random lengths, as a hash map's keys give them: each compare takes the next of 65536 lengths
// drawn evenly from a range, so the branches on the length can't learn the sequence. "equal"
// compares equal bytes (a map hit), "differ" bytes with one difference at a random position
// within the length (a key with the same size and another text). a and b start at varying offsets
// within a 2 KiB window, unaligned. A last table times fixed sizes up to 64 KiB of equal bytes,
// a at 7 and b at 2048 + 13 bytes past a page boundary. With the argument "short" the program
// runs only the random lengths.
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <new>

#include "../../src/styx.h"
#include "../compiler.h"

namespace mem = styx::mem;
using uchar   = unsigned char;

typedef bool ( *equal_fn )( const uchar *, const uchar *, std::size_t );

#if defined( VECMATH_HAS_AVX512 )
constexpr std::size_t eq_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
constexpr std::size_t eq_width = 32;
#elif defined( VECMATH_HAS_SSE2 )
constexpr std::size_t eq_width = 16;
#else
constexpr std::size_t eq_width = 8;
#endif

// One lane of W bytes: diff( a, b ) is a register that is zero where a and b agree, either( x, y )
// ORs two of them, any( x ) tells whether one has a bit set.
template <std::size_t W> struct eq_lane;
template <> struct eq_lane<4> {
  using reg = unsigned int;
  static reg diff( const uchar *a, const uchar *b ) {
    reg x, y;
    mem::copy<4>( &x, a );
    mem::copy<4>( &y, b );
    return x ^ y;
  }
  static reg  either( reg x, reg y ) { return x | y; }
  static bool any( reg x ) { return x != 0; }
};
template <> struct eq_lane<8> {
  using reg = unsigned long long;
  static reg diff( const uchar *a, const uchar *b ) {
    reg x, y;
    mem::copy<8>( &x, a );
    mem::copy<8>( &y, b );
    return x ^ y;
  }
  static reg  either( reg x, reg y ) { return x | y; }
  static bool any( reg x ) { return x != 0; }
};
#if defined( VECMATH_HAS_SSE2 )
template <> struct eq_lane<16> {
  using reg = __m128i;
  static reg diff( const uchar *a, const uchar *b ) {
    return _mm_xor_si128(
      _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) ),
      _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) )
    );
  }
  static reg  either( reg x, reg y ) { return _mm_or_si128( x, y ); }
  static bool any( reg x ) {
#if defined( VECMATH_HAS_SSE4 )
    return _mm_testz_si128( x, x ) == 0;
#else
    return _mm_movemask_epi8( _mm_cmpeq_epi8( x, _mm_setzero_si128() ) ) != 0xFFFF;
#endif
  }
};
#endif
#if defined( VECMATH_HAS_AVX2 )
template <> struct eq_lane<32> {
  using reg = __m256i;
  static reg diff( const uchar *a, const uchar *b ) {
    return _mm256_xor_si256(
      _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) ),
      _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) )
    );
  }
  static reg  either( reg x, reg y ) { return _mm256_or_si256( x, y ); }
  static bool any( reg x ) { return _mm256_testz_si256( x, x ) == 0; }
};
#endif
#if defined( VECMATH_HAS_AVX512 )
template <> struct eq_lane<64> {
  using reg = __m512i;
  static reg diff( const uchar *a, const uchar *b ) {
    return _mm512_xor_si512( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
  }
  static reg  either( reg x, reg y ) { return _mm512_or_si512( x, y ); }
  static bool any( reg x ) { return _mm512_test_epi64_mask( x, x ) != 0; }
};
#endif

// The difference of the V bytes at a and b, in pieces of W (V a multiple of W).
template <std::size_t V, std::size_t W>
inline typename eq_lane<W>::reg block( const uchar *a, const uchar *b ) {
  if constexpr( V == W ) {
    return eq_lane<W>::diff( a, b );
  } else {
    return eq_lane<W>::either( block<V / 2, W>( a, b ), block<V / 2, W>( a + V / 2, b + V / 2 ) );
  }
}

// n from V to 4 V: four blocks of V at 0, b, n - V - b and n - V, with b = V or 0, as mem::copy's
// quad; one test of all four.
template <std::size_t V> inline bool quad_equal( const uchar *a, const uchar *b, std::size_t n ) {
  constexpr std::size_t w = V < eq_width ? V : eq_width;
  using L                 = eq_lane<w>;
  std::size_t     m       = ( n & ( 2 * V ) ) / 2;
  std::size_t     last    = n - V;
  typename L::reg d       = L::either(
    L::either( block<V, w>( a, b ), block<V, w>( a + m, b + m ) ),
    L::either( block<V, w>( a + last - m, b + last - m ), block<V, w>( a + last, b + last ) )
  );
  return !L::any( d );
}

NOINL bool kit_v_memcmp( const uchar *a, const uchar *b, std::size_t n ) {
  return std::memcmp( a, b, n ) == 0;
}

// str_slice's == (helpers::same_short, then memcmp above 32 bytes).
NOINL bool kit_v_words( const uchar *a, const uchar *b, std::size_t n ) {
  if( n > 32 ) {
    return std::memcmp( a, b, n ) == 0;
  }
  using L = eq_lane<8>;
  if( n >= 8 ) {
    L::reg d = L::diff( a, b ) | L::diff( a + n - 8, b + n - 8 );
    if( n > 16 ) {
      d |= L::diff( a + 8, b + 8 ) | L::diff( a + n - 16, b + n - 16 );
    }
    return d == 0;
  }
  if( n >= 4 ) {
    return ( eq_lane<4>::diff( a, b ) | eq_lane<4>::diff( a + n - 4, b + n - 4 ) ) == 0;
  }
  if( n == 0 ) {
    return true;
  }
  return a[0] == b[0] && a[n >> 1] == b[n >> 1] && a[n - 1] == b[n - 1];
}

// From 4 registers up: four per step, stopping at the first difference, then four ending at n.
inline bool long_equal( const uchar *a, const uchar *b, std::size_t n ) {
  constexpr std::size_t W = eq_width;
  using L                 = eq_lane<W>;
  for( std::size_t i = 0; i + 4 * W <= n; i += 4 * W ) {
    if( L::any( block<4 * W, W>( a + i, b + i ) ) ) {
      return false;
    }
  }
  return !L::any( block<4 * W, W>( a + n - 4 * W, b + n - 4 * W ) );
}

NOINL bool kit_v_quad( const uchar *a, const uchar *b, std::size_t n ) {
  if( n < 4 ) {
    if( n == 0 ) {
      return true;
    }
    return ( ( a[0] ^ b[0] ) | ( a[n / 2] ^ b[n / 2] ) | ( a[n - 1] ^ b[n - 1] ) ) == 0;
  }
  if( n < 16 ) {
    return quad_equal<4>( a, b, n );
  }
  if( n < 64 ) {
    return quad_equal<16>( a, b, n );
  }
  if( n < 256 ) {
    return quad_equal<64>( a, b, n );
  }
  return long_equal( a, b, n );
}

static_assert( 4 * eq_width <= 256, "long_equal needs n >= 4 registers" );

#if defined( VECMATH_HAS_AVX512 )
// v4 only: below 64 bytes one masked compare of the n bytes (the masked loads read nothing past
// n), so no branch on the length; quad from there.
NOINL bool kit_v_masked( const uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
    return _mm512_cmpneq_epi8_mask(
             _mm512_maskz_loadu_epi8( k, a ), _mm512_maskz_loadu_epi8( k, b )
           ) == 0;
  }
  return kit_v_quad( a, b, n );
}
#endif
NOINL bool kit_v_styx( const uchar *a, const uchar *b, std::size_t n ) {
  return mem::equal( a, b, n );
}

struct variant {
  const char *name;
  equal_fn    fn;
};
// clang-format off
const variant variants[] = {
  { "memcmp", kit_v_memcmp },
  { "words", kit_v_words },
  { "quad", kit_v_quad },
#if defined( VECMATH_HAS_AVX512 )
  { "masked", kit_v_masked },
#endif
  { "styx", kit_v_styx },
};
// clang-format on

// 64 Ki compares: a length of one byte and an offset of two each.
constexpr std::size_t n_tests = 65536;
unsigned char         g_lengths[n_tests];
unsigned short        g_offsets[n_tests];

// ns per compare of the tests, fastest of five samples; the count of equal results must match.
double time_tests( equal_fn fn, const uchar *a, const uchar *b, std::size_t *equal ) {
  constexpr std::size_t rounds = 16;
  double                best   = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    std::size_t count = 0;
    auto        t0    = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < rounds; ++r ) {
      for( std::size_t i = 0; i < n_tests; ++i ) {
        count += fn( a + g_offsets[i], b + g_offsets[i], g_lengths[i] );
      }
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns =
      std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( rounds * n_tests );
    if( ns < best ) {
      best = ns;
    }
    *equal = count / rounds;
  }
  return best;
}

volatile std::size_t g_n; // the size, read at run time so no call sees a constant

// ns per compare of n equal bytes, fastest of five samples.
double time_size( equal_fn fn, const uchar *a, const uchar *b, std::size_t n ) {
  std::size_t reps = ( std::size_t( 256 ) << 20 ) / ( n ? n : 1 );
  if( reps < 64 ) {
    reps = 64;
  }
  if( reps > 2000000 ) {
    reps = 2000000;
  }
  double best = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    std::size_t count = 0;
    g_n               = n;
    auto t0           = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < reps; ++r ) {
      count += fn( a, b, g_n );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( reps );
    if( count != reps ) {
      std::printf( "error: %zu bytes compared unequal\n", n );
    }
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

// Every variant agrees with memcmp at every length up to 600 and every position of one
// difference, so the timings compare correct code.
bool check() {
  static uchar a[1024], b[1024];
  for( std::size_t i = 0; i < sizeof( a ); ++i ) {
    a[i] = b[i] = uchar( i * 37 + 11 );
  }
  for( std::size_t n = 0; n <= 600; ++n ) {
    for( auto &v : variants ) {
      if( !v.fn( a + 3, b + 3, n ) ) {
        std::printf( "error: %s: %zu equal bytes compared unequal\n", v.name, n );
        return false;
      }
    }
    for( std::size_t p = 0; p < n; ++p ) {
      b[3 + p] ^= 0x80;
      for( auto &v : variants ) {
        if( v.fn( a + 3, b + 3, n ) ) {
          std::printf( "error: %s: %zu bytes differing at %zu compared equal\n", v.name, n, p );
          return false;
        }
      }
      b[3 + p] ^= 0x80;
    }
  }
  return true;
}

int main( int argc, char **argv ) {
  // "short": only the random lengths.
  bool only_short = argc > 1 && std::strcmp( argv[1], "short" ) == 0;
  if( !check() ) {
    return 1;
  }
  constexpr std::size_t max_n = std::size_t( 64 ) << 10;
  constexpr std::size_t alloc = max_n + 8192;
  uchar *a = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar *b = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar *c = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  for( std::size_t i = 0; i < alloc; ++i ) {
    a[i] = b[i] = c[i] = uchar( i * 37 );
  }

  std::printf(
    "mem_equal speed, level %s, register %d bytes\n",
#if defined( VECMATH_HAS_AVX512 )
    "v4",
#elif defined( VECMATH_HAS_AVX2 )
    "v3",
#elif defined( VECMATH_HAS_AVX )
    "avx",
#elif defined( VECMATH_HAS_SSE4 )
    "v2",
#else
    "v1 or scalar",
#endif
    int( eq_width )
  );

  // b equals a; c differs from a at one byte, at diff_at, and each differ test starts p bytes
  // before it (p random below the length). The equal tests start at the same spread of offsets.
  constexpr std::size_t diff_at = 4096 + 256;
  c[diff_at] ^= 0x80;
  struct range {
    std::size_t lo, hi;
  } ranges[] = { { 0, 8 },   { 0, 16 }, { 6, 20 },  { 16, 32 },
                 { 16, 64 }, { 0, 63 }, { 0, 128 }, { 0, 255 } };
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
      if( differ && rg.lo == 0 ) {
        rg.lo = 1; // a difference needs a byte
      }
      for( std::size_t i = 0; i < n_tests; ++i ) {
        rng           = rng * 1664525u + 1013904223u;
        std::size_t n = rg.lo + ( rng >> 8 ) % ( rg.hi - rg.lo + 1 );
        rng           = rng * 1664525u + 1013904223u;
        std::size_t p = n != 0 ? ( rng >> 8 ) % n : 0;
        g_lengths[i]  = uchar( n );
        g_offsets[i]  = (unsigned short)( diff_at - p );
      }
      char label[32];
      std::snprintf( label, sizeof( label ), "%zu-%zu", rg.lo, rg.hi );
      std::printf( "%10s", label );
      std::size_t expected = 0;
      for( std::size_t v = 0; v < sizeof( variants ) / sizeof( variants[0] ); ++v ) {
        std::size_t equal = 0;
        double      ns    = time_tests( variants[v].fn, a, differ ? c : b, &equal );
        if( v == 0 ) {
          expected = equal;
        } else if( equal != expected ) {
          std::printf(
            " (error: %s found %zu equal, memcmp %zu)", variants[v].name, equal, expected
          );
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
  return 0;
}
