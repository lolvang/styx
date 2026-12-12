// Whether the v4 short paths of mem::copy, mem::equal and mem::compare (one AVX-512 masked zmm
// operation below 64 bytes) can use 256-bit registers instead, and what a single 512-bit
// instruction costs a core that lowers its clock for 512-bit code.
//
//   classes   the library at MaxWidth 32 (mem::copy<32> etc.): the factor-of-4 classes with ymm
//             registers, no masks; the code a v3 build runs
//   zmm       as the library at v4: below 64 bytes one masked zmm operation (written out here,
//             as the ymm variants are, so none of the three pays the library's extra jump to its
//             out-of-line short path; classes does)
//   ymm2      below 64 bytes two masked ymm operations (AVX512VL), bytes 0-31 and 32-63, the
//             masks the low and high halves of the 64-bit mask of n bytes: no branch on n
//   ymm1      below 64 bytes one branch on n <= 32: one masked ymm operation, or two plain ymm
//             registers overlapping (at 0 and n - 32)
//
// From 64 bytes zmm takes the library at MaxWidth 64 and the other three the library at
// MaxWidth 32, so the ymm variants hold no 512-bit instruction at all. zmm is therefore the
// library's whole v4 path and ymm2 the candidate without zmm, and the large tables compare just
// those two at every size the library has a zmm path for: the classes from 64 to 255 bytes, the
// loops from 256 bytes (random lengths up to 4 KiB, fixed sizes up to 16 MiB, and a compare that
// stops at one flipped bit up to 16 MiB in), copy_stream, and the compile-time copies of 64 to 256
// bytes.
//
// The tables time each operation with random lengths (65536 lengths drawn evenly from a range,
// so the branches on n can't learn them) and with fixed sizes. equal and compare are timed with
// equal bytes and with one difference at a random position.
//
// The clock table runs a scalar loop in slices of about 1 us for about 4 ms, right after one
// call of a trigger (nothing, a masked ymm copy, a masked zmm copy, an FMA on ymm or on zmm) that
// follows 5 ms of scalar code. It prints each window's time per slice against the run with no
// trigger: 1.00 means no slowdown. Cores that lower their clock for 512-bit code (Intel
// Skylake-SP and Cascade Lake, less so Ice Lake) should show it after the zmm triggers; Zen
// should be flat.
//
// Arguments: "copy", "equal", "compare", "large" or "clock" run one part; none runs all.
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <new>

#include "../../src/styx.h"
#include "../compiler.h"

#if !defined( VECMATH_HAS_AVX512 )
#error "mem_masked needs a v4 build (AVX-512 F, BW and VL)"
#endif

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <x86intrin.h>
#endif

namespace mem = styx::mem;
using uchar   = unsigned char;
using u32     = unsigned int;
using u64     = unsigned long long;

// One signature for the three operations: copy writes a from b and returns 0; equal returns 1 or
// 0; compare returns -1, 0 or 1.
typedef int ( *op_fn )( uchar *, const uchar *, std::size_t );

// ---- copy

NOINL int kit_copy_classes( uchar *d, const uchar *s, std::size_t n ) {
  mem::copy<32>( d, s, n );
  return 0;
}
NOINL int kit_copy_zmm( uchar *d, const uchar *s, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
    _mm512_mask_storeu_epi8( d, k, _mm512_maskz_loadu_epi8( k, s ) );
    return 0;
  }
  mem::copy( d, s, n );
  return 0;
}
NOINL int kit_copy_ymm2( uchar *d, const uchar *s, std::size_t n ) {
  if( n < 64 ) {
    u64       k  = _bzhi_u64( ~0ull, unsigned( n ) );
    __mmask32 k0 = __mmask32( u32( k ) );
    __mmask32 k1 = __mmask32( u32( k >> 32 ) );
    __m256i   x0 = _mm256_maskz_loadu_epi8( k0, s );
    __m256i   x1 = _mm256_maskz_loadu_epi8( k1, s + 32 );
    _mm256_mask_storeu_epi8( d, k0, x0 );
    _mm256_mask_storeu_epi8( d + 32, k1, x1 );
    return 0;
  }
  mem::copy<32>( d, s, n );
  return 0;
}
NOINL int kit_copy_ymm1( uchar *d, const uchar *s, std::size_t n ) {
  if( n < 64 ) {
    if( n <= 32 ) {
      __mmask32 k = __mmask32( _bzhi_u32( ~0u, unsigned( n ) ) );
      _mm256_mask_storeu_epi8( d, k, _mm256_maskz_loadu_epi8( k, s ) );
    } else {
      __m256i x0 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( s ) );
      __m256i x1 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( s + n - 32 ) );
      _mm256_storeu_si256( reinterpret_cast<__m256i *>( d ), x0 );
      _mm256_storeu_si256( reinterpret_cast<__m256i *>( d + n - 32 ), x1 );
    }
    return 0;
  }
  mem::copy<32>( d, s, n );
  return 0;
}

// ---- equal

NOINL int kit_equal_classes( uchar *a, const uchar *b, std::size_t n ) {
  return int( mem::equal<32>( a, b, n ) );
}
NOINL int kit_equal_zmm( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
    return int(
      _mm512_cmpneq_epi8_mask( _mm512_maskz_loadu_epi8( k, a ), _mm512_maskz_loadu_epi8( k, b ) ) ==
      0
    );
  }
  return int( mem::equal( a, b, n ) );
}
NOINL int kit_equal_ymm2( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    u64       k  = _bzhi_u64( ~0ull, unsigned( n ) );
    __mmask32 k0 = __mmask32( u32( k ) );
    __mmask32 k1 = __mmask32( u32( k >> 32 ) );
    u32       d0 =
      _mm256_cmpneq_epi8_mask( _mm256_maskz_loadu_epi8( k0, a ), _mm256_maskz_loadu_epi8( k0, b ) );
    u32 d1 = _mm256_cmpneq_epi8_mask(
      _mm256_maskz_loadu_epi8( k1, a + 32 ), _mm256_maskz_loadu_epi8( k1, b + 32 )
    );
    return int( ( d0 | d1 ) == 0 );
  }
  return int( mem::equal<32>( a, b, n ) );
}
NOINL int kit_equal_ymm1( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    if( n <= 32 ) {
      __mmask32 k = __mmask32( _bzhi_u32( ~0u, unsigned( n ) ) );
      return int(
        _mm256_cmpneq_epi8_mask(
          _mm256_maskz_loadu_epi8( k, a ), _mm256_maskz_loadu_epi8( k, b )
        ) == 0
      );
    }
    __m256i a0 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) );
    __m256i b0 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) );
    __m256i a1 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a + n - 32 ) );
    __m256i b1 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b + n - 32 ) );
    __m256i x  = _mm256_or_si256( _mm256_xor_si256( a0, b0 ), _mm256_xor_si256( a1, b1 ) );
    return _mm256_testz_si256( x, x );
  }
  return int( mem::equal<32>( a, b, n ) );
}

// ---- compare

// The sign of the first differing byte, from the mask of differing bytes d and the mask of the
// bytes where a's is the smaller.
inline int order_of( u64 d, u64 less ) {
  u64 low = d & ( u64( 0 ) - d );
  return int( ( d & ~less & low ) != 0 ) - int( ( less & low ) != 0 );
}

NOINL int kit_compare_classes( uchar *a, const uchar *b, std::size_t n ) {
  return mem::compare<32>( a, b, n );
}
NOINL int kit_compare_zmm( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
    __m512i   x = _mm512_maskz_loadu_epi8( k, a );
    __m512i   y = _mm512_maskz_loadu_epi8( k, b );
    return order_of( _mm512_cmpneq_epi8_mask( x, y ), _mm512_cmplt_epu8_mask( x, y ) );
  }
  return mem::compare( a, b, n );
}
NOINL int kit_compare_ymm2( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    u64       k    = _bzhi_u64( ~0ull, unsigned( n ) );
    __mmask32 k0   = __mmask32( u32( k ) );
    __mmask32 k1   = __mmask32( u32( k >> 32 ) );
    __m256i   a0   = _mm256_maskz_loadu_epi8( k0, a );
    __m256i   b0   = _mm256_maskz_loadu_epi8( k0, b );
    __m256i   a1   = _mm256_maskz_loadu_epi8( k1, a + 32 );
    __m256i   b1   = _mm256_maskz_loadu_epi8( k1, b + 32 );
    u64       d    = u64( u32( _mm256_cmpneq_epi8_mask( a0, b0 ) ) ) |
                     ( u64( u32( _mm256_cmpneq_epi8_mask( a1, b1 ) ) ) << 32 );
    u64       less = u64( u32( _mm256_cmplt_epu8_mask( a0, b0 ) ) ) |
                     ( u64( u32( _mm256_cmplt_epu8_mask( a1, b1 ) ) ) << 32 );
    return order_of( d, less );
  }
  return mem::compare<32>( a, b, n );
}
NOINL int kit_compare_ymm1( uchar *a, const uchar *b, std::size_t n ) {
  if( n < 64 ) {
    if( n <= 32 ) {
      __mmask32 k  = __mmask32( _bzhi_u32( ~0u, unsigned( n ) ) );
      __m256i   a0 = _mm256_maskz_loadu_epi8( k, a );
      __m256i   b0 = _mm256_maskz_loadu_epi8( k, b );
      return order_of(
        u32( _mm256_cmpneq_epi8_mask( a0, b0 ) ), u32( _mm256_cmplt_epu8_mask( a0, b0 ) )
      );
    }
    // Two plain registers at 0 and n - 32; the second only decides when the first is equal,
    // and its bytes that overlap the first are then equal too.
    __m256i a0 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) );
    __m256i b0 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) );
    __m256i a1 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a + n - 32 ) );
    __m256i b1 = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b + n - 32 ) );
    u32     d0 = _mm256_cmpneq_epi8_mask( a0, b0 );
    u32     l0 = _mm256_cmplt_epu8_mask( a0, b0 );
    u32     d1 = _mm256_cmpneq_epi8_mask( a1, b1 );
    u32     l1 = _mm256_cmplt_epu8_mask( a1, b1 );
    u32     d  = d0 != 0 ? d0 : d1;
    u32     l  = d0 != 0 ? l0 : l1;
    return order_of( d, l );
  }
  return mem::compare<32>( a, b, n );
}

struct variant {
  const char *name;
  op_fn       fn;
};
struct operation {
  const char *name;
  variant     variants[4];
};

// clang-format off
const operation operations[] = {
  { "copy",    { { "classes", kit_copy_classes },    { "zmm", kit_copy_zmm },    { "ymm2", kit_copy_ymm2 },    { "ymm1", kit_copy_ymm1 } } },
  { "equal",   { { "classes", kit_equal_classes },   { "zmm", kit_equal_zmm },   { "ymm2", kit_equal_ymm2 },   { "ymm1", kit_equal_ymm1 } } },
  { "compare", { { "classes", kit_compare_classes }, { "zmm", kit_compare_zmm }, { "ymm2", kit_compare_ymm2 }, { "ymm1", kit_compare_ymm1 } } },
};
// clang-format on
constexpr std::size_t n_variants = 4;

// ---- checks

int sign( int x ) { return ( x > 0 ) - ( x < 0 ); }

// Every variant against memcpy / memcmp at every length up to 300, every offset of 0 to 3 and
// every position of one difference (both ways round, bytes above 0x7F); copies must not touch a
// byte outside the n.
bool check() {
  static uchar a[512], b[512], d[512];
  for( std::size_t i = 0; i < sizeof( a ); ++i ) {
    a[i] = b[i] = uchar( i * 37 + 11 );
  }
  for( std::size_t off = 0; off < 4; ++off ) {
    for( std::size_t n = 0; n <= 300; ++n ) {
      for( std::size_t v = 0; v < n_variants; ++v ) {
        std::memset( d, 0xCC, sizeof( d ) );
        operations[0].variants[v].fn( d + 64 + off, a + 64 + off, n );
        for( std::size_t i = 0; i < sizeof( d ); ++i ) {
          bool  inside = i >= 64 + off && i < 64 + off + n;
          uchar want   = inside ? a[i] : uchar( 0xCC );
          if( d[i] != want ) {
            std::printf(
              "error: copy %s: %zu bytes at +%zu, byte %zu\n", operations[0].variants[v].name, n,
              off, i
            );
            return false;
          }
        }
      }
      for( std::size_t p = 0; p <= n; ++p ) {
        uchar *x = a + 64 + off, *y = b + 64 + off;
        uchar  keep = y[p];
        if( p < n ) {
          y[p] = uchar( x[p] ^ 0x80 );
        }
        for( int swap = 0; swap < 2; ++swap ) {
          uchar *l = swap ? y : x, *r = swap ? x : y;
          int    want_eq  = int( std::memcmp( l, r, n ) == 0 );
          int    want_cmp = sign( std::memcmp( l, r, n ) );
          for( std::size_t v = 0; v < n_variants; ++v ) {
            int eq  = operations[1].variants[v].fn( l, r, n );
            int cmp = operations[2].variants[v].fn( l, r, n );
            if( eq != want_eq || cmp != want_cmp ) {
              std::printf(
                "error: %s: %zu bytes at +%zu, difference at %zu: equal %d (want %d), compare %d "
                "(want %d)\n",
                operations[1].variants[v].name, n, off, p, eq, want_eq, cmp, want_cmp
              );
              return false;
            }
          }
        }
        y[p] = keep;
      }
    }
  }
  return true;
}

// ---- timing

constexpr std::size_t n_tests = 65536;
unsigned short        g_lengths[n_tests];
unsigned short        g_offsets[n_tests];
unsigned char         g_which[n_tests];

// ns per call over the tests, fastest of five samples; *sum is the sum of the results.
double time_tests( op_fn fn, uchar *a, const uchar *const b[2], long long *sum ) {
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

double time_size( op_fn fn, uchar *a, const uchar *b, std::size_t n ) {
  constexpr std::size_t reps = 2000000;
  double                best = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    long long s = 0;
    g_n         = n;
    auto t0     = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < reps; ++r ) {
      s += fn( a, b, g_n );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( reps );
    keep_value( s );
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

void print_header( const char *first ) {
  std::printf( "%10s", first );
  for( std::size_t v = 0; v < n_variants; ++v ) {
    std::printf( " %9s", operations[0].variants[v].name );
  }
  std::printf( "\n" );
}

// a and b hold equal bytes; lo and hi differ from a at diff_at (lo smaller, hi greater). A differ
// test starts p bytes before diff_at (p random below its length) and compares with lo or hi at
// random; the copy and equal-bytes tests use b. dst is written by the copies.
struct buffers {
  uchar *a, *b, *lo, *hi, *dst;
};
constexpr std::size_t diff_at = 4096 + 256;

void tables( const operation &op, const buffers &buf ) {
  bool copy = std::strcmp( op.name, "copy" ) == 0;
  struct range {
    std::size_t lo, hi;
  } ranges[] = { { 0, 8 },   { 0, 16 },  { 6, 20 }, { 16, 32 }, { 0, 32 },
                 { 32, 63 }, { 16, 63 }, { 0, 63 }, { 0, 128 }, { 0, 255 } };
  for( int differ = 0; differ < ( copy ? 1 : 2 ); ++differ ) {
    std::printf(
      "\n%s, random lengths%s: ns per call, lower is better\n", op.name,
      copy ? " (dst +13, src +7 bytes, src 2 KiB further into its page)" :
             ( differ ? ", one difference at a random position" : ", equal bytes" )
    );
    print_header( "bytes" );
    unsigned int rng = 12345;
    for( const range &rg : ranges ) {
      std::size_t first = differ && rg.lo == 0 ? 1 : rg.lo;
      for( std::size_t i = 0; i < n_tests; ++i ) {
        rng           = rng * 1664525u + 1013904223u;
        std::size_t n = first + ( rng >> 8 ) % ( rg.hi - first + 1 );
        rng           = rng * 1664525u + 1013904223u;
        std::size_t p = n != 0 ? ( rng >> 8 ) % n : 0;
        g_lengths[i]  = (unsigned short)( n );
        g_offsets[i]  = (unsigned short)( copy ? ( rng >> 12 ) % 2048 : diff_at - p );
        g_which[i]    = uchar( ( rng >> 30 ) & 1 );
      }
      char label[32];
      std::snprintf( label, sizeof( label ), "%zu-%zu", first, rg.hi );
      std::printf( "%10s", label );
      long long expected = 0;
      for( std::size_t v = 0; v < n_variants; ++v ) {
        long long sum = 0;
        double    ns;
        if( copy ) {
          const uchar *const src[2] = { buf.a + 2048 + 7, buf.a + 2048 + 7 };
          ns                        = time_tests( op.variants[v].fn, buf.dst + 13, src, &sum );
        } else {
          const uchar *const equal_b[2]  = { buf.b, buf.b };
          const uchar *const differ_b[2] = { buf.lo, buf.hi };
          ns = time_tests( op.variants[v].fn, buf.a, differ ? differ_b : equal_b, &sum );
        }
        if( v == 0 ) {
          expected = sum;
        } else if( sum != expected ) {
          std::printf( " (error: %s sum %lld, classes %lld)", op.variants[v].name, sum, expected );
        }
        std::printf( " %9.2f", ns );
      }
      std::printf( "\n" );
    }
  }

  const std::size_t sizes[] = { 1, 4, 7, 15, 16, 24, 31, 32, 33, 48, 63, 64, 128, 255 };
  std::printf(
    "\n%s, fixed sizes%s: ns per call, lower is better\n", op.name,
    copy ? " (dst +13, src +7 bytes)" : ", equal bytes (a +7, b +13 bytes)"
  );
  print_header( "bytes" );
  for( std::size_t n : sizes ) {
    std::printf( "%10zu", n );
    for( std::size_t v = 0; v < n_variants; ++v ) {
      double ns = copy ? time_size( op.variants[v].fn, buf.dst + 13, buf.a + 7, n ) :
                         time_size( op.variants[v].fn, buf.a + 7, buf.b + 2048 + 13, n );
      std::printf( " %9.2f", ns );
    }
    std::printf( "\n" );
  }
}

// ---- large: the library's whole v4 path (zmm) against the one without zmm (ymm2)

NOINL int kit_stream_zmm( uchar *d, const uchar *s, std::size_t n ) {
  mem::copy_stream( d, s, n );
  return 0;
}
NOINL int kit_stream_ymm( uchar *d, const uchar *s, std::size_t n ) {
  if( n < 128 ) {
    return kit_copy_ymm2( d, s, n );
  }
  mem::copy_detail::large<32, true>( d, s, n );
  return 0;
}
template <std::size_t Size> NOINL int kit_fixed_zmm( uchar *d, const uchar *s, std::size_t ) {
  mem::copy<Size>( d, s );
  return 0;
}
template <std::size_t Size> NOINL int kit_fixed_ymm( uchar *d, const uchar *s, std::size_t ) {
  mem::copy<Size, 32>( d, s );
  return 0;
}

struct pair_op {
  const char *name;
  op_fn       zmm, ymm;
};
const pair_op pairs[] = {
  { "copy", kit_copy_zmm, kit_copy_ymm2 },
  { "equal", kit_equal_zmm, kit_equal_ymm2 },
  { "compare", kit_compare_zmm, kit_compare_ymm2 },
};

void print_pair_header( const char *first, bool gbs ) {
  if( gbs ) {
    std::printf(
      "%10s %9s %9s %9s %9s %8s\n", first, "zmm", "ymm", "zmm GB/s", "ymm GB/s", "zmm/ymm"
    );
  } else {
    std::printf( "%10s %9s %9s %8s\n", first, "zmm", "ymm", "zmm/ymm" );
  }
}

// Random lengths from 64 bytes to 4 KiB, as in tables.
void large_random( const buffers &buf ) {
  struct range {
    std::size_t lo, hi;
  } ranges[] = { { 64, 255 }, { 256, 1023 }, { 1024, 4095 }, { 0, 4095 } };
  for( const pair_op &op : pairs ) {
    bool copy = std::strcmp( op.name, "copy" ) == 0;
    for( int differ = 0; differ < ( copy ? 1 : 2 ); ++differ ) {
      std::printf(
        "\n%s, random lengths%s: ns per call, lower is better; zmm/ymm = zmm ns / ymm ns, below "
        "1 = zmm faster\n",
        op.name, copy ? "" : ( differ ? ", one difference at a random position" : ", equal bytes" )
      );
      print_pair_header( "bytes", false );
      unsigned int rng = 777;
      for( const range &rg : ranges ) {
        std::size_t first = differ && rg.lo == 0 ? 1 : rg.lo;
        for( std::size_t i = 0; i < n_tests; ++i ) {
          rng           = rng * 1664525u + 1013904223u;
          std::size_t n = first + ( rng >> 8 ) % ( rg.hi - first + 1 );
          rng           = rng * 1664525u + 1013904223u;
          std::size_t p = n != 0 ? ( rng >> 8 ) % n : 0;
          g_lengths[i]  = (unsigned short)( n );
          g_offsets[i]  = (unsigned short)( copy ? ( rng >> 12 ) % 2048 : diff_at - p );
          g_which[i]    = uchar( ( rng >> 30 ) & 1 );
        }
        char label[32];
        std::snprintf( label, sizeof( label ), "%zu-%zu", first, rg.hi );
        double    ns[2];
        long long sums[2];
        op_fn     fns[2] = { op.zmm, op.ymm };
        for( int v = 0; v < 2; ++v ) {
          if( copy ) {
            const uchar *const src[2] = { buf.a + 2048 + 7, buf.a + 2048 + 7 };
            ns[v]                     = time_tests( fns[v], buf.dst + 13, src, &sums[v] );
          } else {
            const uchar *const equal_b[2]  = { buf.b, buf.b };
            const uchar *const differ_b[2] = { buf.lo, buf.hi };
            ns[v] = time_tests( fns[v], buf.a, differ ? differ_b : equal_b, &sums[v] );
          }
        }
        std::printf(
          "%10s %9.2f %9.2f %8.2f%s\n", label, ns[0], ns[1], ns[0] / ns[1],
          sums[0] != sums[1] ? " (error: sums differ)" : ""
        );
      }
    }
  }
}

// ns per call of n bytes, fastest of five samples of reps calls.
double time_big( op_fn fn, uchar *a, const uchar *b, std::size_t n ) {
  std::size_t reps = ( std::size_t( 512 ) << 20 ) / n;
  reps             = reps < 8 ? 8 : ( reps > 2000000 ? 2000000 : reps );
  double best      = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    long long s = 0;
    g_n         = n;
    auto t0     = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < reps; ++r ) {
      s += fn( a, b, g_n );
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( reps );
    keep_value( s );
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

constexpr std::size_t big_n = std::size_t( 16 ) << 20;

// Fixed sizes from 256 bytes to 16 MiB: a +7 and b +13 bytes, b 2 KiB further into its page, the
// same bytes in both (the copies write b from a, so they stay the same).
void large_fixed( uchar *a, uchar *b ) {
  const std::size_t sizes[] =
    { 256,
      1024,
      4096,
      std::size_t( 16 ) << 10,
      std::size_t( 64 ) << 10,
      std::size_t( 256 ) << 10,
      std::size_t( 1 ) << 20,
      std::size_t( 4 ) << 20,
      big_n };
  struct row {
    const char *name;
    op_fn       zmm, ymm;
  } ops[] = {
    { "copy", kit_copy_zmm, kit_copy_ymm2 },
    { "copy_stream", kit_stream_zmm, kit_stream_ymm },
    { "equal", kit_equal_zmm, kit_equal_ymm2 },
    { "compare", kit_compare_zmm, kit_compare_ymm2 },
  };
  for( const row &op : ops ) {
    bool copy = op.name[0] == 'c' && op.name[2] == 'p';
    std::printf(
      "\n%s, fixed sizes%s: ns per call and GB/s (bytes of one buffer per second), lower ns and "
      "higher GB/s are better; zmm/ymm = zmm ns / ymm ns, below 1 = zmm faster\n",
      op.name, copy ? " (b written from a)" : ", equal bytes"
    );
    print_pair_header( "bytes", true );
    for( std::size_t n : sizes ) {
      double z = copy ? time_big( op.zmm, b + 2048 + 13, a + 7, n ) :
                        time_big( op.zmm, a + 7, b + 2048 + 13, n );
      double y = copy ? time_big( op.ymm, b + 2048 + 13, a + 7, n ) :
                        time_big( op.ymm, a + 7, b + 2048 + 13, n );
      std::printf(
        "%10zu %9.1f %9.1f %9.1f %9.1f %8.2f\n", n, z, y, double( n ) / z, double( n ) / y, z / y
      );
    }
  }
}

// Compares of 16 MiB that stop at one flipped bit, the flip at a random position in buckets of a
// power of 2 from 256 bytes, as compare.cpp's flip table.
void large_flip( uchar *a, uchar *b ) {
  std::printf(
    "\none bit flipped at a random position in 16 MiB (a +7, b +13 bytes): ns per call by the "
    "position, lower is better; zmm/ymm = zmm ns / ymm ns, below 1 = zmm faster\n"
  );
  std::printf(
    "%20s %11s %11s %11s %11s %8s %8s\n", "flip at bytes", "equal zmm", "equal ymm", "compare zmm",
    "compare ymm", "eq z/y", "cmp z/y"
  );
  uchar          *x = a + 7;
  uchar          *y = b + 2048 + 13;
  static unsigned pos[65536];
  static uchar    bit[65536];
  unsigned        rng = 4242;
  for( std::size_t lo = 256; lo < big_n; lo *= 2 ) {
    std::size_t hi     = lo * 2 > big_n ? big_n : lo * 2;
    std::size_t trials = ( std::size_t( 256 ) << 20 ) / lo;
    trials             = trials < 32 ? 32 : ( trials > 65536 ? 65536 : trials );
    for( std::size_t t = 0; t < trials; ++t ) {
      rng    = rng * 1664525u + 1013904223u;
      pos[t] = unsigned( lo + ( rng >> 4 ) % ( hi - lo ) );
      rng    = rng * 1664525u + 1013904223u;
      bit[t] = uchar( 1u << ( ( rng >> 28 ) & 7 ) );
    }
    op_fn  fns[4] = { kit_equal_zmm, kit_equal_ymm2, kit_compare_zmm, kit_compare_ymm2 };
    double ns[4];
    for( int v = 0; v < 4; ++v ) {
      double best = 1e30;
      for( int sample = 0; sample < 5; ++sample ) {
        long long missed = 0;
        auto      t0     = std::chrono::steady_clock::now();
        for( std::size_t t = 0; t < trials; ++t ) {
          y[pos[t]] ^= bit[t];
          int r = fns[v]( x, y, big_n );
          missed += v < 2 ? r : ( r == 0 );
          y[pos[t]] ^= bit[t];
        }
        auto   t1 = std::chrono::steady_clock::now();
        double t  = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( trials );
        if( missed != 0 ) {
          std::printf( "error: %lld flips missed\n", missed );
        }
        if( t < best ) {
          best = t;
        }
      }
      ns[v] = best;
    }
    char label[48];
    std::snprintf( label, sizeof( label ), "%zu-%zu", lo, hi - 1 );
    std::printf(
      "%20s %11.1f %11.1f %11.1f %11.1f %8.2f %8.2f\n", label, ns[0], ns[1], ns[2], ns[3],
      ns[0] / ns[1], ns[2] / ns[3]
    );
  }
}

// Compile-time sizes: mem::copy<Size> (zmm pieces at v4) against mem::copy<Size, 32>.
void large_compile_time( const buffers &buf ) {
  struct row {
    std::size_t size;
    op_fn       zmm, ymm;
  } rows[] = {
    { 64, kit_fixed_zmm<64>, kit_fixed_ymm<64> },
    { 128, kit_fixed_zmm<128>, kit_fixed_ymm<128> },
    { 192, kit_fixed_zmm<192>, kit_fixed_ymm<192> },
    { 256, kit_fixed_zmm<256>, kit_fixed_ymm<256> },
  };
  std::printf(
    "\ncompile-time copies (dst +13, src +7 bytes): ns per call, lower is better; zmm/ymm = zmm ns "
    "/ ymm ns, below 1 = zmm faster\n"
  );
  print_pair_header( "bytes", false );
  for( const row &r : rows ) {
    double z = time_size( r.zmm, buf.dst + 13, buf.a + 7, r.size );
    double y = time_size( r.ymm, buf.dst + 13, buf.a + 7, r.size );
    std::printf( "%10zu %9.2f %9.2f %8.2f\n", r.size, z, y, z / y );
  }
}

void large_tables( const buffers &buf ) {
  large_random( buf );
  large_compile_time( buf );
  constexpr std::size_t alloc = big_n + 8192;
  uchar   *a   = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  uchar   *b   = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  unsigned rng = 99;
  for( std::size_t i = 0; i < alloc; ++i ) {
    rng  = rng * 1664525u + 1013904223u;
    a[i] = uchar( rng >> 24 );
  }
  std::memcpy( b + 2048 + 13, a + 7, big_n );
  large_fixed( a, b );
  large_flip( a, b );
  ::operator delete( a, std::align_val_t( 4096 ) );
  ::operator delete( b, std::align_val_t( 4096 ) );
}

// ---- clock

// The triggers: one call each, after 5 ms of scalar code.
NOINL void kit_trigger_none( uchar *, const uchar * ) {}
NOINL void kit_trigger_ymm_copy( uchar *d, const uchar *s ) {
  __mmask32 k = 0x00FFFFFF;
  _mm256_mask_storeu_epi8( d, k, _mm256_maskz_loadu_epi8( k, s ) );
}
NOINL void kit_trigger_zmm_copy( uchar *d, const uchar *s ) {
  __mmask64 k = 0x00FFFFFFFFFFFFFFull;
  _mm512_mask_storeu_epi8( d, k, _mm512_maskz_loadu_epi8( k, s ) );
}
NOINL void kit_trigger_ymm_fma( uchar *d, const uchar *s ) {
  __m256 x = _mm256_loadu_ps( reinterpret_cast<const float *>( s ) );
  for( int i = 0; i < 8; ++i ) {
    x = _mm256_fmadd_ps( x, x, x );
  }
  _mm256_storeu_ps( reinterpret_cast<float *>( d ), x );
}
NOINL void kit_trigger_zmm_fma( uchar *d, const uchar *s ) {
  __m512 x = _mm512_loadu_ps( reinterpret_cast<const float *>( s ) );
  for( int i = 0; i < 8; ++i ) {
    x = _mm512_fmadd_ps( x, x, x );
  }
  _mm512_storeu_ps( reinterpret_cast<float *>( d ), x );
}

volatile u64 g_seed = 1;
u64          g_lead_ticks; // 5 ms in time stamp counter ticks

// A dependent chain of shifts, XORs and multiplies (the shift keeps the compiler from folding
// the chain), about 1 us on a 4-5 GHz core.
NOINL u64 scalar_slice( u64 x ) {
  for( int i = 0; i < 1000; ++i ) {
    x ^= x >> 29;
    x *= 0x9E3779B97F4A7C15ull;
  }
  return x;
}

constexpr int n_slices = 4000;

// The time stamp counter at the start of every slice after one trigger call, preceded by 5 ms of
// slices so the core runs scalar code first.
void trace( void ( *trigger )( uchar *, const uchar * ), uchar *d, const uchar *s, u64 *ts ) {
  u64 x  = g_seed;
  u64 t0 = __rdtsc();
  while( __rdtsc() - t0 < g_lead_ticks ) {
    x = scalar_slice( x );
  }
  trigger( d, s );
  for( int i = 0; i <= n_slices; ++i ) {
    ts[i] = __rdtsc();
    x     = scalar_slice( x );
  }
  g_seed = x;
}

void clock_table( uchar *d, const uchar *s ) {
  struct trig {
    const char *name;
    void ( *fn )( uchar *, const uchar * );
  } trigs[] = {
    { "none", kit_trigger_none },         { "ymm copy", kit_trigger_ymm_copy },
    { "zmm copy", kit_trigger_zmm_copy }, { "ymm fma", kit_trigger_ymm_fma },
    { "zmm fma", kit_trigger_zmm_fma },
  };
  constexpr int n_trigs = 5;
  constexpr int trials  = 15;

  // Time stamp counter ticks per ns, from a scalar run against the steady clock.
  auto t0 = std::chrono::steady_clock::now();
  u64  c0 = __rdtsc();
  u64  x  = g_seed;
  for( int i = 0; i < 20000; ++i ) {
    x = scalar_slice( x );
  }
  u64  c1         = __rdtsc();
  auto t1         = std::chrono::steady_clock::now();
  g_seed          = x;
  double tick_ns  = double( c1 - c0 ) / std::chrono::duration<double, std::nano>( t1 - t0 ).count();
  double slice_ns = double( c1 - c0 ) / 20000.0 / tick_ns;
  g_lead_ticks    = u64( 5e6 * tick_ns );

  // The windows, in slices from the trigger.
  const int     edges[]   = { 0, 10, 50, 200, 500, 1000, 2000, 4000 };
  constexpr int n_windows = 7;

  static u64 ts[n_slices + 1];
  // median over the trials of each window's mean ticks per slice, and the longest slice seen
  static double win[n_trigs][trials][n_windows];
  double        longest[n_trigs] = {};
  for( int t = 0; t < trials; ++t ) {
    for( int k = 0; k < n_trigs; ++k ) {
      trace( trigs[k].fn, d, s, ts );
      for( int w = 0; w < n_windows; ++w ) {
        u64 ticks    = ts[edges[w + 1]] - ts[edges[w]];
        win[k][t][w] = double( ticks ) / double( edges[w + 1] - edges[w] );
      }
      for( int i = 0; i < n_slices; ++i ) {
        double ns = double( ts[i + 1] - ts[i] ) / tick_ns;
        if( ns > longest[k] ) {
          longest[k] = ns;
        }
      }
    }
  }
  double med[n_trigs][n_windows];
  for( int k = 0; k < n_trigs; ++k ) {
    for( int w = 0; w < n_windows; ++w ) {
      double v[trials];
      for( int t = 0; t < trials; ++t ) {
        v[t] = win[k][t][w];
      }
      for( int i = 1; i < trials; ++i ) { // insertion sort
        double key = v[i];
        int    j   = i - 1;
        while( j >= 0 && v[j] > key ) {
          v[j + 1] = v[j];
          --j;
        }
        v[j + 1] = key;
      }
      med[k][w] = v[trials / 2];
    }
  }

  std::printf(
    "\nclock: a scalar slice of %.2f us, %d slices after one trigger call that follows 5 ms of "
    "scalar code; time per slice in each window against \"none\" in the same window (median of "
    "%d trials; 1.00 = no slowdown, above 1 = slower), and the longest slice of any trial in us\n",
    slice_ns / 1000.0, n_slices, trials
  );
  std::printf( "%10s", "trigger" );
  for( int w = 0; w < n_windows; ++w ) {
    char label[32];
    std::snprintf(
      label, sizeof( label ), "%.0f-%.0fus", edges[w] * slice_ns / 1000.0,
      edges[w + 1] * slice_ns / 1000.0
    );
    std::printf( " %11s", label );
  }
  std::printf( " %9s\n", "longest" );
  for( int k = 0; k < n_trigs; ++k ) {
    std::printf( "%10s", trigs[k].name );
    for( int w = 0; w < n_windows; ++w ) {
      std::printf( " %11.3f", med[k][w] / med[0][w] );
    }
    std::printf( " %9.1f\n", longest[k] / 1000.0 );
  }
}

int main( int argc, char **argv ) {
  const char *only = argc > 1 ? argv[1] : nullptr;
  if( !check() ) {
    return 1;
  }
  std::printf( "mem_masked, level v4: copy, equal and compare with and without zmm\n" );

  constexpr std::size_t alloc = 16384;
  buffers               buf;
  uchar               **all[] = { &buf.a, &buf.b, &buf.lo, &buf.hi, &buf.dst };
  for( uchar **p : all ) {
    *p = static_cast<uchar *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  }
  for( std::size_t i = 0; i < alloc; ++i ) {
    buf.a[i] = buf.b[i] = buf.lo[i] = buf.hi[i] = uchar( i * 37 );
    buf.dst[i]                                  = 0;
  }
  std::memcpy( buf.b + 2048 + 13, buf.a + 7, 4096 ); // equal bytes for the fixed sizes
  buf.lo[diff_at] = uchar( buf.a[diff_at] - 1 );
  buf.hi[diff_at] = uchar( buf.a[diff_at] + 1 );

  for( const operation &op : operations ) {
    if( only == nullptr || std::strcmp( only, op.name ) == 0 ) {
      tables( op, buf );
    }
  }
  if( only == nullptr || std::strcmp( only, "large" ) == 0 ) {
    large_tables( buf );
  }
  if( only == nullptr || std::strcmp( only, "clock" ) == 0 ) {
    clock_table( buf.dst, buf.a );
  }
  return 0;
}
