// Ways to copy n bytes known only at run time, timed from 16 bytes to 64 MiB: where
// styx::mem::copy( dst, src, n ) should switch from its exact pieces to its large path, and how
// both compare with memcpy, rep movsb and non-temporal stores.
//
//   pieces    the run-time copy below copy_large_min until 2026-12-11, kept here: the level's
//             widest register from the start, then the tail by the bits of n (a branch per width)
//   large     styx's large path at every size from 4 pieces: an unaligned head, then aligned
//             pieces four per loop, and an overlapping last piece
//   movsb     one rep movsb (fast on CPUs with ERMS / FSRM); no longer in the library
//   memcpy    the C runtime's memcpy, for reference
//   stream    styx::mem::copy_stream: the large path with non-temporal stores
//   copy      styx::mem::copy as it is (overlapping pieces, four per factor of 4 in n, below
//             copy_large_min; the large path from there)
//   masked    v4 only, short table only: below 64 bytes one AVX-512 masked load and store, no
//             branch on the length; mem::copy from there
//
// Each variant is an out-of-line function, so every one pays the same call. A sample copies the
// same src to the same dst over and over, enough times to move about 256 MiB (at least 64
// copies); the time is the fastest of five samples, so small sizes run from L1 and the largest
// from memory. Three placements: dst and src 64-byte aligned; dst 13 and src 7 bytes past a
// boundary with src 2 KiB further into its page; and the same offsets with dst 6 bytes ahead of
// src modulo 4 KiB, where loads falsely wait on the stores just made (4K aliasing).
//
// A last table copies short random lengths (pieces, memcpy and copy only): each copy takes the next
// of 65536 lengths drawn evenly from a range, so the branches on the length see what a string
// builder's appends give them. dst and src are unaligned as in the second placement. With the
// argument "short" the program runs only this table.
//
// With the argument "constant" it runs only a table of lengths the compiler knows: memcpy( d, s,
// N ), the run-time mem::copy( d, s, N ) with that constant (its __builtin_constant_p path on clang
// and gcc), the compile-time mem::copy<N>, and for reference the run-time copy with N read at run
// time.
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <new>
#include <utility>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;

typedef void ( *copy_fn )( unsigned char *, const unsigned char *, std::size_t );

// The tail of the old run-time copy: a piece of W bytes if n has that bit, then the narrower ones.
template <std::size_t W>
inline void old_tail( unsigned char *&d, const unsigned char *&s, std::size_t n ) {
  if constexpr( W >= 1 ) {
    if( n & W ) {
      mem::copy_detail::piece<W>( d, s );
      d += W;
      s += W;
    }
    old_tail<W / 2>( d, s, n );
  }
}

// n bytes in pieces of W from the start, then the rest by the bits of n below W.
template <std::size_t W>
inline void old_pieces_n( unsigned char *d, const unsigned char *s, std::size_t n ) {
  for( ; n >= W; n -= W, d += W, s += W ) {
    mem::copy_detail::piece<W>( d, s );
  }
  old_tail<W / 2>( d, s, n );
}

NOINL void kit_v_pieces( unsigned char *d, const unsigned char *s, std::size_t n ) {
  old_pieces_n<mem::copy_max_width>( d, s, n );
}
NOINL void kit_v_large( unsigned char *d, const unsigned char *s, std::size_t n ) {
  if( n >= 4 * mem::copy_max_width ) {
    mem::copy_detail::large<mem::copy_max_width, false>( d, s, n );
  } else {
    old_pieces_n<mem::copy_max_width>( d, s, n );
  }
}
NOINL void kit_v_movsb( unsigned char *d, const unsigned char *s, std::size_t n ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
  __movsb( d, s, n );
#else
  __asm__ __volatile__( "rep movsb" : "+D"( d ), "+S"( s ), "+c"( n ) : : "memory" );
#endif
}
NOINL void kit_v_memcpy( unsigned char *d, const unsigned char *s, std::size_t n ) {
  std::memcpy( d, s, n );
}
NOINL void kit_v_stream( unsigned char *d, const unsigned char *s, std::size_t n ) {
  mem::copy_stream( d, s, n );
}
NOINL void kit_v_copy( unsigned char *d, const unsigned char *s, std::size_t n ) {
  mem::copy( d, s, n );
}
#if defined( VECMATH_HAS_AVX512 )
// v4 only: below 64 bytes one AVX-512 masked load and masked store of the n bytes (nothing past
// n is read or written), so no branch on the length; mem::copy from there.
NOINL void kit_v_masked( unsigned char *d, const unsigned char *s, std::size_t n ) {
  if( n < 64 ) {
    __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
    _mm512_mask_storeu_epi8( d, k, _mm512_maskz_loadu_epi8( k, s ) );
    return;
  }
  mem::copy( d, s, n );
}
#endif

// A length the compiler knows: each N is its own function.
template <std::size_t N>
NOINL void kit_c_memcpy( unsigned char *d, const unsigned char *s, std::size_t ) {
  std::memcpy( d, s, N );
}
template <std::size_t N>
NOINL void kit_c_copy( unsigned char *d, const unsigned char *s, std::size_t ) {
  mem::copy( d, s, N );
}
template <std::size_t N>
NOINL void kit_c_fixed( unsigned char *d, const unsigned char *s, std::size_t ) {
  mem::copy<N>( d, s );
}

struct constant_row {
  std::size_t n;
  copy_fn     fns[3];
};
template <std::size_t... Ns> constexpr auto constant_rows( std::index_sequence<Ns...> ) {
  struct rows {
    constant_row r[sizeof...( Ns )];
  };
  return rows{ { { Ns, { kit_c_memcpy<Ns>, kit_c_copy<Ns>, kit_c_fixed<Ns> } }... } };
}

struct variant {
  const char *name;
  copy_fn     fn;
  bool        aligned_only;
};
// clang-format off
const variant variants[] = {
  { "pieces", kit_v_pieces, false },
  { "large", kit_v_large, false },
  { "movsb", kit_v_movsb, false },
  { "memcpy", kit_v_memcpy, false },
  { "stream", kit_v_stream, false },
  { "copy", kit_v_copy, false },
};
// clang-format on
constexpr int n_variants = sizeof( variants ) / sizeof( variants[0] );

volatile std::size_t g_n; // the size, read at run time so no call sees a constant

// ns per copy of n bytes, fastest of five samples.
double time_copy( copy_fn fn, unsigned char *d, const unsigned char *s, std::size_t n ) {
  std::size_t reps = ( std::size_t( 256 ) << 20 ) / ( n ? n : 1 );
  if( reps < 64 ) {
    reps = 64;
  }
  if( reps > 2000000 ) {
    reps = 2000000;
  }
  double best = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    g_n     = n;
    auto t0 = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < reps; ++r ) {
      fn( d, s, g_n );
      MEMORY_BARRIER();
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( reps );
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

// 64 Ki lengths of one byte each (64 KiB, in L2): too many for the branch predictor to learn the
// sequence, which it partly did with 4096 repeated lengths (times then moved by up to 2x between
// runs and builds).
constexpr std::size_t n_lengths = 65536;
unsigned char         g_lengths[n_lengths];

double time_lengths( copy_fn fn, unsigned char *d, const unsigned char *s ) {
  constexpr std::size_t rounds = 16;
  double                best   = 1e30;
  for( int sample = 0; sample < 5; ++sample ) {
    auto t0 = std::chrono::steady_clock::now();
    for( std::size_t r = 0; r < rounds; ++r ) {
      for( std::size_t i = 0; i < n_lengths; ++i ) {
        fn( d, s, g_lengths[i] );
        MEMORY_BARRIER();
      }
    }
    auto   t1 = std::chrono::steady_clock::now();
    double ns =
      std::chrono::duration<double, std::nano>( t1 - t0 ).count() / double( rounds * n_lengths );
    if( ns < best ) {
      best = ns;
    }
  }
  return best;
}

int main( int argc, char **argv ) {
  // "short": only the random lengths; "constant": only the lengths the compiler knows.
  bool                  only_short    = argc > 1 && std::strcmp( argv[1], "short" ) == 0;
  bool                  only_constant = argc > 1 && std::strcmp( argv[1], "constant" ) == 0;
  constexpr std::size_t max_n         = std::size_t( 64 ) << 20;
  constexpr std::size_t alloc         = max_n + 8192;
  unsigned char        *src =
    static_cast<unsigned char *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  unsigned char *dst =
    static_cast<unsigned char *>( ::operator new( alloc, std::align_val_t( 4096 ) ) );
  for( std::size_t i = 0; i < alloc; ++i ) {
    src[i] = (unsigned char)( i * 37 );
    dst[i] = 0;
  }
  // clang-format off
  const std::size_t sizes[] = {
    16,      32,      48,      64,       96,       128,      160,      192,     224,     256,
    320,     384,     448,     512,      640,      768,      1024,     1536,    2048,    4096,
    8192,    16384,   32768,   65536,    131072,   262144,   524288,   1048576, 2097152, 4194304,
    8388608, 16777216, 33554432, 67108864,
  };
  // clang-format on
  struct placement {
    const char *name;
    std::size_t dst_off, src_off;
  } placements[] = {
    { "aligned (dst and src at 64-byte boundaries)", 0, 0 },
    { "unaligned (dst +13, src +7 bytes, src 2 KiB further into its page)", 13, 2048 + 7 },
    { "unaligned and 4K-aliased (dst +13, src +7 bytes, same page offsets)", 13, 7 },
  };

  std::printf(
    "mem_copy speed, level %s, copy_max_width %d, copy_large_min %d\n",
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
    int( mem::copy_max_width ), int( mem::copy_large_min )
  );
  if( only_constant ) {
    static constexpr auto rows = constant_rows(
      std::index_sequence<4, 8, 12, 16, 24, 32, 48, 64, 80, 96, 128, 160, 192, 224, 255>()
    );
    for( auto &pl : placements ) {
      if( pl.dst_off != 0 && pl.src_off == 7 ) {
        continue; // the 4K-aliased placement
      }
      std::printf( "\nconstant lengths, %s: ns per copy, lower is better\n", pl.name );
      std::printf( "%10s %9s %9s %9s %9s\n", "bytes", "memcpy", "copy(n)", "copy<N>", "run-time" );
      for( const constant_row &row : rows.r ) {
        std::printf( "%10zu", row.n );
        for( copy_fn fn : row.fns ) {
          std::printf( " %9.2f", time_copy( fn, dst + pl.dst_off, src + pl.src_off, row.n ) );
        }
        std::printf(
          " %9.2f\n", time_copy( kit_v_copy, dst + pl.dst_off, src + pl.src_off, row.n )
        );
      }
    }
    return 0;
  }
  for( auto &pl : placements ) {
    if( only_short ) {
      break;
    }
    std::printf( "\n%s: ns per copy (lower is better), and GB/s of the best variant\n", pl.name );
    std::printf( "%10s", "bytes" );
    for( auto &v : variants ) {
      std::printf( " %9s", v.name );
    }
    std::printf( "  %8s %s\n", "GB/s", "best" );
    for( std::size_t n : sizes ) {
      std::printf( "%10zu", n );
      double      best      = 1e30;
      const char *best_name = "";
      for( auto &v : variants ) {
        if( v.aligned_only && pl.dst_off != 0 ) {
          std::printf( " %9s", "-" );
          continue;
        }
        double ns = time_copy( v.fn, dst + pl.dst_off, src + pl.src_off, n );
        std::printf( " %9.2f", ns );
        if( ns < best ) {
          best      = ns;
          best_name = v.name;
        }
      }
      std::printf( "  %8.1f %s\n", double( n ) / best, best_name );
    }
  }

  // clang-format off
  const copy_fn short_fns[]   = { kit_v_pieces, kit_v_memcpy, kit_v_copy,
#if defined( VECMATH_HAS_AVX512 )
    kit_v_masked,
#endif
  };
  const char   *short_names[] = { "pieces", "memcpy", "copy",
#if defined( VECMATH_HAS_AVX512 )
    "masked",
#endif
  };
  // clang-format on
  struct range {
    std::size_t lo, hi;
  } ranges[] = { { 0, 8 },   { 0, 16 }, { 6, 20 },  { 16, 32 },
                 { 16, 64 }, { 0, 63 }, { 0, 128 }, { 0, 255 } };
  std::printf(
    "\nrandom lengths (dst +13, src +7 bytes, src 2 KiB further into its page): ns per copy, lower "
    "is better\n"
  );
  std::printf( "%10s", "bytes" );
  for( const char *name : short_names ) {
    std::printf( " %9s", name );
  }
  std::printf( "\n" );
  unsigned int rng = 12345;
  for( auto &rg : ranges ) {
    for( std::size_t i = 0; i < n_lengths; ++i ) {
      rng          = rng * 1664525u + 1013904223u;
      g_lengths[i] = static_cast<unsigned char>( rg.lo + ( rng >> 8 ) % ( rg.hi - rg.lo + 1 ) );
    }
    char label[32];
    std::snprintf( label, sizeof( label ), "%zu-%zu", rg.lo, rg.hi );
    std::printf( "%10s", label );
    for( copy_fn fn : short_fns ) {
      std::printf( " %9.2f", time_lengths( fn, dst + 13, src + 2048 + 7 ) );
    }
    std::printf( "\n" );
  }
  return 0;
}
