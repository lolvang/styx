// What reading an array costs when its elements sit in fixed blocks behind a directory of block
// pointers, against one contiguous array, timed in one executable. The growth side (pushes and
// waste) is in explorations/arena_array; this is the read side a block array gives up.
//
//   contiguous ptr     one array, a pointer loop from data to data + n
//   contiguous index   one array, a[i] for i in 0..n
//   blocks_4k index    a[i] as dir[i >> shift][i & mask]: a directory load per element
//   blocks_4k blocks   block by block, a pointer loop over each block (what iteration does)
//   blocks_16k ...     the same with 16 KiB blocks
//
// Two read patterns over the same elements:
//   scan    every element once, in order, summed
//   random  n reads at random indexes (a precomputed list), summed
//
// Blocks hold a power of two of elements, at most the block size in bytes, and start on 64
// bytes. A sample is enough passes to read at least 16 MiB; the time is the fastest of `reps`
// samples, and every table is measured twice.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::mem;

struct particle {
  float         pos[3];
  float         vel[3];
  std::uint32_t id;
  float         life;
}; // 32 bytes

inline std::uint32_t value_of( std::uint32_t v ) { return v; }
inline std::uint32_t value_of( const particle &p ) { return p.id; }

template <class T> T             make( std::size_t i );
template <> inline std::uint32_t make<std::uint32_t>( std::size_t i ) {
  return std::uint32_t( i * 2654435761u );
}
template <> inline particle make<particle>( std::size_t i ) {
  return particle{ { 0, 0, 0 }, { 0, 0, 0 }, std::uint32_t( i * 2654435761u ), 1.0f };
}

// The same n elements, once contiguous and once in blocks of BlockBytes.
template <class T> struct blocks {
  std::size_t shift = 0; // elements per block = 1 << shift
  std::size_t count = 0; // blocks
  T         **dir   = nullptr;
};

template <class T> std::size_t per_block_shift( std::size_t block_bytes ) {
  std::size_t s = 0;
  while( ( std::size_t( 2 ) << s ) * sizeof( T ) <= block_bytes ) {
    ++s;
  }
  return s;
}

template <class T> struct data {
  std::size_t                n;
  fixed_arena                memory;
  T                         *flat;
  blocks<T>                  b4k, b16k;
  std::vector<std::uint32_t> idx; // random indexes, n of them

  data( std::size_t count ) : n( count ), memory( 3 * count * sizeof( T ) + ( 1u << 22 ) ) {
    flat = static_cast<T *>( memory.push_bytes( n * sizeof( T ), 64 ) );
    for( std::size_t i = 0; i < n; ++i ) {
      flat[i] = make<T>( i );
    }
    fill_blocks( b4k, 4096 );
    fill_blocks( b16k, 16384 );
    std::uint64_t r = 88172645463325252ull;
    idx.resize( n );
    for( std::size_t i = 0; i < n; ++i ) {
      r ^= r << 13;
      r ^= r >> 7;
      r ^= r << 17;
      idx[i] = std::uint32_t( r % n );
    }
  }

  void fill_blocks( blocks<T> &b, std::size_t block_bytes ) {
    b.shift               = per_block_shift<T>( block_bytes );
    const std::size_t per = std::size_t( 1 ) << b.shift;
    b.count               = ( n + per - 1 ) / per;
    b.dir = static_cast<T **>( memory.push_bytes( b.count * sizeof( T * ), alignof( T * ) ) );
    for( std::size_t k = 0; k < b.count; ++k ) {
      b.dir[k] = static_cast<T *>( memory.push_bytes( per * sizeof( T ), 64 ) );
    }
    for( std::size_t i = 0; i < n; ++i ) {
      b.dir[i >> b.shift][i & ( per - 1 )] = flat[i];
    }
  }
};

// --- the reads --------------------------------------------------------------------------------

template <class T> NOINL std::uint32_t kit_scan_ptr( const data<T> &d ) {
  std::uint32_t s = 0;
  for( const T *p = d.flat; p != d.flat + d.n; ++p ) {
    s += value_of( *p );
  }
  return s;
}
template <class T> NOINL std::uint32_t kit_scan_index( const data<T> &d ) {
  std::uint32_t s = 0;
  for( std::size_t i = 0; i < d.n; ++i ) {
    s += value_of( d.flat[i] );
  }
  return s;
}
template <class T> std::uint32_t scan_blocks_index( const data<T> &d, const blocks<T> &b ) {
  const std::size_t mask = ( std::size_t( 1 ) << b.shift ) - 1;
  std::uint32_t     s    = 0;
  for( std::size_t i = 0; i < d.n; ++i ) {
    s += value_of( b.dir[i >> b.shift][i & mask] );
  }
  return s;
}
template <class T> std::uint32_t scan_blocks_blocks( const data<T> &d, const blocks<T> &b ) {
  const std::size_t per = std::size_t( 1 ) << b.shift;
  std::uint32_t     s   = 0;
  for( std::size_t k = 0; k < b.count; ++k ) {
    const T          *p   = b.dir[k];
    const std::size_t len = k + 1 < b.count ? per : d.n - k * per;
    for( const T *e = p + len; p != e; ++p ) {
      s += value_of( *p );
    }
  }
  return s;
}
template <class T> NOINL std::uint32_t kit_scan_4k_index( const data<T> &d ) {
  return scan_blocks_index( d, d.b4k );
}
template <class T> NOINL std::uint32_t kit_scan_4k_blocks( const data<T> &d ) {
  return scan_blocks_blocks( d, d.b4k );
}
template <class T> NOINL std::uint32_t kit_scan_16k_index( const data<T> &d ) {
  return scan_blocks_index( d, d.b16k );
}
template <class T> NOINL std::uint32_t kit_scan_16k_blocks( const data<T> &d ) {
  return scan_blocks_blocks( d, d.b16k );
}

template <class T> NOINL std::uint32_t kit_random_flat( const data<T> &d ) {
  std::uint32_t s = 0;
  for( std::size_t k = 0; k < d.n; ++k ) {
    s += value_of( d.flat[d.idx[k]] );
  }
  return s;
}
template <class T> std::uint32_t random_blocks( const data<T> &d, const blocks<T> &b ) {
  const std::size_t mask = ( std::size_t( 1 ) << b.shift ) - 1;
  std::uint32_t     s    = 0;
  for( std::size_t k = 0; k < d.n; ++k ) {
    const std::size_t i = d.idx[k];
    s += value_of( b.dir[i >> b.shift][i & mask] );
  }
  return s;
}
template <class T> NOINL std::uint32_t kit_random_4k( const data<T> &d ) {
  return random_blocks( d, d.b4k );
}
template <class T> NOINL std::uint32_t kit_random_16k( const data<T> &d ) {
  return random_blocks( d, d.b16k );
}

// --- timing -----------------------------------------------------------------------------------

template <class T> struct method {
  const char *name;
  std::uint32_t ( *read )( const data<T> & );
};

// ns per element read, the fastest of `reps` samples of at least 16 MiB read.
template <class T>
double time_read( std::uint32_t ( *read )( const data<T> & ), const data<T> &d, int reps ) {
  using clock              = std::chrono::steady_clock;
  const std::size_t bytes  = d.n * sizeof( T );
  const std::size_t passes = bytes >= ( 16u << 20 ) ? 1 : ( 16u << 20 ) / bytes;
  double            best   = 1e30;
  for( int r = 0; r < reps; ++r ) {
    std::uint32_t           sum = 0;
    const clock::time_point t0  = clock::now();
    for( std::size_t p = 0; p < passes; ++p ) {
      sum += read( d );
    }
    const clock::time_point t1 = clock::now();
    keep_value( sum );
    const double ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count();
    best            = ns < best ? ns : best;
  }
  return best / double( d.n * passes );
}

template <class T>
void run_group( const char *title, const method<T> *m, int count, const data<T> &d, int reps ) {
  const std::uint32_t expect = m[0].read( d );
  double              ns[2][8];
  for( int run = 0; run < 2; ++run ) {
    for( int k = 0; k < count; ++k ) {
      ns[run][k] = time_read( m[k].read, d, reps );
    }
  }
  std::printf( "\n%s\n\n", title );
  std::printf( "| method | run 1 ns | run 2 ns | x %s |\n", m[0].name );
  std::printf( "|---|---:|---:|---:|\n" );
  for( int k = 0; k < count; ++k ) {
    const bool ok = m[k].read( d ) == expect;
    std::printf(
      "| %s%s | %.3f | %.3f | %.2f |\n", m[k].name, ok ? "" : " (WRONG SUM)", ns[0][k], ns[1][k],
      ns[0][k] / ns[0][0]
    );
  }
}

template <class T> void run( const char *type_name, std::size_t bytes, int reps ) {
  const data<T> d( bytes / sizeof( T ) );
  // clang-format off
  const method<T> scans[] = {
    { "contiguous ptr", kit_scan_ptr<T> },
    { "contiguous index", kit_scan_index<T> },
    { "blocks_4k index", kit_scan_4k_index<T> },
    { "blocks_4k blocks", kit_scan_4k_blocks<T> },
    { "blocks_16k index", kit_scan_16k_index<T> },
    { "blocks_16k blocks", kit_scan_16k_blocks<T> },
  };
  const method<T> randoms[] = {
    { "contiguous", kit_random_flat<T> },
    { "blocks_4k", kit_random_4k<T> },
    { "blocks_16k", kit_random_16k<T> },
  };
  // clang-format on
  char title[160];
  std::snprintf(
    title, sizeof title, "Scan: %s, %zu bytes each, %zu elements (%.0f KiB)", type_name,
    sizeof( T ), d.n, double( bytes ) / 1024.0
  );
  run_group( title, scans, int( sizeof scans / sizeof scans[0] ), d, reps );
  std::snprintf(
    title, sizeof title, "Random: %s, %zu bytes each, %zu elements (%.0f KiB)", type_name,
    sizeof( T ), d.n, double( bytes ) / 1024.0
  );
  run_group( title, randoms, int( sizeof randoms / sizeof randoms[0] ), d, reps );
}

int main() {
  std::printf(
    "ns per element read, fastest of the samples, two runs; lower is better. x <first> = this\n"
    "method's ns / the table's first method's ns (run 1), below 1 = faster.\n"
  );
  const std::size_t in_l1   = 12 * 1024;
  const std::size_t in_l2   = 384 * 1024;
  const std::size_t in_dram = 96 * 1024 * 1024; // beyond the 32 MiB L3 of this CCD
  run<std::uint32_t>( "uint32", in_l1, 200 );
  run<particle>( "particle", in_l1, 200 );
  run<std::uint32_t>( "uint32", in_l2, 50 );
  run<particle>( "particle", in_l2, 50 );
  run<std::uint32_t>( "uint32", in_dram, 5 );
  run<particle>( "particle", in_dram, 5 );
  return 0;
}
