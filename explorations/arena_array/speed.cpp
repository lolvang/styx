// Ways to grow an array on an arena, timed in one executable against std::vector: what a push
// costs when the final size isn't known, and how many bytes each way leaves behind.
//
// The arena arrays are prototypes here, not styx code: a pointer, a count and a capacity on a
// small bump arena (see `bump`) that can extend its last allocation.
//
//   vector            std::vector, a new one per fill (the heap allocates and frees)
//   vector_reused     std::vector, clear() and fill again (keeps its capacity)
//   vector_reserved   std::vector, reserve( n ) first (the size known up front)
//   copy_x2           arena array, capacity doubles, always copied to a new block
//   in_place_x2       arena array, capacity doubles, extended in place when the array is the
//                     arena's last allocation, otherwise copied
//   in_place_x1.5     the same with a factor of 1.5
//   dedicated         one styx typed_growing_arena per array: never moves, commits pages as it
//                     grows (the arenas are made once, outside the timing, and reset per fill)
//   blocks_4k         fixed blocks of 4 KiB (rounded down to a power of two of elements) and a
//                     directory of block pointers: growing adds a block and copies only the
//                     directory when it is full, never an element; no contiguous slice
//   blocks_16k        the same with 16 KiB blocks
//   known_size        push_array( n ) on the arena, then one write per element: the floor
//
// Three patterns, each filling the same total number of elements:
//   single       one array
//   interleaved  8 arrays pushed in turn, so none stays the arena's last allocation
//   many_small   arrays of 1 to 200 elements built one after another (like benchmarks/chains'
//                count array per kernel)
//
// And the element path when an array grows by copying (copy_x2), for particle (trivially
// copyable) and mat4 (its own copy constructor, so not trivially copyable):
//   memcpy        the elements moved with mem::copy, as a relocation trait would allow
//   per_element   each element copy-constructed with placement new
//
// A sample is enough fills to push at least 8 MiB, the time is the fastest of `reps` samples,
// and every table is measured twice. waste = bytes the arena (or the vector's capacity) holds
// after the fill / bytes of the elements. For vector_reused in many_small it counts only the 8
// vectors kept, so it says nothing there.
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::mem;

struct particle {
  float pos[3];
  float vel[3];
  int   id;
  float life;
}; // 32 bytes, trivially copyable

template <class T> T             make( std::size_t i );
template <> inline std::uint32_t make<std::uint32_t>( std::size_t i ) { return std::uint32_t( i ); }
template <> inline particle      make<particle>( std::size_t i ) {
  return particle{ { float( i ), 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, int( i ), 1.0f };
}
template <> inline mat4 make<mat4>( std::size_t i ) { return mat4( double( i ) ); } // 128 bytes

volatile unsigned char g_sink;

template <class T> void sink( const T *p ) {
  g_sink = *reinterpret_cast<const volatile unsigned char *>( p );
}

// --- the prototype arena and array ----------------------------------------------------------

// A bump arena over one block of a styx fixed_arena. extend() grows the last allocation in place.
struct bump {
  char       *base;
  std::size_t pos;
  std::size_t cap;

  void *push( std::size_t bytes, std::size_t align ) {
    std::size_t at = ( pos + align - 1 ) & ~( align - 1 );
    if( at + bytes > cap ) {
      std::puts( "bump arena full" );
      std::abort();
    }
    pos = at + bytes;
    return base + at;
  }
  // Whether the block at p of `bytes` ends at the position; if so, it now holds `new_bytes`.
  bool extend( void *p, std::size_t bytes, std::size_t new_bytes ) {
    if( static_cast<char *>( p ) + bytes != base + pos ) {
      return false;
    }
    std::size_t at = std::size_t( static_cast<char *>( p ) - base );
    if( at + new_bytes > cap ) {
      return false;
    }
    pos = at + new_bytes;
    return true;
  }
};

enum class grow { copy, in_place };
enum class relocate { bytes, per_element };

// Num / Den is the growth factor.
template <class T, grow G, relocate M, int Num, int Den> struct arena_array {
  T          *data = nullptr;
  std::size_t n    = 0;
  std::size_t cap  = 0;
  bump       *a;

  explicit arena_array( bump &arena ) : a( &arena ) {}

  NOINL void grow_to( std::size_t new_cap ) {
    if(
      G == grow::in_place && data != nullptr &&
      a->extend( data, cap * sizeof( T ), new_cap * sizeof( T ) )
    ) {
      cap = new_cap;
      return;
    }
    T *p = static_cast<T *>( a->push( new_cap * sizeof( T ), alignof( T ) ) );
    if( M == relocate::bytes ) {
      mem::copy( static_cast<void *>( p ), data, n * sizeof( T ) );
    } else {
      for( std::size_t i = 0; i < n; ++i ) {
        new( p + i ) T( data[i] );
      }
    }
    data = p;
    cap  = new_cap;
  }
  void push( const T &v ) {
    if( n == cap ) {
      std::size_t c = cap * Num / Den;
      grow_to( c > cap + 4 ? c : cap + 4 );
    }
    new( data + n ) T( v );
    ++n;
  }
  const T *last() const { return data + n - 1; }
};

// Elements in fixed blocks of about BlockBytes (a power of two of elements) on the bump arena,
// with a directory of block pointers that doubles (copying the pointers) when it is full.
template <class T, std::size_t BlockBytes> struct block_array {
  static constexpr std::size_t per = [] {
    std::size_t e = 1;
    while( e * 2 * sizeof( T ) <= BlockBytes ) {
      e *= 2;
    }
    return e;
  }();
  T         **dir     = nullptr;
  std::size_t blocks  = 0;
  std::size_t dir_cap = 0;
  std::size_t n       = 0;
  bump       *a;

  explicit block_array( bump &arena ) : a( &arena ) {}

  NOINL void add_block() {
    if( blocks == dir_cap ) {
      const std::size_t c = dir_cap ? dir_cap * 2 : 4;
      T               **d = static_cast<T **>( a->push( c * sizeof( T * ), alignof( T * ) ) );
      for( std::size_t i = 0; i < blocks; ++i ) {
        d[i] = dir[i];
      }
      dir     = d;
      dir_cap = c;
    }
    dir[blocks++] = static_cast<T *>( a->push( per * sizeof( T ), 64 ) );
  }
  void push( const T &v ) {
    if( n % per == 0 ) {
      add_block();
    }
    new( dir[n / per] + n % per ) T( v );
    ++n;
  }
  const T *last() const { return dir[( n - 1 ) / per] + ( n - 1 ) % per; }
};

// --- what a fill works on -------------------------------------------------------------------

constexpr int interleaved_arrays = 8;

template <class T> struct context {
  std::size_t                         total;  // elements per fill
  std::vector<std::size_t>            sizes;  // many_small: each array's size
  fixed_arena                         memory; // the bump arena's block
  bump                                b;
  std::vector<T>                      reused[interleaved_arrays];
  std::vector<typed_growing_arena<T>> dedicated;
  std::size_t                         used = 0; // bytes held after the last fill

  context( std::size_t n, std::size_t bytes ) : total( n ), memory( bytes ) {
    b.base          = static_cast<char *>( memory.push_bytes( bytes - 4096, 64 ) );
    b.pos           = 0;
    b.cap           = bytes - 4096;
    std::uint32_t r = 12345;
    for( std::size_t left = n; left > 0; ) {
      r             = r * 1664525u + 1013904223u;
      std::size_t s = 1 + ( r >> 8 ) % 200;
      s             = s < left ? s : left;
      sizes.push_back( s );
      left -= s;
    }
  }
};

enum class pattern { single, interleaved, many_small };

// The arrays each pattern builds: how many and their sizes.
template <class T> std::size_t array_count( const context<T> &c, pattern p ) {
  return p == pattern::single ? 1 : p == pattern::interleaved ? interleaved_arrays : c.sizes.size();
}

// --- the fills ------------------------------------------------------------------------------

// Pushes the pattern into arrays made by make_array( i ), calling push( array, value ).
template <class T, class A, class Make>
void fill_pattern( context<T> &c, pattern p, Make make_array ) {
  std::size_t k = 0;
  if( p == pattern::single ) {
    A a = make_array( 0 );
    for( std::size_t i = 0; i < c.total; ++i ) {
      a.push( make<T>( i ) );
    }
    sink( a.last() );
  } else if( p == pattern::interleaved ) {
    A arrays[interleaved_arrays] = { make_array( 0 ), make_array( 1 ), make_array( 2 ),
                                     make_array( 3 ), make_array( 4 ), make_array( 5 ),
                                     make_array( 6 ), make_array( 7 ) };
    for( std::size_t i = 0; i < c.total; ++i ) {
      arrays[i % interleaved_arrays].push( make<T>( i ) );
    }
    sink( arrays[0].last() );
  } else {
    for( std::size_t s = 0; s < c.sizes.size(); ++s ) {
      A a = make_array( s );
      for( std::size_t i = 0; i < c.sizes[s]; ++i ) {
        a.push( make<T>( k++ ) );
      }
      sink( a.last() );
    }
  }
}

template <class T, grow G, relocate M, int Num, int Den>
NOINL void kit_arena_fill( context<T> &c, pattern p ) {
  using A = arena_array<T, G, M, Num, Den>;
  c.b.pos = 0;
  fill_pattern<T, A>( c, p, [&]( std::size_t ) { return A( c.b ); } );
  c.used = c.b.pos;
}

template <class T, std::size_t BlockBytes> NOINL void kit_block_fill( context<T> &c, pattern p ) {
  using A = block_array<T, BlockBytes>;
  c.b.pos = 0;
  fill_pattern<T, A>( c, p, [&]( std::size_t ) { return A( c.b ); } );
  c.used = c.b.pos;
}

// std::vector with the same push interface.
template <class T> struct vec {
  std::vector<T> *v;
  void            push( const T &x ) { v->push_back( x ); }
  const T        *last() const { return &v->back(); }
};

template <class T> NOINL void kit_vector_new( context<T> &c, pattern p ) {
  std::size_t used = 0;
  if( p == pattern::single ) {
    std::vector<T> v;
    for( std::size_t i = 0; i < c.total; ++i ) {
      v.push_back( make<T>( i ) );
    }
    sink( &v.back() );
    used = v.capacity() * sizeof( T );
  } else if( p == pattern::interleaved ) {
    std::vector<T> v[interleaved_arrays];
    for( std::size_t i = 0; i < c.total; ++i ) {
      v[i % interleaved_arrays].push_back( make<T>( i ) );
    }
    sink( &v[0].back() );
    for( int k = 0; k < interleaved_arrays; ++k ) {
      used += v[k].capacity() * sizeof( T );
    }
  } else {
    std::size_t k = 0;
    for( std::size_t s = 0; s < c.sizes.size(); ++s ) {
      std::vector<T> v;
      for( std::size_t i = 0; i < c.sizes[s]; ++i ) {
        v.push_back( make<T>( k++ ) );
      }
      sink( &v.back() );
      used += v.capacity() * sizeof( T );
    }
  }
  c.used = used;
}

template <class T> NOINL void kit_vector_reused( context<T> &c, pattern p ) {
  // many_small reuses one vector per array slot of the interleaved set, round-robin: the
  // capacities settle at the largest sizes, as a reused vector's would.
  std::size_t k = 0, used = 0;
  if( p == pattern::many_small ) {
    for( std::size_t s = 0; s < c.sizes.size(); ++s ) {
      std::vector<T> &v = c.reused[s % interleaved_arrays];
      v.clear();
      for( std::size_t i = 0; i < c.sizes[s]; ++i ) {
        v.push_back( make<T>( k++ ) );
      }
      sink( &v.back() );
    }
  } else {
    int arrays = p == pattern::single ? 1 : interleaved_arrays;
    for( int a = 0; a < arrays; ++a ) {
      c.reused[a].clear();
    }
    for( std::size_t i = 0; i < c.total; ++i ) {
      c.reused[i % std::size_t( arrays )].push_back( make<T>( i ) );
    }
    sink( &c.reused[0].back() );
  }
  for( int a = 0; a < ( p == pattern::single ? 1 : interleaved_arrays ); ++a ) {
    used += c.reused[a].capacity() * sizeof( T );
  }
  c.used = used;
}

template <class T> NOINL void kit_vector_reserved( context<T> &c, pattern p ) {
  std::size_t used = 0;
  if( p == pattern::single ) {
    std::vector<T> v;
    v.reserve( c.total );
    for( std::size_t i = 0; i < c.total; ++i ) {
      v.push_back( make<T>( i ) );
    }
    sink( &v.back() );
    used = v.capacity() * sizeof( T );
  } else if( p == pattern::interleaved ) {
    std::vector<T> v[interleaved_arrays];
    for( int k = 0; k < interleaved_arrays; ++k ) {
      v[k].reserve( ( c.total + interleaved_arrays - 1 ) / interleaved_arrays );
    }
    for( std::size_t i = 0; i < c.total; ++i ) {
      v[i % interleaved_arrays].push_back( make<T>( i ) );
    }
    sink( &v[0].back() );
    for( int k = 0; k < interleaved_arrays; ++k ) {
      used += v[k].capacity() * sizeof( T );
    }
  } else {
    std::size_t k = 0;
    for( std::size_t s = 0; s < c.sizes.size(); ++s ) {
      std::vector<T> v;
      v.reserve( c.sizes[s] );
      for( std::size_t i = 0; i < c.sizes[s]; ++i ) {
        v.push_back( make<T>( k++ ) );
      }
      sink( &v.back() );
      used += v.capacity() * sizeof( T );
    }
  }
  c.used = used;
}

// typed_growing_arena with the same push interface.
template <class T> struct dedicated_array {
  typed_growing_arena<T> *a;
  void                    push( const T &x ) { a->push( x ); }
  const T                *last() const { return a->data() + a->count() - 1; }
};

template <class T> NOINL void kit_dedicated_fill( context<T> &c, pattern p ) {
  for( typed_growing_arena<T> &a : c.dedicated ) {
    a.reset();
  }
  fill_pattern<T, dedicated_array<T>>( c, p, [&]( std::size_t i ) {
    return dedicated_array<T>{ &c.dedicated[i] };
  } );
  std::size_t used = 0;
  for( typed_growing_arena<T> &a : c.dedicated ) {
    used += a.committed() * sizeof( T );
  }
  c.used = used;
}

template <class T> NOINL void kit_known_size( context<T> &c, pattern p ) {
  c.b.pos = 0;
  if( p == pattern::many_small ) {
    std::size_t k = 0;
    for( std::size_t s = 0; s < c.sizes.size(); ++s ) {
      T *d = static_cast<T *>( c.b.push( c.sizes[s] * sizeof( T ), alignof( T ) ) );
      for( std::size_t i = 0; i < c.sizes[s]; ++i ) {
        new( d + i ) T( make<T>( k++ ) );
      }
      sink( d + c.sizes[s] - 1 );
    }
  } else if( p == pattern::single ) {
    T *d = static_cast<T *>( c.b.push( c.total * sizeof( T ), alignof( T ) ) );
    for( std::size_t i = 0; i < c.total; ++i ) {
      new( d + i ) T( make<T>( i ) );
    }
    sink( d + c.total - 1 );
  } else {
    // the same order of writes as the interleaved pushes: element i goes to array i % 8
    const std::size_t per = ( c.total + interleaved_arrays - 1 ) / interleaved_arrays;
    T                *d[interleaved_arrays];
    for( int a = 0; a < interleaved_arrays; ++a ) {
      d[a] = static_cast<T *>( c.b.push( per * sizeof( T ), alignof( T ) ) );
    }
    std::size_t at = 0;
    for( std::size_t i = 0; i < c.total; at += 1 ) {
      for( int a = 0; a < interleaved_arrays && i < c.total; ++a, ++i ) {
        new( d[a] + at ) T( make<T>( i ) );
      }
    }
    sink( d[0] );
  }
  c.used = c.b.pos;
}

// --- timing ---------------------------------------------------------------------------------

template <class T> struct method {
  const char *name;
  void ( *fill )( context<T> &, pattern );
};

// ns per element of the fastest of `reps` samples; a sample pushes at least 8 MiB.
template <class T>
double time_fill( void ( *fill )( context<T> &, pattern ), context<T> &c, pattern p, int reps ) {
  using clock             = std::chrono::steady_clock;
  const std::size_t bytes = c.total * sizeof( T );
  const std::size_t fills = bytes >= ( 8u << 20 ) ? 1 : ( 8u << 20 ) / bytes;
  double            best  = 1e30;
  for( int r = 0; r < reps; ++r ) {
    const clock::time_point t0 = clock::now();
    for( std::size_t f = 0; f < fills; ++f ) {
      fill( c, p );
    }
    const clock::time_point t1 = clock::now();
    const double            ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count();
    best                       = ns < best ? ns : best;
  }
  return best / double( c.total * fills );
}

template <class T>
void run_group(
  const char *title, const method<T> *methods, int count, context<T> &c, pattern p, int reps
) {
  double ns[2][16], waste[16];
  for( int run = 0; run < 2; ++run ) {
    for( int m = 0; m < count; ++m ) {
      ns[run][m] = time_fill( methods[m].fill, c, p, reps );
      waste[m]   = double( c.used ) / double( c.total * sizeof( T ) );
    }
  }
  std::printf( "\n%s\n\n", title );
  std::printf( "| method | run 1 ns | run 2 ns | x %s | waste |\n", methods[0].name );
  std::printf( "|---|---:|---:|---:|---:|\n" );
  for( int m = 0; m < count; ++m ) {
    std::printf(
      "| %s | %.3f | %.3f | %.2f | %.2f |\n", methods[m].name, ns[0][m], ns[1][m],
      ns[0][m] / ns[0][0], waste[m]
    );
  }
}

const char *pattern_name( pattern p ) {
  return p == pattern::single ? "single" : p == pattern::interleaved ? "interleaved" : "many_small";
}

// The element count for about `bytes` of data: 3/4 of a power of two, so the final capacity of
// a doubling array isn't an exact fit (that would hide the unused capacity at its end).
template <class T> std::size_t elements( std::size_t bytes ) { return bytes / sizeof( T ) * 3 / 4; }

template <class T> void run_growth( const char *type_name, std::size_t bytes, int reps ) {
  const std::size_t n = elements<T>( bytes );
  // 5x: copy_x2 leaves about 3x; plus a 16 KiB block per many_small array (about n / 100 of
  // them, here n / 80)
  context<T> c( n, 5 * bytes + ( n / 80 + 16 ) * ( 16384 + 128 ) + ( 1u << 20 ) );
  // clang-format off
  const method<T> methods[] = {
    { "vector", kit_vector_new<T> },
    { "vector_reused", kit_vector_reused<T> },
    { "vector_reserved", kit_vector_reserved<T> },
    { "copy_x2", kit_arena_fill<T, grow::copy, relocate::bytes, 2, 1> },
    { "in_place_x2", kit_arena_fill<T, grow::in_place, relocate::bytes, 2, 1> },
    { "in_place_x1.5", kit_arena_fill<T, grow::in_place, relocate::bytes, 3, 2> },
    { "dedicated", kit_dedicated_fill<T> },
    { "blocks_4k", kit_block_fill<T, 4096> },
    { "blocks_16k", kit_block_fill<T, 16384> },
    { "known_size", kit_known_size<T> },
  };
  // clang-format on
  const pattern patterns[] = { pattern::single, pattern::interleaved, pattern::many_small };
  for( pattern p : patterns ) {
    // one dedicated arena per array; many_small only while that stays a few thousand arenas
    std::size_t arrays = array_count( c, p );
    int         count  = int( sizeof methods / sizeof methods[0] );
    c.dedicated.clear();
    for( std::vector<T> &v : c.reused ) {
      std::vector<T>().swap( v ); // each pattern starts with empty reused vectors
    }
    if( arrays <= 8192 ) {
      c.dedicated.reserve( arrays );
      std::size_t per = p == pattern::many_small ? 200 : ( n + arrays - 1 ) / arrays;
      for( std::size_t a = 0; a < arrays; ++a ) {
        c.dedicated.emplace_back( 1, 4096 / sizeof( T ) + 1, per );
      }
    }
    method<T> list[16];
    int       k = 0;
    for( int m = 0; m < count; ++m ) {
      if( methods[m].fill == kit_dedicated_fill<T> && c.dedicated.empty() ) {
        continue;
      }
      list[k++] = methods[m];
    }
    char title[160];
    std::snprintf(
      title, sizeof title, "Growth, %s: %s, %zu bytes each, %zu elements (%.0f KiB)",
      pattern_name( p ), type_name, sizeof( T ), n, double( n * sizeof( T ) ) / 1024.0
    );
    run_group( title, list, k, c, p, reps );
  }
}

template <class T> void run_moves( const char *type_name, std::size_t bytes, int reps ) {
  const std::size_t n = elements<T>( bytes );
  context<T>        c( n, 4 * bytes + ( 1u << 20 ) );
  // clang-format off
  const method<T> methods[] = {
    { "copy_x2 memcpy", kit_arena_fill<T, grow::copy, relocate::bytes, 2, 1> },
    { "copy_x2 per_element", kit_arena_fill<T, grow::copy, relocate::per_element, 2, 1> },
    { "in_place_x2 memcpy", kit_arena_fill<T, grow::in_place, relocate::bytes, 2, 1> },
    { "in_place_x2 per_element", kit_arena_fill<T, grow::in_place, relocate::per_element, 2, 1> },
  };
  // clang-format on
  const pattern patterns[] = { pattern::single, pattern::interleaved };
  for( pattern p : patterns ) {
    char title[160];
    std::snprintf(
      title, sizeof title, "Element path, %s: %s, %zu bytes each, %zu elements (%.0f KiB)",
      pattern_name( p ), type_name, sizeof( T ), n, double( n * sizeof( T ) ) / 1024.0
    );
    run_group( title, methods, int( sizeof methods / sizeof methods[0] ), c, p, reps );
  }
}

int main() {
  std::printf(
    "ns per element pushed, fastest of the samples, two runs; lower is better. x <first> = this\n"
    "method's ns / the table's first method's ns (run 1), below 1 = faster. waste = bytes held\n"
    "after a fill (arena bytes used, or the vectors' capacity, or the dedicated arenas' commits)\n"
    "/ bytes of the elements; 1 = none, lower is better.\n"
  );
  // the data takes 3/4 of these: 12 KiB, 384 KiB and 96 MiB
  const std::size_t in_l1   = 16 * 1024;
  const std::size_t in_l2   = 512 * 1024;
  const std::size_t in_dram = 128 * 1024 * 1024; // beyond the 32 MiB L3 of this CCD
  run_growth<std::uint32_t>( "uint32", in_l1, 200 );
  run_growth<particle>( "particle", in_l1, 200 );
  run_growth<std::uint32_t>( "uint32", in_l2, 50 );
  run_growth<particle>( "particle", in_l2, 50 );
  run_growth<particle>( "particle", in_dram, 3 );
  run_moves<particle>( "particle", in_l2, 50 );
  run_moves<mat4>( "mat4", in_l2, 50 );
  run_moves<particle>( "particle", in_dram, 3 );
  run_moves<mat4>( "mat4", in_dram, 3 );
  return 0;
}
