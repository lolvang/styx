// The ways to fill an arena with data, timed in one executable: what a fill costs per element,
// with the data actually written, for two element sizes and three array sizes.
//
// Copy: n elements already in a source array are copied into the arena.
//   push_array_copy    typed arena, push_array( src, n ): one push, copy-constructs each element
//   push_each_copy     typed arena, push( src[i] ) n times
//   array_then_assign  typed arena, push_array( n ), then dst[i] = src[i]
//   untyped_copy       untyped arena, push_array( src, n )
//   uninit_copy        untyped arena, push_bytes, then std::uninitialized_copy (the standard
//                      library's way to copy-construct into raw memory)
//   bytes_memcpy       untyped arena, push_bytes, then memcpy (bytes only: no object is
//                      constructed, so formally only for trivially copyable types; a reference)
//   vector_assign      a reused std::vector, assign( src, src + n )
//   raw_memcpy         the floor: memcpy into a plain array
//
// Generate: n elements computed in the loop (make( i )) and written into the arena.
//   push_each_make     typed arena, push( make( i ) ) n times
//   array_then_write   typed arena, push_array( n ), then dst[i] = make( i )
//   zeroed_then_write  typed arena, push_array_zeroed( n ), then dst[i] = make( i )
//   untyped_each_make  untyped arena, push( make( i ) ) n times
//   vector_push_back   a reused std::vector (clear, then push_back n times)
//   raw_write          the floor: dst[i] = make( i ) into a plain array
//
// Every arena and the plain array share one destination buffer (typed and untyped buffer arenas
// over it), so the methods see the same memory; the vector has its own. Each method resets its
// arena and fills it; a sample is enough fills to write 8 MiB, and the time is the fastest of
// `reps` samples, so the first fill's page faults don't count. The whole set runs twice, so a time
// that moves between runs shows up as such.
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <memory>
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

inline particle make_particle( std::size_t i ) {
  return particle{ { float( i ), 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }, int( i ), 1.0f };
}

template <class T> T        make( std::size_t i );
template <> inline particle make<particle>( std::size_t i ) { return make_particle( i ); }
template <> inline mat4     make<mat4>( std::size_t i ) { return mat4( double( i ) ); } // 128 bytes

volatile unsigned char g_sink; // keeps each fill's result alive

template <class T> void sink( const T *p ) {
  g_sink = *reinterpret_cast<const volatile unsigned char *>( p );
}

// What every method of one element type and array size works on.
template <class T> struct context {
  std::size_t           n;
  T                    *src; // n elements to copy from
  T                    *dst; // the shared destination buffer, n elements
  typed_buffer_arena<T> typed;
  buffer_arena          untyped;
  std::vector<T>        vec;

  context( std::size_t count, T *source, T *dest )
  : n( count ), src( source ), dst( dest ), typed( dest, count ),
    untyped( dest, count * sizeof( T ) ) {
    vec.reserve( count );
  }
};

// --- copy -----------------------------------------------------------------------------------

template <class T> NOINL void kit_push_array_copy( context<T> &c ) {
  c.typed.reset();
  sink( c.typed.push_array( c.src, c.n ) + c.n - 1 );
}

template <class T> NOINL void kit_push_each_copy( context<T> &c ) {
  c.typed.reset();
  T *last = nullptr;
  for( std::size_t i = 0; i < c.n; ++i ) {
    last = c.typed.push( c.src[i] );
  }
  sink( last );
}

template <class T> NOINL void kit_array_then_assign( context<T> &c ) {
  c.typed.reset();
  T *d = c.typed.push_array( c.n );
  for( std::size_t i = 0; i < c.n; ++i ) {
    d[i] = c.src[i];
  }
  sink( d + c.n - 1 );
}

template <class T> NOINL void kit_untyped_copy( context<T> &c ) {
  c.untyped.reset();
  sink( c.untyped.push_array( c.src, c.n ) + c.n - 1 );
}

template <class T> NOINL void kit_uninit_copy( context<T> &c ) {
  c.untyped.reset();
  T *d = static_cast<T *>( c.untyped.push_bytes( c.n * sizeof( T ), alignof( T ) ) );
  sink( std::uninitialized_copy( c.src, c.src + c.n, d ) - 1 );
}

template <class T> NOINL void kit_bytes_memcpy( context<T> &c ) {
  c.untyped.reset();
  void *d = c.untyped.push_bytes( c.n * sizeof( T ), alignof( T ) );
  std::memcpy( d, c.src, c.n * sizeof( T ) );
  sink( static_cast<T *>( d ) + c.n - 1 );
}

template <class T> NOINL void kit_vector_assign( context<T> &c ) {
  c.vec.assign( c.src, c.src + c.n );
  sink( c.vec.data() + c.n - 1 );
}

template <class T> NOINL void kit_raw_memcpy( context<T> &c ) {
  std::memcpy( static_cast<void *>( c.dst ), c.src, c.n * sizeof( T ) );
  sink( c.dst + c.n - 1 );
}

// --- generate -------------------------------------------------------------------------------

template <class T> NOINL void kit_push_each_make( context<T> &c ) {
  c.typed.reset();
  T *last = nullptr;
  for( std::size_t i = 0; i < c.n; ++i ) {
    last = c.typed.push( make<T>( i ) );
  }
  sink( last );
}

template <class T> NOINL void kit_array_then_write( context<T> &c ) {
  c.typed.reset();
  T *d = c.typed.push_array( c.n );
  for( std::size_t i = 0; i < c.n; ++i ) {
    d[i] = make<T>( i );
  }
  sink( d + c.n - 1 );
}

template <class T> NOINL void kit_zeroed_then_write( context<T> &c ) {
  c.typed.reset();
  T *d = c.typed.push_array_zeroed( c.n );
  for( std::size_t i = 0; i < c.n; ++i ) {
    d[i] = make<T>( i );
  }
  sink( d + c.n - 1 );
}

template <class T> NOINL void kit_untyped_each_make( context<T> &c ) {
  c.untyped.reset();
  T *last = nullptr;
  for( std::size_t i = 0; i < c.n; ++i ) {
    last = c.untyped.push( make<T>( i ) );
  }
  sink( last );
}

template <class T> NOINL void kit_vector_push_back( context<T> &c ) {
  c.vec.clear();
  for( std::size_t i = 0; i < c.n; ++i ) {
    c.vec.push_back( make<T>( i ) );
  }
  sink( c.vec.data() + c.n - 1 );
}

template <class T> NOINL void kit_raw_write( context<T> &c ) {
  for( std::size_t i = 0; i < c.n; ++i ) {
    c.dst[i] = make<T>( i );
  }
  sink( c.dst + c.n - 1 );
}

// --- timing ---------------------------------------------------------------------------------

// ns per element of the fastest of `reps` samples. A sample is enough fills to write at least
// 8 MiB, so a small array's sample is long against the clock's tick (100 ns on Windows).
template <class T> double time_fill( void ( *fill )( context<T> & ), context<T> &c, int reps ) {
  using clock             = std::chrono::steady_clock;
  const std::size_t bytes = c.n * sizeof( T );
  const std::size_t fills = bytes >= ( 8u << 20 ) ? 1 : ( 8u << 20 ) / bytes;
  double            best  = 1e30;
  for( int r = 0; r < reps; ++r ) {
    const clock::time_point t0 = clock::now();
    for( std::size_t f = 0; f < fills; ++f ) {
      fill( c );
    }
    const clock::time_point t1 = clock::now();
    const double            ns = std::chrono::duration<double, std::nano>( t1 - t0 ).count();
    best                       = ns < best ? ns : best;
  }
  return best / double( c.n * fills );
}

template <class T> struct method {
  const char *name;
  void ( *fill )( context<T> & );
};

template <class T>
void run_group( const char *title, const method<T> *methods, int count, context<T> &c, int reps ) {
  double ns[2][16];
  for( int run = 0; run < 2; ++run ) {
    for( int m = 0; m < count; ++m ) {
      ns[run][m] = time_fill( methods[m].fill, c, reps );
    }
  }
  std::printf( "\n%s\n\n", title );
  std::printf( "| method | run 1 ns | run 2 ns | GB/s | x %s |\n", methods[0].name );
  std::printf( "|---|---:|---:|---:|---:|\n" );
  for( int m = 0; m < count; ++m ) {
    const double best = ns[0][m] < ns[1][m] ? ns[0][m] : ns[1][m];
    std::printf(
      "| %s | %.3f | %.3f | %.1f | %.2f |\n", methods[m].name, ns[0][m], ns[1][m],
      double( sizeof( T ) ) / best, ns[0][m] / ns[0][0]
    );
  }
}

template <class T> void run_type( const char *type_name, std::size_t bytes, int reps ) {
  const std::size_t    n = bytes / sizeof( T );
  typed_fixed_arena<T> src_arena( n );
  typed_fixed_arena<T> dst_arena( n );
  T                   *src = src_arena.push_array( n );
  for( std::size_t i = 0; i < n; ++i ) {
    src[i] = make<T>( i + 1 );
  }
  T         *dst = dst_arena.push_array( n );
  context<T> c( n, src, dst );

  // clang-format off
  const method<T> copies[] = {
    { "push_array_copy", kit_push_array_copy<T> },
    { "push_each_copy", kit_push_each_copy<T> },
    { "array_then_assign", kit_array_then_assign<T> },
    { "untyped_copy", kit_untyped_copy<T> },
    { "uninit_copy", kit_uninit_copy<T> },
    { "bytes_memcpy", kit_bytes_memcpy<T> },
    { "vector_assign", kit_vector_assign<T> },
    { "raw_memcpy", kit_raw_memcpy<T> },
  };
  const method<T> makes[] = {
    { "push_each_make", kit_push_each_make<T> },
    { "array_then_write", kit_array_then_write<T> },
    { "zeroed_then_write", kit_zeroed_then_write<T> },
    { "untyped_each_make", kit_untyped_each_make<T> },
    { "vector_push_back", kit_vector_push_back<T> },
    { "raw_write", kit_raw_write<T> },
  };
  // clang-format on
  char title[160];
  std::snprintf(
    title, sizeof title, "Copy: %s, %zu bytes each, %zu elements (%.0f KiB)", type_name,
    sizeof( T ), n, double( n * sizeof( T ) ) / 1024.0
  );
  run_group( title, copies, int( sizeof copies / sizeof copies[0] ), c, reps );
  std::snprintf(
    title, sizeof title, "Generate: %s, %zu bytes each, %zu elements (%.0f KiB)", type_name,
    sizeof( T ), n, double( n * sizeof( T ) ) / 1024.0
  );
  run_group( title, makes, int( sizeof makes / sizeof makes[0] ), c, reps );
}

int main() {
  std::printf(
    "ns per element, fastest of the fills, two runs; lower is better. GB/s = bytes of the\n"
    "element / ns per element (the better run), higher is better. x <first> = this method's ns\n"
    "/ the group's first method's ns (run 1), below 1 = faster.\n"
  );
  const std::size_t in_l2   = 256 * 1024;        // fits in L2
  const std::size_t in_l3   = 8 * 1024 * 1024;   // beyond L2, in L3
  const std::size_t in_dram = 256 * 1024 * 1024; // well beyond L3: limited by memory
  run_type<particle>( "particle", in_l2, 100 );
  run_type<mat4>( "mat4", in_l2, 100 );
  run_type<particle>( "particle", in_l3, 20 );
  run_type<mat4>( "mat4", in_l3, 20 );
  run_type<particle>( "particle", in_dram, 5 );
  run_type<mat4>( "mat4", in_dram, 5 );
  return 0;
}
