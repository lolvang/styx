// Ways to set n bytes known only at run time to one value, from 16 bytes to 100 MiB:
//
//   memset    the C runtime's, for reference
//   stosb     one rep stosb
//   set       styx::mem::set
//   stream    styx::mem::set_stream: non-temporal stores, past the cache
//
// Each is an out-of-line function, so every one pays the same call. The first table sets the same
// memory again and again, aligned to 64 bytes and 13 bytes past that. The second takes each length
// from 65,536 drawn evenly from a range, so that the branches on it can't be learnt. All times are
// the fastest of seven samples. The argument "short" runs the second table alone.
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;

typedef void ( *set_fn )( unsigned char *, int, usize );

NOINL void kit_v_memset( unsigned char *d, int value, usize n ) { std::memset( d, value, n ); }
NOINL void kit_v_stosb( unsigned char *d, int value, usize n ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
  __stosb( d, uint8( value ), n );
#else
  __asm__ __volatile__( "rep stosb" : "+D"( d ), "+c"( n ) : "a"( value ) : "memory" );
#endif
}
NOINL void kit_v_set( unsigned char *d, int value, usize n ) { mem::set( d, uint8( value ), n ); }

NOINL void kit_v_stream( unsigned char *d, int value, usize n ) {
  mem::set_stream( d, uint8( value ), n );
}

const set_fn   variants[] = { kit_v_memset, kit_v_stosb, kit_v_set, kit_v_stream };
volatile usize the_size; // read at run time, so that no call sees a constant
volatile int   the_value;

constexpr usize length_count = 65536;
unsigned char   lengths[length_count];

// ns per call.
static fp64 time_one( set_fn fn, unsigned char *d, usize n ) {
  usize reps = ( usize( 32 ) << 20 ) / n;
  reps       = reps < 4 ? 4 : reps > 400000 ? 400000 : reps;
  the_size   = n;
  fp64 best  = 1e30;
  for( int sample = 0; sample < 7; ++sample ) {
    const int64 from = os::ticks();
    for( usize r = 0; r < reps; ++r ) {
      fn( d, the_value, the_size );
      MEMORY_BARRIER();
    }
    const fp64 ns = fp64( os::ticks() - from ) * os::tick_seconds() * 1e9 / fp64( reps );
    best          = ns < best ? ns : best;
  }
  return best;
}

static fp64 time_lengths( set_fn fn, unsigned char *d ) {
  constexpr usize rounds = 4;
  fp64            best   = 1e30;
  for( int sample = 0; sample < 7; ++sample ) {
    const int64 from = os::ticks();
    for( usize r = 0; r < rounds; ++r ) {
      for( unsigned char n : lengths ) {
        fn( d, the_value, n );
        MEMORY_BARRIER();
      }
    }
    const fp64 ns =
      fp64( os::ticks() - from ) * os::tick_seconds() * 1e9 / fp64( rounds * length_count );
    best = ns < best ? ns : best;
  }
  return best;
}

int main( int argc, char **argv ) {
  const bool     only_short = argc > 1 && std::strcmp( argv[1], "short" ) == 0;
  const usize    room       = usize( 101 ) << 20;
  unsigned char *d          = static_cast<unsigned char *>( os::reserve( room ) );
  if( d == nullptr || !os::commit( d, room ) ) {
    return 1;
  }
  std::memset( d, 1, room );
  std::printf(
    "ns per call, lower is better; registers of %d bytes\n", int( mem::copy_max_width )
  );
  std::printf( "%18s %10s %10s %10s %10s\n", "bytes", "memset", "stosb", "set", "stream" );
  const usize sizes[] = { 16,       32,       64,       100,      256,      512,
                          1024,     2048,     4096,     16384,    65536,    1 << 20,
                          16 << 20, 32 << 20, 48 << 20, 64 << 20, 100 << 20 };
  for( usize offset : { 0, 13 } ) {
    for( usize n : sizes ) {
      if( !only_short ) {
        std::printf( "%10zu at +%-3zu", n, offset );
        for( set_fn fn : variants ) {
          std::printf( " %10.2f", time_one( fn, d + offset, n ) );
        }
        std::printf( "\n" );
      }
    }
  }
  const usize ranges[][2] = { { 0, 8 },  { 0, 16 },  { 6, 20 }, { 16, 64 },
                              { 0, 63 }, { 0, 128 }, { 0, 255 } };
  uint32      rng         = 12345;
  for( const auto &range : ranges ) {
    for( unsigned char &n : lengths ) {
      rng = rng * 1664525u + 1013904223u;
      n   = uint8( range[0] + ( rng >> 8 ) % ( range[1] - range[0] + 1 ) );
    }
    std::printf( "%7zu to %-3zu, any ", range[0], range[1] );
    for( set_fn fn : variants ) {
      std::printf( " %10.2f", time_lengths( fn, d + 13 ) );
    }
    std::printf( "\n" );
  }
  return 0;
}
