// Which parts of the 128 TiB user address space are in use when a program starts, so that the
// fixed-address plan can recommend a range for os::reserve_at that is free on Windows and Linux.
// Run it many times: each run walks its own address space (VirtualQuery on Windows,
// /proc/self/maps on Linux), prints which 1 TiB slots hold anything, where the executable, the
// stack, the C heap and an os::reserve land, and then tries os::reserve_at in every slot.
#define STYX_INCLUDE_WINDOWS_H
#include "../../single_headers/styx.h"

#include <cstdio>
#include <cstdlib>
#if defined( _WIN32 )
#include <windows.h>
#endif

using namespace styx;

namespace {
  constexpr std::uintptr_t tib   = std::uintptr_t( 1 ) << 40;
  constexpr int            slots = 128; // 128 TiB of user address space on x86-64

  struct usage {
    bool           used[slots];
    std::uintptr_t lowest;
    std::uintptr_t highest; // one past the last used byte
    int            ranges;
  };

  void mark( usage &u, std::uintptr_t start, std::uintptr_t end ) {
    if( end <= start ) {
      return;
    }
    u.ranges += 1;
    if( start < u.lowest ) {
      u.lowest = start;
    }
    if( end > u.highest ) {
      u.highest = end;
    }
    for( std::uintptr_t s = start / tib; s <= ( end - 1 ) / tib && s < slots; ++s ) {
      u.used[s] = true;
    }
  }

  usage walk() {
    usage u  = {};
    u.lowest = ~std::uintptr_t( 0 );
#if defined( _WIN32 )
    MEMORY_BASIC_INFORMATION info;
    const char              *p = nullptr;
    while( VirtualQuery( p, &info, sizeof( info ) ) == sizeof( info ) ) {
      const std::uintptr_t start = reinterpret_cast<std::uintptr_t>( info.BaseAddress );
      const std::uintptr_t end   = start + info.RegionSize;
      if( info.State != MEM_FREE ) {
        mark( u, start, end );
      }
      if( end <= start || end >= slots * tib ) {
        break;
      }
      p = reinterpret_cast<const char *>( end );
    }
#else
    FILE *f = std::fopen( "/proc/self/maps", "r" );
    if( f != nullptr ) {
      char line[512];
      while( std::fgets( line, sizeof( line ), f ) != nullptr ) {
        unsigned long long start = 0;
        unsigned long long end   = 0;
        if( std::sscanf( line, "%llx-%llx", &start, &end ) == 2 ) {
          mark( u, std::uintptr_t( start ), std::uintptr_t( end ) );
        }
      }
      std::fclose( f );
    }
#endif
    return u;
  }

  void print_slots( const char *label, const bool *used ) {
    char row[slots + 1];
    for( int i = 0; i < slots; ++i ) {
      row[i] = used[i] ? '#' : '.';
    }
    row[slots] = 0;
    std::printf( "%-10s %s\n", label, row );
  }

  int local_on_stack = 0;
} // namespace

int main() {
  int         on_stack = 0;
  void       *heap     = std::malloc( 64 );
  void       *reserved = os::reserve( std::size_t( 1 ) << 30 );
  const usage u        = walk();

  std::printf( "1 TiB slots from 0 to 128 TiB, # = something mapped there at start-up:\n" );
  std::printf(
    "%-10s 0         1         2         3         4         5         6         7         8       "
    "  9         10        11        12\n",
    "TiB x10"
  );
  print_slots( "mapped", u.used );

  // reserve_at a 1 GiB range at the middle of every slot; # = refused.
  bool refused[slots];
  int  refused_count = 0;
  for( int i = 0; i < slots; ++i ) {
    void *want = reinterpret_cast<void *>( std::uintptr_t( i ) * tib + tib / 2 );
    void *got  = os::reserve_at( want, std::size_t( 1 ) << 30 );
    refused[i] = got == nullptr;
    refused_count += refused[i] ? 1 : 0;
    if( got != nullptr ) {
      os::release( got, std::size_t( 1 ) << 30 );
    }
  }
  print_slots( "refused", refused );

  std::printf(
    "ranges %d, lowest %#llx, highest %#llx\n", u.ranges, (unsigned long long)u.lowest,
    (unsigned long long)u.highest
  );
  std::printf(
    "executable %#llx, stack %#llx, heap %#llx, os::reserve %#llx\n",
    (unsigned long long)reinterpret_cast<std::uintptr_t>( &local_on_stack ),
    (unsigned long long)reinterpret_cast<std::uintptr_t>( &on_stack ),
    (unsigned long long)reinterpret_cast<std::uintptr_t>( heap ),
    (unsigned long long)reinterpret_cast<std::uintptr_t>( reserved )
  );
  std::printf( "reserve_at refused in %d of %d slots\n", refused_count, slots );

  os::release( reserved, std::size_t( 1 ) << 30 );
  std::free( heap );
  return 0;
}
