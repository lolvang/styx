#pragma once
#include <cstring>

// Regions to test with, and dumps of them in memory; the physics tests dump worlds with them.
namespace styx {
  namespace region_test {
    using namespace styx::mem;

    // An address the OS just handed out and took back, so free for a region.
    inline char *free_address( usize bytes ) {
      void *p = os::reserve( bytes );
      REQUIRE( p != nullptr );
      os::release( p, bytes );
      return static_cast<char *>( p );
    }

    constexpr usize k_region = usize( 64 ) << 20; // 64 MiB

    // A dump in memory: write appends to a byte buffer, read takes from it in order. `limit`
    // makes read fail after that many bytes, for a cut-off dump.
    struct memory_dump {
      char *bytes;
      usize size;
      usize cap;
      usize read_pos;
      usize limit;
    };
    inline bool write_memory( void *context, const void *data, usize bytes ) {
      memory_dump *d = static_cast<memory_dump *>( context );
      if( bytes > d->cap - d->size ) {
        return false;
      }
      std::memcpy( d->bytes + d->size, data, bytes );
      d->size += bytes;
      return true;
    }
    inline bool read_memory( void *context, void *data, usize bytes ) {
      memory_dump *d = static_cast<memory_dump *>( context );
      if( bytes > d->size - d->read_pos || d->read_pos + bytes > d->limit ) {
        return false;
      }
      std::memcpy( data, d->bytes + d->read_pos, bytes );
      d->read_pos += bytes;
      return true;
    }
  } // namespace region_test
} // namespace styx
