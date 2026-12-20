#pragma once
#include <cstdio>
#include <cstring>
#if defined( _WIN32 )
#include <windows.h>
#else
#include <sys/mman.h>
#endif

namespace styx {
  namespace os_test {

    // A byte pattern that differs between neighbouring bytes and pages.
    inline uint8 pattern( std::size_t i ) { return uint8( ( i * 7 + i / 4096 + 1 ) & 0xff ); }

    inline void fill( uint8 *p, std::size_t bytes ) {
      for( std::size_t i = 0; i < bytes; ++i ) {
        p[i] = pattern( i );
      }
    }

    inline bool holds_pattern( const uint8 *p, std::size_t bytes ) {
      for( std::size_t i = 0; i < bytes; ++i ) {
        if( p[i] != pattern( i ) ) {
          return false;
        }
      }
      return true;
    }

    inline bool all_zero( const uint8 *p, std::size_t bytes ) {
      for( std::size_t i = 0; i < bytes; ++i ) {
        if( p[i] != 0 ) {
          return false;
        }
      }
      return true;
    }

    // TEST-ONLY HELPERS: page_state and resident_pages ask the OS about memory so the tests can
    // check what styx::mem did. styx itself never needs them: an arena knows its own state
    // (`end`, `reserved`), and asking the OS is slow (a system call; on Linux it reads and
    // parses /proc/self/maps). Don't copy them into production code to manage arenas.

    // What the OS says about the page at p, the same three states on every platform.
    enum class page { free, reserved, committed };

#if defined( _WIN32 )
    inline page page_state( const void *p ) {
      MEMORY_BASIC_INFORMATION mbi;
      VirtualQuery( p, &mbi, sizeof mbi );
      if( mbi.State == MEM_COMMIT ) {
        return page::committed;
      }
      return mbi.State == MEM_RESERVE ? page::reserved : page::free;
    }
#else
    // Linux has no reserved/committed query: styx::os reserves with PROT_NONE and commits
    // by making pages readable and writable, so the permissions of the mapping that holds p
    // (from /proc/self/maps) give the state; an address in no mapping is free.
    inline page page_state( const void *p ) {
      const unsigned long long a = reinterpret_cast<std::uintptr_t>( p );
      FILE                    *f = std::fopen( "/proc/self/maps", "r" );
      REQUIRE( f != nullptr );
      page result = page::free;
      char line[512];
      while( std::fgets( line, sizeof line, f ) != nullptr ) {
        unsigned long long lo, hi;
        char               perms[5];
        if( std::sscanf( line, "%llx-%llx %4s", &lo, &hi, perms ) == 3 && lo <= a && a < hi ) {
          result = perms[0] == 'r' && perms[1] == 'w' ? page::committed : page::reserved;
          break;
        }
      }
      std::fclose( f );
      return result;
    }

    // How many of the pages in [p, p + bytes) are in RAM. Committed pages that were never
    // written aren't, so this can't tell committed from reserved; page_state does that.
    inline std::size_t resident_pages( void *p, std::size_t bytes ) {
      const std::size_t page  = os::info().page_size;
      const std::size_t pages = bytes / page;
      unsigned char     vec[64];
      REQUIRE( pages <= sizeof vec );
      REQUIRE( mincore( p, bytes, vec ) == 0 );
      std::size_t n = 0;
      for( std::size_t i = 0; i < pages; ++i ) {
        n += vec[i] & 1;
      }
      return n;
    }
#endif

    TEST_CASE( "os_memory_page_info" ) {
      const os::page_info pi = os::info();
      CHECK( pi.page_size >= 4096 );
      CHECK( ( pi.page_size & ( pi.page_size - 1 ) ) == 0 );
      CHECK( pi.reserve_granularity >= pi.page_size );
      CHECK( pi.reserve_granularity % pi.page_size == 0 );
    }

    // Reserve, commit in the middle, write, decommit, commit again, release; with the page
    // states checked through the OS (page_state; on Linux also mincore for what is in RAM).
    TEST_CASE( "os_memory_reserve_commit_decommit_release" ) {
      const std::size_t reserved = std::size_t( 1 ) << 30;   // 1 GiB
      const std::size_t offset   = std::size_t( 512 ) << 20; // 512 MiB in
      const std::size_t bytes    = std::size_t( 64 ) << 10;  // 64 KiB
      REQUIRE( offset % os::info().page_size == 0 );
      REQUIRE( bytes % os::info().page_size == 0 );

      void *base = os::reserve( reserved );
      REQUIRE( base != nullptr );
      CHECK( reinterpret_cast<std::uintptr_t>( base ) % os::info().reserve_granularity == 0 );
      uint8 *p = static_cast<uint8 *>( base ) + offset;
      CHECK( page_state( p ) == page::reserved );

      // Committed pages read as zero, then hold what is written.
      REQUIRE( os::commit( p, bytes ) );
      CHECK( page_state( p ) == page::committed );
      CHECK( page_state( p + bytes ) == page::reserved );
      CHECK( all_zero( p, bytes ) );
      fill( p, bytes );
      CHECK( holds_pattern( p, bytes ) );
#if !defined( _WIN32 )
      CHECK( resident_pages( p, bytes ) == bytes / os::info().page_size );
#endif

      // Committing again keeps the contents.
      REQUIRE( os::commit( p, bytes ) );
      CHECK( holds_pattern( p, bytes ) );

      // Decommit gives the pages back: the range is reserved again, holds no RAM, and a new
      // commit gives zeroed pages.
      os::decommit( p, bytes );
      CHECK( page_state( p ) == page::reserved );
#if !defined( _WIN32 )
      CHECK( resident_pages( p, bytes ) == 0 );
#endif
      REQUIRE( os::commit( p, bytes ) );
      CHECK( all_zero( p, bytes ) );

      os::release( base, reserved );
      CHECK( page_state( base ) == page::free );
    }

    // reserve_at gets exactly the address asked for, or fails and changes nothing. The address is
    // one the OS just handed out and took back, so it is free.
    TEST_CASE( "os_memory_reserve_at" ) {
      const std::size_t granularity = os::info().reserve_granularity;
      const std::size_t reserved    = std::size_t( 16 ) << 20; // 16 MiB
      void             *probe       = os::reserve( reserved );
      REQUIRE( probe != nullptr );
      os::release( probe, reserved );
      uint8 *const address = static_cast<uint8 *>( probe );

      void *base = os::reserve_at( address, reserved );
      REQUIRE( base == address );
      CHECK( page_state( address ) == page::reserved );
      REQUIRE( os::commit( address, os::info().page_size ) );
      fill( address, os::info().page_size );

      // The range, any part of it, or a range overlapping its end is refused, and the memory
      // already there is untouched.
      CHECK( os::reserve_at( address, reserved ) == nullptr );
      CHECK( os::reserve_at( address + granularity, granularity ) == nullptr );
      CHECK( os::reserve_at( address + reserved - granularity, 2 * granularity ) == nullptr );
      CHECK( holds_pattern( address, os::info().page_size ) );
      CHECK( page_state( address ) == page::committed );

      // Bad arguments are refused rather than adjusted.
      CHECK( os::reserve_at( nullptr, reserved ) == nullptr );
      CHECK( os::reserve_at( address + reserved + 1, granularity ) == nullptr );
      if( granularity > os::info().page_size ) { // Windows: page aligned isn't enough
        CHECK(
          os::reserve_at( address + reserved + os::info().page_size, granularity ) == nullptr
        );
      }
      CHECK( os::reserve_at( address + reserved, 0 ) == nullptr );

      os::release( base, reserved );
      CHECK( page_state( address ) == page::free );

      // Released, the same address can be had again.
      void *again = os::reserve_at( address, reserved );
      CHECK( again == address );
      if( again != nullptr ) {
        os::release( again, reserved );
      }
    }

    // A large reservation costs address space, not RAM, so it succeeds on a 64-bit system even
    // when it is far larger than the machine's memory.
    TEST_CASE( "os_memory_large_reserve" ) {
      const std::size_t reserved = std::size_t( 64 ) << 30; // 64 GiB
      void             *base     = os::reserve( reserved );
      REQUIRE( base != nullptr );
      REQUIRE( os::commit( base, os::info().page_size ) );
      static_cast<uint8 *>( base )[0] = 1;
      CHECK( static_cast<uint8 *>( base )[0] == 1 );
      os::release( base, reserved );
    }
  } // namespace os_test
} // namespace styx
