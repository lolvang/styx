#pragma once
#include <cstring>
#if defined( _WIN32 )
#include <windows.h>
#else
#include <sys/mman.h>
#endif

namespace styx {
  namespace os_memory_test {
    using namespace styx::mem;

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

#if defined( _WIN32 )
    // The state of the page at p: MEM_FREE, MEM_RESERVE or MEM_COMMIT.
    inline DWORD page_state( const void *p ) {
      MEMORY_BASIC_INFORMATION mbi;
      VirtualQuery( p, &mbi, sizeof mbi );
      return mbi.State;
    }
#else
    // How many of the pages in [p, p + bytes) are in RAM.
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
    // states checked through the OS (VirtualQuery on Windows, mincore elsewhere).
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
#if defined( _WIN32 )
      CHECK( page_state( p ) == MEM_RESERVE );
#endif

      // Committed pages read as zero, then hold what is written.
      REQUIRE( os::commit( p, bytes ) );
#if defined( _WIN32 )
      CHECK( page_state( p ) == MEM_COMMIT );
      CHECK( page_state( p + bytes ) == MEM_RESERVE );
#endif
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
#if defined( _WIN32 )
      CHECK( page_state( p ) == MEM_RESERVE );
#else
      CHECK( resident_pages( p, bytes ) == 0 );
#endif
      REQUIRE( os::commit( p, bytes ) );
      CHECK( all_zero( p, bytes ) );

      os::release( base, reserved );
#if defined( _WIN32 )
      CHECK( page_state( base ) == MEM_FREE );
#endif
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
  } // namespace os_memory_test
} // namespace styx
