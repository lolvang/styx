#pragma once
#include <cstdio>
#include <cstring>

#include "os_helpers.h" // pattern, page_state, resident_pages

namespace styx {
  namespace os_test {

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
      const usize reserved = usize( 1 ) << 30;   // 1 GiB
      const usize offset   = usize( 512 ) << 20; // 512 MiB in
      const usize bytes    = usize( 64 ) << 10;  // 64 KiB
      REQUIRE( offset % os::info().page_size == 0 );
      REQUIRE( bytes % os::info().page_size == 0 );

      void *base = os::reserve( reserved );
      REQUIRE( base != nullptr );
      CHECK( reinterpret_cast<uintptr>( base ) % os::info().reserve_granularity == 0 );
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
      const usize granularity = os::info().reserve_granularity;
      const usize reserved    = usize( 16 ) << 20; // 16 MiB
      void       *probe       = os::reserve( reserved );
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
      const usize reserved = usize( 64 ) << 30; // 64 GiB
      void       *base     = os::reserve( reserved );
      REQUIRE( base != nullptr );
      REQUIRE( os::commit( base, os::info().page_size ) );
      static_cast<uint8 *>( base )[0] = 1;
      CHECK( static_cast<uint8 *>( base )[0] == 1 );
      os::release( base, reserved );
    }
  } // namespace os_test
} // namespace styx
