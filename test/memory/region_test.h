#pragma once
#include <new>

namespace styx {
  namespace region_test {
    using namespace styx::mem;
    using namespace styx::os_test; // page_state, test-only

    // An address the OS just handed out and took back, so free for a region.
    inline char *free_address( std::size_t bytes ) {
      void *p = os::reserve( bytes );
      REQUIRE( p != nullptr );
      os::release( p, bytes );
      return static_cast<char *>( p );
    }

    constexpr std::size_t k_region = std::size_t( 64 ) << 20; // 64 MiB

    // A region starts at its address with its header; its arenas follow in the order added,
    // each a page-aligned slice that grows in place.
    TEST_CASE( "region_layout" ) {
      char *const address = free_address( k_region );
      region      r( place_at{ address }, k_region, 4 );
      CHECK( r.base() == address );
      CHECK( r.size() == k_region );
      CHECK( reinterpret_cast<region_header *>( address )->magic == region_magic );
      CHECK( r.arena_count() == 0 );
      CHECK( r.arenas_left() == 4 );

      arena_ref a = r.add_arena( 4096, 4096, 1 << 20 );
      arena_ref b = r.add_arena( 0, 4096, 1 << 16 );
      CHECK( r.arena_count() == 2 );
      char *pa = static_cast<char *>( a.push_bytes( 100, 1 ) );
      char *pb = static_cast<char *>( b.push_bytes( 100, 1 ) );
      CHECK( pa > address );
      CHECK( reinterpret_cast<std::uintptr_t>( pa ) % os::info().page_size == 0 );
      CHECK( pb == pa + ( 1 << 20 ) );
      CHECK( r.used() == std::size_t( pa - address ) + ( 1 << 20 ) + ( 1 << 16 ) );
      CHECK( r.space_left() == k_region - r.used() );

      // Grows past its first commit, in place, and stops at its cap.
      char *more = static_cast<char *>( a.push_bytes( 200000, 1 ) );
      CHECK( more == pa + 100 );
      more[199999] = 1;
      CHECK( a.try_push_bytes( 1 << 20, 1 ) == nullptr );
      CHECK( r.arena( 0 ).same_arena( a ) );
      CHECK( r.arena( 1 ).same_arena( b ) );
    }

    // A hash map and an array built on a region's arenas work as on any arena, and keep working
    // after the region object moves: their arena references point into the region.
    TEST_CASE( "region_collections_survive_a_move" ) {
      char *const address = free_address( k_region );
      region      r( place_at{ address }, k_region, 4 );
      arena_ref   objects = r.add_arena( 4096, 4096, 1 << 20 );
      arena_ref   data    = r.add_arena( 1 << 16, 1 << 16, 16 << 20 );

      // The map object itself lives in the region too, and is its root.
      typedef col::hash_map<uint64, uint64> map_t;
      map_t *m = new( objects.push_bytes( sizeof( map_t ), alignof( map_t ) ) ) map_t( data );
      r.set_root( 0, m );
      col::fixed_array<uint32> numbers( data, 1000 );
      for( uint32 i = 0; i < 1000; ++i ) {
        m->insert( i, uint64( i ) * 3 );
        numbers.push( i * 7 );
      }

      region moved( static_cast<region &&>( r ) );
      CHECK( r.base() == nullptr );
      CHECK( moved.base() == address );
      map_t *again = static_cast<map_t *>( moved.root( 0 ) );
      CHECK( again == m );
      for( uint32 i = 1000; i < 3000; ++i ) {
        again->insert( i, uint64( i ) * 3 );
      }
      bool all = true;
      for( uint32 i = 0; i < 3000; ++i ) {
        const uint64 *v = again->find( i );
        all             = all && v != nullptr && *v == uint64( i ) * 3;
      }
      CHECK( all );
      CHECK( numbers.data[999] == 999 * 7 );
      CHECK( moved.arena( 1 ).pos() > 0 );
    }

    // Reset ends one arena's contents and keeps its commits; reset_and_decommit gives the pages
    // above initial back; reset counts go up, as on other arenas.
    TEST_CASE( "region_reset" ) {
      char *const       address = free_address( k_region );
      region            r( place_at{ address }, k_region, 2 );
      arena_ref         a      = r.add_arena( 4096, 4096, 1 << 20 );
      char             *first  = static_cast<char *>( a.push_bytes( 300000, 1 ) );
      const std::size_t resets = a.reset_count();
      r.reset( 0 );
      CHECK( a.pos() == 0 );
      CHECK( a.reset_count() == resets + 1 );
      CHECK( a.push_bytes( 10, 1 ) == first );
      r.reset_and_decommit( 0 );
      CHECK( page_state( first + 8192 ) == page::reserved );
      r.reset_all();
      CHECK( a.pos() == 0 );
    }

    // A typed arena in a region holds one array of T, sized in elements, and is found again by
    // index; asking for it as a type its contents aren't a whole number of is a failure.
    TEST_CASE( "region_typed_arena" ) {
      char *const           address = free_address( k_region );
      region                r( place_at{ address }, k_region, 2 );
      typed_arena_ref<vec3> points = r.add_typed_arena<vec3>( 100, 100, 10000 );
      for( int i = 0; i < 1000; ++i ) {
        points.push( vec3( i, 2 * i, 3 * i ) );
      }
      CHECK( points.count() == 1000 );
      CHECK( points[999].z == 2997 );
      typed_arena_ref<vec3> again = r.typed_arena<vec3>( 0 );
      CHECK( again.data() == points.data() );
      CHECK( again.count() == 1000 );

      arena_ref bytes = r.add_arena( 4096, 4096, 1 << 16 );
      bytes.push_bytes( 3, 1 );
      CHECK(
        arena_test::fail_message(
          [&r]() { r.typed_arena<uint32>( 1 ); }
        ).find( "styx: region: typed_arena: arena 1 holds 3 bytes" ) == 0
      );
    }

    // A tracker sees a region's arenas, and stops seeing them when the region goes.
    TEST_CASE( "region_tracked" ) {
      memory_tracker tracker;
      {
        char *const address = free_address( k_region );
        region      r( place_at{ address }, k_region, 2, &tracker );
        arena_ref   a = r.add_arena( 4096, 4096, 1 << 20 );
        a.push_bytes( 5000, 1 );
        const memory_report rep = tracker.update();
        CHECK( rep.arenas == 1 );
        CHECK( rep.in_use == 5000 );
        CHECK( rep.reserved == ( 1 << 20 ) );
      }
      CHECK( tracker.update().arenas == 0 );
    }

    // A region at an address in use is refused; released, its address can be had again. Too
    // little room for an arena, bad sizes and unknown arenas are failures.
    TEST_CASE( "region_place_and_fail" ) {
      char *const   address = free_address( k_region );
      region        r( place_at{ address }, k_region, 2 );
      placed_region taken = region::try_place( place_at{ address }, k_region, 2 );
      CHECK( !taken.placed );
      CHECK( taken.r.base() == nullptr );
      CHECK( taken.r.arenas_left() == 0 );

      CHECK(
        arena_test::fail_message(
          [&r]() { r.add_arena( 0, 4096, std::size_t( 1 ) << 40 ); }
        ).find( "styx: region: no room" ) == 0
      );
      CHECK(
        arena_test::fail_message(
          [&r]() { r.add_arena( 8192, 4096, 4096 ); }
        ).find( "styx: region: bad sizes" ) == 0
      );
      CHECK(
        arena_test::fail_message( [&r]() { r.arena( 0 ); } ).find( "styx: region: arena" ) == 0
      );
      CHECK(
        arena_test::fail_message(
          []() { region tiny( place_at{ nullptr }, 4096, 1000 ); }
        ).find( "styx: region: bad sizes" ) == 0
      );
      r.add_arena( 0, 4096, 4096 );
      r.add_arena( 0, 4096, 4096 );
      CHECK(
        arena_test::fail_message(
          [&r]() { r.add_arena( 0, 4096, 4096 ); }
        ).find( "styx: region: no room" ) == 0
      );

      r.release();
      CHECK( page_state( address ) == page::free );
      placed_region again = region::try_place( place_at{ address }, k_region, 2 );
      CHECK( again.placed );
      CHECK( again.r.base() == address );
    }
  } // namespace region_test
} // namespace styx
