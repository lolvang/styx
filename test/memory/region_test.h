#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#if !defined( _WIN32 )
#include <unistd.h>
#if defined( __APPLE__ )
#include <mach-o/dyld.h>
#endif
#endif

#include "arena_helpers.h"  // fail_message
#include "region_helpers.h" // free_address, k_region, memory_dump

// The program can be started as region_restore_in_another_process's second process (main.h).
#define STYX_TEST_REGION_CHILD

namespace styx {
  namespace region_test {
    using namespace styx::mem;
    using namespace styx::os_test; // page_state, test-only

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
      CHECK( reinterpret_cast<uintptr>( pa ) % os::info().page_size == 0 );
      CHECK( pb == pa + ( 1 << 20 ) );
      CHECK( r.used() == usize( pa - address ) + ( 1 << 20 ) + ( 1 << 16 ) );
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
      const usize page    = os::info().page_size;
      char *const address = free_address( k_region );
      region      r( place_at{ address }, k_region, 2 );
      arena_ref   a      = r.add_arena( page, page, 1 << 20 );
      char       *first  = static_cast<char *>( a.push_bytes( 300000, 1 ) );
      const usize resets = a.reset_count();
      r.reset( 0 );
      CHECK( a.pos() == 0 );
      CHECK( a.reset_count() == resets + 1 );
      CHECK( a.push_bytes( 10, 1 ) == first );
      r.reset_and_decommit( 0 );
      CHECK( page_state( first + 2 * page ) == page::reserved );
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
          [&r]() { r.add_arena( 0, 4096, usize( 1 ) << 40 ); }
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

    // ---- Dumps ----

    constexpr region_layout k_layout = { mem::layout_fingerprint(), 7 };

    // The scene the dump tests build and check: a hash map whose object is root 0, an array of
    // 1,000 numbers whose fixed_array object is root 1, both on the region's arenas.
    typedef col::hash_map<uint64, uint64> dump_map;
    typedef col::fixed_array<uint32>      dump_array;
    inline void                           build_scene( region &r ) {
      arena_ref objects = r.add_arena( 4096, 4096, 1 << 20 );
      arena_ref data    = r.add_arena( 1 << 16, 1 << 16, 16 << 20 );
      r.add_arena( 0, 4096, 1 << 16 ); // an arena never pushed to
      dump_map *m =
        new( objects.push_bytes( sizeof( dump_map ), alignof( dump_map ) ) ) dump_map( data );
      dump_array *a = new( objects.push_bytes( sizeof( dump_array ), alignof( dump_array ) ) )
        dump_array( data, 1000 );
      for( uint32 i = 0; i < 1000; ++i ) {
        m->insert( i, uint64( i ) * 3 );
        a->push( i * 7 );
      }
      r.set_root( 0, m );
      r.set_root( 1, a );
    }
    // True when the scene is as build_scene left it, and still grows.
    inline bool scene_intact( region &r ) {
      dump_map   *m  = static_cast<dump_map *>( r.root( 0 ) );
      dump_array *a  = static_cast<dump_array *>( r.root( 1 ) );
      bool        ok = m != nullptr && a != nullptr && m->count == 1000 && a->count == 1000;
      for( uint32 i = 0; ok && i < 1000; ++i ) {
        const uint64 *v = m->find( i );
        ok              = v != nullptr && *v == uint64( i ) * 3 && a->data[i] == i * 7;
      }
      for( uint32 i = 1000; ok && i < 2000; ++i ) {
        m->insert( i, uint64( i ) * 3 );
      }
      return ok && m->count == 2000 && *m->find( 1999 ) == 1999 * 3;
    }

#if defined( STYX_MEM_ASAN )
    // Whether the first free byte of the region's arena 1 is poisoned.
    inline bool free_part_poisoned( const region &r ) {
      const arena_state &s =
        mem::helpers::region_states( reinterpret_cast<region_header *>( r.base() ) )[1];
      return s.pos < s.end && __asan_address_is_poisoned( s.data + s.pos ) != 0;
    }
#endif

    // Dumped, released and restored in the same process, the region is back at its address with
    // its arenas, roots and contents, and the collections in it keep working.
    TEST_CASE( "region_dump_restore" ) {
      typed_growing_arena<char> buffer( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      memory_dump               d       = { nullptr, 0, 0, 0, SIZE_MAX };
      char *const               address = free_address( k_region );
      usize                     used, pos1;
      {
        region r( place_at{ address }, k_region, 4 );
        build_scene( r );
        used    = r.used();
        pos1    = r.arena( 1 ).pos();
        d.cap   = usize( 64 ) << 20;
        d.bytes = buffer.push_array( d.cap );
        REQUIRE( r.dump( write_memory, &d, k_layout ) );
#if defined( STYX_MEM_ASAN )
        CHECK( free_part_poisoned( r ) );
#endif
        // The dump holds the used bytes only, not each arena's committed or reserved space.
        CHECK( d.size < sizeof( region_dump_header ) + r.arena( 0 ).pos() + pos1 + ( 64 << 10 ) );
      }
      CHECK( os_test::page_state( address ) == page::free );

      memory_tracker  tracker;
      restored_region back =
        region::restore( read_memory, &d, k_layout, region_check_layout, &tracker );
      REQUIRE( back.status == region_restored );
      CHECK( back.dumped.styx == k_layout.styx );
      CHECK( back.dumped.caller == 7 );
      CHECK( back.r.base() == address );
      CHECK( back.r.used() == used );
      CHECK( back.r.arena_count() == 3 );
      CHECK( back.r.arena( 1 ).pos() == pos1 );
      CHECK( back.r.arena( 2 ).pos() == 0 );
      CHECK( d.read_pos == d.size );
      CHECK( tracker.update().arenas == 3 );
#if defined( STYX_MEM_ASAN )
      CHECK( free_part_poisoned( back.r ) );
#endif
      CHECK( scene_intact( back.r ) );
    }

    // Each way a restore can fail says so and leaves nothing reserved; a skipped layout check
    // restores a dump with another caller version.
    TEST_CASE( "region_restore_failures" ) {
      typed_growing_arena<char> buffer( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      memory_dump               d = { buffer.push_array( 64 << 20 ), 0, 64 << 20, 0, SIZE_MAX };
      char *const               address = free_address( k_region );
      {
        region r( place_at{ address }, k_region, 4 );
        build_scene( r );
        REQUIRE( r.dump( write_memory, &d, k_layout ) );

        // The region is still there, so its range is in use.
        restored_region taken = region::restore( read_memory, &d, k_layout );
        CHECK( taken.status == region_address_in_use );
        CHECK( taken.r.base() == nullptr );
      }

      d.read_pos                = 0;
      const region_layout other = { k_layout.styx, 8 };
      CHECK( region::restore( read_memory, &d, other ).status == region_layout_differs );
      CHECK( page_state( address ) == page::free );
      const region_layout other_styx = { k_layout.styx ^ 1, 7 };
      d.read_pos                     = 0;
      CHECK( region::restore( read_memory, &d, other_styx ).status == region_layout_differs );

      d.read_pos             = 0;
      restored_region forced = region::restore( read_memory, &d, other, region_skip_layout_check );
      REQUIRE( forced.status == region_restored );
      CHECK( forced.dumped.caller == 7 );
      CHECK( scene_intact( forced.r ) );
      forced.r.release();

      // Cut off inside an arena's bytes: read fails, and the reservation is given back.
      d.read_pos = 0;
      d.limit    = d.size - 100;
      CHECK( region::restore( read_memory, &d, k_layout ).status == region_read_failed );
      CHECK( page_state( address ) == page::free );
#if defined( STYX_MEM_ASAN )
      CHECK( __asan_region_is_poisoned( address, k_region ) == nullptr ); // nor poison left behind
#endif
      d.limit = SIZE_MAX;

      // Arena 1's position past its committed end: the head doesn't add up.
      const usize states =
        sizeof( region_dump_header ) +
        reinterpret_cast<uintptr>(
          mem::helpers::region_states( reinterpret_cast<region_header *>( address ) )
        ) -
        reinterpret_cast<uintptr>( address );
      arena_state s1; // a copy, as the dump's bytes aren't aligned for it
      mem::copy( &s1, d.bytes + states + sizeof s1, sizeof s1 );
      s1.pos = s1.end + 1;
      mem::copy( d.bytes + states + sizeof s1, &s1, sizeof s1 );
      d.read_pos = 0;
      CHECK( region::restore( read_memory, &d, k_layout ).status == region_corrupt );
      CHECK( page_state( address ) == page::free );

      // Not a dump, and an empty one.
      d.bytes[0] ^= 1;
      d.read_pos = 0;
      CHECK( region::restore( read_memory, &d, k_layout ).status == region_not_a_dump );
      d.size     = 10;
      d.read_pos = 0;
      CHECK( region::restore( read_memory, &d, k_layout ).status == region_read_failed );
    }

#if defined( _WIN32 )
    // A dump that needs more memory than the OS gives is refused like the others. Only on Windows:
    // Linux hands out address space without counting it against the memory there is.
    TEST_CASE( "region_restore_out_of_memory" ) {
      const usize               huge = usize( 1 ) << 44; // 16 TiB
      typed_growing_arena<char> buffer( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      memory_dump               d = { buffer.push_array( 1 << 20 ), 0, 1 << 20, 0, SIZE_MAX };
      region                    r( place_at{ free_address( huge ) }, huge, 1 );
      char *const               address = r.base();
      r.add_arena( 4096, 4096, huge / 2 );
      REQUIRE( r.dump( write_memory, &d, k_layout ) );
      const usize states =
        sizeof( region_dump_header ) + usize(
                                         reinterpret_cast<char *>( mem::helpers::region_states(
                                           reinterpret_cast<region_header *>( address )
                                         ) ) -
                                         address
                                       );
      r.release();

      arena_state s; // a copy, as the dump's bytes aren't aligned for it
      mem::copy( &s, d.bytes + states, sizeof s );
      s.end = s.cap;
      mem::copy( d.bytes + states, &s, sizeof s );
      CHECK( region::restore( read_memory, &d, k_layout ).status == region_out_of_memory );
      CHECK( page_state( address ) == page::free );
    }
#endif

    // The fingerprints are compile-time constants, and each layer's differs from the one below.
    TEST_CASE( "region_layout_fingerprints" ) {
      constexpr uint64 m = mem::layout_fingerprint();
      constexpr uint64 c = col::layout_fingerprint();
      constexpr uint64 g = geometric::layout_fingerprint();
      CHECK( m != c );
      CHECK( c != g );
      CHECK( m != layout_basis );
    }

    // ---- Across processes ----
    //
    // The test program dumps a region at a fixed address to a file and starts itself with
    // --region-child <file>, which restores the file in a new process and checks the scene.

    constexpr uintptr k_child_address = 0x1a00'0000'0000ull; // 26 TiB, in styx's range

    inline FILE *open_file( const char *path, const char *mode ) {
#if defined( _MSC_VER )
      FILE *f = nullptr;
      return fopen_s( &f, path, mode ) == 0 ? f : nullptr;
#else
      return std::fopen( path, mode );
#endif
    }
    inline bool write_file( void *context, const void *data, usize bytes ) {
      return std::fwrite( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
    }
    inline bool read_file( void *context, void *data, usize bytes ) {
      return std::fread( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
    }

    // The child: 0 when the file restores at its address and the scene is intact.
    inline int region_child( const char *path ) {
      FILE *f = open_file( path, "rb" );
      if( f == nullptr ) {
        std::printf( "region child: can't open %s\n", path );
        return 2;
      }
      restored_region back = region::restore( read_file, f, k_layout );
      std::fclose( f );
      if( back.status != region_restored ) {
        std::printf( "region child: restore failed with status %u\n", unsigned( back.status ) );
        return 3;
      }
      if( back.r.base() != reinterpret_cast<char *>( k_child_address ) || !scene_intact( back.r ) ) {
        std::printf( "region child: the restored scene differs\n" );
        return 4;
      }
      return 0;
    }

    // This test program's own path, to start it again.
    inline bool own_path( char *out, usize cap ) {
#if defined( _WIN32 )
      const DWORD n = GetModuleFileNameA( nullptr, out, DWORD( cap ) );
      return n != 0 && n < cap;
#elif defined( __APPLE__ )
      uint32_t size = uint32_t( cap );
      return _NSGetExecutablePath( out, &size ) == 0;
#else
      const ssize_t n = readlink( "/proc/self/exe", out, cap - 1 );
      if( n <= 0 ) {
        return false;
      }
      out[n] = 0;
      return true;
#endif
    }

    TEST_CASE( "region_restore_in_another_process" ) {
      char self[4096], file[4104];
      REQUIRE( own_path( self, sizeof self ) );
      // Named after the program, as the test programs of several levels run at the same time.
      std::snprintf( file, sizeof file, "%s.region", self );
      {
        placed_region p =
          region::try_place( place_at{ reinterpret_cast<void *>( k_child_address ) }, k_region, 4 );
        REQUIRE( p.placed );
        build_scene( p.r );
        FILE *f = open_file( file, "wb" );
        REQUIRE( f != nullptr );
        const bool written = p.r.dump( write_file, f, k_layout );
        CHECK( std::fclose( f ) == 0 );
        REQUIRE( written );
      }
      char command[8400];
#if defined( _WIN32 )
      // cmd strips the outer quotes of a command line that starts with one.
      std::snprintf( command, sizeof command, "\"\"%s\" --region-child \"%s\"\"", self, file );
#else
      std::snprintf( command, sizeof command, "\"%s\" --region-child \"%s\"", self, file );
#endif
      const int status = std::system( command );
      std::remove( file );
      CHECK( status == 0 );
    }
  } // namespace region_test
} // namespace styx
