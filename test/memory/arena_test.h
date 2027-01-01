#pragma once
#include <cstring>
#include <new>
#include <type_traits>
#include <utility>

#include "arena_helpers.h" // aligned, fail_message, k_page; page_state through os/os_helpers.h

namespace styx {
  namespace arena_test {
    using namespace styx::mem;
    using namespace styx::os_test; // page_state, test-only

    TEST_CASE( "arena_not_copyable" ) {
      CHECK( !std::is_copy_constructible<buffer_arena>::value );
      CHECK( !std::is_copy_assignable<buffer_arena>::value );
      CHECK( !std::is_copy_constructible<fixed_arena>::value );
      CHECK( !std::is_copy_assignable<fixed_arena>::value );
      CHECK( !std::is_copy_constructible<growing_arena>::value );
      CHECK( !std::is_copy_assignable<growing_arena>::value );
      CHECK( std::is_nothrow_move_constructible<buffer_arena>::value );
      CHECK( std::is_nothrow_move_constructible<fixed_arena>::value );
      CHECK( std::is_nothrow_move_constructible<growing_arena>::value );
    }

    // Pushes follow each other, each aligned as asked, measured from the buffer's real address
    // (the buffer here starts 3 bytes past a 64-byte boundary).
    TEST_CASE( "buffer_arena_push_and_align" ) {
      alignas( 64 ) unsigned char mem[1024 + 3];
      buffer_arena                a( mem + 3, 1024 );
      CHECK( a.capacity() == 1024 );
      CHECK( a.pos() == 0 );

      char *p1 = static_cast<char *>( a.push_bytes( 5, 1 ) );
      CHECK( p1 == reinterpret_cast<char *>( mem + 3 ) );
      CHECK( a.pos() == 5 );
      void *p16 = a.push_bytes( 16, 16 );
      CHECK( aligned( p16, 16 ) );
      CHECK( static_cast<char *>( p16 ) >= p1 + 5 );
      void *p64 = a.push_bytes( 8, 64 );
      CHECK( aligned( p64, 64 ) );
      CHECK( a.pos() == usize( static_cast<char *>( p64 ) - p1 ) + 8 );

      // Data on an 8-byte boundary but not a 16-byte one: pushes aligned to at most 8 align
      // the position alone, larger ones go by the address. Both must give aligned pointers.
      buffer_arena b( mem + 8, 1000 );
      char        *q1 = static_cast<char *>( b.push_bytes( 3, 1 ) );
      CHECK( q1 == reinterpret_cast<char *>( mem + 8 ) );
      void *q8 = b.push_bytes( 8, 8 );
      CHECK( q8 == mem + 16 );
      void *q16 = b.push_bytes( 16, 16 );
      CHECK( q16 == mem + 32 );
      void *q4 = b.push_bytes( 4, 4 );
      CHECK( q4 == mem + 48 );
      void *q64b = b.push_bytes( 1, 64 );
      CHECK( q64b == mem + 64 );
      CHECK( b.pos() == 64 - 8 + 1 );
    }

    TEST_CASE( "buffer_arena_full" ) {
      alignas( 16 ) unsigned char mem[256];
      buffer_arena                a( mem, 256 );
      CHECK( a.push_bytes( 200, 1 ) != nullptr );
      CHECK( a.try_push_bytes( 57, 1 ) == nullptr ); // 200 + 57 > 256
      CHECK( a.pos() == 200 );                       // a failed push changes nothing
      CHECK( a.try_push_bytes( 56, 1 ) != nullptr ); // exactly full
      CHECK( a.pos() == 256 );
      CHECK( a.try_push_bytes( 1, 1 ) == nullptr );
      const std::string msg = fail_message( [&]() { a.push_bytes( 32, 16 ); } );
      CHECK( msg == "styx: buffer_arena full: push of 32 bytes (align 16) at position 256 of 256" );
    }

    // The normal use: fill, reset, fill again, many times, over the same memory.
    TEST_CASE( "buffer_arena_reset_and_refill" ) {
      alignas( 16 ) unsigned char mem[4096];
      buffer_arena                a( mem, sizeof mem );
      for( int round = 0; round < 100; ++round ) {
        int *first = static_cast<int *>( a.push_bytes( sizeof( int ), alignof( int ) ) );
        CHECK( static_cast<void *>( first ) == static_cast<void *>( mem ) );
        *first = round;
        while( a.try_push_bytes( 100, 4 ) != nullptr ) {
        }
        CHECK( a.pos() > 4096 - 100 );
        CHECK( *first == round );
        a.reset();
        CHECK( a.pos() == 0 );
      }
    }

    TEST_CASE( "arena_zeroed_push" ) {
      unsigned char mem[128];
      std::memset( mem, 0xab, sizeof mem );
      buffer_arena   a( mem, sizeof mem );
      unsigned char *plain = static_cast<unsigned char *>( a.push_bytes( 16, 1 ) );
      CHECK( plain[0] == 0xab ); // a plain push leaves the bytes as they were
      unsigned char *z = static_cast<unsigned char *>( a.push_bytes_zeroed( 32, 1 ) );
      for( int i = 0; i < 32; ++i ) {
        CHECK( z[i] == 0 );
      }
#if !defined( STYX_MEM_ASAN ) // under ASan the byte past the push is poisoned: no reading it
      CHECK( z[32] == 0xab ); // and touches nothing past the push
#endif
      CHECK( a.try_push_bytes_zeroed( 1000, 1 ) == nullptr );
    }

    // A function that only pushes takes an arena_ref; any arena converts to one.
    inline int *push_ints( arena_ref r, int n ) {
      int *p = static_cast<int *>( r.push_bytes( sizeof( int ) * usize( n ), alignof( int ) ) );
      for( int i = 0; i < n; ++i ) {
        p[i] = i;
      }
      return p;
    }

    TEST_CASE( "arena_ref" ) {
      alignas( 16 ) unsigned char mem[256];
      buffer_arena                b( mem, sizeof mem );
      fixed_arena                 f( 4096 );
      int                        *pb = push_ints( b, 10 );
      int                        *pf = push_ints( f, 10 );
      CHECK( pb[9] == 9 );
      CHECK( pf[9] == 9 );
      CHECK( b.pos() == 40 );
      CHECK( f.pos() == 40 );
      arena_ref r = b;
      CHECK( r.pos() == 40 );
      CHECK( r.capacity() == 256 );
      CHECK( r.try_push_bytes( 1000, 1 ) == nullptr );
      CHECK( fail_message( [&]() { r.push_bytes( 1000, 1 ); } ).find( "styx: arena full" ) == 0 );
    }

    TEST_CASE( "fixed_arena_capacity" ) {
      fixed_arena a( 10000 ); // not a whole number of pages
      CHECK( a.capacity() == 10000 );
      unsigned char *p = static_cast<unsigned char *>( a.push_bytes( 10000, 1 ) );
      CHECK( aligned( p, 4096 ) ); // OS memory starts on a page
      p[0]    = 1;
      p[9999] = 2; // the last byte is usable
      CHECK( a.try_push_bytes( 1, 1 ) == nullptr );
      a.reset();
      CHECK( a.push_bytes( 10000, 1 ) == p );

      fixed_arena empty( 0 );
      CHECK( empty.capacity() == 0 );
      CHECK( empty.try_push_bytes( 1, 1 ) == nullptr );
    }

    // styx's types in an untyped arena: each push gets the type's alignment (64 for mat4), and
    // the tests' VECMATH_ALIGN_CHECK checks it again in the constructors.
    TEST_CASE( "fixed_arena_styx_types" ) {
      fixed_arena a( 4096 );
      a.push_bytes( 1, 1 );
      mat4 *m = new( a.push_bytes( sizeof( mat4 ), alignof( mat4 ) ) ) mat4;
      CHECK( aligned( m, 64 ) );
      *m       = mat4( 2.0 );
      vec3f *v = new( a.push_bytes( sizeof( vec3f ), alignof( vec3f ) ) ) vec3f( 1.0f, 2.0f, 3.0f );
      CHECK( aligned( v, 16 ) );
      CHECK( v->y == 2.0f );
    }

    // The typed pushes on an untyped arena: each object gets its type's alignment wherever the
    // position is, and is constructed in place.
    TEST_CASE( "untyped_arena_typed_pushes" ) {
      fixed_arena a( 4096 );
      a.push_bytes( 1, 1 );
      mat4 *m = a.push<mat4>();
      CHECK( aligned( m, 64 ) );
      mat4 *m2 = a.push( mat4( 2.0 ) ); // T deduced from the value
      CHECK( aligned( m2, 64 ) );
      CHECK( m2->_r[3].w == 2.0 );
      a.push_bytes( 3, 1 );
      vec3f *v = a.push_array<vec3f>( 10 );
      CHECK( aligned( v, 16 ) );
      CHECK( aligned( v + 9, 16 ) );
      double *d = a.push<double>( 1.5 );
      CHECK( aligned( d, alignof( double ) ) );
      CHECK( *d == 1.5 );

      // Zeroed pushes over dirty memory.
      a.reset();
      std::memset( a.push_bytes( 512, 1 ), 0xAB, 512 );
      a.reset();
      a.push_bytes( 1, 1 );
      int *z = a.push_array_zeroed<int>( 100 );
      CHECK( aligned( z, alignof( int ) ) );
      CHECK( z[0] == 0 );
      CHECK( z[99] == 0 );
      vec4f *zv = a.push_zeroed<vec4f>();
      CHECK( zv->x == 0.0f );
      CHECK( zv->w == 0.0f );

      // Full: the try_ forms return nullptr, the others report.
      fixed_arena tiny( 64 );
      CHECK( tiny.try_push<mat4f>() != nullptr ); // 64 bytes: fills it
      CHECK( tiny.try_push<mat4f>() == nullptr );
      CHECK( tiny.try_push( 1.0 ) == nullptr );
      CHECK( tiny.try_push_array<int>( 1 ) == nullptr );
      CHECK( tiny.try_push_zeroed<int>() == nullptr );
      CHECK( tiny.try_push_array_zeroed<int>( 1 ) == nullptr );
      CHECK( fail_message( [&]() { tiny.push<int>(); } ).find( "styx: fixed_arena full" ) == 0 );
    }

    // push_array( values, n ) copies n elements into the arena, aligned for their type: here
    // elements 50 to 149 of one arena's array into another arena, at an odd position.
    TEST_CASE( "untyped_arena_push_copies" ) {
      fixed_arena a( 8192 );
      fixed_arena b( 8192 );
      vec3f      *all = a.push_array<vec3f>( 200 );
      for( int i = 0; i < 200; ++i ) {
        all[i] = vec3f( float( i ), float( i ) + 0.5f, -float( i ) );
      }
      b.push_bytes( 1, 1 );
      vec3f *part = b.push_array( all + 50, 100 ); // T deduced from the pointer
      CHECK( aligned( part, 16 ) );
      bool same = true;
      for( int k = 0; k < 100; ++k ) {
        same = same && part[k].x == all[50 + k].x && part[k].y == all[50 + k].y &&
               part[k].z == all[50 + k].z;
      }
      CHECK( same );
      CHECK( part[0].x == 50.0f );
      CHECK( part[99].z == -149.0f );

      // Full: try_ returns nullptr and pushes nothing, the plain form reports.
      fixed_arena tiny( 64 );
      CHECK( tiny.try_push_array( all, 3 ) != nullptr ); // 48 bytes
      CHECK( tiny.try_push_array( all, 3 ) == nullptr );
      CHECK( tiny.pos() == 48 );
      CHECK(
        fail_message( [&]() { tiny.push_array( all, 3 ); } ).find( "styx: fixed_arena full" ) == 0
      );
    }

    // The same through a ref, and on the buffer and growing arenas.
    TEST_CASE( "untyped_arena_typed_pushes_other_kinds" ) {
      alignas( 64 ) unsigned char mem[1024 + 3];
      buffer_arena                b( mem + 3, 1024 );
      arena_ref                   r = b;
      vec3                       *v = r.push( vec3( 1.0, 2.0, 3.0 ) );
      CHECK( aligned( v, alignof( vec3 ) ) );
      CHECK( v->z == 3.0 );
      CHECK( aligned( b.push<mat4f>(), 64 ) );
      const int n[4] = { 1, 2, 3, 4 };
      CHECK( r.push_array( n, 4 )[3] == 4 );
      CHECK( r.try_push_array<mat4>( 100 ) == nullptr );
      CHECK( fail_message( [&]() { r.push_array<mat4>( 100 ); } ).find( "styx: arena full" ) == 0 );

      const usize   page = 4096;
      growing_arena g( 0, page, 64 * page );
      mat4         *p = g.push_array<mat4>( 3 * page / sizeof( mat4 ) ); // grows to 3 pages
      CHECK( aligned( p, 64 ) );
      CHECK( g.committed() >= 3 * page );
      quatf *q = g.push( quatf( 1.0f, 0.0f, 0.0f, 0.0f ) );
      CHECK( aligned( q, alignof( quatf ) ) );
    }

    // A move hands over the memory: pointers into it stay valid, the source is left empty.
    TEST_CASE( "fixed_arena_move" ) {
      fixed_arena a( 4096 );
      int        *p = static_cast<int *>( a.push_bytes( sizeof( int ), alignof( int ) ) );
      *p            = 42;
      fixed_arena b( std::move( a ) );
      CHECK( *p == 42 );
      CHECK( b.pos() == sizeof( int ) );
      CHECK( b.capacity() == 4096 );
      CHECK( a.capacity() == 0 );
      CHECK( a.try_push_bytes( 1, 1 ) == nullptr );
      CHECK(
        fail_message( [&]() { a.push_bytes( 1, 1 ); } ).find( "styx: fixed_arena full" ) == 0
      );

      // A ref kept across a move points at the emptied source: pushes through it fail loudly.
      fixed_arena c( 4096 );
      arena_ref   r = c;
      fixed_arena d( std::move( c ) );
      CHECK( r.try_push_bytes( 1, 1 ) == nullptr );
      CHECK( d.try_push_bytes( 1, 1 ) != nullptr );

      // Move assignment frees the target's old memory, then takes the source's.
      fixed_arena e( 8192 );
      void       *old = e.push_bytes( 1, 1 );
      e               = std::move( b );
      CHECK( e.capacity() == 4096 );
      CHECK( *p == 42 );
      CHECK( b.capacity() == 0 );
      CHECK( page_state( old ) == page::free );
    }

    TEST_CASE( "arena_release" ) {
      fixed_arena f( 4096 );
      void       *p = f.push_bytes( 1, 1 );
      f.release();
      CHECK( f.capacity() == 0 );
      CHECK( f.try_push_bytes( 1, 1 ) == nullptr );
      CHECK( page_state( p ) == page::free );
      f.release(); // releasing an empty arena does nothing

      unsigned char mem[64];
      buffer_arena  b( mem, sizeof mem );
      b.release();
      CHECK( b.capacity() == 0 );
      CHECK( b.try_push_bytes( 1, 1 ) == nullptr );

      buffer_arena c( mem, sizeof mem );
      buffer_arena d( std::move( c ) );
      CHECK( c.capacity() == 0 );
      CHECK( d.capacity() == 64 );
    }

    // The OS page size (4 KiB on x86-64, 16 KiB on Apple Silicon).

    // `initial` is committed at creation and used before any grow; then the arena commits a
    // step at a time.
    TEST_CASE( "growing_arena_initial_and_step" ) {
      REQUIRE( os::info().page_size == k_page );
      growing_arena a( 16 * k_page, 4 * k_page, 1024 * k_page );
      CHECK( a.capacity() == 1024 * k_page );
      CHECK( a.committed() == 16 * k_page );
      char *p = static_cast<char *>( a.push_bytes( 16 * k_page, 1 ) );
      CHECK( aligned( p, k_page ) );
      p[0]               = 1;
      p[16 * k_page - 1] = 2;
      CHECK( a.committed() == 16 * k_page ); // exactly initial: no grow yet
      CHECK( page_state( p + 16 * k_page ) == page::reserved );
      char *q = static_cast<char *>( a.push_bytes( 1, 1 ) );
      CHECK( q == p + 16 * k_page ); // the next byte: the memory never moves
      CHECK( a.committed() == 20 * k_page );
      CHECK( page_state( p + 20 * k_page - 1 ) == page::committed );
      CHECK( page_state( p + 20 * k_page ) == page::reserved );
      CHECK( p[0] == 1 );
      CHECK( p[16 * k_page - 1] == 2 );
    }

    // Many tiny pushes across many commit steps stay one contiguous block, and what was
    // written before a grow is still there after it.
    TEST_CASE( "growing_arena_pushes_across_steps" ) {
      growing_arena a( 0, k_page, 256 * k_page );
      CHECK( a.committed() == 0 );
      int *first           = static_cast<int *>( a.push_bytes( sizeof( int ), alignof( int ) ) );
      *first               = 0;
      const int n          = int( 40 * k_page / sizeof( int ) );
      bool      contiguous = true;
      for( int i = 1; i < n; ++i ) {
        int *p     = static_cast<int *>( a.push_bytes( sizeof( int ), alignof( int ) ) );
        contiguous = contiguous && p == first + i;
        *p         = i;
      }
      CHECK( contiguous );
      CHECK( a.committed() == 40 * k_page );
      bool same = true;
      for( int i = 0; i < n; ++i ) {
        same = same && first[i] == i;
      }
      CHECK( same );
    }

    // A push bigger than a step commits what it needs, rounded up to a page.
    TEST_CASE( "growing_arena_push_larger_than_step" ) {
      growing_arena a( k_page, k_page, 1024 * k_page );
      a.push_bytes( 100, 1 );
      unsigned char *p = static_cast<unsigned char *>( a.push_bytes( 10 * k_page, 1 ) );
      CHECK( a.committed() == 11 * k_page );
      std::memset( p, 1, 10 * k_page ); // every byte is usable
      CHECK( p[10 * k_page - 1] == 1 );
    }

    // A step that isn't a whole number of pages is rounded up to one, and so is initial.
    TEST_CASE( "growing_arena_step_rounds_to_pages" ) {
      growing_arena a( k_page + 100, k_page + 100, 64 * k_page );
      CHECK( a.committed() == 2 * k_page );
      a.push_bytes( 2 * k_page + 1, 1 );
      CHECK( a.committed() == 4 * k_page ); // one step: k_page + 100 rounded up to two pages
      a.push_bytes( 2 * k_page, 1 );
      CHECK( a.committed() == 6 * k_page );
    }

    // The arena stops at cap, not at the next page: cap need not be a whole number of pages.
    TEST_CASE( "growing_arena_cap" ) {
      growing_arena a( 0, k_page, 10000 );
      CHECK( a.capacity() == 10000 );
      CHECK( a.push_bytes( 9000, 1 ) != nullptr );
      CHECK( a.try_push_bytes( 1001, 1 ) == nullptr ); // 9000 + 1001 > 10000
      CHECK( a.pos() == 9000 );                        // a failed push changes nothing
      CHECK( a.try_push_bytes( 1000, 1 ) != nullptr ); // exactly full
      CHECK( a.committed() == 10000 );
      CHECK( a.try_push_bytes( 1, 1 ) == nullptr );
      const std::string msg = fail_message( [&]() { a.push_bytes( 32, 16 ); } );
      CHECK(
        msg == "styx: growing_arena full: push of 32 bytes (align 16) at position 10000 of 10000"
      );

      // initial rounds up past cap: everything is committed at creation.
      growing_arena b( 5000, k_page, 6000 );
      CHECK( b.committed() == 6000 );
      CHECK( b.try_push_bytes( 6000, 1 ) != nullptr );
      CHECK( b.try_push_bytes( 1, 1 ) == nullptr );

      // A large reserve costs address space only.
      growing_arena c( 0, 16 * k_page, usize( 1 ) << 30 );
      CHECK( c.capacity() == usize( 1 ) << 30 );
      CHECK( c.committed() == 0 );
      CHECK( c.push_bytes( 100, 1 ) != nullptr );
      CHECK( c.committed() == 16 * k_page );
    }

    TEST_CASE( "growing_arena_bad_sizes" ) {
      const std::string bad_msg = "styx: growing_arena: bad sizes: initial " +
                                  std::to_string( 2 * k_page ) + ", step " +
                                  std::to_string( k_page ) + ", cap " + std::to_string( k_page );
      CHECK(
        fail_message( []() { growing_arena a( 2 * k_page, k_page, k_page ); } ).find( bad_msg ) == 0
      );
      CHECK(
        fail_message(
          []() { growing_arena a( k_page, 0, 2 * k_page ); }
        ).find( "styx: growing_arena: bad sizes" ) == 0
      );
      // step 0 is fine when there is nothing to grow into, and so is an empty arena.
      CHECK( fail_message( []() { growing_arena a( k_page, 0, k_page ); } ) == "" );
      growing_arena empty( 0, 0, 0 );
      CHECK( empty.capacity() == 0 );
      CHECK( empty.try_push_bytes( 1, 1 ) == nullptr );
    }

    // reset keeps the commits, so a refill makes no OS calls.
    TEST_CASE( "growing_arena_reset_keeps_commits" ) {
      growing_arena a( k_page, k_page, 64 * k_page );
      void         *p = a.push_bytes( 10 * k_page, 1 );
      CHECK( a.committed() == 10 * k_page );
      a.reset();
      CHECK( a.pos() == 0 );
      CHECK( a.committed() == 10 * k_page );
      CHECK( a.push_bytes( 10 * k_page, 1 ) == p );
      CHECK( a.committed() == 10 * k_page );
    }

    // reset_and_decommit gives the pages above initial back; the initial pages and their
    // contents stay, and the pages above come back zeroed when the arena grows again.
    TEST_CASE( "growing_arena_reset_and_decommit" ) {
      growing_arena  a( 2 * k_page, k_page, 64 * k_page );
      unsigned char *p = static_cast<unsigned char *>( a.push_bytes( 20 * k_page, 1 ) );
      std::memset( p, 0xab, 20 * k_page );
      CHECK( a.committed() == 20 * k_page );
      a.reset_and_decommit();
      CHECK( a.pos() == 0 );
      CHECK( a.committed() == 2 * k_page );
      CHECK( page_state( p + 2 * k_page - 1 ) == page::committed );
      CHECK( page_state( p + 2 * k_page ) == page::reserved );
#if defined( STYX_MEM_ASAN ) // no poison left behind for whoever gets the address next
      CHECK( __asan_region_is_poisoned( p + 2 * k_page, 18 * k_page ) == nullptr );
#endif
#if !defined( _WIN32 )
      CHECK( resident_pages( p + 2 * k_page, 18 * k_page ) == 0 );
#endif
      unsigned char *q = static_cast<unsigned char *>( a.push_bytes( 20 * k_page, 1 ) );
      CHECK( q == p );
#if defined( STYX_MEM_POISON ) && !defined( STYX_MEM_ASAN )
      CHECK( q[0] == 0xDD ); // the reset filled what it freed
#else
      CHECK( q[0] == 0xab ); // the initial pages keep their contents
#endif
      CHECK( q[2 * k_page] == 0 ); // the pages above come back zeroed
      CHECK( q[20 * k_page - 1] == 0 );
      a.reset_and_decommit();
      a.reset_and_decommit(); // nothing above initial: does nothing
      CHECK( a.committed() == 2 * k_page );
    }

    // A function given an arena_ref grows the arena behind it.
    TEST_CASE( "growing_arena_ref" ) {
      growing_arena a( 0, k_page, 64 * k_page );
      const int     count = int( 3 * k_page / sizeof( int ) ) - 10; // just under three pages
      int          *p     = push_ints( a, count );
      CHECK( p[count - 1] == count - 1 );
      CHECK( a.committed() == 3 * k_page );
      arena_ref r = a;
      CHECK( r.capacity() == 64 * k_page );
    }

    TEST_CASE( "growing_arena_move_and_release" ) {
      growing_arena a( k_page, k_page, 64 * k_page );
      int          *p = static_cast<int *>( a.push_bytes( sizeof( int ), alignof( int ) ) );
      *p              = 42;
      growing_arena b( std::move( a ) );
      CHECK( *p == 42 );
      CHECK( b.pos() == sizeof( int ) );
      CHECK( a.capacity() == 0 );
      CHECK( a.committed() == 0 );
      CHECK( a.try_push_bytes( 1, 1 ) == nullptr );
      CHECK( b.push_bytes( 4 * k_page, 1 ) != nullptr ); // the moved-to arena still grows

      // Move assignment frees the target's old memory, then takes the source's.
      growing_arena e( k_page, k_page, 8 * k_page );
      void         *old = e.push_bytes( 1, 1 );
      e                 = std::move( b );
      CHECK( e.capacity() == 64 * k_page );
      CHECK( *p == 42 );
      CHECK( page_state( old ) == page::free );
      e.release();
      CHECK( e.capacity() == 0 );
      CHECK( e.try_push_bytes( 1, 1 ) == nullptr );
      CHECK( page_state( p ) == page::free );
      e.release(); // releasing an empty arena does nothing
    }

    // The last push grows and shrinks in place; any other block, or one that wouldn't fit, is
    // left as it was.
    TEST_CASE( "arena_resize_last" ) {
      alignas( 16 ) unsigned char mem[256];
      buffer_arena                b( mem, sizeof mem );
      arena_ref                   r = b;
      char                       *p = static_cast<char *>( r.push_bytes( 10, 1 ) );
      std::memset( p, 7, 10 );
      CHECK( r.resize_last( p, 10, 100 ) );
      CHECK( r.pos() == 100 );
      CHECK( p[9] == 7 ); // the bytes stay where they were
      p[99] = 1;
      CHECK( !r.resize_last( p, 100, 300 ) ); // past the buffer: nothing changes
      CHECK( r.pos() == 100 );
      CHECK( r.resize_last( p, 100, 256 ) ); // exactly to the end
      CHECK( r.resize_last( p, 256, 20 ) );  // shrinking gives the rest back
      CHECK( r.pos() == 20 );
      char *q = static_cast<char *>( r.push_bytes( 8, 1 ) );
      CHECK( q == p + 20 );
      CHECK( !r.resize_last( p, 20, 40 ) ); // p is no longer last
      CHECK( !r.resize_last( p, 10, 40 ) ); // nor with a wrong size
      CHECK( r.pos() == 28 );
      CHECK( r.resize_last( q, 8, 16 ) );
      CHECK( r.pos() == 36 );
      int other = 0;
      CHECK( !r.resize_last( &other, sizeof other, 64 ) ); // not in the arena
      CHECK( r.resize_last( q, 16, 0 ) );                  // down to nothing
      CHECK( r.pos() == 20 );
      CHECK( r.high_water() == 256 ); // the peak is kept
    }

    // On a growing arena the last push grows past the committed end, never past cap.
    TEST_CASE( "growing_arena_resize_last" ) {
      growing_arena a( k_page, k_page, 16 * k_page );
      arena_ref     r = a;
      char         *p = static_cast<char *>( r.push_bytes( 100, 16 ) );
      p[0]            = 3;
      CHECK( r.resize_last( p, 100, 5 * k_page + 1 ) );
      CHECK( a.committed() == 6 * k_page );
      p[5 * k_page] = 4;
      CHECK( p[0] == 3 );
      CHECK( !r.resize_last( p, 5 * k_page + 1, 16 * k_page + 1 ) );
      CHECK( a.pos() == 5 * k_page + 1 );
      CHECK( r.resize_last( p, 5 * k_page + 1, 16 * k_page ) );
      CHECK( a.committed() == 16 * k_page );

      fixed_arena f( k_page );
      arena_ref   rf = f;
      void       *pf = rf.push_bytes( 100, 1 );
      CHECK( rf.resize_last( pf, 100, k_page ) );
      CHECK( !rf.resize_last( pf, k_page, k_page + 1 ) );
    }

    // Every reset and release counts; pushes and resize_last don't.
    TEST_CASE( "arena_reset_count" ) {
      growing_arena a( k_page, k_page, 16 * k_page );
      arena_ref     r = a;
      CHECK( r.reset_count() == 0 );
      void *p = r.push_bytes( 64, 1 );
      CHECK( r.resize_last( p, 64, 32 ) );
      CHECK( r.reset_count() == 0 );
      a.reset();
      CHECK( r.reset_count() == 1 );
      a.reset_and_decommit();
      CHECK( r.reset_count() == 2 );
      a.release();
      CHECK( r.reset_count() == 3 );

      alignas( 16 ) unsigned char mem[64];
      buffer_arena                b( mem, sizeof mem );
      fixed_arena                 f( k_page );
      b.reset();
      f.reset();
      f.reset();
      CHECK( arena_ref( b ).reset_count() == 1 );
      CHECK( arena_ref( f ).reset_count() == 2 );
    }

    // pop rewinds the position by bytes, keeps the memory and isn't counted as a reset.
    TEST_CASE( "arena_pop" ) {
      growing_arena a( k_page, k_page, 64 * k_page );
      arena_ref     r    = a;
      char         *keep = static_cast<char *>( a.push_bytes( 100, 1 ) );
      char         *temp = static_cast<char *>( r.push_bytes( 10 * k_page, 1 ) );
      CHECK( a.committed() == 11 * k_page );
      CHECK( r.pop( 10 * k_page ) ); // a function rewinding its own scratch pushes through a ref
      CHECK( a.pos() == 100 );
      CHECK( a.committed() == 11 * k_page ); // the pages stay committed
      CHECK( a.high_water() == 100 + 10 * k_page );
      CHECK( r.reset_count() == 0 );
      CHECK( static_cast<char *>( a.push_bytes( 10, 1 ) ) == temp ); // reused
      CHECK( a.pop( 10 ) );
      CHECK( a.pop( 0 ) );
      CHECK( a.pos() == 100 );
      keep[99] = 1;
      CHECK( !a.pop( 101 ) ); // fewer bytes in use: nothing changes
      CHECK( a.pos() == 100 );
      CHECK( !r.pop( 200 ) );

      fixed_arena f( k_page );
      f.push_bytes( 64, 1 );
      CHECK( f.pop( 64 ) );
      CHECK( f.pos() == 0 );
      CHECK( !f.pop( 1 ) );
      alignas( 16 ) unsigned char mem[64];
      buffer_arena                b( mem, sizeof mem );
      b.push_bytes( 48, 1 );
      CHECK( b.pop( 16 ) );
      CHECK( b.pos() == 32 );
      CHECK( b.push_bytes( 32, 1 ) == mem + 32 );
    }

    // An address the OS just handed out and took back, so free for a placed arena.
    inline char *free_address( usize bytes ) {
      void *p = os::reserve( bytes );
      REQUIRE( p != nullptr );
      os::release( p, bytes );
      return static_cast<char *>( p );
    }

    // A fixed arena at an address starts there; a second one at the same address is refused,
    // by try_place as placed false and by the constructor as a failure, and the first arena's
    // memory is untouched.
    TEST_CASE( "fixed_arena_place_at" ) {
      const usize bytes   = 1 << 20;
      char *const address = free_address( bytes );
      fixed_arena a( place_at{ address }, bytes );
      CHECK( a.capacity() == bytes );
      char *first = static_cast<char *>( a.push_bytes( 16, 1 ) );
      CHECK( first == address );
      std::memset( first, 0x5a, 16 );

      placed_fixed_arena second = fixed_arena::try_place( place_at{ address }, bytes );
      CHECK( !second.placed );
      CHECK( second.arena.capacity() == 0 );
      CHECK( second.arena.try_push_bytes( 1, 1 ) == nullptr );
      CHECK(
        fail_message(
          [address]() { fixed_arena b( place_at{ address }, 4096 ); }
        ).find( "styx: fixed_arena: the OS refused" ) == 0
      );
      CHECK( first[15] == 0x5a );

      a.release();
      CHECK( page_state( address ) == page::free );
      placed_fixed_arena again = fixed_arena::try_place( place_at{ address }, bytes );
      CHECK( again.placed );
      CHECK( again.arena.push_bytes( 1, 1 ) == address );
    }

    // A growing arena at an address grows in place from there; a misaligned address or one in
    // use is refused.
    TEST_CASE( "growing_arena_place_at" ) {
      const usize   cap     = 16 * k_page;
      char *const   address = free_address( cap );
      growing_arena a( place_at{ address }, k_page, k_page, cap );
      CHECK( a.committed() == k_page );
      char *p = static_cast<char *>( a.push_bytes( 3 * k_page, 1 ) );
      CHECK( p == address );
      CHECK( a.committed() >= 3 * k_page );
      p[3 * k_page - 1] = 7;

      CHECK( !growing_arena::try_place( place_at{ address }, k_page, k_page, cap ).placed );
      CHECK(
        !growing_arena::try_place( place_at{ address + cap + 1 }, k_page, k_page, k_page ).placed
      );
      CHECK( p[3 * k_page - 1] == 7 );

      placed_growing_arena empty = growing_arena::try_place( place_at{ address }, 0, 0, 0 );
      CHECK( empty.placed ); // nothing to place
      CHECK( empty.arena.capacity() == 0 );
    }

    // The typed arenas at an address start there too.
    TEST_CASE( "typed_arenas_place_at" ) {
      const usize bytes   = 1 << 20;
      char *const address = free_address( bytes );
      {
        typed_fixed_arena<vec3> a( place_at{ address }, 100 );
        CHECK( reinterpret_cast<char *>( a.data() ) == address );
        CHECK( a.capacity() == 100 );
        a.push( vec3( 1, 2, 3 ) );
        CHECK( a[0].z == 3 );
      }
      {
        typed_growing_arena<uint64> g( place_at{ address }, 16, 512, 4096 );
        CHECK( reinterpret_cast<char *>( g.push_array( 1000 ) ) == address );
      }
      CHECK( page_state( address ) == page::free );
    }

    // Arenas side by side share no cache line, or one thread's pushes would slow another's: in an
    // array and in a region. What a push and a pop use lies in one line.
    TEST_CASE( "arenas_on_lines_of_their_own" ) {
      CHECK( sizeof( arena_state ) % 64 == 0 );
      CHECK( alignof( fixed_arena ) == 64 );
      CHECK( alignof( growing_arena ) == 64 );
      CHECK( offsetof( arena_state, data ) < 64 );
      CHECK( offsetof( arena_state, pos ) < 64 );
      CHECK( offsetof( arena_state, end ) < 64 );
      CHECK( offsetof( arena_state, data_align ) < 64 );
      CHECK( offsetof( arena_state, high ) < 64 );

      const usize bytes = 1 << 20;
      region      r( place_at{ free_address( bytes ) }, bytes, 3 );
      CHECK(
        reinterpret_cast<uintptr>(
          mem::helpers::region_states( reinterpret_cast<region_header *>( r.base() ) )
        ) %
          64 ==
        0
      );
    }
  } // namespace arena_test
} // namespace styx
