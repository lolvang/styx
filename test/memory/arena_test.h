#pragma once
#include <cstring>
#include <new>
#include <type_traits>
#include <utility>

#include "os_memory_test.h" // page_state, for checks that memory went back to the OS

namespace styx {
  namespace arena_test {
    using namespace styx::mem;

    inline bool aligned( const void *p, std::size_t align ) {
      return reinterpret_cast<std::uintptr_t>( p ) % align == 0;
    }

    // The failure message a push on a full arena reports, or "" when it doesn't fail.
    template <class F> std::string fail_message( F push ) {
      try {
        push();
      } catch( const styx_test_mem_fail &e ) {
        return e.msg;
      }
      return "";
    }

    TEST_CASE( "arena_not_copyable" ) {
      CHECK( !std::is_copy_constructible<buffer_arena>::value );
      CHECK( !std::is_copy_assignable<buffer_arena>::value );
      CHECK( !std::is_copy_constructible<fixed_arena>::value );
      CHECK( !std::is_copy_assignable<fixed_arena>::value );
      CHECK( std::is_nothrow_move_constructible<buffer_arena>::value );
      CHECK( std::is_nothrow_move_constructible<fixed_arena>::value );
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
      CHECK( a.pos() == std::size_t( static_cast<char *>( p64 ) - p1 ) + 8 );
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
      CHECK( z[32] == 0xab ); // and touches nothing past the push
      CHECK( a.try_push_bytes_zeroed( 1000, 1 ) == nullptr );
    }

    // A function that only pushes takes an arena_ref; any arena converts to one.
    inline int *push_ints( arena_ref r, int n ) {
      int *p =
        static_cast<int *>( r.push_bytes( sizeof( int ) * std::size_t( n ), alignof( int ) ) );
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
#if defined( _WIN32 )
      CHECK( os_memory_test::page_state( old ) == MEM_FREE );
#else
      (void)old;
#endif
    }

    TEST_CASE( "arena_release" ) {
      fixed_arena f( 4096 );
      void       *p = f.push_bytes( 1, 1 );
      f.release();
      CHECK( f.capacity() == 0 );
      CHECK( f.try_push_bytes( 1, 1 ) == nullptr );
#if defined( _WIN32 )
      CHECK( os_memory_test::page_state( p ) == MEM_FREE );
#else
      (void)p;
#endif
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
  } // namespace arena_test
} // namespace styx
