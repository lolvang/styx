#pragma once
#include <cstring>
#include <utility>

#include "arena_test.h" // fail_message, k_page

// The opt-in debug checks: STYX_MEM_CHECK (always on in the tests) and STYX_MEM_POISON (on with
// -Dmem-poison; under ASan with MSVC's -Dasan). The poison tests check what the build does:
// poison under ASan, the 0xDD fill without it, and nothing without STYX_MEM_POISON.

namespace styx {
  namespace poison_test {
    using namespace styx::mem;
    using arena_test::fail_message;
    using arena_test::k_page;

    // Whether ASan reports an access to p (false when the build has no ASan poisoning).
    inline bool poisoned( const void *p ) {
#if defined( STYX_MEM_ASAN )
      return __asan_address_is_poisoned( p ) != 0;
#else
      (void)p;
      return false;
#endif
    }

    TEST_CASE( "mem_check_index" ) {
      typed_fixed_arena<int> a( 10 );
      a.push( 1 );
      a.push( 2 );
      a.push( 3 );
      CHECK( a[2] == 3 );
      CHECK( fail_message( [&]() {
               (void)a[3];
             } ) == "styx: typed_fixed_arena: index 3 out of range (count 3)" );
      const typed_fixed_arena<int> &c = a;
      CHECK( fail_message( [&]() {
               (void)c[10];
             } ) == "styx: typed_fixed_arena: index 10 out of range (count 3)" );
      typed_arena_ref<int> r = a;
      CHECK( r[0] == 1 );
      CHECK( fail_message( [&]() {
               (void)r[5];
             } ) == "styx: typed arena: index 5 out of range (count 3)" );
      a.reset();
      CHECK(
        fail_message( [&]() { (void)a[0]; } ).find( "index 0 out of range (count 0)" ) !=
        std::string::npos
      );

      int                     mem[4];
      typed_buffer_arena<int> b( mem, 4 );
      b.push_array( 4 );
      CHECK(
        fail_message( [&]() { (void)b[4]; } ).find( "styx: typed_buffer_arena: index 4" ) == 0
      );
      typed_growing_arena<int> g( 0, 1024, 1 << 20 );
      g.push( 7 );
      CHECK( g[0] == 7 );
      CHECK(
        fail_message( [&]() { (void)g[1]; } ).find( "styx: typed_growing_arena: index 1" ) == 0
      );
    }

    // The normal use: reset and refill many times, reading and writing everything pushed. With
    // poisoning on, nothing here may be reported; under ASan, everything at and above the
    // position is poisoned at every point.
    TEST_CASE( "mem_poison_refill" ) {
      growing_arena a( k_page, k_page, 64 * k_page );
      for( int round = 0; round < 50; ++round ) {
        unsigned char *last = nullptr;
        std::size_t    size = 0;
        for( int i = 0; i < 40; ++i ) {
          size = std::size_t( 100 + 37 * i );
          last = static_cast<unsigned char *>( a.push_bytes( size, 8 ) );
          std::memset( last, round, size );
        }
        CHECK( a.committed() > k_page ); // it grew past initial, which poisons the new pages
        CHECK( last[0] == ( round & 0xff ) );
        CHECK( last[size - 1] == ( round & 0xff ) );
        CHECK( !poisoned( last ) );
        CHECK( !poisoned( last + size - 1 ) );
#if defined( STYX_MEM_ASAN )
        CHECK( poisoned( last + size ) ); // one byte past the last push, in grown pages
#endif
        a.reset();
#if defined( STYX_MEM_ASAN )
        CHECK( poisoned( last ) ); // a pointer kept from before the reset: above the position
#endif
      }
    }

    // What a reset does to the memory it frees, per build.
    TEST_CASE( "mem_poison_reset" ) {
      fixed_arena    a( 4096 );
      unsigned char *p = static_cast<unsigned char *>( a.push_bytes( 64, 1 ) );
      std::memset( p, 0xab, 64 );
      a.reset();
#if defined( STYX_MEM_ASAN )
      CHECK( poisoned( p ) );
      CHECK( poisoned( p + 63 ) );
#elif defined( STYX_MEM_POISON )
      bool filled = true;
      for( int i = 0; i < 64; ++i ) {
        filled = filled && p[i] == mem::helpers::poison_fill;
      }
      CHECK( filled ); // a stale read shows garbage
#else
      CHECK( p[0] == 0xab ); // a reset touches no memory
      CHECK( p[63] == 0xab );
#endif
      unsigned char *q = static_cast<unsigned char *>( a.push_bytes( 64, 1 ) );
      CHECK( q == p );
      CHECK( !poisoned( q ) ); // pushed again: in use
      q[63] = 1;
    }

    // pop poisons what it ends, as a reset does, and leaves what stays below untouched.
    TEST_CASE( "mem_poison_pop" ) {
      fixed_arena    a( 4096 );
      unsigned char *keep = static_cast<unsigned char *>( a.push_bytes( 32, 1 ) );
      unsigned char *p    = static_cast<unsigned char *>( a.push_bytes( 64, 1 ) );
      std::memset( keep, 0x11, 32 );
      std::memset( p, 0xab, 64 );
      a.pop( 64 );
      CHECK( !poisoned( keep + 31 ) );
      CHECK( keep[31] == 0x11 );
#if defined( STYX_MEM_ASAN )
      CHECK( poisoned( p ) );
      CHECK( poisoned( p + 63 ) );
#elif defined( STYX_MEM_POISON )
      CHECK( p[0] == mem::helpers::poison_fill );
      CHECK( p[63] == mem::helpers::poison_fill );
#else
      CHECK( p[0] == 0xab ); // a pop touches no memory
#endif
      CHECK( static_cast<unsigned char *>( a.push_bytes( 64, 1 ) ) == p );
      CHECK( !poisoned( p ) );
    }

    // A buffer arena gives its buffer back unpoisoned: on destruction, release and move
    // assignment, so the caller's memory (here the stack) is usable again.
    TEST_CASE( "mem_poison_buffer_returned" ) {
      alignas( 16 ) unsigned char mem[256];
      {
        buffer_arena b( mem, sizeof mem );
        b.push_bytes( 16, 1 );
#if defined( STYX_MEM_ASAN )
        CHECK( !poisoned( mem ) );
        CHECK( poisoned( mem + 16 ) );
#endif
      }
      CHECK( !poisoned( mem + 16 ) );
      mem[200] = 1;

      buffer_arena c( mem, sizeof mem );
      c.release();
      CHECK( !poisoned( mem + 100 ) );

      alignas( 16 ) unsigned char other[64];
      buffer_arena                d( mem, sizeof mem );
      buffer_arena                e( other, sizeof other );
      d = std::move( e ); // d lets go of mem
      CHECK( !poisoned( mem + 100 ) );
#if defined( STYX_MEM_ASAN )
      CHECK( poisoned( other ) ); // d now holds other, nothing pushed yet
#endif

      int mem_int[8];
      {
        typed_buffer_arena<int> t( mem_int, 8 );
        t.push( 1 );
      }
      CHECK( !poisoned( mem_int + 5 ) );
      mem_int[5] = 5;
    }

    // What resize_last hands out is usable, and what a shrink gives back is poisoned as a reset
    // would.
    TEST_CASE( "mem_poison_resize_last" ) {
      growing_arena     a( k_page, k_page, 16 * k_page );
      arena_ref         r = a;
      unsigned char    *p = static_cast<unsigned char *>( r.push_bytes( 64, 1 ) );
      const std::size_t n = 3 * k_page - 100; // ends inside a committed page
      CHECK( r.resize_last( p, 64, n ) );     // grows into new pages
      CHECK( !poisoned( p + n - 1 ) );
      std::memset( p, 1, n );
#if defined( STYX_MEM_ASAN )
      CHECK( poisoned( p + n ) );
#endif
      CHECK( r.resize_last( p, n, 32 ) );
#if defined( STYX_MEM_ASAN )
      CHECK( poisoned( p + 32 ) );
#elif defined( STYX_MEM_POISON )
      CHECK( p[32] == mem::helpers::poison_fill );
#endif
      CHECK( !poisoned( p + 31 ) );
      CHECK( p[31] == 1 );
    }
  } // namespace poison_test
} // namespace styx
