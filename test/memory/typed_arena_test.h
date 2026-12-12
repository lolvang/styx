#pragma once
#include <cstring>
#include <type_traits>
#include <utility>

#include "arena_test.h" // aligned, fail_message, k_page; page_state through os/memory_test.h

namespace styx {
  namespace typed_arena_test {
    using namespace styx::mem;
    using namespace styx::os_test; // page_state, test-only
    using arena_test::aligned;
    using arena_test::fail_message;
    using arena_test::k_page;

    struct item {
      int    id;
      double value;
    };

    struct alignas( 256 ) wide {
      unsigned char bytes[256];
    };

    // Aligned above the page size (and above the reserve granularity on Linux, where it is a
    // page), so the data starts inside the reservation.
    struct alignas( 8192 ) huge {
      unsigned char bytes[8192];
    };

    TEST_CASE( "typed_arena_not_copyable" ) {
      CHECK( !std::is_copy_constructible<typed_buffer_arena<int>>::value );
      CHECK( !std::is_copy_constructible<typed_fixed_arena<int>>::value );
      CHECK( !std::is_copy_constructible<typed_growing_arena<int>>::value );
      CHECK( !std::is_copy_assignable<typed_buffer_arena<int>>::value );
      CHECK( !std::is_copy_assignable<typed_fixed_arena<int>>::value );
      CHECK( !std::is_copy_assignable<typed_growing_arena<int>>::value );
      CHECK( std::is_nothrow_move_constructible<typed_buffer_arena<int>>::value );
      CHECK( std::is_nothrow_move_constructible<typed_fixed_arena<int>>::value );
      CHECK( std::is_nothrow_move_constructible<typed_growing_arena<int>>::value );
    }

    // count, indexing and iteration see one array: data()[0 .. count()).
    TEST_CASE( "typed_arena_count_index_iterate" ) {
      typed_fixed_arena<item> a( 100 );
      CHECK( a.count() == 0 );
      CHECK( a.begin() == a.end() );
      item *first = a.push( item{ 0, 0.0 } );
      CHECK( first == a.data() );
      for( int i = 1; i < 10; ++i ) {
        item *p = a.push();
        CHECK( p == first + i );
        p->id    = i;
        p->value = i * 0.5;
      }
      item *more = a.push_array( 5 );
      CHECK( more == first + 10 );
      for( int i = 0; i < 5; ++i ) {
        more[i] = item{ 10 + i, ( 10 + i ) * 0.5 };
      }
      CHECK( a.count() == 15 );
      CHECK( a[14].id == 14 );
      int n = 0;
      for( const item &it : a ) {
        CHECK( it.id == n );
        CHECK( it.value == n * 0.5 );
        ++n;
      }
      CHECK( n == 15 );
      const typed_fixed_arena<item> &c = a;
      CHECK( c[3].id == 3 );
      CHECK( c.end() - c.begin() == 15 );
    }

    // A typed_fixed_arena( n ) holds exactly n, whatever the page rounding.
    TEST_CASE( "typed_fixed_arena_holds_exactly_n" ) {
      typed_fixed_arena<item> a( 1000 ); // 16000 bytes: not a whole number of pages
      CHECK( a.capacity() == 1000 );
      CHECK( a.try_push_array( 1000 ) != nullptr );
      CHECK( a.count() == 1000 );
      CHECK( a.try_push() == nullptr );
      CHECK( a.count() == 1000 ); // a failed push changes nothing
      const std::string msg = fail_message( [&]() { a.push(); } );
      CHECK(
        msg == "styx: typed_fixed_arena full: push of 16 bytes (align 8) at position 16000 of 16000"
      );
      a.reset();
      CHECK( a.count() == 0 );
      CHECK( a.try_push_array( 1001 ) == nullptr );
    }

    TEST_CASE( "typed_buffer_arena_holds_exactly_n" ) {
      int                     mem[50];
      typed_buffer_arena<int> a( mem, 50 );
      CHECK( a.capacity() == 50 );
      CHECK( a.data() == mem );
      for( int i = 0; i < 50; ++i ) {
        CHECK( a.try_push( i ) != nullptr );
      }
      CHECK( a.try_push( 50 ) == nullptr );
      CHECK( mem[49] == 49 );
      a.reset();
      CHECK( a.count() == 0 );
      CHECK( a.push( 7 ) == mem );
    }

    // Over-aligned types land aligned: every element, in every kind of arena.
    TEST_CASE( "typed_arena_over_aligned" ) {
      typed_fixed_arena<wide> f( 10 );
      for( int i = 0; i < 10; ++i ) {
        CHECK( aligned( f.push(), 256 ) );
      }
      typed_growing_arena<wide> g( 1, 1, 100 );
      for( int i = 0; i < 100; ++i ) {
        CHECK( aligned( g.push(), 256 ) );
      }

      typed_fixed_arena<huge> hf( 3 );
      CHECK( aligned( hf.data(), 8192 ) );
      CHECK( aligned( hf.push_array( 3 ) + 2, 8192 ) );
      hf.data()[2].bytes[8191] = 1; // the last byte is usable
      typed_growing_arena<huge> hg( 0, 1, 20 );
      for( int i = 0; i < 20; ++i ) {
        CHECK( aligned( hg.push(), 8192 ) );
      }
      CHECK( hg.try_push() == nullptr );
    }

    // An alignment above the reserve granularity (64 KiB on Windows, a page on Linux) starts the
    // data inside the reservation; release gives back the whole reservation from its start.
    TEST_CASE( "typed_arena_alignment_above_reserve_granularity" ) {
      const std::size_t align = std::size_t( 1 ) << 17; // 128 KiB
      REQUIRE( align > os::info().reserve_granularity );
      arena_state s = mem::helpers::make_fixed( 3 * k_page, align, "test" );
      CHECK( aligned( s.data, align ) );
      CHECK( s.cap == 3 * k_page );
      char *base = s.data - s.lead;
      CHECK( page_state( s.data ) == page::committed );
      CHECK( page_state( s.data + 3 * k_page ) == page::reserved );
      static_cast<char *>( mem::helpers::push( s, 3 * k_page, 1, "test" ) )[3 * k_page - 1] = 1;
      mem::helpers::release( s );
      CHECK( page_state( base ) == page::free );

      arena_state g = mem::helpers::make_growing( k_page, k_page, 64 * k_page, align, "test" );
      CHECK( aligned( g.data, align ) );
      CHECK( mem::helpers::push( g, 10 * k_page, 1, "test" ) == g.data );
      CHECK( g.end == 10 * k_page );
      base = g.data - g.lead;
      mem::helpers::release( g );
      CHECK( page_state( base ) == page::free );
    }

    // Zeroed pushes return zeroed memory even over memory dirtied before a reset.
    TEST_CASE( "typed_arena_zeroed_after_dirty_reset" ) {
      typed_fixed_arena<item> a( 64 );
      item                   *p = a.push_array( 64 );
      std::memset( static_cast<void *>( p ), 0xab, 64 * sizeof( item ) );
      a.reset();
      item *z = a.push_zeroed();
      CHECK( z->id == 0 );
      CHECK( z->value == 0.0 );
      item *za = a.push_array_zeroed( 10 );
      for( int i = 0; i < 10; ++i ) {
        CHECK( za[i].id == 0 );
      }
#if !defined( STYX_MEM_ASAN )  // under ASan the element past the push is poisoned
      CHECK( za[10].id != 0 ); // past the push: still dirty (0xab, or 0xDD under the fill)
#endif
      CHECK( a.try_push_zeroed() != nullptr );
      CHECK( a.try_push_array_zeroed( 52 ) != nullptr );
      CHECK( a.try_push_array_zeroed( 1 ) == nullptr );
    }

    // The array stays contiguous across commit steps, and sizes are in elements.
    TEST_CASE( "typed_growing_arena_contiguous_across_steps" ) {
      typed_growing_arena<item> a( 100, 100, 100000 ); // 1600 bytes: one page, 256 items
      CHECK( a.capacity() == 100000 );
      CHECK( a.committed() == k_page / sizeof( item ) );
      item *first      = a.data();
      bool  contiguous = true;
      for( int i = 0; i < 10000; ++i ) {
        item *p    = a.push( item{ i, 0.0 } );
        contiguous = contiguous && p == first + i;
      }
      CHECK( contiguous );
      CHECK( a.count() == 10000 );
      CHECK( a.committed() >= 10000 );
      bool same = true;
      for( int i = 0; i < 10000; ++i ) {
        same = same && a[std::size_t( i )].id == i;
      }
      CHECK( same );
      a.reset_and_decommit();
      CHECK( a.count() == 0 );
      CHECK( a.committed() == k_page / sizeof( item ) );
    }

    // An element size that doesn't divide the page: pushes straddle each committed end, so the
    // fast path's fit check must send them to the slow path, which grows and places them right
    // after the last element (the typed pushes skip the alignment step).
    struct rgb {
      unsigned char r, g, b;
    };

    TEST_CASE( "typed_growing_arena_odd_size_across_steps" ) {
      static_assert( sizeof( rgb ) == 3, "rgb has no padding" );
      typed_growing_arena<rgb> a( 1, 1, 100000 ); // a page at a time
      rgb                     *first      = a.data();
      bool                     contiguous = true;
      for( int i = 0; i < 9000; ++i ) {
        rgb *p     = i % 3 == 0 ? a.push_array( 2 ) : a.push( rgb{ 1, 2, 3 } );
        contiguous = contiguous && p == first + ( a.count() - ( i % 3 == 0 ? 2 : 1 ) );
      }
      CHECK( contiguous );
      CHECK( a.count() == 12000 );
      CHECK( a.committed() >= 12000 );
      CHECK( a.committed() * sizeof( rgb ) < 12000 * sizeof( rgb ) + k_page ); // a page at a time
      CHECK( a[11999].b == 3 );
    }

    // A subfunction pushes through a typed_arena_ref and sees the same count as the arena.
    inline void push_squares( typed_arena_ref<int> out, int n ) {
      for( int i = 0; i < n; ++i ) {
        out.push( i * i );
      }
    }

    TEST_CASE( "typed_arena_ref" ) {
      typed_growing_arena<int> g( 0, 1024, 1 << 20 );
      int                      mem[16];
      typed_buffer_arena<int>  b( mem, 16 );
      typed_fixed_arena<int>   f( 100 );
      push_squares( g, 5000 );
      push_squares( b, 16 );
      push_squares( f, 100 );
      CHECK( g.count() == 5000 );
      CHECK( g[4999] == 4999 * 4999 );
      CHECK( b[15] == 225 );
      CHECK( f.count() == 100 );
      typed_arena_ref<int> r = b;
      CHECK( r.count() == 16 );
      CHECK( r.capacity() == 16 );
      CHECK( r.try_push( 1 ) == nullptr );
      CHECK( fail_message( [&]() { r.push( 1 ); } ).find( "styx: typed arena full" ) == 0 );
      int sum = 0;
      for( int v : r ) {
        sum += v;
      }
      CHECK( sum == 1240 ); // 0 + 1 + 4 + ... + 225
      b.reset();
      CHECK( r.count() == 0 ); // the ref sees the arena's reset
    }

    // styx's own types: each element is aligned for SIMD (the tests' VECMATH_ALIGN_CHECK checks
    // it again in the constructors).
    // push_array( values, n ) appends copies of n elements, on every kind and through a ref.
    TEST_CASE( "typed_arena_push_copies" ) {
      const item              src[3] = { { 1, 1.5 }, { 2, 2.5 }, { 3, 3.5 } };
      typed_fixed_arena<item> f( 10 );
      f.push( item{ 0, 0.5 } );
      item *p = f.push_array( src, 3 );
      CHECK( p == f.data() + 1 );
      CHECK( f.count() == 4 );
      CHECK( f[3].id == 3 );
      CHECK( f[3].value == 3.5 );
      typed_arena_ref<item> r = f;
      r.push_array( src, 3 );
      CHECK( f.count() == 7 );
      CHECK( f.try_push_array( src, 3 ) != nullptr );
      CHECK( f.try_push_array( src, 3 ) == nullptr ); // 10 elements: full
      CHECK( f.count() == 10 );

      item                     mem[3];
      typed_buffer_arena<item> b( mem, 3 );
      b.push_array( src, 3 );
      CHECK( mem[1].id == 2 );
      typed_growing_arena<item> g( 0, 1, 1000 );
      CHECK( g.push_array( src, 3 )[2].value == 3.5 );
    }

    // A copy constructor that isn't trivial runs for each element (the memcpy path is only for
    // trivial ones): this one marks its copies.
    struct marked {
      int id;
      int copies;
      marked( int i ) : id( i ), copies( 0 ) {}
      marked( const marked &o ) : id( o.id ), copies( o.copies + 1 ) {}
    };

    TEST_CASE( "typed_arena_push_copies_runs_copy_constructor" ) {
      const marked              src[3] = { marked( 1 ), marked( 2 ), marked( 3 ) };
      typed_fixed_arena<marked> t( 10 );
      marked                   *p = t.push_array( src, 3 );
      CHECK( p[2].id == 3 );
      CHECK( p[2].copies == 1 );
      fixed_arena u( 1024 );
      marked     *q = u.push_array( p, 3 );
      CHECK( q[0].id == 1 );
      CHECK( q[0].copies == 2 );
      CHECK( u.try_push_array( src, 0 ) != nullptr );
    }

    TEST_CASE( "typed_arena_styx_types" ) {
      typed_growing_arena<mat4> m( 10, 10, 1000 );
      for( int i = 0; i < 100; ++i ) {
        CHECK( aligned( m.push( mat4( double( i ) ) ), 64 ) );
      }
      CHECK( m[99]._r[0].x == 99.0 );
      typed_fixed_arena<vec3f> v( 1000 );
      vec3f                   *a = v.push_array( 1000 );
      CHECK( aligned( a + 999, 16 ) );
    }

    // Sizes that overflow size_t in bytes: a push fails as on a full arena, a constructor
    // reports it.
    TEST_CASE( "typed_arena_size_overflow" ) {
      typed_fixed_arena<item> a( 10 );
      CHECK( a.try_push_array( SIZE_MAX / 2 ) == nullptr );
      CHECK( a.count() == 0 );
      CHECK(
        fail_message(
          []() { typed_fixed_arena<item> b( SIZE_MAX / 4 ); }
        ).find( "styx: typed_fixed_arena: " ) == 0
      );
      CHECK(
        fail_message(
          []() { typed_growing_arena<item> g( 0, 1, SIZE_MAX / 8 ); }
        ).find( "styx: typed_growing_arena: " ) == 0
      );
    }

    TEST_CASE( "typed_arena_move_and_release" ) {
      typed_growing_arena<int> a( 16, 16, 1 << 16 );
      int                     *p = a.push( 42 );
      typed_growing_arena<int> b( std::move( a ) );
      CHECK( *p == 42 );
      CHECK( b.count() == 1 );
      CHECK( a.capacity() == 0 );
      CHECK( a.try_push() == nullptr );

      typed_fixed_arena<int> f( 10 );
      int                   *old = f.push( 1 );
      typed_fixed_arena<int> g( 20 );
      g.push( 2 );
      f = std::move( g );
      CHECK( page_state( old ) == page::free );
      CHECK( f.capacity() == 20 );
      CHECK( f[0] == 2 );
      f.release();
      CHECK( f.capacity() == 0 );
      CHECK( f.count() == 0 );
    }

    // pop( n = 1 ) ends the last elements; the next pushes reuse their memory.
    TEST_CASE( "typed_arena_pop" ) {
      typed_growing_arena<int> a( 16, 16, 1 << 16 );
      for( int i = 0; i < 10; ++i ) {
        a.push( i );
      }
      int *eight = &a[8];
      CHECK( a.last() == &a[9] );
      CHECK( *a.last() == 9 );
      CHECK( a.pop() );
      CHECK( a.count() == 9 );
      CHECK( a.pop( 3 ) );
      CHECK( a.count() == 6 );
      CHECK( *a.last() == 5 );
      CHECK( a.high_water() == 10 );
      int *sixty = a.push( 60 ); // pushed first: a[6] exists only after it
      CHECK( sixty == &a[6] );
      a.push( 70 );
      CHECK( a.push( 80 ) == eight );
      CHECK( a[5] == 5 );
      typed_arena_ref<int> r = a;
      CHECK( *r.last() == 80 );
      CHECK( r.pop( 2 ) );
      CHECK( a.count() == 7 );
      CHECK( !a.pop( 8 ) ); // only 7: nothing changes
      CHECK( a.count() == 7 );
      int sum = 0; // the stack idiom: read through last(), then pop
      while( const int *t = a.last() ) {
        sum += *t;
        a.pop();
      }
      CHECK( sum == 0 + 1 + 2 + 3 + 4 + 5 + 60 );
      CHECK( a.last() == nullptr );
      CHECK( !a.pop() );

      typed_fixed_arena<double> f( 4 );
      f.push_array( 4 );
      CHECK( f.pop( 4 ) );
      CHECK( f.count() == 0 );
      CHECK( !f.pop() );
      CHECK( f.last() == nullptr );
      int                     mem[4];
      typed_buffer_arena<int> b( mem, 4 );
      b.push_array( 3 );
      CHECK( b.pop() );
      CHECK( b.count() == 2 );
      CHECK( b.last() == mem + 1 );
    }
  } // namespace typed_arena_test
} // namespace styx
