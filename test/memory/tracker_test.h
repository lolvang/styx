#pragma once
#include <utility>

#include "arena_test.h" // k_page

// memory_tracker: arenas register through their constructors, keep their place through moves,
// leave on release and destruction; update() sums what it reads.

namespace styx {
  namespace tracker_test {
    using namespace styx::mem;
    using arena_test::k_page;

    // The number of arenas for_each visits.
    inline std::size_t visited( const memory_tracker &t ) {
      std::size_t n = 0;
      t.for_each( [&]( const arena_stats & ) { ++n; } );
      return n;
    }

    TEST_CASE( "arena_high_water" ) {
      fixed_arena a( 4096 );
      CHECK( a.high_water() == 0 );
      a.push_bytes( 100, 1 );
      CHECK( a.high_water() == 100 );
      a.reset();
      CHECK( a.high_water() == 100 );
      a.push_bytes( 30, 1 );
      CHECK( a.high_water() == 100 );
      a.push_bytes( 200, 1 );
      CHECK( a.high_water() == 230 );
      arena_ref r = a;
      CHECK( r.high_water() == 230 );

      growing_arena g( 0, k_page, 16 * k_page );
      g.push_bytes( 3 * k_page, 1 );
      g.reset_and_decommit();
      CHECK( g.high_water() == 3 * k_page );

      typed_fixed_arena<int> t( 100 );
      t.push_array( 40 );
      t.reset();
      t.push_array( 10 );
      CHECK( t.high_water() == 40 ); // elements
      typed_arena_ref<int> tr = t;
      CHECK( tr.high_water() == 40 );
    }

    TEST_CASE( "tracker_sums" ) {
      memory_tracker t;
      CHECK( t.update().arenas == 0 );

      alignas( 16 ) unsigned char mem[256];
      buffer_arena                b( mem, sizeof mem, &t );
      fixed_arena                 f( 1000, &t );
      growing_arena               g( k_page, k_page, 64 * k_page, &t );
      fixed_arena                 untracked( 1000 );
      untracked.push_bytes( 500, 1 );

      b.push_bytes( 10, 1 );
      f.push_bytes( 100, 1 );
      g.push_bytes( 3 * k_page, 1 ); // grows to 3 pages
      const memory_report r = t.update();
      CHECK( t.report().in_use == r.in_use ); // report() keeps what update() returned
      CHECK( t.report().reserved == r.reserved );
      CHECK( r.arenas == 3 );
      CHECK( visited( t ) == 3 );
      CHECK( r.in_use == 10 + 100 + 3 * k_page );
      CHECK( r.committed == 1000 + g.committed() ); // a buffer has no OS memory
      CHECK( r.reserved >= 1000 + 64 * k_page );
      CHECK( r.in_use_peak == r.in_use );
      CHECK( r.peaks == r.in_use );

      std::size_t with_os = 0;
      t.for_each( [&]( const arena_stats &a ) {
        with_os += a.reserved != 0 ? 1 : 0;
        CHECK( a.peak >= a.in_use );
      } );
      CHECK( with_os == 2 );

      // The peaks stay when the arenas empty; peaks is the sum of each arena's own.
      g.reset_and_decommit();
      f.reset();
      f.push_bytes( 20, 1 );
      t.update();
      CHECK( t.report().in_use == 10 + 20 );
      CHECK( t.report().in_use_peak == 10 + 100 + 3 * k_page );
      CHECK( t.report().peaks == 10 + 100 + 3 * k_page );
      CHECK( t.report().committed == 1000 + k_page );
      CHECK( t.report().committed_peak == 1000 + 3 * k_page );
    }

    TEST_CASE( "tracker_lifetimes" ) {
      memory_tracker t;
      fixed_arena    a( 100, &t );
      {
        fixed_arena b( 200, &t );
        fixed_arena c( 300, &t );
        CHECK( t.update().arenas == 3 );
        CHECK( t.report().committed == 600 );
        // The middle and the head of the list leave; the walk still reaches the rest.
      }
      CHECK( t.update().arenas == 1 );
      CHECK( t.report().committed == 100 );
      CHECK( t.report().committed_peak == 600 );

      // release leaves the tracker; the empty arena can still be destroyed.
      fixed_arena d( 400, &t );
      CHECK( t.update().arenas == 2 );
      d.release();
      CHECK( t.update().arenas == 1 );
      CHECK( visited( t ) == 1 );
    }

    TEST_CASE( "tracker_arena_moves" ) {
      memory_tracker t;
      fixed_arena    a( 100, &t );
      fixed_arena    b( 200, &t ); // the head
      fixed_arena    c( 300, &t );
      b.push_bytes( 50, 1 );

      // Move construction: the new arena takes b's place; the moved-from b is out.
      fixed_arena moved( std::move( b ) );
      CHECK( t.update().arenas == 3 );
      CHECK( t.report().committed == 600 );
      CHECK( t.report().in_use == 50 );
      CHECK( visited( t ) == 3 );

      // Move assignment between trackers: the target's old arena leaves t2, and the target
      // takes the source's place in t.
      memory_tracker t2;
      fixed_arena    x( 1000, &t2 );
      fixed_arena    y( 2000, &t2 );
      x = std::move( c );
      CHECK( t2.update().arenas == 1 );
      CHECK( t2.report().committed == 2000 );
      CHECK( t.update().arenas == 3 );
      CHECK( t.report().committed == 600 );

      // Into an untracked arena: it becomes tracked; and an untracked source makes the target
      // untracked.
      fixed_arena u( 5000 );
      u = std::move( a );
      CHECK( t.update().arenas == 3 );
      fixed_arena v( 7000 );
      moved = std::move( v );
      CHECK( t.update().arenas == 2 );
      CHECK( t.report().committed == 100 + 300 );

      // Self-move changes nothing.
      fixed_arena &self = u;
      u                 = std::move( self );
      CHECK( t.update().arenas == 2 );
    }

    TEST_CASE( "tracker_move" ) {
      memory_tracker t;
      fixed_arena    a( 100, &t );
      fixed_arena    b( 200, &t );
      t.update();

      // Move construction: the new tracker has the arenas and the last report; the old is empty.
      memory_tracker moved( std::move( t ) );
      CHECK( moved.report().arenas == 2 );
      CHECK( t.report().arenas == 0 );
      CHECK( t.update().arenas == 0 );
      CHECK( moved.update().arenas == 2 );
      CHECK( moved.report().committed == 300 );
      {
        fixed_arena c( 400, &moved ); // arenas now link to the new tracker
        CHECK( moved.update().arenas == 3 );
      }
      CHECK( moved.update().arenas == 2 ); // and unlink from it

      // Move assignment: the target's own arenas become untracked, then it takes the source's.
      memory_tracker other;
      fixed_arena    mine( 1000, &other );
      other = std::move( moved );
      CHECK( other.update().arenas == 2 );
      CHECK( other.report().committed == 300 );
      CHECK( moved.update().arenas == 0 );
      fixed_arena again( std::move( mine ) ); // untracked now: moving it touches no tracker
      CHECK( other.update().arenas == 2 );
      memory_tracker &self = other;
      other                = std::move( self );
      CHECK( other.update().arenas == 2 );
    }

    // A struct holding a tracker and its arenas moves member by member: the tracker first (it is
    // declared first, as the arenas' constructors need it), then each arena takes its place.
    struct subsystem {
      memory_tracker tracker;
      fixed_arena    a{ 100, &tracker };
      fixed_arena    b{ 200, &tracker };
    };

    TEST_CASE( "tracker_moves_with_its_arenas" ) {
      subsystem s1;
      s1.a.push_bytes( 10, 1 );
      subsystem s2( std::move( s1 ) );
      CHECK( s2.tracker.update().arenas == 2 );
      CHECK( s2.tracker.report().in_use == 10 );
      CHECK( s1.tracker.update().arenas == 0 );

      subsystem s3;
      s3 = std::move( s2 ); // s3's own arenas are released, then it takes s2's
      CHECK( s3.tracker.update().arenas == 2 );
      CHECK( s3.tracker.report().in_use == 10 );
      CHECK( s2.tracker.update().arenas == 0 );
      s3.b.push_bytes( 5, 1 );
      CHECK( s3.tracker.update().in_use == 15 );
    }

    TEST_CASE( "tracker_destroyed_first" ) {
      fixed_arena *survivor = nullptr;
      {
        memory_tracker t;
        survivor = new fixed_arena( 100, &t );
        fixed_arena other( 200, &t );
        CHECK( t.update().arenas == 2 );
      } // t goes first: the arenas still in it are left untracked
      survivor->push_bytes( 10, 1 );
      fixed_arena moved( std::move( *survivor ) );
      delete survivor;
      CHECK( moved.pos() == 10 );
    }

    TEST_CASE( "tracker_typed_arenas" ) {
      memory_tracker              t;
      typed_fixed_arena<double>   f( 100, &t );
      typed_growing_arena<double> g( 0, 1024, 1 << 20, &t );
      double                      mem[8];
      typed_buffer_arena<double>  b( mem, 8, &t );
      f.push_array( 10 );
      g.push_array( 20 );
      b.push_array( 3 );
      CHECK( t.update().arenas == 3 );
      CHECK( t.report().in_use == ( 10 + 20 + 3 ) * sizeof( double ) ); // bytes

      typed_fixed_arena<double>   moved( std::move( f ) );
      typed_growing_arena<double> target( 0, 1024, 4096 );
      target = std::move( g );
      CHECK( t.update().arenas == 3 );
      CHECK( t.report().in_use == ( 10 + 20 + 3 ) * sizeof( double ) );
    }
  } // namespace tracker_test
} // namespace styx
