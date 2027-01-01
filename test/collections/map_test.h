#pragma once
#include <cstdint>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../memory/arena_helpers.h" // fail_message

namespace styx {
  // A key whose hash is the same for every value, so every key collides: the map must tell
  // them apart by ==. Hash 0 also gives tag 1, whose erased tag would be 0 without care.
  namespace map_test {
    struct same_hash_key {
      int  v;
      bool operator==( const same_hash_key &o ) const { return v == o.v; }
    };
    enum class color : uint8 { red, green, blue };
  } // namespace map_test
  namespace col {
    template <> struct key_hash<map_test::same_hash_key> {
      static uint64 of( const map_test::same_hash_key & ) { return 0; }
    };
  } // namespace col

  namespace map_test {
    using namespace styx::col;
    using arena_test::fail_message;

    TEST_CASE( "col_map_basics" ) {
      mem::fixed_arena      a( 1 << 20 );
      hash_map<int, double> m( a );
      CHECK( m.count == 0 );
      CHECK( m.bytes == 0 );
      CHECK( a.pos() == 0 ); // nothing taken until the first insert
      CHECK( m.find( 1 ) == nullptr );
      CHECK( !m.erase( 1 ) );
      CHECK( m.begin() == m.end() );

      hash_map<int, double>::insert_res r = m.insert( 7, 1.5 );
      CHECK( r.inserted );
      CHECK( *r.value == 1.5 );
      r = m.insert( 7, 2.5 ); // there already: unchanged
      CHECK( !r.inserted );
      CHECK( *r.value == 1.5 );
      CHECK( *m.find( 7 ) == 1.5 );
      CHECK( m.contains( 7 ) );
      CHECK( !m.contains( 8 ) );
      m[8] += 4.0; // added as 0, then 4
      CHECK( *m.find( 8 ) == 4.0 );
      CHECK( m.count == 2 );
      CHECK( m.appended == 2 );
      CHECK( m.bytes <= a.pos() );
      CHECK( a.pos() - m.bytes < 3 * 64 ); // alignment padding only
      CHECK( m.slot_count() == 16 );

      // Negative and large keys, an enum and a pointer.
      CHECK( m.insert( -1, 3.0 ).inserted );
      CHECK( *m.find( -1 ) == 3.0 );
      hash_map<color, int> c( a );
      c[color::blue] = 3;
      CHECK( *c.find( color::blue ) == 3 );
      CHECK( c.find( color::red ) == nullptr );
      int                  x = 0, y = 0;
      hash_map<int *, int> p( a );
      p[&x] = 1;
      p[&y] = 2;
      CHECK( *p.find( &y ) == 2 );
    }

    TEST_CASE( "col_map_erase_and_order" ) {
      mem::fixed_arena   a( 1 << 20 );
      hash_map<int, int> m( a );
      for( int i = 0; i < 10; ++i ) {
        m.insert( i, i * 10 );
      }
      int *v3 = m.find( 3 );
      CHECK( m.erase( 4 ) );
      CHECK( !m.erase( 4 ) );
      CHECK( m.erase( 0 ) );
      CHECK( m.find( 4 ) == nullptr );
      CHECK( m.count == 8 );
      CHECK( m.appended == 10 );

      // Iteration: the live entries in insertion order.
      std::vector<int> keys;
      for( hash_map<int, int>::entry &e : m ) {
        keys.push_back( e.key );
      }
      CHECK( keys == std::vector<int>{ 1, 2, 3, 5, 6, 7, 8, 9 } );

      // Inserting an erased key again appends a new entry at the end.
      CHECK( m.insert( 4, 44 ).inserted );
      CHECK( *m.find( 4 ) == 44 );
      CHECK( m.appended == 11 );
      keys.clear();
      for( hash_map<int, int>::entry &e : m ) {
        keys.push_back( e.key );
      }
      CHECK( keys == std::vector<int>{ 1, 2, 3, 5, 6, 7, 8, 9, 4 } );
      CHECK( m.find( 3 ) == v3 ); // values never move
    }

    // Iteration across block and 64-entry word edges, with small and multi-word blocks and a
    // last block partly full.
    template <usize E> bool iterates_live( int n, int erase_every ) {
      mem::fixed_arena      a( 1 << 22 );
      hash_map<int, int, E> m( a );
      for( int i = 0; i < n; ++i ) {
        m.insert( i, i );
      }
      for( int i = 0; i < n; i += erase_every ) {
        m.erase( i );
      }
      int  next = 0;
      bool ok   = true;
      for( const typename hash_map<int, int, E>::entry &e : m ) {
        while( next % erase_every == 0 ) {
          ++next;
        }
        ok = ok && e.key == next;
        ++next;
      }
      while( next < n && next % erase_every == 0 ) {
        ++next;
      }
      return ok && next >= n;
    }

    TEST_CASE( "col_map_iteration_blocks" ) {
      CHECK( iterates_live<4>( 37, 3 ) );
      CHECK( iterates_live<64>( 64, 2 ) );
      CHECK( iterates_live<64>( 65, 5 ) );
      CHECK( iterates_live<128>( 1000, 7 ) );
      CHECK( iterates_live<256>( 255, 1000 ) ); // only key 0 erased
      CHECK( iterates_live<256>( 300, 1 ) );    // all erased: nothing visited
    }

    TEST_CASE( "col_map_colliding_keys" ) {
      mem::fixed_arena                a( 1 << 20 );
      hash_map<same_hash_key, int, 4> m( a );
      for( int i = 0; i < 40; ++i ) {
        m.insert( same_hash_key{ i }, i );
      }
      CHECK( m.count == 40 );
      CHECK( m.slot_count() == 64 );
      bool ok = true;
      for( int i = 0; i < 40; ++i ) {
        ok = ok && *m.find( same_hash_key{ i } ) == i;
      }
      CHECK( ok );
      CHECK( m.find( same_hash_key{ 40 } ) == nullptr );
      // Erase every other one: the rest are still found past the erased slots.
      for( int i = 0; i < 40; i += 2 ) {
        CHECK( m.erase( same_hash_key{ i } ) );
      }
      ok = true;
      for( int i = 0; i < 40; ++i ) {
        ok = ok && ( m.find( same_hash_key{ i } ) != nullptr ) == ( i % 2 == 1 );
      }
      CHECK( ok );
      CHECK( m.insert( same_hash_key{ 2 }, 22 ).inserted );
      CHECK( *m.find( same_hash_key{ 2 } ) == 22 );
    }

    TEST_CASE( "col_map_string_keys" ) {
      mem::fixed_arena         a( 1 << 20 );
      hash_map<str_slice, int> m( a );
      m["alpha"]        = 1;
      m["beta"]         = 2;
      m[""]             = 3;
      const char text[] = "alphabet";
      CHECK( m.find( take( str_slice( text ), 5 ) ) != nullptr ); // a cut finds "alpha"
      CHECK( *m.find( take( str_slice( text ), 5 ) ) == 1 );
      CHECK( m.find( str_slice( text ) ) == nullptr );
      CHECK( *m.find( "" ) == 3 );
      CHECK( *m.find( "beta" ) == 2 );

      hash_map<str, int> s( a );
      s[copy( a, "gamma" )] = 5;
      CHECK( *s.find( copy( a, "gamma" ) ) == 5 );
    }

    // Many random inserts and erases against std::unordered_map, across many rebuilds.
    TEST_CASE( "col_map_against_std" ) {
      mem::growing_arena                 a( 1 << 16, 1 << 16, usize( 1 ) << 30 );
      hash_map<uint64, uint64, 64>       m( a );
      std::unordered_map<uint64, uint64> ref;
      uint64                             s  = 1;
      bool                               ok = true;
      for( int i = 0; i < 200000; ++i ) {
        s += 0x9E3779B97F4A7C15ull;
        const uint64 k = ( s >> 20 ) % 50000;
        if( ( s >> 7 ) % 4 == 0 ) {
          ok = ok && m.erase( k ) == ( ref.erase( k ) == 1 );
        } else {
          const bool fresh = ref.emplace( k, uint64( i ) ).second;
          ok               = ok && m.insert( k, uint64( i ) ).inserted == fresh;
        }
      }
      CHECK( ok );
      CHECK( m.count == ref.size() );
      usize seen = 0;
      ok         = true;
      for( const hash_map<uint64, uint64, 64>::entry &e : m ) {
        ok = ok && ref.at( e.key ) == e.value;
        ++seen;
      }
      CHECK( ok );
      CHECK( seen == ref.size() );
      CHECK( m.slots_used() * 4 <= m.slot_count() * 3 );
      CHECK( m.appended > m.count ); // the erased entries stay

      // A copy of the live entries: the same entries in the same order, nothing erased.
      mem::growing_arena           b( 1 << 16, 1 << 16, usize( 1 ) << 30 );
      hash_map<uint64, uint64, 64> c = copy_live( b, m );
      CHECK( c.count == m.count );
      CHECK( c.appended == m.count );
      CHECK( c.bytes < m.bytes );
      hash_map<uint64, uint64, 64>::iterator i = m.begin();
      ok                                       = true;
      for( const hash_map<uint64, uint64, 64>::entry &e : c ) {
        ok = ok && e.key == i->key && e.value == i->value;
        ++i;
      }
      CHECK( ok );
    }

    TEST_CASE( "col_map_reserve_and_growth" ) {
      mem::fixed_arena   a( 1 << 22 );
      hash_map<int, int> m( a, 1000 );
      const usize        slots = m.slot_count();
      CHECK( slots == 2048 );
      for( int i = 0; i < 1000; ++i ) {
        m.insert( i, i );
      }
      CHECK( m.slot_count() == slots ); // no rebuild within the reserve
      for( int i = 1000; i < 1537; ++i ) {
        m.insert( i, i );
      }
      CHECK( m.slot_count() == 2 * slots ); // full: doubled

      // Erasing most entries, then inserting: the rebuild is sized by the live entries.
      hash_map<int, int> e( a );
      for( int i = 0; i < 12; ++i ) {
        e.insert( i, i );
      }
      for( int i = 0; i < 11; ++i ) {
        e.erase( i );
      }
      for( int i = 100; i < 110; ++i ) {
        e.insert( i, i );
      }
      CHECK( e.slot_count() == 16 ); // rebuilt at the same size, without the erased slots
      CHECK( e.count == 11 );
      CHECK( e.appended == 22 );
    }

    TEST_CASE( "col_map_full_table_keeps_known_keys" ) {
      mem::fixed_arena   a( 1 << 20 );
      hash_map<int, int> m( a );
      for( int i = 0; i < 12; ++i ) {
        m.insert( i, i );
      }
      CHECK( m.slots_used() * 4 == m.slot_count() * 3 ); // the next new key rebuilds
      const usize bytes = m.bytes;
      for( int i = 0; i < 12; ++i ) {
        const hash_map<int, int>::insert_res r = m.insert( i, -1 );
        CHECK( !r.inserted );
        CHECK( *r.value == i );
        CHECK( m[i] == i );
      }
      CHECK( m.bytes == bytes ); // nothing was added, so nothing was built
      CHECK( m.slot_count() == 16 );
      CHECK( m.insert( 12, 12 ).inserted );
      CHECK( m.slot_count() == 32 );
      CHECK( *m.find( 12 ) == 12 );
    }

    TEST_CASE( "col_map_move" ) {
      CHECK( !std::is_copy_constructible<hash_map<int, int>>::value );
      CHECK( std::is_nothrow_move_constructible<hash_map<int, int>>::value );
      CHECK( std::is_nothrow_move_assignable<hash_map<int, int>>::value );
      mem::fixed_arena   a( 1 << 20 );
      hash_map<int, int> m( a );
      m[1] = 10;
      hash_map<int, int> n( std::move( m ) );
      CHECK( *n.find( 1 ) == 10 );
      CHECK( m.count == 0 );
      CHECK( m.find( 1 ) == nullptr );
      m[2] = 20; // the source starts over
      CHECK( *m.find( 2 ) == 20 );
      n = std::move( m );
      CHECK( n.find( 1 ) == nullptr );
      CHECK( *n.find( 2 ) == 20 );
    }

    TEST_CASE( "col_map_reset_check" ) {
      mem::fixed_arena   a( 1 << 16 );
      hash_map<int, int> m( a );
      m[1] = 1;
      a.reset();
      CHECK(
        fail_message( [&]() { (void)m.find( 1 ); } ).find( "styx: hash_map: its arena was" ) == 0
      );
      hash_map<int, int> n( a ); // made after the reset: fine
      n[1] = 2;
      CHECK( *n.find( 1 ) == 2 );
    }
  } // namespace map_test
} // namespace styx
