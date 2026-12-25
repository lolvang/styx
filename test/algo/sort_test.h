#pragma once

namespace styx {
  namespace sort_test {
    struct item {
      uint32 key, at;
    };

    struct by_key {
      bool before( const item &a, const item &b ) const {
        return a.key != b.key ? a.key < b.key : a.at < b.at;
      }
    };

    struct key_down {
      const fp64 *key;
      bool        before( uint32 a, uint32 b ) const { return key[a] > key[b]; }
    };

    TEST_CASE( "algo_sort_nothing_and_one" ) {
      item one = { 3, 7 };
      algo::insertion_sort( static_cast<item *>( nullptr ), 0, by_key() );
      algo::insertion_sort( &one, 1, by_key() );
      algo::quick_sort( static_cast<item *>( nullptr ), 0, by_key() );
      algo::quick_sort( &one, 1, by_key() );
      CHECK( one.key == 3 );
      CHECK( one.at == 7 );
    }

    TEST_CASE( "algo_sort_indices_by_a_key_elsewhere" ) {
      const fp64 key[5] = { 1, 5, 2, 4, 3 };
      uint32     idx[5] = { 0, 1, 2, 3, 4 };
      algo::quick_sort( idx, 5, key_down{ key } );
      const uint32 expected[5] = { 1, 3, 4, 2, 0 };
      for( uint32 i = 0; i < 5; ++i ) {
        CHECK( idx[i] == expected[i] );
      }
    }

    struct by_key_only {
      bool before( const item &a, const item &b ) const { return a.key < b.key; }
    };

    // The key with the place below it, so that equal keys keep their order.
    struct wide_key {
      uint64 key( const item &v ) const { return uint64( v.key ) << 32 | v.at; }
    };

    struct item_key {
      uint32 key( const item &v ) const { return v.key; }
    };

    struct plain_key {
      uint32 key( uint32 v ) const { return v; }
    };

    template <class Key> struct float_key {
      const Key *keys;
      Key        key( uint32 i ) const { return keys[i]; }
    };

    // Whether v is keys sorted, every item still there and equal keys in the order they came.
    inline bool sorted_from( const item *v, const uint32 *keys, uint32 count ) {
      for( uint32 i = 0; i < count; ++i ) {
        if( v[i].at >= count || keys[v[i].at] != v[i].key ) {
          return false;
        }
        if( i > 0 && !by_key().before( v[i - 1], v[i] ) ) {
          return false; // also when an item is there twice
        }
      }
      return true;
    }

    // Counts on both sides of the switch to insertion; in order, in reverse, few different keys,
    // many, and up then down. The insertion and radix sorts
    // keep equal keys in order themselves.
    TEST_CASE( "algo_sorts_any_count_and_order" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 5 );
      uint32             wrong = 0;
      for( uint32 count = 0; count < 1200; count += count < 80 ? 1 : 137 ) {
        for( uint32 kind = 0; kind < 5; ++kind ) {
          const usize base = arena.pos();
          item       *a    = arena.push_array<item>( count );
          item       *b    = arena.push_array<item>( count );
          item       *c    = arena.push_array<item>( count );
          item       *d    = arena.push_array<item>( count );
          uint32     *key  = arena.push_array<uint32>( count );
          for( uint32 i = 0; i < count; ++i ) {
            const uint32 up_down = i < count / 2 ? i : count - i;
            key[i]               = kind == 0 ? i :
                                   kind == 1 ? count - i :
                                   kind == 2 ? rng.next() % 5 :
                                   kind == 3 ? rng.next() :
                                               up_down;
            a[i] = b[i] = c[i] = d[i] = item{ key[i], i };
          }
          algo::insertion_sort( a, count, by_key_only() );
          algo::quick_sort( b, count, by_key() );
          algo::radix_sort_in_place( c, count, wide_key() );
          const usize before = arena.pos();
          algo::radix_sort( d, count, item_key(), arena );
          wrong += arena.pos() != before ? 1 : 0;
          wrong += !sorted_from( a, key, count ) ? 1 : 0;
          wrong += !sorted_from( b, key, count ) ? 1 : 0;
          wrong += !sorted_from( c, key, count ) ? 1 : 0;
          wrong += !sorted_from( d, key, count ) ? 1 : 0;
          arena.pop( arena.pos() - base );
        }
      }
      CHECK( wrong == 0 );
    }

    TEST_CASE( "algo_quick_sort_with_another_generator" ) {
      split_mix::Rng32 rng( 2 );
      item             a[500], b[500];
      for( uint32 i = 0; i < 500; ++i ) {
        a[i] = b[i] = item{ rng.next() % 100, i };
      }
      algo::quick_sort( a, 500, by_key() );
      algo::quick_sort( b, 500, by_key(), split_mix::Rng64( 12345 ) );
      uint32 wrong = 0;
      for( uint32 i = 0; i < 500; ++i ) {
        wrong += a[i].at != b[i].at ? 1 : 0;
      }
      CHECK( wrong == 0 );
    }

    struct counted {
      uint64 *asked;
      bool    before( uint32 a, uint32 b ) const {
        ++*asked;
        return a < b;
      }
    };

    // Orders that are quadratic for a pivot at a fixed place: in order and in reverse (first or
    // last), up then down (last), all equal, and one made against the middle of the first, middle
    // and last (Musser's).
    TEST_CASE( "algo_quick_sort_is_fast_in_any_order" ) {
      constexpr uint32   count = 20000;
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 26 );
      uint32            *v = arena.push_array<uint32>( count );
      for( uint32 kind = 0; kind < 5; ++kind ) {
        const uint32 half = count / 2;
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 against = i >= half ? 2 * ( i - half + 1 ) : i % 2 == 0 ? i + 1 : half + i;
          v[i]                 = kind == 0 ? i :
                                 kind == 1 ? count - i :
                                 kind == 2 ? ( i < half ? i : count - i ) :
                                 kind == 3 ? 7 :
                                             against;
        }
        uint64 asked = 0;
        algo::quick_sort( v, count, counted{ &asked } );
        uint32 wrong = 0;
        for( uint32 i = 1; i < count; ++i ) {
          wrong += v[i - 1] > v[i] ? 1 : 0;
        }
        CHECK( wrong == 0 );
        CHECK( asked < 600000 ); // about 2 n log2 n; n^2 / 2 is 200 million
      }
    }

    // Keys all over, in a narrow range, all the same, and mostly the same.
    TEST_CASE( "algo_radix_sorts_many" ) {
      constexpr uint32   count = 100000;
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 26 );
      split_mix::Rng32   rng( 9 );
      uint32            *v = arena.push_array<uint32>( count );
      for( uint32 kind = 0; kind < 8; ++kind ) {
        uint64 sum = 0, sum_after = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 r = rng.next();
          v[i]           = kind % 4 == 0 ? r :
                           kind % 4 == 1 ? 70000 + r % 1000 :
                           kind % 4 == 2 ? 5 :
                           r % 50 == 0   ? r :
                                           5;
          sum += uint64( v[i] ) * v[i];
        }
        if( kind < 4 ) {
          algo::radix_sort( v, count, plain_key(), arena );
        } else {
          algo::radix_sort_in_place( v, count, plain_key() );
        }
        uint32 wrong = 0;
        for( uint32 i = 0; i < count; ++i ) {
          wrong += i > 0 && v[i - 1] > v[i] ? 1 : 0;
          sum_after += uint64( v[i] ) * v[i];
        }
        CHECK( wrong == 0 );
        CHECK( sum == sum_after );
      }
    }

    TEST_CASE( "algo_radix_sort_by_floats" ) {
      const fp64   big = 1e300, tiny = 5e-324;
      const fp64   v[9]        = { 1.5, -2, 0.0, big, -tiny, -0.0, tiny, -big, 1.25 };
      const fp32   vf[9]       = { 1.5f, -2, 0.0f, 1e38f, -1e-45f, -0.0f, 1e-45f, -1e38f, 1.25f };
      const uint32 expected[9] = { 7, 1, 4, 5, 2, 6, 8, 0, 3 };
      uint64       keys[9];
      uint32       keysf[9], order[9], orderf[9];
      for( uint32 i = 0; i < 9; ++i ) {
        keys[i]  = algo::radix_key( v[i] );
        keysf[i] = algo::radix_key( vf[i] );
        order[i] = orderf[i] = i;
      }
      algo::radix_sort_in_place( order, 9, float_key<uint64>{ keys } );
      algo::radix_sort_in_place( orderf, 9, float_key<uint32>{ keysf } );
      for( uint32 i = 0; i < 9; ++i ) {
        CHECK( order[i] == expected[i] );
        CHECK( orderf[i] == expected[i] );
      }
    }
  } // namespace sort_test
} // namespace styx
