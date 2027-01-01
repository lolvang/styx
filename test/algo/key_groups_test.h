#pragma once

namespace styx {
  namespace key_groups_test {
    TEST_CASE( "algo_group_by_key_keeps_the_order_in_a_group" ) {
      mem::fixed_arena       a( 1 << 16 );
      const uint32           keys[7]  = { 2, 0, algo::no_group, 2, 4, 0, 2 };
      const algo::key_groups g        = algo::group_by_key( { keys, 7 }, 5, a );
      const uint32           first[6] = { 0, 2, 2, 5, 5, 6 };
      const uint32           index[6] = { 1, 5, 0, 3, 6, 4 };
      REQUIRE( g.first.count == 6 );
      REQUIRE( g.index.count == 6 );
      for( uint32 i = 0; i < 6; ++i ) {
        CHECK( g.first[i] == first[i] );
        CHECK( g.index[i] == index[i] );
      }
    }

    TEST_CASE( "algo_group_by_key_of_nothing" ) {
      mem::fixed_arena       a( 1 << 16 );
      const algo::key_groups none = algo::group_by_key( { nullptr, 0 }, 0, a );
      CHECK( none.first.count == 1 );
      CHECK( none.first[0] == 0 );
      CHECK( none.index.count == 0 );

      const uint32           keys[2] = { algo::no_group, algo::no_group };
      const algo::key_groups out     = algo::group_by_key( { keys, 2 }, 2, a );
      CHECK( out.first[0] == 0 );
      CHECK( out.first[2] == 0 );
      CHECK( out.index.count == 0 );
    }

    TEST_CASE( "algo_edges_by_node_lists_both_ends" ) {
      mem::fixed_arena       a( 1 << 16 );
      const algo::edge       edges[4] = { { 0, 2 }, { 2, 1 }, { algo::no_group, 2 }, { 1, 1 } };
      const algo::key_groups g        = algo::edges_by_node( { edges, 4 }, 3, a );
      const uint32           first[4] = { 0, 1, 4, 7 };
      const uint32           index[7] = { 0, 1, 3, 3, 0, 1, 2 };
      REQUIRE( g.index.count == 7 );
      for( uint32 i = 0; i < 4; ++i ) {
        CHECK( g.first[i] == first[i] );
      }
      for( uint32 i = 0; i < 7; ++i ) {
        CHECK( g.index[i] == index[i] );
      }
    }

    // Random keys and edges against a search through every item for each group.
    TEST_CASE( "algo_key_groups_match_a_plain_version" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 11 );
      uint32             wrong = 0;
      for( uint32 round = 0; round < 200; ++round ) {
        const usize  base   = arena.pos();
        const uint32 groups = 1 + rng.next() % 20, count = rng.next() % 80;
        uint32      *keys  = arena.push_array<uint32>( count );
        algo::edge  *edges = arena.push_array<algo::edge>( count );
        for( uint32 i = 0; i < count; ++i ) {
          keys[i]  = rng.next() % 8 == 0 ? algo::no_group : rng.next() % groups;
          edges[i] = algo::edge{ keys[i], rng.next() % groups };
        }
        const algo::key_groups by_key  = algo::group_by_key( { keys, count }, groups, arena );
        const algo::key_groups by_node = algo::edges_by_node( { edges, count }, groups, arena );
        uint32                 at = 0, node_at = 0;
        for( uint32 g = 0; g < groups; ++g ) {
          wrong += by_key.first[g] != at || by_node.first[g] != node_at ? 1 : 0;
          for( uint32 i = 0; i < count; ++i ) {
            if( keys[i] == g ) {
              wrong += by_key.index[at++] != i ? 1 : 0;
            }
            if( edges[i].a == g ) {
              wrong += by_node.index[node_at++] != i ? 1 : 0;
            }
            if( edges[i].b == g ) {
              wrong += by_node.index[node_at++] != i ? 1 : 0;
            }
          }
        }
        wrong += by_key.first[groups] != at || by_key.index.count != at ? 1 : 0;
        wrong += by_node.first[groups] != node_at || by_node.index.count != node_at ? 1 : 0;
        arena.pop( arena.pos() - base );
      }
      CHECK( wrong == 0 );
    }

    // With only some nodes listed, their edges are those that all nodes give.
    TEST_CASE( "algo_edges_by_node_of_some_nodes" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 23 );
      uint32             wrong = 0;
      for( uint32 round = 0; round < 200; ++round ) {
        const usize  base  = arena.pos();
        const uint32 nodes = 1 + rng.next() % 40;
        uint32      *of    = arena.push_array<uint32>( nodes );
        uint32       some  = 0;
        for( uint32 i = 0; i < nodes; ++i ) {
          if( rng.next() % 2 == 0 ) {
            of[some++] = i;
          }
        }
        const uint32 count = some > 0 ? rng.next() % 80 : 0;
        algo::edge  *edges = arena.push_array<algo::edge>( count );
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 a = of[rng.next() % some], b = of[rng.next() % some];
          edges[i] = algo::edge{ rng.next() % 8 == 0 ? algo::no_group : a, b };
        }
        const usize mark = arena.pos(), bytes = ( nodes + 1 ) * sizeof( uint32 );
        std::memset( arena.push_array<uint32>( nodes + 1 ), 0xCD, bytes );
        arena.pop( arena.pos() - mark );
        const algo::key_groups part =
          algo::edges_by_node( { edges, count }, nodes, { of, some }, arena );
        const algo::key_groups all = algo::edges_by_node( { edges, count }, nodes, arena );
        REQUIRE( part.index.count == all.index.count );
        for( uint32 k = 0; k < some; ++k ) {
          wrong += part.first[of[k]] != all.first[of[k]] ? 1 : 0;
          wrong += part.first[of[k] + 1] != all.first[of[k] + 1] ? 1 : 0;
        }
        for( uint32 k = 0; k < part.index.count; ++k ) {
          wrong += part.index[k] != all.index[k] ? 1 : 0;
        }
        arena.pop( arena.pos() - base );
      }
      CHECK( wrong == 0 );
    }
  } // namespace key_groups_test
} // namespace styx
