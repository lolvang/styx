#pragma once
#include "box_tree_faults.h"

namespace styx {
  namespace box_tree_test {
    inline axis_boxf random_box( xor_shift::Rng32 &rng, fp64 spread ) {
      const vec3 at = gjk_test::random_point( rng, spread );
      const fp64 r  = rng.drand( 0.1, 1.0 );
      return rounded_out( axis_box{ { at.x - r, at.y - r, at.z - r }, { at.x + r, at.y, at.z } } );
    }

    // Searches that find something else than comparing with every item does.
    inline uint32 wrong_searches(
      const box_trees &s, uint32 room, xor_shift::Rng32 &rng, fp64 spread, mem::arena_ref scratch
    ) {
      uint32 wrong = 0;
      for( uint32 i = 0; i < 20; ++i ) {
        const axis_boxf b    = random_box( rng, spread );
        const uint32    tree = i % 2;
        const usize     mark = scratch.pos();
        uint32         *hits = scratch.push_array<uint32>( room );
        std::memset( hits, 0, room * sizeof( uint32 ) );
        slot_list found = no_slots( scratch );
        find_in_tree( s, tree, b, found );
        for( usize j = 0; j < found.count; ++j ) {
          ++hits[found.data[j]];
        }
        for( uint32 slot = 0; slot < room; ++slot ) {
          const tree_item &k    = s.items[slot];
          bool             meet = k.tree == tree;
          for( uint32 a = 0; meet && a < 3; ++a ) {
            meet = k.box.lower.a[a] <= b.upper.a[a] && b.lower.a[a] <= k.box.upper.a[a];
          }
          wrong += hits[slot] != ( meet ? 1u : 0u ) ? 1 : 0;
        }
        scratch.pop( scratch.pos() - mark );
      }
      return wrong;
    }

    // When a moving box meets one that stands still, from 0 to 1, or 2 for never; both a little
    // larger by `more`.
    inline fp64 time_met( const axis_box &b, const vec3 &move, const axis_boxf &with, fp64 more ) {
      fp64 enter = 0, leave = 1;
      for( uint32 k = 0; k < 3; ++k ) {
        const fp64 ahead = fp64( with.lower.a[k] ) - b.upper.a[k] - more; // to go to its low side
        const fp64 past  = fp64( with.upper.a[k] ) - b.lower.a[k] + more; // and to be past it
        if( move.a[k] == 0 ) {
          leave = ahead > 0 || past < 0 ? -1 : leave;
          continue;
        }
        const fp64 t0 = ahead / move.a[k], t1 = past / move.a[k];
        enter = std::fmax( enter, std::fmin( t0, t1 ) );
        leave = std::fmin( leave, std::fmax( t0, t1 ) );
      }
      return enter <= leave ? enter : 2;
    }

    // Moving boxes and rays against every item by itself: all that are met are handed out, once and
    // no later than they are met, nothing else is, and what lies behind a hit is passed over.
    TEST_CASE( "box_tree_paths" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      xor_shift::Rng32   rng( 31 );
      const uint32       room = 3000;
      box_trees          s    = make_box_trees( room, 1.2, 8, memory );
      uint32            *list = memory.push_array<uint32>( room );
      uint32            *seen = memory.push_array<uint32>( room );
      box_search         none = search_path( s, 3, axis_box{ vec3( 0 ), vec3( 1 ) }, vec3( 1 ) );
      CHECK( next_met( s, none, 1 ).slot == no_box );
      for( uint32 i = 0; i < room; ++i ) {
        s.items[i].box = random_box( rng, 20 );
        list[i]        = i;
      }
      add_boxes( s, 0, list, room / 3, scratch );
      add_boxes( s, 1, list + room / 3, room - room / 3, scratch );

      uint32 wrong = 0, met = 0, looked_at = 0, first_met = 0;
      for( uint32 i = 0; i < 600; ++i ) {
        const uint32 trees = 1 + i % 3;
        const vec3   at    = gjk_test::random_point( rng, 25 );
        const fp64   size  = i % 2 == 0 ? 0 : rng.drand( 0, 2 ); // rays, every second time
        axis_box     b{ at - vec3( size ), at + vec3( size ) };
        vec3         move = gjk_test::random_point( rng, 40 );
        for( uint32 k = 0; k < 3; ++k ) { // some along the axes, and some nowhere
          move.a[k] = ( i / 6 >> k & 1 ) != 0 && i % 5 < 2 ? 0 : move.a[k];
        }
        std::memset( seen, 0, room * sizeof( uint32 ) );
        box_search q = search_path( s, trees, b, move );
        for( box_met m = next_met( s, q, 1 ); m.slot != no_box; m = next_met( s, q, 1 ) ) {
          ++seen[m.slot];
          const fp64 t = time_met( b, move, s.items[m.slot].box, 1e-4 );
          wrong += t > 1 || std::fabs( m.time - t ) > 1e-3 * ( 1 + 1 / len( move ) ) ? 1 : 0;
          wrong += m.time > time_met( b, move, s.items[m.slot].box, 0 ) ? 1 : 0;
        }
        fp64 first = 2;
        for( uint32 slot = 0; slot < room; ++slot ) {
          const bool in = ( trees >> s.items[slot].tree & 1 ) != 0;
          const fp64 t  = in ? time_met( b, move, s.items[slot].box, 0 ) : 2;
          first         = std::fmin( first, t );
          met += t <= 1 ? 1 : 0;
          wrong += seen[slot] > 1 || ( t <= 1 && seen[slot] == 0 ) || ( !in && seen[slot] != 0 );
        }
        // the first one alone
        fp64 best = 2;
        q         = search_path( s, trees, b, move );
        for( box_met m = next_met( s, q, 1 ); m.slot != no_box;
             m         = next_met( s, q, std::fmin( best, 1.0 ) ) ) {
          best = std::fmin( best, time_met( b, move, s.items[m.slot].box, 0 ) );
          ++looked_at;
        }
        wrong += best != first ? 1 : 0;
        first_met += first <= 1 ? 1 : 0;
      }
      CHECK( wrong == 0 );
      CHECK( met > 1000 );
      CHECK( first_met > 200 );
      CHECK( looked_at < met / 3 );
    }

    // Items come, go and move in random numbers, and the trees stay whole and find what they
    // should. Enough of them that a tree is rebuilt in parts, or all at once in the second pass.
    TEST_CASE( "box_tree_random_changes" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      const uint32       room = 3000;
      for( uint32 pass = 0; pass < 2; ++pass ) {
        xor_shift::Rng32 rng( 17 + pass );
        box_trees        s        = make_box_trees( room, 1.2, pass == 0 ? 8 : 1, memory );
        uint32          *list     = memory.push_array<uint32>( room );
        uint32           in_trees = 0, wrong = 0, in_parts = 0;
        fp64             spread = 10;
        for( uint32 step = 0; step < 60; ++step ) {
          const uint32 tree = step % 5 == 0 ? 0 : 1, one_in = 1 + rng.next() % 40;
          uint32       count = 0;
          spread             = step % 20 == 10 ? 30 : spread * 0.97; // they crowd together
          if( step % 3 == 0 ) {                                      // some come
            for( uint32 slot = 0; slot < room; ++slot ) {
              if( s.items[slot].tree == no_tree && rng.next() % one_in == 0 ) {
                s.items[slot].box = random_box( rng, spread );
                list[count++]     = slot;
              }
            }
            add_boxes( s, tree, list, count, scratch );
            in_trees += count;
          } else if( step % 3 == 1 ) { // some move
            for( uint32 slot = 0; slot < room; ++slot ) {
              if( s.items[slot].tree == tree && rng.next() % one_in == 0 ) {
                s.items[slot].box = random_box( rng, spread );
                list[count++]     = slot;
              }
            }
            move_boxes( s, tree, list, count, scratch );
          } else { // a few go, and come one by one
            for( uint32 i = 0; i < 200; ++i ) {
              const uint32 slot = rng.next() % room;
              if( s.items[slot].tree != no_tree ) {
                take_out_box( s, slot );
                --in_trees;
              } else if( i % 2 == 0 ) {
                add_box( s, tree, slot, random_box( rng, spread ), scratch );
                ++in_trees;
              }
            }
          }
          tend_trees( s, scratch );
          in_parts += s.rebuilding != no_tree ? 1 : 0;
          if( step % 10 == 9 ) {
            shift_trees( s, room, vec3( 1, -2, 3 ) );
          }
          wrong += faults_of( s, in_trees );
          wrong += wrong_searches( s, room, rng, spread, scratch );
          wrong += scratch.pos() != 0 ? 1 : 0;
        }
        CHECK( wrong == 0 );
        CHECK( in_trees > room / 2 );
        CHECK( ( in_parts > 5 ) == ( pass == 0 ) );
        // and empty again
        for( uint32 slot = 0; slot < room; ++slot ) {
          if( s.items[slot].tree != no_tree ) {
            take_out_box( s, slot );
          }
        }
        CHECK( faults_of( s, 0 ) == 0 );
        CHECK( wrong_searches( s, room, rng, spread, scratch ) == 0 );
      }
    }

    // Whether two pairs of trees that had the same done to them are the same to the bit.
    inline bool same_trees( const box_trees &a, const box_trees &b, uint32 room ) {
      bool same = a.node_count == b.node_count && a.spare_node == b.spare_node &&
                  a.rebuilding == b.rebuilding;
      for( uint32 k = 0; k < 2; ++k ) {
        same = same && a.tree[k].root == b.tree[k].root && a.tree[k].area == b.tree[k].area &&
               a.tree[k].count == b.tree[k].count;
      }
      for( uint32 i = 0; i < room; ++i ) {
        same = same && a.items[i].tree == b.items[i].tree &&
               ( a.items[i].tree == no_tree || a.items[i].place == b.items[i].place );
      }
      return same && std::memcmp( a.nodes, b.nodes, a.node_count * sizeof( box_node ) ) == 0 &&
             std::memcmp( a.above, b.above, a.node_count * sizeof( uint32 ) ) == 0;
    }

    // Trees made on several threads are the ones that a single thread makes: all at once, in
    // parts, of boxes in one point, and of few.
    TEST_CASE( "box_tree_the_same_on_threads" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  four;
      four.threads = 4;
      thr::pool    pool( memory, four );
      const uint32 room = 6000;
      for( uint32 pass = 0; pass < 4; ++pass ) {
        xor_shift::Rng32 rng( 5 + pass );
        const uint32     steps  = pass % 2 == 0 ? 8 : 1;
        const uint32     count  = pass == 3 ? 200 : room;
        box_trees        alone  = make_box_trees( room, 1.2, steps, memory );
        box_trees        shared = make_box_trees( room, 1.2, steps, memory );
        uint32          *list   = memory.push_array<uint32>( room );
        uint32           wrong = 0, in_parts = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const bool one_point = pass == 1 && i % 3 != 0;
          list[i]              = i;
          alone.items[i].box   = shared.items[i].box =
            one_point ? rounded_out( axis_box{ vec3( 1, 1, 1 ), vec3( 2, 2, 2 ) } ) :
                        random_box( rng, 20 );
        }
        add_boxes( alone, 1, list, count, scratch );
        add_boxes( shared, 1, list, count, scratch, &pool.outside );
        wrong += same_trees( alone, shared, room ) ? 0 : 1;
        for( uint32 step = 0; step < 30; ++step ) {
          uint32 moved = 0;
          for( uint32 i = step % 2; i < count; i += 2 ) {
            alone.items[i].box = shared.items[i].box = random_box( rng, 20 + step );
            list[moved++]                            = i;
          }
          move_boxes( alone, 1, list, moved, scratch );
          move_boxes( shared, 1, list, moved, scratch );
          tend_trees( alone, scratch );
          tend_trees( shared, scratch, &pool.outside );
          in_parts += shared.rebuilding != no_tree ? 1 : 0;
          wrong += same_trees( alone, shared, room ) ? 0 : 1;
          wrong += scratch.pos() != 0 ? 1 : 0;
        }
        CAPTURE( pass );
        CHECK( wrong == 0 );
        CHECK( ( in_parts > 0 ) == ( steps > 1 ) );
        CHECK( faults_of( shared, count ) == 0 );
        CHECK( wrong_searches( shared, room, rng, 20, scratch ) == 0 );
      }
    }

    // Items that wander far in short steps, and now and then one in a long one, are moved from
    // place to place: the tree stays whole and shallow without being rebuilt.
    TEST_CASE( "box_tree_items_wander" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      const uint32       count = 1500;
      xor_shift::Rng32   rng( 11 );
      box_trees          s    = make_box_trees( count, 1.5, 1, memory );
      uint32            *list = memory.push_array<uint32>( count );
      vec3      *at = memory.push_array<vec3>( count ), *way = memory.push_array<vec3>( count );
      const vec3 half( 0.5 );
      for( uint32 i = 0; i < count; ++i ) {
        list[i]        = i;
        at[i]          = gjk_test::random_point( rng, 15 );
        way[i]         = gjk_test::random_point( rng, 0.6 );
        s.items[i].box = rounded_out( axis_box{ at[i] - half, at[i] + half } );
      }
      add_boxes( s, 1, list, count, scratch );
      uint32 wrong = 0, moved = 0;
      for( uint32 step = 0; step < 80; ++step ) {
        for( uint32 i = 0; i < count; ++i ) {
          at[i] = rng.next() % 500 == 0 ? gjk_test::random_point( rng, 40 ) : at[i] + way[i];
          s.items[i].box = rounded_out( axis_box{ at[i] - half, at[i] + half } );
          list[i]        = s.items[i].place;
        }
        uint32 *all = scratch.push_array<uint32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          all[i] = i;
        }
        move_boxes( s, 1, all, count, scratch );
        scratch.pop( scratch.pos() );
        for( uint32 i = 0; i < count; ++i ) {
          moved += list[i] != s.items[i].place ? 1 : 0;
        }
        wrong += faults_of( s, count );
        tree_tally t = {};
        tally_node( s, s.tree[1].root, 1, t );
        wrong += t.deepest > geometric::helpers::most_depth( count ) ? 1 : 0;
      }
      CHECK( wrong == 0 );
      CHECK( moved > count );
      CHECK( wrong_searches( s, count, rng, 40, scratch ) == 0 );
    }

    // A large item among small ones gets a place in the root, wherever it lies among them.
    TEST_CASE( "box_tree_large_items_on_top" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      const uint32       count = 600;
      xor_shift::Rng32   rng( 7 );
      box_trees          s    = make_box_trees( count, 1.5, 1, memory );
      uint32            *list = memory.push_array<uint32>( count );
      for( uint32 i = 0; i < count; ++i ) {
        const vec3 at = i == 300 ? vec3( 0, 0, 0 ) : gjk_test::random_point( rng, 10 );
        const vec3 half( i == 300 ? 6 : 0.3 );
        list[i]        = i;
        s.items[i].box = rounded_out( axis_box{ at - half, at + half } );
      }
      add_boxes( s, 1, list, count, scratch );
      CHECK( s.items[300].place >> 3 == s.tree[1].root );
      CHECK( faults_of( s, count ) == 0 );
      CHECK( wrong_searches( s, count, rng, 12, scratch ) == 0 );
    }

    // Items that draw together and mix make the boxes smaller, so these never tell that the tree
    // has become bad: it is made anew because the items have moved many times. Without that it ends
    // 14 times as large as a new one.
    TEST_CASE( "box_tree_items_draw_together" ) {
      for( uint32 steps = 1; steps <= 8; steps += 7 ) {
        mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
        mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
        const uint32       count = 1500;
        xor_shift::Rng32   rng( 5 );
        box_trees          s     = make_box_trees( count, 1.5, steps, memory );
        box_trees          fresh = make_box_trees( count, 1.5, 1, memory );
        uint32            *list  = memory.push_array<uint32>( count );
        vec3      *from = memory.push_array<vec3>( count ), *to = memory.push_array<vec3>( count );
        const vec3 half( 0.3 );
        for( uint32 i = 0; i < count; ++i ) {
          list[i]        = i;
          from[i]        = gjk_test::random_point( rng, 40 );
          to[i]          = gjk_test::random_point( rng, 8 );
          s.items[i].box = rounded_out( axis_box{ from[i] - half, from[i] + half } );
        }
        add_boxes( s, 1, list, count, scratch );
        uint32 wrong = 0;
        for( uint32 step = 1; step <= 300; ++step ) {
          for( uint32 i = 0; i < count; ++i ) {
            const vec3 at  = from[i] + ( to[i] - from[i] ) * ( step / 300.0 );
            s.items[i].box = rounded_out( axis_box{ at - half, at + half } );
          }
          move_boxes( s, 1, list, count, scratch );
          tend_trees( s, scratch );
          wrong += step % 10 == 0 ? faults_of( s, count ) : 0;
        }
        for( uint32 i = 0; i < count; ++i ) {
          fresh.items[i].box = s.items[i].box;
        }
        add_boxes( fresh, 1, list, count, scratch );
        CHECK( wrong == 0 );
        CHECK( s.tree[1].area < 2 * fresh.tree[1].area );
      }
    }
  } // namespace box_tree_test
} // namespace styx
