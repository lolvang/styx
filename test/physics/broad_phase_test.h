#pragma once

namespace styx {
  namespace physics_test {
    // Whether a tree is whole: every box holds what lies below it, everything knows its place,
    // nodes hold two or more, and the counts and the sum of the areas are right.
    struct tree_tally {
      uint32 bodies, nodes, wrong, deepest;
      fp64   area;
    };
    inline void tally_node(
      const geometric::box_trees &p, uint32 node, uint32 depth, tree_tally &t
    ) {
      uint32 children = 0;
      ++t.nodes;
      t.deepest                      = depth > t.deepest ? depth : t.deepest;
      const geometric::axis_boxf all = geometric::helpers::node_box( p, node );
      t.area += geometric::area_of( all );
      t.wrong += p.area[node] != geometric::area_of( all ) ? 1 : 0;
      for( uint32 j = 0; j < 8; ++j ) {
        const uint32 c = p.nodes[node].child[j], place = node << 3 | j;
        if( c == geometric::no_box ) {
          t.wrong +=
            geometric::helpers::box_in( p, place ).lower[0] != geometric::helpers::beyond_all ? 1 :
                                                                                                0;
          continue;
        }
        ++children;
        const geometric::axis_boxf b = geometric::helpers::box_in( p, place );
        if( ( c & geometric::box_leaf ) != 0 ) {
          const geometric::tree_item &k = p.items[c & ~geometric::box_leaf];
          ++t.bodies;
          t.wrong += k.place != place || std::memcmp( &b, &k.box, sizeof( b ) ) != 0 ? 1 : 0;
        } else {
          const geometric::axis_boxf below = geometric::helpers::node_box( p, c );
          t.wrong += p.above[c] != place || std::memcmp( &b, &below, sizeof( b ) ) != 0 ? 1 : 0;
          tally_node( p, c, depth + 1, t );
        }
      }
      t.wrong += children < 2 && p.above[node] != geometric::no_box ? 1 : 0;
    }

    inline uint32 faults_of_trees( const world &w ) {
      const geometric::box_trees &p     = w.broad.trees;
      uint32                      wrong = 0, nodes = 0, bodies = 0, used = 0, spare = 0;
      for( uint32 tree = 0; tree < 2; ++tree ) {
        tree_tally t = {};
        if( p.tree[tree].root != geometric::no_box ) {
          wrong += p.above[p.tree[tree].root] != geometric::no_box ? 1 : 0;
          tally_node( p, p.tree[tree].root, 1, t );
        }
        wrong += t.wrong + ( t.bodies != p.tree[tree].count ? 1 : 0 );
        wrong += std::fabs( t.area - p.tree[tree].area ) > 1e-6 * ( 1 + t.area ) ? 1 : 0;
        nodes += t.nodes;
        bodies += t.bodies;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        used += w.bodies[i].used ? 1 : 0;
      }
      for( uint32 n = p.spare_node; n != geometric::no_box; n = p.above[n] ) {
        ++spare;
      }
      wrong += bodies != used || nodes + spare != p.node_count ? 1 : 0;
      return wrong + ( p.node_count > w.body_capacity ? 1 : 0 );
    }

    // What is wrong with the list of slots that a step looks at: it rises, and has all that moves.
    inline uint32 active_faults( const world &w ) {
      const active_slots &s     = w.active;
      uint32              wrong = s.sorted == s.count ? 0 : 1, listed = 0;
      for( uint32 at = 0; at < s.count; ++at ) {
        wrong += at > 0 && s.slots[at] <= s.slots[at - 1] ? 1 : 0;
        wrong += s.listed[s.slots[at]] == 0 ? 1 : 0;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        listed += s.listed[i];
        wrong += w.bodies[i].inverse_mass != 0 && s.listed[i] == 0 ? 1 : 0;
      }
      return wrong + ( listed != s.count ? 1 : 0 );
    }

    // The bodies in the ring that a body fell asleep in, 0 when it doesn't close.
    inline uint32 ring_of( const world &w, uint32 slot ) {
      uint32 at = slot, count = 0;
      do {
        at = w.bodies[at].next_asleep;
        ++count;
      } while( at != slot && at != no_island && count <= w.body_count );
      return at == slot ? count : 0;
    }

    // The pairs against every body compared with every other.
    inline uint32 pairs_that_differ( world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch ) {
      const usize                 mark  = scratch.pos();
      const col::slice<body_pair> found = find_pairs( w, reach, ahead, scratch );
      const col::slice<body_pair> all   = ph::compare_all( w, reach, ahead, scratch );
      const bool                  same =
        found.count == all.count &&
        ( all.count == 0 || std::memcmp( found.data, all.data, 8 * all.count ) == 0 );
      const uint32 count = uint32( all.count ), faults = active_faults( w );
      scratch.pop( scratch.pos() - mark );
      return same ? faults : count + 1;
    }

    // Searches from a shape and from a body, with the broad phase and without.
    inline uint32 searches_that_differ( world &w, split_mix::Rng64 &rng, mem::arena_ref scratch ) {
      const usize mark  = scratch.pos();
      uint32      wrong = 0;
      for( uint32 i = 0; i < 8; ++i ) {
        const vec3  at    = 12.0 * random_vec3( rng );
        const shape s     = i % 2 == 0 ? geo::make_sphere( at, rng.drand( 0, 2 ) ) :
                                         geo::make_box( at, random_turn( rng ), vec3( 2, 1, 0.5 ) );
        const fp64  reach = i < 2 ? 0 : i < 7 ? rng.drand( 0, 3 ) : 1e300;
        body_filter f;
        f.kinds                  = body_kinds( 1 + rng.next() % 3 );
        f.group                  = uint32( rng.next() % 3 );
        f.except                 = uint32( rng.next() % w.body_count );
        const body_id         id = id_of_body( w, uint32( rng.next() % w.body_count ) );
        col::slice<uint32>    near_by[2], within[2];
        col::slice<body_pair> pairs[2];
        closest_body          closest[2];
        for( uint32 k = 0; k < 2; ++k ) {
          w.broad.options.enabled = k == 0;
          near_by[k]              = find_near( w, s, reach, f, scratch );
          within[k]               = find_within( w, s, reach, f, scratch );
          pairs[k]                = find_pairs_of( w, id, reach, scratch );
          closest[k]              = find_closest( w, s, reach, f );
        }
        w.broad.options.enabled = true;
        const usize a = near_by[1].count, b = within[1].count, c = pairs[1].count;
        wrong += near_by[0].count != a || within[0].count != b || pairs[0].count != c ? 1 : 0;
        if( wrong == 0 ) {
          wrong += a > 0 && std::memcmp( near_by[0].data, near_by[1].data, 4 * a ) != 0 ? 1 : 0;
          wrong += b > 0 && std::memcmp( within[0].data, within[1].data, 4 * b ) != 0 ? 1 : 0;
          wrong += c > 0 && std::memcmp( pairs[0].data, pairs[1].data, 8 * c ) != 0 ? 1 : 0;
        }
        wrong += closest[0].slot != closest[1].slot ? 1 : 0;
        wrong += closest[0].d.distance != closest[1].d.distance ? 1 : 0;
      }
      scratch.pop( scratch.pos() - mark );
      return wrong;
    }

    // Bodies that fly, are moved, added, removed, put to sleep, woken and made static, with room
    // for all pairs that are kept, or not always, or never.
    inline void random_changes_leave_trees_right( uint32 steps ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      const uint32       room[3] = { 16, 2, 0 };
      for( uint32 k = 0; k < 3; ++k ) {
        split_mix::Rng64    rng( 3 + k );
        broad_phase_options o;
        o.pairs_per_body = room[k];
        o.rebuild_steps  = k == 2 ? 1 : 16;
        world  w = make_world( 300, 10, memory, contacts.a, contacts.b, contacts.resting, o );
        uint32 wrong_pairs = 0, faults = 0, wrong_searches = 0, kept = 0;
        for( uint32 step = 0; step < steps; ++step ) {
          const uint32 changes = step == 0 ? 200 : uint32( rng.next() % 6 );
          for( uint32 i = 0; i < changes; ++i ) {
            const uint32 slot = w.body_count == 0 ? 0 : uint32( rng.next() % w.body_count );
            const uint64 what = step == 0 ? 0 : rng.next() % 8;
            body        *b    = what > 1 && w.bodies[slot].used ? &w.bodies[slot] : nullptr;
            if( what == 0 && ( w.body_count < 300 || w.free_body_count > 0 ) ) {
              const vec3    at = 10.0 * random_vec3( rng );
              const quat    q  = random_turn( rng );
              const vec3    h( rng.drand( 0.1, 1 ), rng.drand( 0.1, 1 ), rng.drand( 0.1, 3 ) );
              const body_id id =
                add_body( w, geo::make_box( at, q, h ), fp64( rng.next() % 3 ), scratch );
              find_body( w, id )->velocity = 5.0 * random_vec3( rng );
              find_body( w, id )->group    = uint32( rng.next() % 4 );
            } else if( what == 1 && w.bodies[slot].used ) {
              remove_body( w, id_of_body( w, slot ) );
            } else if( what == 2 && b != nullptr && !is_static( *b ) && !b->asleep ) {
              ph::sleep_body( *b );
            } else if( what == 3 && b != nullptr ) {
              wake( w, id_of_body( w, slot ) );
            } else if( what == 4 && b != nullptr ) { // the other sort of body
              wake( w, id_of_body( w, slot ) );
              b->inverse_mass = b->inverse_mass == 0 ? 1 : 0;
            } else if( what == 5 && b != nullptr ) {
              ph::note_active( w, slot );
              b->position = 10.0 * random_vec3( rng );
            } else if( what == 6 && b != nullptr ) {
              ph::note_active( w, slot );
              b->core  = geo::make_sphere( b->position, rng.drand( 0.1, 2 ) ).core;
              b->bound = geometric::bound_of( b->core );
            }
          }
          for( uint32 i = 0; i < w.body_count; ++i ) {
            body &b = w.bodies[i];
            if( b.used && !is_static( b ) && !b.asleep ) {
              b.position += b.velocity * ( 1.0 / 60 );
              b.rotation = norm( b.rotation + 0.01 * random_turn( rng ) );
            }
          }
          if( step % 3 != 0 ) { // else find_pairs does
            update_boxes( w, scratch );
            wrong_searches += searches_that_differ( w, rng, scratch );
          }
          faults += step % 3 != 0 ? faults_of_trees( w ) : 0;
          const fp64 reach = step < steps / 2 ? 0.02 : fp64( rng.next() % 3 );
          wrong_pairs += pairs_that_differ( w, reach, step % 4 * 0.1, scratch ) > 0 ? 1 : 0;
          faults += faults_of_trees( w );
          kept += w.broad.pairs_known ? 1 : 0;
        }
        CHECK( wrong_pairs == 0 );
        CHECK( wrong_searches == 0 );
        CHECK( faults == 0 );
        CHECK( ( k == 0 ? kept == steps : k == 1 ? kept > 0 && kept < steps : kept == 0 ) );
        CHECK( scratch.pos() == 0 );
      }
    }
    TEST_CASE( "physics_broad_phase_random" ) { random_changes_leave_trees_right( 40 ); }

    // Enough bodies that a tree is rebuilt in parts, thrown together and apart again, and put in
    // one by one in the order that makes the deepest tree.
    TEST_CASE( "physics_broad_phase_rebuilds" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      split_mix::Rng64   rng( 9 );
      const uint32       count = 2500;
      world w = make_world( count, 0, memory, contacts.a, contacts.b, contacts.resting );
      for( uint32 i = 0; i < count; ++i ) {
        const vec3    at( 1.0 * i, 0, 0 );
        const body_id id             = add_body( w, geo::make_sphere( at, 0.4 ), 1, scratch );
        find_body( w, id )->velocity = 100.0 * random_vec3( rng ) - 0.5 * at;
      }
      tree_tally t = {};
      tally_node( w.broad.trees, w.broad.trees.tree[1].root, 1, t );
      CHECK( t.deepest <= geometric::helpers::most_depth( count ) );
      uint32 wrong = 0, faults = 0, in_parts = 0;
      for( uint32 step = 0; step < 60; ++step ) {
        for( uint32 i = 0; i < count; ++i ) {
          body &b = w.bodies[i];
          b.position += b.velocity * ( 1.0 / 60 );
        }
        if( step % 20 == 10 ) { // while the parts are waiting
          for( uint32 i = 0; i < 400; ++i ) {
            remove_body( w, id_of_body( w, uint32( rng.next() % count ) ) );
          }
        }
        if( step % 10 == 0 ) {
          wrong += pairs_that_differ( w, 0.02, 1.0 / 60, scratch ) > 0 ? 1 : 0;
        } else {
          const usize mark = scratch.pos();
          find_pairs( w, 0.02, 0, scratch );
          scratch.pop( scratch.pos() - mark );
        }
        faults += faults_of_trees( w );
        in_parts += w.broad.trees.rebuilding != geometric::no_tree ? 1 : 0;
      }
      CHECK( wrong == 0 );
      CHECK( faults == 0 );
      CHECK( in_parts > 10 );
    }

    // Bodies whose place is no number, or beyond what a float holds, disturb no others.
    TEST_CASE( "physics_broad_phase_far_out" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      world              w = make_world( 40, 0, memory, contacts.a, contacts.b, contacts.resting );
      const fp64         inf   = std::numeric_limits<fp64>::infinity();
      const fp64         x[8]  = { 0, 0.5, 1e18, 1e18 + 200, 1e200, inf, -inf, std::nan( "" ) };
      uint32             wrong = 0;
      for( uint32 i = 0; i < 40; ++i ) {
        const vec3 at( x[i % 8], fp64( i / 8 ), 0 );
        add_body( w, geo::make_sphere( at, 0.6 ), i % 3, scratch );
        w.bodies[i].velocity = vec3( x[( i / 3 ) % 8], 0, 0 );
      }
      for( uint32 step = 0; step < 4; ++step ) {
        wrong += pairs_that_differ( w, 0.02, 1.0 / 60, scratch ) > 0 ? 1 : 0;
        for( uint32 i = 0; i < 40; ++i ) {
          wake( w, id_of_body( w, i ) ); // some are static
          w.bodies[i].position.y += 0.3;
        }
      }
      CHECK( wrong == 0 );
      CHECK( pairs_that_differ( w, 0.02, 1.0 / 60, scratch ) == 0 );
    }

    // Steps look only at what moves. A static or sleeping body that is changed is found where it is
    // once wake was called for it, and one that wasn't reported is told of.
    TEST_CASE( "physics_active_slots" ) {
      step_scene    s( 8 );
      const body_id ground = s.add_ground();
      const body_id low = s.add_cube( vec3( 0, 0.5, 0 ) ), top = s.add_cube( vec3( 0, 1.5, 0 ) );
      const body_id wall =
        s.add( geo::make_box( vec3( 9, 2, 0 ), quat::identity(), vec3( 0.5, 2, 2 ) ), 0 );
      s.run( 1 );
      CHECK( s.w.active.count == 2 );
      s.run( 60 );
      REQUIRE( ( s.at( low ).asleep && s.at( top ).asleep ) );
      CHECK( s.w.active.count == 0 );
      CHECK( find_unreported( s.w ) == no_body );
      // a wall into the path of a ball, reported or not
      for( uint32 told = 0; told < 2; ++told ) {
        if( told == 1 ) {
          CHECK( wake( s.w, wall ) );
        }
        s.at( wall ).position.x = 5 + told;
        CHECK( find_unreported( s.w ) == ( told == 1 ? no_body : wall.slot ) );
        const body_id ball    = s.add_ball_at( vec3( 3, 2, 0 ), 1000 );
        s.at( ball ).velocity = vec3( 12, 0, 0 );
        s.run( 30 );
        CHECK( ( s.at( ball ).position.x < 6 ) == ( told == 1 ) );
        remove_body( s.w, ball );
      }
      CHECK( ( s.at( low ).asleep && s.at( top ).asleep ) );
      // the ground goes: what rests on it is woken by hand, and wakes the rest
      wake( s.w, ground );
      s.at( ground ).position.y -= 5;
      wake( s.w, top );
      s.run( 20 );
      CHECK_FALSE( s.at( low ).asleep );
      CHECK( s.at( low ).position.y < 0.3 );
      s.run( 150 );
      CHECK( s.at( low ).position.y == Approx( -4.5 ).margin( 0.01 ) );
      CHECK( s.w.active.count == 0 );
      // one of three is removed and its slot used again: the others keep their ring, without it
      const body_id last = s.add_cube( vec3( 0, -2.5, 0 ) );
      s.run( 90 );
      REQUIRE( s.at( last ).asleep );
      CHECK( ring_of( s.w, top.slot ) == 3 );
      remove_body( s.w, low );
      CHECK( s.add_cube( vec3( 5, -4.5, 0 ) ).slot == low.slot );
      CHECK( ring_of( s.w, top.slot ) == 2 );
      s.run( 150 );
      CHECK( ring_of( s.w, last.slot ) == 2 );
      CHECK( ring_of( s.w, low.slot ) == 0 );
    }

    // A pile falls and comes to rest the same to the bit with a broad phase and without, under both
    // solvers, and a searched body is found where the step left it.
    inline void trees_change_no_step( uint32 steps ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 28 );
      for( uint32 solver = 0; solver < 2; ++solver ) {
        contact_arenas contacts[2], avbd[2];
        uint32         wrong = 0, faults = 0;
        world          w[2] =
          { make_world( 80, 4, memory, contacts[0].a, contacts[0].b, contacts[0].resting ),
            make_world(
              80, 4, memory, contacts[1].a, contacts[1].b, contacts[1].resting,
              broad_phase_options{ false, 0, 0, 0, 0, 0 }
            ) };
        avbd_state state[2] =
          { make_avbd_state( w[0], memory, avbd[0].a, avbd[0].b, avbd[0].resting ),
            make_avbd_state( w[1], memory, avbd[1].a, avbd[1].b, avbd[1].resting ) };
        step_options o;
        o.solver = solver == 0 ? solver_soft : solver_avbd;
        for( uint32 k = 0; k < 2; ++k ) {
          const quat same = quat::identity();
          for( uint32 i = 0; i < 4; ++i ) {
            const vec3 at( i % 2 * 4.0 - 2, -1, i / 2 * 4.0 - 2 );
            add_body( w[k], geo::make_box( at, same, vec3( 2, 1, 2 ) ), 0, scratch );
          }
          for( uint32 i = 0; i < 48; ++i ) {
            const vec3  at( i % 4 * 0.9 - 1.3, 0.6 + i / 16 * 0.9, i / 4 % 4 * 0.9 - 1.3 );
            const shape s = i % 3 == 0 ? geo::make_sphere( at, 0.4 ) :
                                         geo::make_box( at, same, vec3( 0.4, 0.4, 0.4 ) );
            add_body( w[k], s, 1000, scratch );
          }
          add_ball( w[k], id_of_body( w[k], 10 ), id_of_body( w[k], 11 ), vec3( 1, 1, 0 ) );
        }
        for( uint32 i = 0; i < steps; ++i ) {
          for( uint32 k = 0; k < 2; ++k ) {
            if( i == steps * 2 / 3 ) {
              remove_body( w[k], id_of_body( w[k], 5 ) );
              add_body( w[k], geo::make_sphere( vec3( 0, 5, 0 ), 0.5 ), 5000, scratch );
              w[k].bodies[5].velocity = vec3( 0, -20, 0 );
            }
            step( w[k], &state[k], 1.0 / 60, o, scratch );
          }
          faults += faults_of_trees( w[0] );
          wrong += w[0].contacts.count != w[1].contacts.count ? 1 : 0;
          for( uint32 j = 0; j < w[0].body_count; ++j ) {
            const body &a = w[0].bodies[j], &b = w[1].bodies[j];
            wrong += std::memcmp( &a.position, &b.position, sizeof( vec3 ) ) != 0 ||
                         std::memcmp( &a.rotation, &b.rotation, sizeof( quat ) ) != 0 ?
                       1 :
                       0;
            if( i % 10 != 9 ) {
              continue;
            }
            const shape        here = geo::make_point( a.position );
            const body_filter  any;
            const closest_body c = find_closest( w[0], here, 1, any );
            wrong += c.slot != find_closest( w[1], here, 1, any ).slot ? 1 : 0;
          }
        }
        CHECK( wrong == 0 );
        CHECK( faults == 0 );
        CHECK( w[0].contacts.count > 20 );
        CHECK( w[1].broad.trees.nodes == nullptr );
      }
    }
    TEST_CASE( "physics_broad_phase_same_steps" ) { trees_change_no_step( 30 ); }
  } // namespace physics_test
} // namespace styx
