#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    inline bool passes_filter( const world &w, uint32 slot, const body_filter &f ) {
      const body &b    = w.bodies[slot];
      const bool  kind = is_static( b ) ? ( f.kinds & body_kinds_static ) != 0 :
                                          ( f.kinds & body_kinds_moving ) != 0;
      return b.used && kind && slot != f.except && ( f.group == 0 || b.group != f.group );
    }

    // The searches from a shape against every body tried by its distance, and those from a body
    // against the search of all pairs: a heap of every kind of shape, some asleep, in groups, on
    // joints and removed.
    TEST_CASE( "physics_queries_match_one_by_one" ) {
      mem::growing_arena    memory( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena    scratch( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena    found( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas        contacts;
      const contact_options o;
      split_mix::Rng64      rng( 9 );
      const shape_kinds     k      = every_kind( 0.05, memory, scratch );
      const uint32          bodies = 60;
      world w = make_world( bodies, 10, memory, contacts.a, contacts.b, contacts.resting );
      for( uint32 i = 0; i < bodies; ++i ) {
        shape s    = k.s[i % kind_count];
        s.position = random_vec3( rng ) * 3;
        s.rotation = random_turn( rng );
        body &b    = *find_body( w, add_body( w, s, i % 4 == 0 ? 0 : 1, scratch ) );
        b.group    = i % 3;
        if( i % 5 == 1 ) {
          ph::sleep_body( b );
        }
      }
      for( uint32 i = 0; i < 10; ++i ) {
        add_ball( w, id_of_body( w, 2 * i ), id_of_body( w, 2 * i + 1 ), vec3( 0, 0, 0 ) );
      }
      for( uint32 i = 0; i < 5; ++i ) {
        remove_body( w, id_of_body( w, 11 * i + 3 ) );
      }
      update_boxes( w, scratch ); // some static bodies sleep now, which no step does

      uint32       wrong = 0, near_bodies = 0, within = 0, closest = 0, none = 0, deep = 0;
      const fp64   reaches[] = { 0, 0.1, 1.5 };
      const uint32 kinds[]   = { body_kinds_static, body_kinds_moving, body_kinds_all };
      for( uint32 i = 0; i < 180; ++i ) {
        shape s    = k.s[i % kind_count];
        s.position = random_vec3( rng ) * 5;
        s.rotation = random_turn( rng );
        body_filter f;
        f.kinds                        = body_kinds( kinds[i % 3] );
        f.except                       = i % 2 == 0 ? no_body : i % bodies;
        f.group                        = i / 3 % 3;
        const fp64               reach = reaches[i / 9 % 3];
        const usize              mark  = found.pos();
        const col::slice<uint32> a     = find_near( w, s, reach, f, found );
        const col::slice<uint32> b     = find_within( w, s, reach, f, found );
        const closest_body       c     = find_closest( w, s, reach, f );

        // near holds within, and both are rising and let through by the filter
        uint32 next_near = 0, next_within = 0, best = no_body;
        fp64   best_d = 1e300;
        for( uint32 j = 0; j < w.body_count; ++j ) {
          const bool in_near = next_near < a.count && a[next_near] == j;
          next_near += in_near ? 1 : 0;
          const bool in_within = next_within < b.count && b[next_within] == j;
          next_within += in_within ? 1 : 0;
          const geo::distance_res d    = geo::distance( s, shape_of( w.bodies[j] ) );
          const bool              pass = passes_filter( w, j, f );
          wrong += in_within != ( pass && d.distance <= reach ) ? 1 : 0;
          wrong += ( in_within && !in_near ) || ( in_near && !pass ) ? 1 : 0;
          const fp64 as = d.status == geo::gjk_deep ? -1e300 : d.distance;
          if( pass && d.distance <= reach && as < best_d ) {
            best   = j;
            best_d = as;
          }
        }
        wrong += next_near != a.count || next_within != b.count ? 1 : 0;
        wrong += c.slot != best ? 1 : 0;
        if( best == no_body ) {
          ++none;
        } else {
          const geo::distance_res d = geo::distance( s, shape_of( w.bodies[best] ) );
          wrong += d.status != c.d.status || d.distance != c.d.distance ? 1 : 0;
          wrong += len( d.normal - c.d.normal ) != 0 ? 1 : 0;
          deep += d.status == geo::gjk_deep ? 1 : 0;
          ++closest;
        }
        near_bodies += uint32( a.count );
        within += uint32( b.count );
        wrong += found.pos() - mark != 4 * ( a.count + b.count ) ? 1 : 0;
        found.pop( found.pos() - mark );
      }
      CHECK( wrong == 0 );
      CHECK( within > 100 );
      CHECK( near_bodies > within );
      CHECK( closest - deep > 20 );
      CHECK( deep > 10 );
      CHECK( none > 20 );

      // one body at a time against all
      find_contacts( w, find_pairs( w, o.reach, 0, scratch ), o, 0, scratch );
      const col::slice<body_pair> all      = find_pairs( w, o.reach, 0, scratch );
      uint32                      touching = 0;
      for( uint32 i = 0; i < w.body_count; ++i ) {
        if( !w.bodies[i].used ) {
          continue;
        }
        const usize                    mark = found.pos(), scratch_mark = scratch.pos();
        const body_id                  id    = id_of_body( w, i );
        const col::slice<contact_pair> cs    = find_contacts_of( w, id, o, found, scratch );
        const col::slice<body_pair>    pairs = find_pairs_of( w, id, o.reach, scratch );
        uint32                         next  = 0;
        // without those of which neither body moves
        usize moving = 0;
        for( usize j = 0; j < pairs.count; ++j ) {
          if( ph::one_moves( w, pairs[j].a, pairs[j].b ) ) {
            pairs[moving++] = pairs[j];
          }
        }
        for( usize j = 0; j < all.count; ++j ) {
          if( all[j].a == i || all[j].b == i ) {
            wrong +=
              next >= moving || pairs[next].a != all[j].a || pairs[next].b != all[j].b ? 1 : 0;
            ++next;
          }
        }
        wrong += next != moving ? 1 : 0;
        next = 0;
        // the search passes over the pairs of which neither body moves
        uint32 at = 0;
        for( usize j = 0; j < cs.count; ++j ) {
          contact_pair have = cs[j];
          while( at < w.contacts.count &&
                 ph::comes_before( w.contacts.items[at], body_pair{ have.a, have.b } ) ) {
            ++at;
          }
          if(
            at < w.contacts.count && w.contacts.items[at].a == have.a &&
            w.contacts.items[at].b == have.b
          ) {
            contact_pair want = w.contacts.items[at];
            wrong += !same_contacts(
                       contact_set{ &have, 1, 0, found }, contact_set{ &want, 1, 0, found }
                     ) ?
                       1 :
                       0;
            ++next;
          } else {
            const body &a = w.bodies[have.a], &b = w.bodies[have.b];
            wrong += a.inverse_mass != 0 || b.inverse_mass != 0 ? 1 : 0;
          }
        }
        for( uint32 j = 0; j < w.contacts.count; ++j ) {
          next -= w.contacts.items[j].a == i || w.contacts.items[j].b == i ? 1 : 0;
        }
        wrong += next != 0 ? 1 : 0;
        touching += uint32( cs.count );
        found.pop( found.pos() - mark );
        scratch.pop( scratch.pos() - scratch_mark );
      }
      CHECK( wrong == 0 );
      CHECK( touching > 60 );
    }

    // What a caller asks: is there room, what is under this point, and what a stale id gives.
    TEST_CASE( "physics_queries_simple" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      contact_arenas     contacts;
      world              w = make_world( 3, 0, memory, contacts.a, contacts.b, contacts.resting );
      const body_filter  any;
      const vec3         half( 1, 1, 1 );
      CHECK( find_closest( w, geo::make_point( vec3( 0, 0, 0 ) ), 1e300, any ).slot == no_body );
      CHECK( find_near( w, geo::make_point( vec3( 0, 0, 0 ) ), 1e300, any, memory ).count == 0 );

      const body_id ground = add_body(
        w, geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 9, 1, 9 ) ), 0, scratch
      );
      const body_id box =
        add_body( w, geo::make_box( vec3( 0, 1, 0 ), quat::identity(), half ), 1, scratch );

      const shape place = geo::make_box( vec3( 2.5, 1.5, 0 ), quat::identity(), half );
      CHECK( find_within( w, place, 0, any, memory ).count == 0 );
      CHECK( find_within( w, place, 0.499, any, memory ).count == 0 );
      CHECK( find_within( w, place, 0.501, any, memory ).count == 2 );

      const closest_body c = find_closest( w, geo::make_point( vec3( 4, 2.5, 0 ) ), 1e300, any );
      CHECK( c.slot == ground.slot );
      CHECK( c.d.distance == Approx( 2.5 ) );
      CHECK( c.d.normal.y == Approx( 1 ) );
      CHECK( find_closest( w, geo::make_point( vec3( 4, 2.5, 0 ) ), 2.4, any ).slot == no_body );
      CHECK( find_closest( w, geo::make_point( vec3( 0, 1, 0 ) ), 1, any ).slot == box.slot );

      const contact_options          o;
      const col::slice<contact_pair> cs = find_contacts_of( w, box, o, memory, scratch );
      REQUIRE( cs.count == 1 );
      CHECK( cs[0].a == ground.slot );
      CHECK( cs[0].m.count == 4 );
      CHECK( w.contacts.count == 0 );
      CHECK( w.searches == 0 );
      remove_body( w, box );
      CHECK( find_contacts_of( w, box, o, memory, scratch ).count == 0 );
      CHECK( find_pairs_of( w, box, 1, memory ).count == 0 );
      CHECK( scratch.pos() == 0 );
    }
  } // namespace physics_test
} // namespace styx
