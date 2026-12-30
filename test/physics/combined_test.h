#pragma once
#include <cmath>
#include <cstring>

// Bodies of several parts (geometric/combined.h).

namespace styx {
  namespace physics_test {
    inline geo::shape make_table( mem::arena_ref arena, mem::arena_ref scratch ) {
      shape parts[5];
      parts[0] = geo::make_box( vec3( 0, 0.95, 0 ), quat::identity(), vec3( 0.8, 0.05, 0.5 ) );
      for( uint32 i = 0; i < 4; ++i ) {
        const vec3 at( i & 1 ? 0.7 : -0.7, 0.45, i & 2 ? 0.4 : -0.4 );
        parts[1 + i] = geo::make_box( at, quat::identity(), vec3( 0.05, 0.45, 0.05 ) );
      }
      return geo::make_combined( parts, 5, arena, scratch );
    }

    // A box in n x n x n blocks.
    inline geo::shape make_blocks(
      const vec3 &at, const vec3 &half, uint32 n, mem::arena_ref arena, mem::arena_ref scratch
    ) {
      shape *parts = scratch.push_array<shape>( n * n * n );
      for( uint32 i = 0; i < n * n * n; ++i ) {
        const vec3 k( i % n + 0.5, i / n % n + 0.5, i / ( n * n ) + 0.5 );
        const vec3 where(
          half.x * ( 2 * k.x / n - 1 ), half.y * ( 2 * k.y / n - 1 ), half.z * ( 2 * k.z / n - 1 )
        );
        parts[i] = geo::make_box( at + where, quat::identity(), half / fp64( n ) );
      }
      const geo::shape c = geo::make_combined( parts, n * n * n, arena, scratch );
      scratch.pop( n * n * n * sizeof( shape ) );
      return c;
    }

    inline bool same_points( const contact_pair &a, const contact_pair &b ) {
      bool r = a.key.count == b.key.count && len( a.m.normal - b.m.normal ) < 1e-6;
      for( uint32 k = 0; r && k < a.key.count; ++k ) {
        const vec3 pa = a.m.points[k].point_a, pb = a.m.points[k].point_b;
        bool       is = false;
        for( uint32 j = 0; j < b.key.count; ++j ) {
          is = is || ( len( pa - b.m.points[j].point_a ) < 1e-6 &&
                       len( pb - b.m.points[j].point_b ) < 1e-6 );
        }
        r = is;
      }
      return r;
    }

    // Against a world with each part as a body of its own, whose own contacts with each other are
    // left out: the same contacts, asked for part by part, and the same answers to every search.
    TEST_CASE( "physics_combined_as_its_parts" ) {
      split_mix::Rng64 rng( 5 );
      uint32           contacts = 0, wrong = 0, rays = 0, casts = 0, close = 0, near_by = 0;
      for( uint32 pass = 0; pass < 60; ++pass ) {
        step_scene s( 8 ), apart( 200 );
        for( step_scene *of : { &s, &apart } ) {
          of->w.gravity                     = vec3( 0, 0, 0 );
          of->o.contacts.cap.merged.enabled = false;
        }
        uint32 body_of[200], part_in[200];
        for( uint32 i = 0; i < 6; ++i ) {
          const uint32 n = i % 2 == 0 ? 2 : 3;
          geo::shape   c =
            i == 5 ? make_table( s.memory, s.scratch ) :
                     make_blocks( vec3( 0, 0, 0 ), vec3( 0.6, 0.4, 0.5 ), n, s.memory, s.scratch );
          const vec3 at( rng.drand( -1.2, 1.2 ), rng.drand( -1.2, 1.2 ), rng.drand( -1.2, 1.2 ) );
          c.position = at;
          c.rotation = norm(
            quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
          );
          const body_id id = i == 3 ? s.add( part_of( c, 0 ), 1000 ) :
                                      add_body( s.w, c, i == 0 ? 0 : 1000, s.scratch );
          for( uint32 k = 0; k < part_count( s.at( id ) ); ++k ) {
            const body_id p     = apart.add( shape_of( s.at( id ), k ), i == 0 ? 0 : 1000 );
            apart.at( p ).group = i + 1;
            body_of[p.slot]     = id.slot;
            part_in[p.slot]     = k;
          }
        }
        for( step_scene *of : { &s, &apart } ) {
          update_boxes( of->w, of->scratch );
          const col::slice<body_pair> p = find_pairs( of->w, 0.02, 0, of->scratch );
          find_contacts( of->w, p, of->o.contacts, 0, of->scratch );
        }
        const contact_set &have = s.w.contacts, &want = apart.w.contacts;
        wrong += have.count != want.count;
        contacts += have.count;
        for( uint32 i = 0; i < want.count;
             ++i ) { // in another order: there by the parts of a first
          const contact_pair   b = contact_at( want, i );
          const ph::body_parts p =
            { body_of[b.key.a], body_of[b.key.b], uint16( part_in[b.key.a] ),
              uint16( part_in[b.key.b] ) };
          const uint32 at = ph::first_not_before( have, 0, p );
          wrong += at == have.count || !ph::continues( s.w, have.keys[at], { p.a, p.b } ) ||
                   have.keys[at].part_a != p.part_a || have.keys[at].part_b != p.part_b ||
                   !same_points( contact_at( have, at ), b );
        }
        for( uint32 i = 0; i < s.w.body_count; ++i ) { // one body's
          const usize                    mark = s.memory.pos();
          const col::slice<contact_pair> own =
            find_contacts_of( s.w, id_of_body( s.w, i ), s.o.contacts, s.memory, s.scratch );
          uint32 at = 0;
          for( uint32 k = 0; k < have.count; ++k ) {
            const contact_key &c = have.keys[k];
            if( c.a != i && c.b != i ) {
              continue;
            }
            wrong += at >= own.count || own.data[at].key.part_a != c.part_a ||
                     own.data[at].key.part_b != c.part_b ||
                     !same_points( own.data[at], contact_at( have, k ) );
            ++at;
          }
          wrong += at != own.count;
          s.memory.pop( s.memory.pos() - mark );
        }
        for( uint32 i = 0; i < 20; ++i ) {
          const vec3      from( rng.drand( -4, 4 ), rng.drand( -4, 4 ), rng.drand( -4, 4 ) );
          const vec3      move = ( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0 ) - from ) * 1.5;
          const shape     ball = geo::make_sphere( from * 0.5, 0.1 );
          body_filter     f;
          const ray_body  r = cast_ray( s.w, from, move, f );
          const ray_body  t = cast_ray( apart.w, from, move, f );
          const cast_body c =
            cast_shape( s.w, ball, geo::make_motion( ball, move, vec3( 0, 1, 0 ) ), f );
          const cast_body d =
            cast_shape( apart.w, ball, geo::make_motion( ball, move, vec3( 0, 1, 0 ) ), f );
          const closest_body e = find_closest( s.w, ball, 1, f );
          const closest_body g = find_closest( apart.w, ball, 1, f );
          wrong += ( r.slot == no_body ) != ( t.slot == no_body ) || r.hit.time != t.hit.time;
          wrong += ( c.slot == no_body ) != ( d.slot == no_body ) || c.hit.time != d.hit.time;
          wrong += ( e.slot == no_body ) != ( g.slot == no_body ) || e.d.distance != g.d.distance;
          wrong += r.slot != no_body && ( r.slot != body_of[t.slot] || r.part != part_in[t.slot] );
          wrong += c.slot != no_body && ( c.slot != body_of[d.slot] || c.part != part_in[d.slot] );
          rays += r.slot != no_body;
          casts += c.slot != no_body;
          close += e.slot != no_body;
          const col::slice<uint32> in     = find_within( s.w, ball, 0.2, f, s.memory );
          const col::slice<uint32> single = find_within( apart.w, ball, 0.2, f, apart.memory );
          uint32                   last = no_body, many = 0;
          for( usize k = 0; k < single.count; ++k ) {
            if( body_of[single.data[k]] != last ) {
              last = body_of[single.data[k]];
              wrong += many >= in.count || in.data[many] != last;
              ++many;
            }
          }
          wrong += many != in.count;
          near_by += many;
        }
      }
      CHECK( wrong == 0 );
      CHECK( contacts > 1000 );
      CHECK( rays > 200 );
      CHECK( casts > 200 );
      CHECK( close > 200 );
      CHECK( near_by > 200 );
    }

    // A table lands on its legs, a box stays on it, and both fall asleep and wake again.
    TEST_CASE( "physics_combined_rests" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        CAPTURE( k );
        avbd_scene s( 8 );
        s.o.solver        = k == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled = true;
        s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
        geo::shape t = make_table( s.memory, s.scratch );
        const fp64 y = t.position.y; // with its feet at 0
        t.position.y += 0.3;
        const body_id table = add_body( s.w, t, 700, s.scratch );
        const shape crate = geo::make_box( vec3( 0.2, 1.6, 0.1 ), quat::identity(), vec3( 0.25 ) );
        const body_id box = add_body( s.w, crate, 500, s.scratch );
        CHECK(
          find_body( s.w, table )->inverse_mass * 700 * combined_of( t.core ).mass.volume ==
          Approx( 1 )
        );
        uint32 lost = 0;
        for( uint32 i = 0; i < 300; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
          for( uint32 c = 0; c < s.w.contacts.count && i > 100; ++c ) {
            lost += s.w.contacts.keys[c].from == no_contact; // each goes on from its own last one
          }
        }
        const body &a = *find_body( s.w, table ), &b = *find_body( s.w, box );
        CHECK( lost == 0 );
        CHECK( std::fabs( a.position.y - y ) < 0.01 );
        CHECK( std::fabs( b.position.y - 1.25 ) < 0.015 );
        CHECK( rotate( vec3( 0, 1, 0 ), a.rotation ).y > 0.9999 );
        CHECK( a.asleep );
        CHECK( b.asleep );
        CHECK( s.w.resting.held == 2 ); // on the ground with all legs, and the box
        const body_id ball =
          add_body( s.w, geo::make_sphere( vec3( -3, 0.9, 0 ), 0.2 ), 3000, s.scratch );
        find_body( s.w, ball )->velocity = vec3( 15, 2, 0 );
        for( uint32 i = 0; i < 60; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
        }
        CHECK( len( find_body( s.w, table )->position - t.position ) > 0.3 );
      }
    }

    // Blocks in 64 pieces stand on each other askew with one contact each, of four points, and fall
    // asleep where they are.
    TEST_CASE( "physics_combined_one_contact_a_side" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        CAPTURE( k );
        avbd_scene s( 8 );
        s.o.solver        = k == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled = true;
        s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
        geo::shape c = make_blocks( vec3( 0, 0, 0 ), vec3( 0.5 ), 4, s.memory, s.scratch );
        body_id    id[4];
        for( uint32 i = 0; i < 4; ++i ) {
          c.position = vec3( 0, 0.5 + i, 0 );
          c.rotation = quat::rotation_y( 0.3 * i );
          id[i]      = add_body( s.w, c, 1000, s.scratch );
        }
        uint32 wrong = 0;
        for( uint32 i = 0; i < 120; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
          if( i > 5 && i < 25 ) { // before they sleep
            wrong += s.w.contacts.count != 4;
            for( uint32 j = 0; j < s.w.contacts.count; ++j ) {
              wrong += s.w.contacts.keys[j].count != 4;
            }
          }
        }
        CHECK( wrong == 0 );
        for( uint32 i = 0; i < 4; ++i ) {
          const body &b = *find_body( s.w, id[i] );
          CHECK( len( b.position - vec3( 0, 0.5 + i, 0 ) ) < 0.01 );
          CHECK( b.asleep );
        }
      }
    }

    // Fast ones, straight and turning, are held by a thin wall: also a part far out that the turn
    // alone takes there.
    TEST_CASE( "physics_combined_fast_hits" ) {
      for( uint32 k = 0; k < 16; ++k ) {
        CAPTURE( k );
        avbd_scene s( 4 );
        s.o.solver  = k % 2 == 0 ? solver_soft : solver_avbd;
        s.w.gravity = vec3( 0, 0, 0 );
        s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.02, 6, 6 ) ), 0 );
        geo::shape c       = make_table( s.memory, s.scratch );
        c.position         = vec3( -1.5 - ( k / 2 ) * 0.09, 0, 0 );
        const body_id id   = add_body( s.w, c, 700, s.scratch );
        body         &b    = *find_body( s.w, id );
        b.velocity         = vec3( 50, 0, 0 );
        b.angular_velocity = k / 2 % 2 == 0 ? vec3( 0, 0, 0 ) : vec3( 0, 3, 20 );
        for( uint32 i = 0; i < 20; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
        }
        fp64 furthest = -10;
        for( uint32 i = 0; i < part_count( b ); ++i ) {
          furthest = std::fmax( furthest, support( shape_of( b, i ), vec3( 1, 0, 0 ) ).x );
        }
        CHECK( furthest < 0.05 );
      }
    }

    // A crate slides fast over the floor of a room and is stopped by its wall, which is a part of
    // the same shape: what is about to touch counts also where the bodies touch already.
    TEST_CASE( "physics_combined_slides_into_a_wall" ) {
      for( uint32 k = 0; k < 8; ++k ) {
        CAPTURE( k );
        avbd_scene s( 4 );
        s.o.solver          = k % 2 == 0 ? solver_soft : solver_avbd;
        const quat  none    = quat::identity();
        const shape room[2] = {
          geo::make_box( vec3( 0, -0.5, 0 ), none, vec3( 10, 0.5, 5 ) ),
          geo::make_box( vec3( 8.05, 2, 0 ), none, vec3( 0.05, 2, 5 ) ),
        };
        const body_id ground =
          add_body( s.w, geo::make_combined( room, 2, s.memory, s.scratch ), 0, s.scratch );
        const uint32  n = k / 2 % 2 == 0 ? 1 : 3;
        const vec3    at( k / 4 * 0.3, 0.4, 0 );
        const body_id id =
          add_body( s.w, make_blocks( at, vec3( 0.4 ), n, s.memory, s.scratch ), 1000, s.scratch );
        s.w.bodies[ground.slot].friction = 0;
        for( uint32 i = 0; i < 30; ++i ) { // it comes to rest first
          step( s.w, &s.state, s.dt, s.o, s.scratch );
        }
        find_body( s.w, id )->velocity = vec3( 60, 0, 0 );
        fp64 furthest                  = 0;
        for( uint32 i = 0; i < 30; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
          furthest = std::fmax( furthest, find_body( s.w, id )->position.x );
        }
        CHECK( furthest > 7.5 );
        CHECK( furthest < 7.65 );
      }
    }

    // A box slides over a slab that floats, in one piece and in 64 blocks, and either may be the
    // one that is made of blocks: nothing catches where they meet.
    TEST_CASE( "physics_combined_slides_over_its_seams" ) {
      for( uint32 k = 0; k < 8; ++k ) {
        CAPTURE( k );
        fp64 speed[2] = { 0, 0 }, height[2] = { 0, 0 };
        for( uint32 whole = 0; whole < 2; ++whole ) {
          avbd_scene s( 4 );
          s.o.solver  = k % 2 == 0 ? solver_soft : solver_avbd;
          s.w.gravity = vec3( 0, 0, 0 );
          const vec3    slab( 3, 0.5, 3 ), crate( 0.4, 0.2, 0.4 );
          const vec3    at( -2, 0.7, 0.13 );
          const uint32  n = k / 2 % 2 == 0 ? 4 : 1, m = k / 4 == 0 ? 1 : 3;
          const body_id ground = add_body(
            s.w, make_blocks( vec3( 0, 0, 0 ), slab, whole ? 1 : n, s.memory, s.scratch ),
            k % 4 < 2 ? 2000 : 0, s.scratch
          );
          const body_id slides = add_body(
            s.w, make_blocks( at, crate, whole ? 1 : m, s.memory, s.scratch ), 1000, s.scratch
          );
          s.w.bodies[ground.slot].friction = 0;
          s.w.bodies[slides.slot].velocity = vec3( 4, 0, 0 );
          for( uint32 i = 0; i < 50; ++i ) {
            s.w.bodies[slides.slot].velocity.y -= 10.0 / 60; // only this one falls
            step( s.w, &s.state, s.dt, s.o, s.scratch );
          }
          speed[whole]  = s.w.bodies[slides.slot].velocity.x;
          height[whole] = s.w.bodies[slides.slot].position.y;
        }
        CHECK( speed[1] > 3.9 );
        CHECK( std::fabs( speed[0] - speed[1] ) < 0.05 );
        CHECK( std::fabs( height[0] - height[1] ) < 0.005 );
      }
    }

    inline void add_combined_heap( avbd_scene &s, uint32 count ) {
      s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
      const geo::shape table = make_table( s.memory, s.scratch );
      const geo::shape block =
        make_blocks( vec3( 0, 0, 0 ), vec3( 0.5, 0.3, 0.4 ), 3, s.memory, s.scratch );
      split_mix::Rng64 rng( 9 );
      for( uint32 i = 0; i < count; ++i ) {
        geo::shape c = i % 2 == 0 ? table : block;
        c.position   = vec3( i % 3 * 1.8 - 1.8, 0.8 + 1.1 * ( i / 9 ), i / 3 % 3 * 1.3 );
        c.rotation   = quat::rotation_y( rng.drand( -0.4, 0.4 ) );
        if( i % 5 == 4 ) {
          s.add( geo::make_sphere( c.position, 0.3 ), 1000 );
        } else {
          add_body( s.w, c, 600, s.scratch );
        }
      }
    }

    TEST_CASE( "physics_combined_same_on_threads" ) {
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool pool( memory, how );
      for( solver_kind solver : { solver_soft, solver_avbd } ) {
        avbd_scene alone( 64 ), shared( 64 );
        for( avbd_scene *s : { &alone, &shared } ) {
          add_combined_heap( *s, 36 );
          s->o.solver        = solver;
          s->o.sleep.enabled = true;
        }
        uint32 different = 0, faults = 0;
        for( uint32 i = 0; i < 90; ++i ) {
          step( alone.w, &alone.state, alone.dt, alone.o, alone.scratch );
          step( shared.w, &shared.state, shared.dt, shared.o, shared.scratch, &pool.outside );
          different += differences( alone.w, shared.w ) != 0 ? 1 : 0;
          faults += faults_of_resting( alone.w );
          for( uint32 j = 1; j < alone.w.contacts.count; ++j ) { // in order, and none twice
            const contact_key &c = alone.w.contacts.keys[j];
            faults += !ph::comes_before(
              alone.w.contacts.keys[j - 1], ph::body_parts{ c.a, c.b, c.part_a, c.part_b }
            );
          }
        }
        CAPTURE( solver );
        CHECK( different == 0 );
        CHECK( faults == 0 );
        CHECK( alone.w.contacts.count > 20 );
      }
    }

    // Searches from a shape of several parts against one search for each of them.
    // Few pairs with many contacts each: more than the first search on threads makes room for, so
    // that some of it is done again.
    TEST_CASE( "physics_combined_heavy_ones_on_threads" ) {
      mem::growing_arena memory( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 20, 1 << 20, 1 << 28 );
      thr::pool_options  how;
      how.threads = 4;
      thr::pool      pool( memory, how );
      const quat     none = quat::identity();
      geo::shape     cells[512];
      constexpr fp64 half = 1.0 / 8;
      for( uint32 i = 0; i < 512; ++i ) {
        const vec3 at( i % 8, i / 8 % 8, i / 64 );
        cells[i] = geo::make_box( at * ( 2 * half ), none, vec3( half ) );
      }
      geo::shape block = geo::make_combined( cells, 512, memory, scratch );
      avbd_scene alone( 16 ), shared( 16 );
      for( avbd_scene *s : { &alone, &shared } ) {
        s->o.solver                      = solver_soft;
        s->o.contacts.cap.merged.enabled = false;
        add_body( s->w, geo::make_box( vec3( 0, -1, 0 ), none, vec3( 9, 1, 9 ) ), 0, s->scratch );
        for( uint32 i = 0; i < 8; ++i ) { // askew, so that each cell meets four
          block.position = vec3( 0.1 * ( i % 2 ), 0.999 + 1.999 * i, 0.1 * ( i % 2 ) );
          add_body( s->w, block, 1000, s->scratch );
        }
      }
      uint32 different = 0;
      for( uint32 i = 0; i < 4; ++i ) {
        step( alone.w, nullptr, alone.dt, alone.o, alone.scratch );
        step( shared.w, nullptr, shared.dt, shared.o, shared.scratch, &pool.outside );
        different += differences( alone.w, shared.w ) != 0 ? 1 : 0;
        CHECK( alone.w.contacts.count > 1000 );
      }
      CHECK( different == 0 );
    }

    TEST_CASE( "physics_combined_searches" ) {
      avbd_scene s( 64 );
      add_combined_heap( s, 24 );
      for( uint32 i = 0; i < 60; ++i ) {
        step( s.w, &s.state, s.dt, s.o, s.scratch );
      }
      update_boxes( s.w, s.scratch );
      geo::shape        c     = make_table( s.memory, s.scratch );
      const uint32      count = part_count( c.core );
      uint32            wrong = 0, touched = 0, hits = 0, close = 0;
      const body_filter all;
      for( uint32 k = 0; k < 150; ++k ) {
        const vec3 way( fp64( k % 7 ) - 3, fp64( k % 4 ) * 0.8 + 0.3, fp64( k % 11 ) * 0.5 - 2.5 );
        c.position = way;
        c.rotation = norm( quat( 0.1 * ( k % 5 ), 0.3, 0.1 * ( k % 3 ), 1 ) );
        const vec3               move( -way.x, -0.5, -way.z );
        const geo::shape_motion  goes    = make_motion( c, move );
        const closest_body       near_by = find_closest( s.w, c, 0.4, all );
        const cast_body          hit     = cast_shape( s.w, c, goes, all );
        const col::slice<uint32> found   = find_within( s.w, c, 0.1, all, s.scratch );
        fp64                     closest = 1e30, time = 2;
        bool                     deep     = false;
        bool                     seen[64] = {};
        for( uint32 i = 0; i < count; ++i ) {
          const geo::shape         p  = part_of( c, i );
          const closest_body       pn = find_closest( s.w, p, 0.4, all );
          const cast_body          ph = cast_shape( s.w, p, goes, all );
          const col::slice<uint32> pf = find_within( s.w, p, 0.1, all, s.scratch );
          if( pn.slot != no_body ) {
            deep    = deep || pn.d.status == geo::gjk_deep;
            closest = std::fmin( closest, pn.d.distance );
          }
          time = ph.slot != no_body ? std::fmin( time, ph.hit.time ) : time;
          for( usize j = 0; j < pf.count; ++j ) {
            seen[pf.data[j]] = true;
          }
        }
        uint32 bodies = 0;
        for( const bool b : seen ) {
          bodies += b;
        }
        wrong += found.count != bodies;
        for( usize j = 0; j < found.count; ++j ) {
          wrong += !seen[found.data[j]];
        }
        wrong += ( near_by.slot != no_body ) != ( closest < 1e29 );
        if( near_by.slot != no_body ) {
          wrong += ( near_by.d.status == geo::gjk_deep ) != deep;
          wrong += !deep && std::fabs( near_by.d.distance - closest ) > 1e-9;
          close += !deep;
        }
        wrong += ( hit.slot != no_body ) != ( time < 2 );
        // where in the touch a cast stops depends on the last digits
        wrong += hit.slot != no_body && std::fabs( hit.hit.time - time ) * len( move ) > 1e-3;
        touched += bodies;
        hits += hit.slot != no_body && time > 0;
        s.scratch.pop( s.scratch.pos() );
      }
      CHECK( wrong == 0 );
      CHECK( touched > 100 );
      CHECK( hits > 20 );
      CHECK( close > 5 );
    }

    // A heap that sleeps, out as bytes and back in: it sleeps on, with the same contacts.
    TEST_CASE( "physics_combined_stored" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        CAPTURE( k );
        avbd_scene s( 64 );
        s.o.solver        = k == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled = true;
        add_combined_heap( s, 18 );
        for( uint32 i = 0; i < 900; ++i ) {
          step( s.w, &s.state, s.dt, s.o, s.scratch );
        }
        const uint32    asleep = count_asleep( s.w ), held = s.w.resting.held;
        geo::named_hull names[2] = {};
        body_id         ids[64];
        const uint32    count = s.w.body_count;
        for( uint32 i = 0; i < count; ++i ) {
          ids[i] = id_of_body( s.w, i );
        }
        for( uint32 i = 0; i < 2; ++i ) {
          names[i].name = 5 + i;
          names[i].core = s.w.bodies[1 + i].core;
        }
        CHECK( asleep == 18 );
        const col::slice<const geo::named_hull> table{ names, 2 }, less{ names, 1 };
        const saved_bodies none = save_bodies( s.w, ids, count, less, s.memory, s.scratch );
        CHECK( none.status == storing_unnamed_hull );
        const saved_bodies all = save_bodies( s.w, ids, count, table, s.memory, s.scratch );
        REQUIRE( all.status == storing_ok );
        avbd_scene to( 64 );
        to.o = s.o;
        CHECK( start_load( all.bytes, less, to.memory ).status == storing_unnamed_hull );
        const body_load l =
          load_bodies( to.w, all.bytes, table, to.o.contacts, to.memory, to.scratch );
        REQUIRE( l.status == storing_ok );
        CHECK( to.w.resting.held == held );
        uint32 wrong = faults_of_resting( to.w );
        fp64   force = 0, before = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const body &a = s.w.bodies[i], &b = to.w.bodies[l.ids[i].slot];
          const bool  same =
            a.core.type == b.core.type &&
            ( !is_combined( a.core ) || &combined_of( a.core ) == &combined_of( b.core ) );
          wrong += !same || a.bound != b.bound || len( a.position - b.position ) > 0;
        }
        for( uint32 i = 0; i < to.w.resting.count; ++i ) {
          force += len( vec3( to.w.resting.items[i].contact.impulse.normal[0], 0, 0 ) );
        }
        for( uint32 i = 0; i < s.w.resting.count; ++i ) {
          before += s.w.resting.items[i].held ? s.w.resting.items[i].contact.impulse.normal[0] : 0;
        }
        CHECK( wrong == 0 );
        CHECK( std::fabs( force / before - 1 ) < 0.05 );
        for( uint32 i = 0; i < 30; ++i ) {
          step( to.w, &to.state, to.dt, to.o, to.scratch );
        }
        CHECK( count_asleep( to.w ) == asleep );
      }
    }
  } // namespace physics_test
} // namespace styx
