#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    inline geometric::axis_box loaded_to( fp64 half ) {
      return geometric::axis_box{ { -half, -unbounded, -half }, { half, unbounded, half } };
    }

    // A ball thrown over the border stays where it got to until the border moves, whatever is done
    // to wake it, and then flies on as if nothing had been.
    TEST_CASE( "physics_borders_flight" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        avbd_scene s[2] = { avbd_scene( 4 ), avbd_scene( 4 ) };
        for( uint32 i = 0; i < 2; ++i ) {
          s[i].o.solver        = k == 0 ? solver_soft : solver_avbd;
          s[i].o.sleep.enabled = i == 0;
          body &b              = s[i].add( geo::make_sphere( vec3( 0, 50, 0 ), 0.5 ), 1000 );
          b.velocity           = vec3( 12, 3, 0 );
          b.angular_velocity   = vec3( 1, 2, 3 );
          s[i].w.gravity       = vec3( 0, -10, 0 );
        }
        s[0].w.loaded = loaded_to( 4 );
        uint32 steps  = 0;
        while( !s[0].w.bodies[0].frozen && steps < 100 ) {
          s[0].run( 1 );
          ++steps;
        }
        s[1].run( steps - 1 ); // it was frozen before it moved in the last step
        const body &b = s[0].w.bodies[0], &free = s[1].w.bodies[0];
        CHECK( b.asleep );
        CHECK( b.position == free.position );
        CHECK( b.position.x + 0.5 > 4 );
        CHECK( b.position.x + 0.5 < 4 + 12 * s[0].dt );
        CHECK( b.frozen_velocity == free.velocity );
        for( uint32 i = 0; i < 60; ++i ) {
          wake( s[0].w, id_of_body( s[0].w, 0 ) );
          s[0].run( 1 );
        }
        CHECK( b.position == free.position );
        CHECK( s[0].w.frozen.count == 1 );
        s[0].w.loaded = loaded_to( 8 );
        s[0].run( 5 );
        s[1].run( 5 );
        CHECK( !b.frozen );
        CHECK( s[0].w.frozen.count == 0 );
        CHECK( len( b.position - free.position ) < 1e-12 );
        CHECK( len( b.velocity - free.velocity ) < 1e-12 );
        CHECK( len( b.angular_velocity - free.angular_velocity ) < 1e-12 );
      }
    }

    // What is joined freezes when any of it reaches out, and is released when all is inside; what
    // hangs on the same static body does not.
    TEST_CASE( "physics_borders_joined" ) {
      avbd_scene s( 20 );
      s.add_chain( vec3( 0, 9, 0 ), 5 ); // slots 0 to 5, to x = 5
      const body_id hook = id_of_body( s.w, 0 );
      const body_id other =
        add_body( s.w, geo::make_sphere( vec3( -1, 9, 0 ), 0.1 ), 1000, s.scratch );
      add_ball( s.w, hook, other, vec3( 0, 9, 0 ) );
      s.w.loaded = loaded_to( 4.5 );
      s.run( 1 );
      for( uint32 i = 1; i <= 5; ++i ) {
        CHECK( s.w.bodies[i].frozen );
      }
      CHECK( !s.w.bodies[0].frozen );
      CHECK( !find_body( s.w, other )->frozen );
      s.run( 30 );
      CHECK( s.w.bodies[1].position == vec3( 0.5, 9, 0 ) );
      CHECK( find_body( s.w, other )->position.y < 8.9 );
      remove_body( s.w, id_of_body( s.w, 5 ) ); // the one that reached out
      s.run( 30 );
      CHECK( s.w.frozen.count == 0 );
      CHECK( s.w.bodies[1].position.y < 8.9 );
      CHECK( s.worst_joint() < 0.01 );
    }

    // Of three boxes that fell asleep together the upper one is woken alone and freezes: it is out
    // of their ring, and the others sleep on in it.
    TEST_CASE( "physics_borders_leaves_sleepers" ) {
      avbd_scene s( 4 );
      s.o.sleep.enabled = true;
      s.w.gravity       = vec3( 0, -10, 0 );
      s.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 9, 1, 9 ) ), 0 );
      for( uint32 i = 0; i < 3; ++i ) {
        s.add( geo::make_box( vec3( 0, 0.5 + i, 0 ), quat::identity(), vec3( 0.5 ) ), 1000 );
      }
      for( uint32 i = 0; i < 300 && !s.w.bodies[3].asleep; ++i ) {
        s.run( 1 );
      }
      REQUIRE( ring_of( s.w, 3 ) == 3 );
      wake( s.w, id_of_body( s.w, 3 ) );
      s.w.loaded.upper.y = 2.5;
      freeze_outside( s.w, s.scratch );
      CHECK( s.w.bodies[3].frozen );
      CHECK( s.w.bodies[3].next_asleep == no_island );
      CHECK( ring_of( s.w, 1 ) == 2 );
      CHECK( ring_of( s.w, 2 ) == 2 );
      s.run( 5 );
      CHECK( s.w.bodies[1].asleep );
      CHECK( s.w.bodies[2].asleep );
    }

    // Boxes on a border and beyond, hit and undermined while the border moves to and fro: what is
    // frozen stays where it is, what is awake is inside, nothing is flung away, and all of it calms
    // down once everything is loaded.
    inline void heap_on_a_border( uint32 worlds, uint32 steps ) {
      const uint32 until = steps * 5 / 6;
      for( uint32 k = 0; k < worlds; ++k ) {
        split_mix::Rng64 rng( k );
        avbd_scene       s( 80 );
        s.o.solver        = k % 2 == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled = true;
        s.w.gravity       = vec3( 0, -10, 0 );
        s.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 30, 1, 30 ) ), 0 );
        for( uint32 i = 0; i < 48; ++i ) {
          const vec3 at( i % 4 * 1.05 - 1.6, 0.5 + i / 16 * 1.02, i / 4 % 4 * 1.05 - 1.6 );
          s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
          if( i % 8 == 7 ) {
            add_ball(
              s.w, id_of_body( s.w, i ), id_of_body( s.w, i + 1 ), at - vec3( 0.525, 0, 0 )
            );
          }
        }
        uint32 moved = 0, outside = 0, faults = 0, seen = 0, slept = 0;
        fp64   fastest = 0;
        vec3   at[80];
        for( uint32 i = 0; i < steps; ++i ) {
          if( i % 40 == 0 ) {
            s.w.loaded = i < until ? loaded_to( rng.drand( 0.8, 4 ) ) : loaded_to( unbounded );
          }
          if( i % 60 == 30 && i < until ) {
            body &ball    = s.add( geo::make_sphere( vec3( 0, 5, 0 ), 0.3 ), 1000 );
            ball.velocity = vec3( rng.drand( -3, 3 ), -5, rng.drand( -3, 3 ) );
          }
          if( i % 100 == 99 && i < until ) {
            remove_body( s.w, id_of_body( s.w, 1 + uint32( rng.next() % 40 ) ) );
          }
          freeze_outside( s.w, s.scratch );
          for( uint32 j = 0; j < s.w.body_count; ++j ) {
            const body &b = s.w.bodies[j];
            at[j]         = b.position;
            slept += b.asleep && !b.frozen ? 1 : 0;
            outside += b.inverse_mass != 0 && ph::reaches_out( s.w, b ) ? 1 : 0;
          }
          // a step, with the lists of sleepers' contacts looked at after the search
          const usize mark = s.scratch.pos();
          find_contacts(
            s.w, find_pairs( s.w, s.o.contacts.reach, s.dt, s.scratch ), s.o.contacts, s.dt,
            s.scratch
          );
          const uint32 *island = wake_islands( s.w, s.scratch );
          faults += faults_of_resting( s.w );
          ph::solve( s.w, &s.state, s.dt, s.o, s.scratch, nullptr );
          sleep_islands( s.w, island, s.dt, s.o.sleep, s.scratch );
          s.scratch.pop( s.scratch.pos() - mark );
          for( uint32 j = 0; j < s.w.body_count; ++j ) {
            const body &b = s.w.bodies[j];
            fastest       = std::fmax( fastest, len( b.velocity ) );
            seen += b.frozen ? 1 : 0;
            moved += b.frozen && !( b.position == at[j] ) ? 1 : 0;
          }
        }
        CAPTURE( k );
        CHECK( moved == 0 );
        CHECK( outside == 0 );
        CHECK( faults == 0 );
        CHECK( fastest < 12 );
        CHECK( seen > steps / 2 );
        CHECK( slept > steps / 6 );
        CHECK( s.w.frozen.count == 0 );
        s.run( steps / 2 );
        fastest = 0;
        for( uint32 j = 0; j < s.w.body_count; ++j ) {
          const body &b = s.w.bodies[j];
          if( b.core.type != geo::shape_point ) { // the balls roll on
            fastest = std::fmax( fastest, len( b.velocity ) );
          }
        }
        CHECK( fastest < 0.5 );
      }
    }
    TEST_CASE( "physics_borders_heap" ) { heap_on_a_border( 2, 240 ); }

    // Borders that nothing reaches change nothing, to the bit.
    TEST_CASE( "physics_borders_unreached" ) {
      step_scene s[2] = { step_scene( 40 ), step_scene( 40 ) };
      s[1].w.loaded   = loaded_to( 1000 );
      for( uint32 k = 0; k < 2; ++k ) {
        s[k].add_ground();
        for( uint32 i = 0; i < 30; ++i ) {
          s[k].add_cube( vec3( i % 3 * 0.9, 1 + i / 3 * 1.1, 0.1 * ( i % 2 ) ) );
        }
        s[k].run( 50 );
      }
      CHECK( bodies_apart( s[0].w, s[1].w ) == 0 );
    }
  } // namespace physics_test
} // namespace styx
