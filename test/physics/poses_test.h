#pragma once

namespace styx {
  namespace physics_test {
    // What is drawn between two steps: bodies on their way, one that is new in the slot of another,
    // one that is gone, and all of it over a move of the origin.
    TEST_CASE( "physics_poses" ) {
      step_scene s( 8 );
      s.w.gravity                     = vec3( 0, 0, 0 );
      const body_id still             = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
      const body_id moving            = s.add_cube( vec3( 5, 0, 0 ) );
      const body_id leaves            = s.add_ball_at( vec3( 0, 0, 9 ), 1000 );
      const body_id gone              = s.add_ball_at( vec3( 0, 0, 20 ), 1000 );
      s.at( moving ).velocity         = vec3( 6, 0, 0 );
      s.at( moving ).angular_velocity = vec3( 0, 3, 0 );
      s.at( moving ).lasting_id       = 77;
      body_poses a = make_poses( 8, s.memory ), b = make_poses( 8, s.memory );
      CHECK( a.count == 0 );
      copy_poses( s.w, a );
      const pose from = a.bodies[moving.slot].at;
      s.run( 1 );
      remove_body( s.w, gone );
      remove_body( s.w, leaves );
      const vec3    place( 0, 7, 0 );
      const body_id comes = s.add_ball_at( place, 1000 );
      const body_id last  = s.add( geo::make_sphere( place * 2, 0.25 ), 1000 );
      REQUIRE( comes.slot == leaves.slot );
      REQUIRE( last.slot == gone.slot );
      const body_id more = s.add_ball_at( place * 3, 1000 );
      remove_body( s.w, last );
      copy_poses( s.w, b );

      CHECK( b.count == s.w.body_count );
      CHECK( b.bodies[moving.slot].lasting_id == 77 );
      CHECK( b.bodies[moving.slot].generation == moving.generation );
      CHECK( b.bodies[moving.slot].moves );
      CHECK( !b.bodies[still.slot].moves );
      CHECK( !b.bodies[still.slot].asleep );
      CHECK( b.bodies[last.slot].generation == 0 );
      const pose to = b.bodies[moving.slot].at;
      CHECK( to.position == s.at( moving ).position );
      CHECK( to.rotation == s.at( moving ).rotation );
      const pose third = pose_between( a, b, moving.slot, 1.0 / 3 );
      CHECK( len( third.position - vec3( 5 + 6 * s.dt / 3, 0, 0 ) ) < 1e-9 );
      CHECK( len( rotation_delta( third.rotation, from.rotation ) - vec3( 0, s.dt, 0 ) ) < 1e-4 );
      CHECK( pose_between( a, b, comes.slot, 0.3 ).position == place );    // not from `leaves`
      CHECK( pose_between( a, b, more.slot, 0.3 ).position == place * 3 ); // no slot in a
      CHECK( pose_between( a, b, still.slot, 0.3 ).rotation == b.bodies[still.slot].at.rotation );

      // moved by -100 between the copies, seen from the new origin
      const vec3 by( -100, 0, 50 );
      move_origin( s.w, by );
      copy_poses( s.w, b );
      CHECK(
        len( pose_between( a, b, moving.slot, 1.0 / 3 ).position - third.position - by ) < 1e-9
      );
      CHECK( pose_between( a, b, still.slot, 0.3 ).position == by );

      physics::helpers::sleep_body( s.at( moving ) );
      copy_poses( s.w, b );
      CHECK( b.bodies[moving.slot].asleep );
      CHECK( !b.bodies[moving.slot].moves );
    }
  } // namespace physics_test
} // namespace styx
