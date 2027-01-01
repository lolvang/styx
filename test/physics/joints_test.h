#pragma once
#include <cmath>

namespace styx {
  namespace physics_test {
    // Where a joint's anchor is now, by body A or B.
    inline vec3 anchor_a( const world &w, const joint &j ) {
      return w.bodies[j.a].position + rotate( j.local_a, w.bodies[j.a].rotation );
    }
    inline vec3 anchor_b( const world &w, const joint &j ) {
      return w.bodies[j.b].position + rotate( j.local_b, w.bodies[j.b].rotation );
    }

    // The number of joints the world counts between two slots.
    inline uint32 joints_between( const world &w, uint32 a, uint32 b ) {
      const uint32 *count = w.joined.find( styx::helpers::pair_key( a, b ) );
      return count != nullptr ? *count : 0;
    }
    // The bodies whose own number of joints isn't that of the joints that hold them.
    inline uint32 miscounted( const world &w ) {
      uint32 wrong = 0;
      for( uint32 i = 0; i < w.body_count; ++i ) {
        uint32 holding = 0;
        for( uint32 k = 0; k < w.joint_count; ++k ) {
          const joint &j = w.joints[k];
          holding += j.used && ( j.a == i || j.b == i ) ? 1 : 0;
        }
        wrong += w.bodies[i].joints == holding ? 0 : 1;
      }
      return wrong;
    }

    TEST_CASE( "physics_joint_anchors_and_axes" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng64   rng( 3 );
      for( uint32 round = 0; round < 50; ++round ) {
        world         w = make_world( 2, 3, memory, contacts.a, contacts.b, contacts.resting );
        const vec3    half( 0.1, 0.4, 0.2 );
        const quat    qa = random_turn( rng ), qb = random_turn( rng );
        const vec3    pa = random_vec3( rng ), pb = random_vec3( rng ), p = random_vec3( rng );
        const body_id a      = add_body( w, geo::make_box( pa, qa, half ), 1, scratch );
        const body_id b      = add_body( w, geo::make_box( pb, qb, half ), 1, scratch );
        const joint  &ball   = *find_joint( w, add_ball( w, a, b, p ) );
        const joint  &spring = *find_joint( w, add_spring( w, a, b, p, 2, 0.5 ) );
        const vec3    axis   = random_vec3( rng ) * 3;
        const joint  &hinge  = *find_joint( w, add_hinge( w, a, b, p, axis ) );
        const joint  *all[3] = { &ball, &spring, &hinge };
        for( uint32 i = 0; i < 3; ++i ) {
          CHECK( len( anchor_a( w, *all[i] ) - p ) < 1e-14 );
          CHECK( len( anchor_b( w, *all[i] ) - p ) < 1e-14 );
          CHECK( all[i]->hinge == ( i == 2 ) );
          CHECK_FALSE( all[i]->limit );
          CHECK( all[i]->friction == 0 );
          CHECK( all[i]->motor_speed == 0 );
          CHECK( all[i]->target_time == 0 );
        }
        CHECK( ball.hertz == 0 );
        CHECK( spring.hertz == 2 );
        CHECK( spring.damping_ratio == 0.5 );

        const vec3 n = norm( axis );
        CHECK( len( rotate( hinge.axis_a, qa ) - n ) < 1e-14 );
        CHECK( len( rotate( hinge.axis_b, qb ) - n ) < 1e-14 );
        CHECK( std::fabs( dot( hinge.perp_a[0], hinge.axis_a ) ) < 1e-14 );
        CHECK( std::fabs( dot( hinge.perp_a[1], hinge.axis_a ) ) < 1e-14 );
        CHECK( std::fabs( dot( hinge.perp_a[0], hinge.perp_a[1] ) ) < 1e-14 );
        CHECK( std::fabs( hinge_angle( w, hinge ) ) < 1e-14 );
        // B turned about the axis by an angle, and both turned together
        const fp64 angle          = rng.drand( -3, 3 );
        const quat both           = random_turn( rng );
        w.bodies[b.slot].rotation = both * quat::rotation( n, angle ) * qb;
        w.bodies[a.slot].rotation = both * qa;
        CHECK( hinge_angle( w, hinge ) == Approx( angle ).epsilon( 1e-12 ) );
      }
    }

    // The angles of a ball joint with an axis: from its making, and after B is turned by a twist
    // and a tilt; and the axes give the angles' rates.
    TEST_CASE( "physics_joint_ball_angles" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng64   rng( 5 );
      for( uint32 round = 0; round < 50; ++round ) {
        world         w = make_world( 2, 1, memory, contacts.a, contacts.b, contacts.resting );
        const vec3    half( 0.1, 0.4, 0.2 );
        const quat    qa = random_turn( rng ), qb = random_turn( rng );
        const body_id a = add_body( w, geo::make_box( random_vec3( rng ), qa, half ), 1, scratch );
        const body_id b = add_body( w, geo::make_box( random_vec3( rng ), qb, half ), 1, scratch );
        const vec3    middle = norm( random_vec3( rng ) );
        const vec3    side   = norm( cross( middle, random_vec3( rng ) ) );
        const fp64    start  = rng.drand( 0.1, 2.5 );
        const vec3    axis   = rotate( middle, quat::rotation( side, start ) );
        const joint  &j =
          *find_joint( w, add_ball( w, a, b, random_vec3( rng ), axis * 3, middle * 0.5 ) );
        CHECK_FALSE( j.tilt_limit );
        CHECK( tilt_angle( w, j ) == Approx( start ).epsilon( 1e-12 ) );
        CHECK( std::fabs( twist_angle( w, j ) ) < 1e-12 );
        // back to the middle, twisted there, then tilted another way, and all turned together
        const fp64 twist = rng.drand( -3, 3 ), tilt = rng.drand( 0.1, 2.5 );
        const vec3 other          = norm( cross( middle, random_vec3( rng ) ) );
        const quat both           = random_turn( rng );
        w.bodies[b.slot].rotation = both * quat::rotation( other, tilt ) *
                                    quat::rotation( middle, twist ) *
                                    quat::rotation( side, -start ) * qb;
        w.bodies[a.slot].rotation = both * qa;
        CHECK( tilt_angle( w, j ) == Approx( tilt ).epsilon( 1e-12 ) );
        CHECK( twist_angle( w, j ) == Approx( twist ).epsilon( 1e-10 ) );

        const ph::ball_turn t    = ph::ball_turn_of( w, j );
        const vec3          spin = random_vec3( rng );
        const fp64          e    = 1e-6;
        body               &bb   = w.bodies[b.slot];
        const quat          q    = bb.rotation;
        bb.rotation              = quat::rotation( norm( spin ), len( spin ) * e ) * q;
        CHECK( std::fabs( ( tilt_angle( w, j ) - t.tilt ) / e - dot( spin, t.tilt_axis ) ) < 1e-4 );
        CHECK(
          std::fabs( ( twist_angle( w, j ) - t.twist ) / e - dot( spin, t.twist_axis ) ) < 1e-3
        );
      }
    }

    // Joints go with either of their bodies, others stay, and a freed slot's old id is stale.
    TEST_CASE( "physics_joints_removed_with_their_bodies" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      world              w = make_world( 4, 4, memory, contacts.a, contacts.b, contacts.resting );
      const shape        s = geo::make_sphere( vec3( 0, 0, 0 ), 1 );
      const vec3         p( 0, 0, 0 );
      body_id            b[4];
      for( uint32 i = 0; i < 4; ++i ) {
        b[i] = add_body( w, s, 1, scratch );
      }
      const joint_id ab = add_ball( w, b[0], b[1], p ), bc = add_ball( w, b[2], b[1], p );
      const joint_id cd = add_ball( w, b[2], b[3], p ), again = add_ball( w, b[1], b[0], p );
      CHECK_THROWS_AS( add_ball( w, b[0], b[3], p ), styx_test_mem_fail );
      CHECK( joints_between( w, 0, 1 ) == 2 );
      CHECK( joints_between( w, 1, 2 ) == 1 );
      CHECK( joints_between( w, 0, 2 ) == 0 );
      CHECK( w.bodies[1].joints == 3 );
      CHECK( miscounted( w ) == 0 );

      // two joints between the same bodies: they are joined until both are gone
      CHECK( remove_joint( w, again ) );
      CHECK_FALSE( remove_joint( w, again ) );
      CHECK( joints_between( w, 1, 0 ) == 1 );
      CHECK( miscounted( w ) == 0 );
      const joint_id taken = add_ball( w, b[0], b[3], p );
      CHECK( taken.slot == again.slot );
      CHECK( find_joint( w, again ) == nullptr );
      CHECK( find_joint( w, taken ) != nullptr );

      CHECK( remove_body( w, b[1] ) );
      CHECK( find_joint( w, ab ) == nullptr );
      CHECK( find_joint( w, bc ) == nullptr );
      CHECK( find_joint( w, cd ) != nullptr );
      CHECK( find_joint( w, taken ) != nullptr );
      CHECK( joints_between( w, 0, 1 ) == 0 );
      CHECK( joints_between( w, 1, 2 ) == 0 );
      CHECK( joints_between( w, 3, 2 ) == 1 );
      CHECK( miscounted( w ) == 0 );

      // a stale body, or one body twice, joins nothing
      CHECK( add_ball( w, b[0], b[1], p ).generation == 0 );
      CHECK( add_spring( w, b[1], b[0], p, 1, 1 ).generation == 0 );
      CHECK( add_hinge( w, b[0], b[0], p, vec3( 0, 1, 0 ) ).generation == 0 );
      CHECK( w.free_joint_count == 2 );
    }
  } // namespace physics_test
} // namespace styx
