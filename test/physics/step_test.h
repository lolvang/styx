#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // A world with joints, moved by step.
    struct step_scene {
      mem::growing_arena memory, scratch;
      contact_arenas     contacts;
      world              w;
      step_options       o;
      fp64               dt = 1.0 / 60;

      explicit step_scene( uint32 bodies )
      : memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 28 ),
        w( make_world( bodies, bodies, memory, contacts.a, contacts.b ) ) {}

      body_id add( const shape &s, fp64 density ) { return add_body( w, s, density, scratch ); }
      body_id add_ground() {
        return add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 50, 0.5, 50 ) ), 0 );
      }
      body_id add_cube( const vec3 &at ) {
        return add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
      }
      body_id add_ball_at( const vec3 &at, fp64 density ) {
        return add( geo::make_sphere( at, 0.25 ), density );
      }
      body &at( body_id id ) { return *find_body( w, id ); }
      void  run( uint32 steps ) {
        for( uint32 i = 0; i < steps; ++i ) {
          step( w, nullptr, dt, o, scratch );
        }
      }
    };

    // Fast bodies are stopped at the surface and not inside it, also by a wall they would be
    // through in a step, whatever way is left when the step begins.
    TEST_CASE( "physics_step_fast_hits" ) {
      for( uint32 i = 0; i < 16; ++i ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        const fp64 way       = ( i / 2 ) / 8.0; // of a step
        s.add_ground();
        s.add( geo::make_box( vec3( 10, 2, 0 ), quat::identity(), vec3( 0.02, 2, 2 ) ), 0 );
        const body_id falls    = s.add_ball_at( vec3( 0, 0.3 + 12 * s.dt * way, 0 ), 1000 );
        const body_id shot     = s.add_ball_at( vec3( 9.7 - 60 * s.dt * way, 2, 0 ), 1000 );
        s.at( falls ).velocity = vec3( 0, -12, 0 );
        s.at( shot ).velocity  = vec3( 60, 0, 0 );
        fp64 deepest = 0, furthest = 0;
        for( uint32 k = 0; k < 10; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          deepest  = std::fmax( deepest, 0.25 - s.at( falls ).position.y );
          furthest = std::fmax( furthest, s.at( shot ).position.x );
        }
        CAPTURE( i );
        CHECK( deepest < contact_margin + 1e-3 );
        CHECK( furthest < 9.73 + contact_margin + 1e-3 );
        CHECK( len( s.at( falls ).velocity ) < 0.7 );
      }
    }

    // A pendulum swings with the period its mass and inertia give, and stays at its anchor.
    TEST_CASE( "physics_step_pendulum" ) {
      step_scene    s( 2 );
      const body_id still = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
      const quat    tilt  = quat::rotation_z( 0.05 );
      const body_id bob   = s.add(
        geo::make_box( rotate( vec3( 0, -1, 0 ), tilt ), tilt, vec3( 0.1, 0.5, 0.1 ) ), 1000
      );
      const joint_id j     = add_ball( s.w, still, bob, vec3( 0, 0, 0 ) );
      const body    &b     = s.at( bob );
      fp64           apart = 0, last = b.position.x, crossed[3] = {};
      uint32         count = 0;
      for( uint32 i = 1; i <= 300 && count < 3; ++i ) {
        s.run( 1 );
        const joint &held = *find_joint( s.w, j );
        apart             = std::fmax( apart, len( anchor_b( s.w, held ) ) );
        if( ( last > 0 ) != ( b.position.x > 0 ) ) {
          crossed[count++] = ( i - 1 + last / ( last - b.position.x ) ) * s.dt;
        }
        last = b.position.x;
      }
      REQUIRE( count == 3 );
      const fp64 swing  = b.inertia_local( 2, 2 ) * b.inverse_mass + 1;
      const fp64 period = 2 * 3.14159265358979324 * std::sqrt( swing / 10 );
      CHECK( std::fabs( crossed[2] - crossed[0] - period ) < 0.005 * period );
      CHECK( apart < 1e-3 );
    }

    // At rest a joint holds the weight below it, and a spring is stretched by g / ( 2 pi f )^2.
    TEST_CASE( "physics_step_joints_hold" ) {
      step_scene s( 6 );
      s.o.sleep.enabled    = false;
      const body_id  still = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
      const body_id  upper = s.add_ball_at( vec3( 0, -1, 0 ), 1000 );
      const body_id  lower = s.add_ball_at( vec3( 0, -2, 0 ), 1000 );
      const body_id  hung  = s.add_ball_at( vec3( 3, 0, 0 ), 1000 );
      const joint_id top   = add_ball( s.w, still, upper, vec3( 0, -0.5, 0 ) );
      const joint_id low   = add_ball( s.w, upper, lower, vec3( 0, -1.5, 0 ) );
      const joint_id soft  = add_spring( s.w, still, hung, vec3( 3, 0, 0 ), 1, 1 );
      s.run( 150 );
      const fp64 weight = 10 / s.at( upper ).inverse_mass * s.dt;
      CHECK(
        std::fabs( find_joint( s.w, top )->impulse.force.y ) == Approx( 2 * weight ).epsilon( 1e-3 )
      );
      CHECK(
        std::fabs( find_joint( s.w, low )->impulse.force.y ) == Approx( weight ).epsilon( 1e-3 )
      );
      CHECK(
        std::fabs( find_joint( s.w, soft )->impulse.force.y ) == Approx( weight ).epsilon( 1e-2 )
      );
      CHECK( len( s.at( lower ).position - vec3( 0, -2, 0 ) ) < 1e-3 );
      CHECK( s.at( hung ).position.y == Approx( -10 / 39.4784176 ).epsilon( 1e-2 ) );
    }

    // A hinge turns about its axis only, and stops at its limit.
    TEST_CASE( "physics_step_hinge" ) {
      step_scene    s( 2 );
      const body_id post = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
      const body_id door =
        s.add( geo::make_box( vec3( 0.6, 0, 0 ), quat::identity(), vec3( 0.5, 1, 0.05 ) ), 500 );
      const joint_id id  = add_hinge( s.w, post, door, vec3( 0, 0, 0 ), vec3( 0, 1, 0 ) );
      joint         &j   = *find_joint( s.w, id );
      j.limit            = true;
      j.lower            = -0.5;
      j.upper            = 1;
      body &b            = s.at( door );
      b.angular_velocity = vec3( 0, 2, 0 );
      b.velocity         = vec3( 0, 0, -1.2 );
      fp64 most = 0, tilted = 0, apart = 0;
      for( uint32 i = 0; i < 60; ++i ) {
        s.run( 1 );
        most = std::fmax( most, hinge_angle( s.w, j ) );
        tilted =
          std::fmax( tilted, len( rotate( vec3( 0, 1, 0 ), b.rotation ) - vec3( 0, 1, 0 ) ) );
        apart = std::fmax( apart, len( anchor_b( s.w, j ) ) );
      }
      CHECK( most > 0.95 );
      CHECK( most < 1.02 );
      CHECK( tilted < 1e-2 );
      CHECK( apart < 2e-3 );
    }

    TEST_CASE( "physics_step_joints_keep_momentum" ) {
      step_scene       s( 6 );
      split_mix::Rng64 rng( 9 );
      s.w.gravity = vec3( 0, 0, 0 );
      body_id last{ 0, 0 };
      for( uint32 i = 0; i < 6; ++i ) {
        const body_id id = s.add(
          geo::make_box( vec3( i, 0, 0 ), quat::identity(), vec3( 0.4, 0.1, 0.2 ) ), 100 + 100 * i
        );
        s.at( id ).velocity         = random_vec3( rng );
        s.at( id ).angular_velocity = random_vec3( rng );
        if( i % 3 == 1 ) {
          add_hinge( s.w, last, id, vec3( i - 0.5, 0, 0 ), vec3( 0, 0, 1 ) );
        } else if( i % 3 == 2 ) {
          add_spring( s.w, last, id, vec3( i - 0.5, 0, 0 ), 2, 0.1 );
        } else if( i > 0 ) {
          add_ball( s.w, last, id, vec3( i - 0.5, 0, 0 ) );
        }
        last = id;
      }
      const momentum before = momentum_of( s.w );
      s.run( 60 );
      const momentum after = momentum_of( s.w );
      CHECK( len( after.along - before.along ) < 1e-9 );
    }

    // Two stacks fall asleep; one is hit and wakes whole, the other sleeps on.
    TEST_CASE( "physics_step_sleep_and_wake" ) {
      step_scene s( 12 );
      s.add_ground();
      body_id box[2][3];
      for( uint32 k = 0; k < 2; ++k ) {
        for( uint32 i = 0; i < 3; ++i ) {
          box[k][i] = s.add_cube( vec3( 4.0 * k, i + 0.5, 0 ) );
        }
      }
      s.run( 27 );
      CHECK_FALSE( s.at( box[0][0] ).asleep );
      s.run( 15 );
      vec3 rest[2][3];
      for( uint32 k = 0; k < 2; ++k ) {
        for( uint32 i = 0; i < 3; ++i ) {
          const body &b = s.at( box[k][i] );
          CHECK( b.asleep );
          CHECK_FALSE( is_static( b ) );
          CHECK( len( b.velocity ) == 0 );
          rest[k][i] = b.position;
        }
      }
      s.run( 30 );
      CHECK( len( s.at( box[0][2] ).position - rest[0][2] ) == 0 );
      s.add_cube( vec3( 0, 3.6, 0 ) );
      s.run( 15 );
      for( uint32 i = 0; i < 3; ++i ) {
        const body &hit = s.at( box[0][i] );
        CHECK_FALSE( hit.asleep );
        CHECK( hit.inverse_mass == hit.awake_inverse_mass );
        CHECK( hit.inverse_mass > 0 );
        CHECK( s.at( box[1][i] ).asleep );
        CHECK( len( s.at( box[1][i] ).position - rest[1][i] ) == 0 );
      }
      s.run( 60 );
      CHECK( s.at( box[0][0] ).asleep );
      // woken by hand, with all it touches
      CHECK( wake( s.w, box[1][0] ) );
      CHECK_FALSE( s.at( box[1][0] ).asleep );
      CHECK( s.at( box[1][2] ).asleep );
      s.run( 1 );
      CHECK_FALSE( s.at( box[1][2] ).asleep );
      s.run( 60 );
      CHECK( s.at( box[1][2] ).asleep );
      s.o.sleep.enabled = false;
      s.run( 1 );
      CHECK_FALSE( s.at( box[1][2] ).asleep );
      CHECK_FALSE( s.at( box[0][0] ).asleep );
      s.run( 60 );
      CHECK_FALSE( s.at( box[0][0] ).asleep );
    }

    // What held a sleeping body is taken away: a body below, the ground, or a joint.
    TEST_CASE( "physics_step_removing_wakes" ) {
      step_scene     s( 12 );
      const body_id  ground = s.add_ground();
      const body_id  low = s.add_cube( vec3( 0, 0.5, 0 ) ), top = s.add_cube( vec3( 0, 1.5, 0 ) );
      const body_id  hook = s.add_ball_at( vec3( 5, 5, 0 ), 0 );
      const body_id  hung = s.add_ball_at( vec3( 5, 4, 0 ), 1000 );
      const body_id  next = s.add_ball_at( vec3( 5, 3, 0 ), 1000 );
      const joint_id j    = add_ball( s.w, hook, hung, vec3( 5, 4.5, 0 ) );
      add_ball( s.w, hung, next, vec3( 5, 3.5, 0 ) );
      s.run( 45 );
      REQUIRE( ( s.at( top ).asleep && s.at( low ).asleep ) );
      REQUIRE( ( s.at( hung ).asleep && s.at( next ).asleep ) );
      remove_joint( s.w, j );
      CHECK_FALSE( s.at( hung ).asleep );
      s.run( 10 );
      CHECK( s.at( next ).velocity.y < -1 );
      CHECK( s.at( top ).asleep );
      remove_body( s.w, low );
      CHECK_FALSE( wake( s.w, low ) );
      CHECK_FALSE( s.at( top ).asleep );
      s.run( 10 );
      CHECK( s.at( top ).velocity.y < -1 );
      s.run( 120 );
      REQUIRE( s.at( top ).asleep );
      CHECK( s.at( top ).position.y == Approx( 0.5 ).margin( 1e-2 ) );
      remove_body( s.w, ground );
      s.run( 10 );
      CHECK( s.at( top ).velocity.y < -1 );
    }

    // step is its parts called one by one, to the bit, and gives its scratch back.
    TEST_CASE( "physics_step_is_its_parts" ) {
      step_scene  a( 12 ), b( 12 );
      step_scene *both[2] = { &a, &b };
      for( uint32 k = 0; k < 2; ++k ) {
        step_scene &s = *both[k];
        s.add_ground();
        body_id last{ 0, 0 };
        for( uint32 i = 0; i < 8; ++i ) {
          const body_id id = s.add_cube( vec3( 0.3 * i, 0.6 + 1.1 * i, 0.1 * ( i % 3 ) ) );
          if( i % 4 == 1 ) {
            add_ball( s.w, last, id, vec3( 0.3 * i, 0.05 + 1.1 * i, 0 ) );
          }
          last = id;
        }
      }
      for( uint32 i = 0; i < 40; ++i ) {
        const usize mark = a.scratch.pos();
        step( a.w, nullptr, a.dt, a.o, a.scratch );
        CHECK( a.scratch.pos() == mark );
        const usize from = b.scratch.pos();
        find_contacts(
          b.w, find_pairs( b.w, b.o.contacts.reach, b.dt, b.scratch ), b.o.contacts, b.dt, b.scratch
        );
        const uint32 *island = wake_islands( b.w, b.scratch );
        soft_step( b.w, b.dt, b.o.soft, b.scratch );
        sleep_islands( b.w, island, b.dt, b.o.sleep, b.scratch );
        b.scratch.pop( b.scratch.pos() - from );
      }
      fp64 apart = 0;
      for( uint32 i = 0; i < a.w.body_count; ++i ) {
        apart = std::fmax( apart, len( a.w.bodies[i].position - b.w.bodies[i].position ) );
        apart = std::fmax( apart, len( a.w.bodies[i].velocity - b.w.bodies[i].velocity ) );
      }
      CHECK( apart == 0 );
    }
  } // namespace physics_test
} // namespace styx
