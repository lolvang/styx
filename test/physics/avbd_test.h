#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    // A world stepped by AVBD.
    struct avbd_scene {
      mem::growing_arena memory, scratch;
      contact_arenas     contacts, kept;
      world              w;
      avbd_state         state;
      step_options       o;
      fp64               dt = 1.0 / 60;

      explicit avbd_scene( uint32 bodies )
      : memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 28 ),
        w( make_world( bodies, 0, memory, contacts.a, contacts.b ) ),
        state( make_avbd_state( w, memory, kept.a, kept.b ) ) {
        o.solver        = solver_avbd;
        o.sleep.enabled = false;
      }

      body &add( const shape &s, fp64 density ) {
        return *find_body( w, add_body( w, s, density, scratch ) );
      }
      body &add_cube( const vec3 &at, fp64 density ) {
        return add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), density );
      }
      void add_ground() {
        add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 50, 0.5, 50 ) ), 0 );
      }
      void run( uint32 steps ) {
        for( uint32 i = 0; i < steps; ++i ) {
          step( w, &state, dt, o, scratch );
        }
      }
      // What a contact gave along its normal, N s.
      fp64 push_of( uint32 contact ) const {
        const contact_pair &c     = w.contacts.items[contact];
        fp64                total = 0;
        for( uint32 k = 0; k < c.m.count; ++k ) {
          total += c.impulse.given[k];
        }
        return total;
      }
    };

    TEST_CASE( "physics_avbd_falls" ) {
      avbd_scene s( 4 );
      body      &ball  = s.add( geo::make_sphere( vec3( 0, 100, 0 ), 0.5 ), 1000 );
      body      &still = s.add( geo::make_sphere( vec3( 9, 100, 0 ), 0.5 ), 0 );
      ball.velocity    = vec3( 2, 0, 0 );
      s.run( 60 );
      // implicit Euler's fall over 60 steps
      CHECK( std::fabs( ball.position.x - 2 ) < 1e-12 );
      CHECK( std::fabs( ball.position.y - ( 100 - 5 * ( 1 + 1.0 / 60 ) ) ) < 1e-10 );
      CHECK( std::fabs( ball.velocity.y + 10 ) < 1e-10 );
      CHECK( len( still.position - vec3( 9, 100, 0 ) ) == 0 );
    }

    TEST_CASE( "physics_avbd_stack_stands" ) {
      for( uint32 lanes = 4; lanes <= 8; lanes += 4 ) {
        avbd_scene s( 8 );
        s.o.avbd.lanes = lanes;
        s.add_ground();
        for( uint32 i = 0; i < 5; ++i ) {
          s.add_cube( vec3( 0, i + 0.5, 0 ), 1000 );
        }
        s.run( 120 );
        fp64 moved = 0, speed = 0;
        for( uint32 i = 1; i < 6; ++i ) {
          const body &b = s.w.bodies[i];
          moved         = std::fmax( moved, len( b.position - vec3( 0, i - 0.5, 0 ) ) );
          speed         = std::fmax( speed, len( b.velocity ) + len( b.angular_velocity ) );
        }
        CHECK( moved < 0.02 );
        CHECK( speed < 5e-3 );
        // each contact carries about the boxes above it: 10,000 N each, for a sixtieth of a second
        REQUIRE( s.w.contacts.count == 5 );
        for( uint32 i = 0; i < 5; ++i ) {
          const fp64 weight = ( 5 - i ) * 10000.0 / 60;
          CHECK( std::fabs( s.push_of( i ) - weight ) < 0.1 * weight );
        }
      }
    }

    // A box a thousand times heavier than the one it stands on.
    TEST_CASE( "physics_avbd_heavy_on_light" ) {
      avbd_scene s( 3 );
      s.add_ground();
      const body &light = s.add_cube( vec3( 0, 0.5, 0 ), 100 );
      const body &heavy = s.add_cube( vec3( 0, 1.5, 0 ), 100000 );
      s.run( 60 );
      CHECK( std::fabs( light.position.y - 0.5 ) < 0.03 );
      CHECK( std::fabs( heavy.position.y - 1.5 ) < 0.06 );
      CHECK( len( heavy.position - light.position ) > 0.95 );
    }

    // A box slides v^2 / ( 2 mu g ), and stays on a slope below the friction's angle.
    TEST_CASE( "physics_avbd_friction" ) {
      avbd_scene s( 3 );
      s.add_ground();
      body &box = s.add(
        geo::make_box( vec3( 0, 0.25, 0 ), quat::identity(), vec3( 0.5, 0.25, 0.5 ) ), 1000
      );
      box.velocity = vec3( 3, 0, 0 );
      s.run( 60 );
      const fp64 expected = 9 / ( 2 * 0.6 * 10 );
      CHECK( std::fabs( box.position.x - expected ) < 0.05 * expected );
      CHECK( std::fabs( box.position.z ) < 1e-3 );
      const fp64 at = box.position.x;
      s.w.gravity   = vec3( 5, -10, 0 );
      s.run( 30 );
      CHECK( std::fabs( box.position.x - at ) < 5e-3 );
      s.w.gravity = vec3( 8, -10, 0 );
      s.run( 30 );
      CHECK( box.position.x - at > 0.1 );
    }

    TEST_CASE( "physics_avbd_bounces" ) {
      avbd_scene s( 3 );
      s.add_ground();
      body &ball       = s.add( geo::make_sphere( vec3( 0, 0.51, 0 ), 0.5 ), 1000 );
      ball.restitution = 0.5;
      ball.velocity    = vec3( 0, -4, 0 );
      s.run( 1 );
      CHECK( ball.velocity.y == Approx( 2 ).epsilon( 0.05 ) );
      REQUIRE( s.w.contacts.count == 1 );
      // the contact's impulse is what stopped it and sent it back, and what gravity added
      const fp64 mass = 1 / ball.inverse_mass;
      CHECK(
        s.push_of( 0 ) == Approx( mass * ( ball.velocity.y + 4 + 10 * s.dt ) ).epsilon( 1e-9 )
      );
      // slower than the threshold it stays
      ball.position = vec3( 0, 0.5, 0 );
      ball.velocity = vec3( 0, -0.5, 0 );
      s.run( 5 );
      CHECK( std::fabs( ball.velocity.y ) < 0.05 );
    }

    // A cylinder on its side rolls on without rolling resistance, and stops with it.
    TEST_CASE( "physics_avbd_rolling" ) {
      fp64 speed[2] = {};
      for( uint32 i = 0; i < 2; ++i ) {
        avbd_scene s( 3 );
        s.o.avbd.rolling = i * 0.5;
        s.add_ground();
        const quat side    = quat::rotation_x( 1.5707963267948966 );
        body      &c       = s.add( geo::make_cylinder( vec3( 0, 0.5, 0 ), side, 0.5, 0.5 ), 1000 );
        c.velocity         = vec3( 1, 0, 0 );
        c.angular_velocity = vec3( 0, 0, -2 );
        s.run( 60 );
        speed[i] = c.velocity.x;
      }
      CHECK( speed[0] > 0.9 );
      // the torque share x mu x N x 0.05, the lever's bound, slows it by torque / ( 1.5 m r )
      CHECK( std::fabs( speed[1] - ( speed[0] - 0.5 * 0.6 * 10 * 0.05 / ( 1.5 * 0.5 ) ) ) < 0.05 );
    }

    // More bodies touching each other than there are colours, some of which then go one at a time.
    TEST_CASE( "physics_avbd_more_neighbours_than_colours" ) {
      avbd_scene       s( 72 );
      split_mix::Rng64 rng( 4 );
      s.w.gravity = vec3( 0, 0, 0 );
      for( uint32 i = 0; i < 72; ++i ) {
        s.add( geo::make_sphere( random_vec3( rng ) * 0.1, 0.5 ), 1000 );
      }
      s.run( 1 );
      REQUIRE( s.w.contacts.count == 72 * 71 / 2 );
      s.run( 11 );
      fp64 speed = 0;
      for( uint32 i = 0; i < 72; ++i ) {
        speed = std::fmax( speed, len( s.w.bodies[i].velocity ) );
      }
      CHECK( s.w.contacts.count < 1500 ); // pushed apart
      CHECK( speed < 5 );
    }

    // The solvers take turns, with neither told of it, and the pile stays.
    TEST_CASE( "physics_avbd_takes_turns" ) {
      avbd_scene s( 8 );
      s.add_ground();
      for( uint32 i = 0; i < 5; ++i ) {
        s.add_cube( vec3( 0, i + 0.5, 0 ), 1000 );
      }
      const body &top = s.w.bodies[5];
      s.run( 60 );
      fp64 speed = 0;
      for( uint32 i = 0; i < 90; ++i ) {
        s.o.solver = i / 15 % 2 == 0 ? solver_soft : solver_avbd;
        s.run( 1 );
        speed = std::fmax( speed, len( top.velocity ) );
      }
      CHECK( speed < 0.1 );
      CHECK( len( top.position - vec3( 0, 4.5, 0 ) ) < 0.03 );
    }

    // A body in a place that was freed starts afresh, as it does in a new world.
    TEST_CASE( "physics_avbd_forgets_removed_bodies" ) {
      vec3 ended[2];
      for( uint32 run = 0; run < 2; ++run ) {
        avbd_scene s( 2 );
        s.add_ground();
        if( run == 1 ) {
          const body_id gone = add_body(
            s.w, geo::make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 1000, s.scratch
          );
          s.run( 20 );
          remove_body( s.w, gone );
        }
        const body &box = s.add_cube( vec3( 0, 0.52, 0 ), 500 );
        s.run( 20 );
        ended[run] = box.position;
      }
      CHECK( len( ended[0] - ended[1] ) == 0 );
    }

    // Sleeping bodies are as static ones, a pile sleeps and wakes, scratch is given back, and what
    // it held before doesn't matter.
    TEST_CASE( "physics_avbd_sleepers_and_scratch" ) {
      vec3 ended[2];
      for( uint32 run = 0; run < 2; ++run ) {
        avbd_scene s( 6 );
        s.o.sleep.enabled = true;
        s.add_ground();
        const body &low  = s.add_cube( vec3( 0, 0.5, 0 ), 1000 );
        body       &top  = s.add_cube( vec3( 0.1, 1.5, 0 ), 1000 );
        const usize mark = s.scratch.pos(), bytes = 1 << 18;
        for( uint32 i = 0; i < 90; ++i ) {
          std::memset( s.scratch.push_bytes( bytes, 16 ), run == 0 ? 0 : 0xCD, bytes );
          s.scratch.pop( s.scratch.pos() - mark );
          s.run( 1 );
        }
        CHECK( s.scratch.pos() == mark );
        REQUIRE( ( low.asleep && top.asleep ) );
        const vec3 at   = low.position;
        const fp64 held = s.w.contacts.items[0].impulse.normal[0];
        CHECK( held > 0 );
        s.run( 10 );
        CHECK( len( low.position - at ) == 0 );
        CHECK( s.w.contacts.items[0].impulse.normal[0] == held );
        wake( s.w, id_of_body( s.w, 2 ) );
        top.velocity = vec3( 0.5, 0, 0 );
        s.run( 10 );
        CHECK_FALSE( low.asleep );
        CHECK( std::fabs( low.position.y - at.y ) < 2e-3 );
        ended[run] = top.position;
      }
      CHECK( len( ended[0] - ended[1] ) == 0 );
      CHECK( ended[0].x > 0.1 );
    }
  } // namespace physics_test
} // namespace styx
