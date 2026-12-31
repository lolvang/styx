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
        w( make_world( bodies, bodies, memory, contacts.a, contacts.b, contacts.resting ) ) {}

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
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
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

    // Boxes that fall as a column, with gaps between them, land on each other in a few steps. None
    // may get deep into another, which would press the column together and throw its top up.
    TEST_CASE( "physics_step_column_lands" ) {
      for( uint32 i = 0; i < 6; ++i ) {
        const fp64 gap = 0.01 + 0.01 * ( i / 2 );
        CAPTURE( i );
        step_scene     s( 13 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        body_id boxes[12];
        for( uint32 k = 0; k < 12; ++k ) {
          const vec3 at( 0, 0.5 + gap + ( 1 + gap ) * k, 0 );
          boxes[k] = s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
        }
        fp64 deepest = 0, fastest = 0;
        for( uint32 n = 0; n < 60; ++n ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          for( uint32 k = 0; k < 12; ++k ) {
            const fp64 under = k == 0 ? -0.5 : s.at( boxes[k - 1] ).position.y;
            deepest          = std::fmax( deepest, under + 1 - s.at( boxes[k] ).position.y );
            fastest          = std::fmax( fastest, s.at( boxes[k] ).velocity.y );
          }
        }
        CAPTURE( deepest );
        CAPTURE( fastest );
        CHECK( deepest < contact_margin );
        CHECK( fastest < 0.5 );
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

    // Friction in a joint holds a bar out level when it is enough for the weight, and else lets it
    // sink, slower than without.
    TEST_CASE( "physics_step_joint_friction_holds" ) {
      for( uint32 i = 0; i < 12; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        const fp64     share = i / 4 == 0 ? 1.2 : i / 4 == 1 ? 0.5 : 0; // of what holds it
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        const body_id post   = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        const body_id bar =
          s.add( geo::make_box( vec3( 1, 0, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) ), 1000 );
        const vec3     none( 0, 0, 0 );
        const joint_id id    = i % 4 < 2 ? add_ball( s.w, post, bar, none ) :
                                           add_hinge( s.w, post, bar, none, vec3( 0, 0, 1 ) );
        const fp64     holds = 10 / s.at( bar ).inverse_mass;
        joint         &j     = *find_joint( s.w, id );
        j.friction           = share * holds;
        const uint32 steps   = share > 1 ? 300 : 18;
        for( uint32 k = 0; k < steps; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        const fp64 sunk = -s.at( bar ).position.y, gave = len( j.impulse.friction ) / s.dt;
        if( share > 1 ) {
          CHECK( sunk < 1e-3 );
          CHECK( gave == Approx( holds ).epsilon( 1e-2 ) );
        } else {
          // from rest and nearly level: half of the angular acceleration times the time squared
          const fp64 turn =
            ( 1 - share ) * holds / ( s.at( bar ).inertia_local( 2, 2 ) + holds / 10 ) * 0.5 * 0.09;
          CHECK( std::asin( sunk ) == Approx( turn ).epsilon( 0.1 ) );
          CHECK( gave == Approx( j.friction ).epsilon( 1e-9 ) );
        }
      }
    }

    // The same for bars joined to each other, also when the solvers take turns.
    TEST_CASE( "physics_step_joint_friction_holds_chain" ) {
      for( uint32 i = 0; i < 3; ++i ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.sleep.enabled    = false;
        body_id last         = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        for( uint32 n = 0; n < 3; ++n ) {
          const body_id bar = s.add(
            geo::make_box( vec3( 0.5 + n, 0, 0 ), quat::identity(), vec3( 0.45, 0.1, 0.1 ) ), 1000
          );
          const vec3     at( n, 0, 0 );
          const joint_id id = n == 1 ? add_hinge( s.w, last, bar, at, vec3( 0, 0, 1 ) ) :
                                       add_ball( s.w, last, bar, at );
          // 1.2 times what holds the bars from here on out
          const fp64 out                  = 3 - n;
          find_joint( s.w, id )->friction = 1.2 * 10 / s.at( bar ).inverse_mass * out * out / 2;
          last                            = bar;
        }
        for( uint32 k = 0; k < 180; ++k ) {
          s.o.solver = i == 0 || ( i == 2 && k / 20 % 2 == 0 ) ? solver_soft : solver_avbd;
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        CHECK( -s.at( last ).position.y < 0.02 );
      }
    }

    // Friction takes the spin that two joined bodies have against each other at an even pace, and
    // leaves what they have together.
    TEST_CASE( "physics_step_joint_friction_brakes" ) {
      for( uint32 i = 0; i < 4; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.w.gravity          = vec3( 0, 0, 0 );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        const body_id  a     = s.add_ball_at( vec3( 0, 0, 0 ), 1000 );
        const body_id  b     = s.add_ball_at( vec3( 0, 0, 0 ), 3000 );
        const vec3     axis( 0, 1, 0 );
        const joint_id id = i < 2 ? add_ball( s.w, a, b, vec3( 0, 0, 0 ) ) :
                                    add_hinge( s.w, a, b, vec3( 0, 0, 0 ), axis );
        joint         &j  = *find_joint( s.w, id );
        const fp64     ia = s.at( a ).inertia_local( 0, 0 ), ib = 3 * ia;
        s.at( a ).angular_velocity = axis * 8;
        j.friction                 = 8 / ( 1 / ia + 1 / ib ); // stops them in a second
        for( uint32 k = 0; k < 30; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        const vec3 half = s.at( a ).angular_velocity - s.at( b ).angular_velocity;
        for( uint32 k = 0; k < 40; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        const vec3 wa = s.at( a ).angular_velocity, wb = s.at( b ).angular_velocity;
        CAPTURE( i );
        CHECK( len( half - axis * 4 ) < 0.1 );
        CHECK( len( wa - wb ) < 1e-3 );
        CHECK( len( wa * ia + wb * ib - axis * ( 8 * ia ) ) < 1e-3 * ia );
      }
    }

    // A motor brings two bodies to its speed against each other at the pace of its torque, and
    // holds it with a load that swings about the axis. It gives them no spin together.
    TEST_CASE( "physics_step_motor_turns" ) {
      for( uint32 i = 0; i < 4; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state  = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        const bool     loaded = i >= 2;
        s.o.solver            = i % 2 == 0 ? solver_soft : solver_avbd;
        const vec3    axis( 0, 0, 1 ), none( 0, 0, 0 );
        const body_id a = s.add_ball_at( none, loaded ? 0 : 1000 );
        const body_id b = s.add(
          geo::make_box( vec3( loaded ? 1 : 0, 0, 0 ), quat::identity(), vec3( 0.5 ) ), 1000
        );
        if( !loaded ) {
          s.w.gravity = none;
        }
        joint     &j    = *find_joint( s.w, add_hinge( s.w, a, b, none, axis ) );
        const fp64 ia   = 1 / s.at( a ).inertia_local( 0, 0 );
        const fp64 ib   = s.at( b ).inertia_local( 2, 2 );
        const fp64 load = 10 / s.at( b ).inverse_mass; // the most that the weight turns it by
        j.motor_speed   = 4;
        j.friction      = loaded ? 3 * load : 4 / ( ia + 1 / ib ); // gets there in a second
        fp64 off = 0, top = 0;
        CAPTURE( i );
        for( uint32 k = 0; k < 240; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          const fp64 speed = s.at( b ).angular_velocity.z - s.at( a ).angular_velocity.z;
          if( k == 29 && !loaded ) {
            CHECK( speed == Approx( 2 ).epsilon( 0.03 ) );
          }
          top = std::fmax( top, speed );
          off = k >= 70 ? std::fmax( off, std::fabs( speed - 4 ) ) : 0;
        }
        CAPTURE( off );
        CAPTURE( top );
        CHECK( off < 1e-3 );
        CHECK( top < 4.02 ); // it does not overshoot
        if( !loaded ) {
          const vec3 both = s.at( a ).angular_velocity * s.at( a ).inertia_local( 0, 0 ) +
                            s.at( b ).angular_velocity * ib;
          CHECK( len( both ) < 1e-6 * ib );
        }
      }
    }

    // A motor with a target turns a hinge or a ball there against a weight, no faster than it may,
    // doesn't swing past it, and then lets it sleep.
    TEST_CASE( "physics_step_motor_reaches_target" ) {
      const vec3 none( 0, 0, 0 );
      const quat pose = quat::rotation( norm( vec3( 0.3, 0.2, 1 ) ), 0.8 );
      for( uint32 i = 0; i < 4; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        const bool     ball  = i >= 2;
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        const body_id post   = s.add_ball_at( none, 0 );
        const body_id bar    = s.add(
          geo::make_box( vec3( 0.5, 0, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) ), 1000
        );
        joint &j = *find_joint(
          s.w, ball ? add_ball( s.w, post, bar, none ) :
                      add_hinge( s.w, post, bar, none, vec3( 0, 0, 1 ) )
        );
        j.friction     = 3 * 10 * 0.5 / s.at( bar ).inverse_mass;
        j.target_time  = 0.1;
        j.target_angle = 0.8;
        j.target_pose  = pose;
        j.motor_speed  = 2;
        fp64 fastest = 0, nearest = 9, past = 0, left = 0;
        for( uint32 k = 0; k < 120; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          fastest = std::fmax( fastest, len( s.at( bar ).angular_velocity ) );
          left =
            ball ?
              2 * std::acos( std::fmin( std::fabs( dot( s.at( bar ).rotation, pose ) ), 1.0 ) ) :
              std::fabs( 0.8 - hinge_angle( s.w, j ) );
          nearest = std::fmin( nearest, left );
          past    = std::fmax( past, left - nearest );
        }
        CAPTURE( i );
        CHECK( left < 5e-3 );
        CHECK( past < 5e-3 );
        CHECK( fastest < 2.05 );
        CHECK( fastest > 1.8 );
        CHECK( s.at( bar ).asleep );
      }
    }

    // A hinge with limits goes to its target within them, though the other way round is shorter,
    // and one without takes the shorter way.
    TEST_CASE( "physics_step_motor_keeps_within_limits" ) {
      const vec3 none( 0, 0, 0 );
      for( uint32 i = 0; i < 4; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        s.w.gravity          = none;
        const body_id post = s.add_ball_at( none, 0 ), ball = s.add_ball_at( none, 1000 );
        joint        &j = *find_joint( s.w, add_hinge( s.w, post, ball, none, vec3( 0, 0, 1 ) ) );
        s.at( ball ).rotation = quat::rotation_z( 2.5 );
        j.limit               = i < 2;
        j.lower               = -2.7;
        j.upper               = 2.7;
        j.friction            = 1000 / s.at( ball ).inverse_mass;
        j.target_time         = 0.1;
        j.target_angle        = -2.5;
        fp64 middle           = 9; // the nearest to 0 that it comes
        for( uint32 k = 0; k < 120; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          middle = std::fmin( middle, std::fabs( hinge_angle( s.w, j ) ) );
        }
        CAPTURE( i );
        CHECK( hinge_angle( s.w, j ) == Approx( -2.5 ).epsilon( 5e-3 ) );
        CHECK( ( middle < 0.5 ) == j.limit );
      }
    }

    // Motors that are much stronger than they need to be hold a chain of thin limbs still.
    TEST_CASE( "physics_step_motors_hold_chain_still" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        body_id last         = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        for( uint32 n = 0; n < 3; ++n ) {
          const body_id bar = s.add(
            geo::make_box(
              vec3( 0.25 + 0.5 * n, 0, 0 ), quat::identity(), vec3( 0.22, 0.05, 0.05 )
            ),
            1000
          );
          joint &j      = *find_joint( s.w, add_ball( s.w, last, bar, vec3( 0.5 * n, 0, 0 ) ) );
          j.friction    = 1e5; // the first needs 100
          j.target_time = 0.1;
          j.target_pose = quat::rotation( norm( vec3( 0.3, 0.2, 1 ) ), 0.8 );
          last          = bar;
        }
        for( uint32 k = 0; k < 150; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        CHECK( s.at( last ).asleep );
      }
    }

    // A hinge whose anchors a spring joins, as a driven wheel's on a car, still keeps its axes
    // along each other: what a blow leaves them off is taken away.
    TEST_CASE( "physics_step_sprung_hinge_keeps_axis" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        s.w.gravity          = vec3( 0, 0, 0 );
        const vec3    axis( 0, 0, 1 ), none( 0, 0, 0 );
        const body_id a = s.add_ball_at( none, 0 ), b = s.add_ball_at( none, 1000 );
        joint        &j = *find_joint( s.w, add_hinge( s.w, a, b, none, axis ) );
        j.hertz         = 2;
        j.damping_ratio = 1;
        // as it stands after a blow
        s.at( b ).rotation = quat::rotation( vec3( 1, 0, 0 ), 0.05 );
        for( uint32 k = 0; k < 120; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        CHECK( len( cross( rotate( axis, s.at( b ).rotation ), axis ) ) < 1e-3 );
      }
    }

    // A motor slower than what counts as slow turns on, and sleeps once something stops it.
    TEST_CASE( "physics_step_slow_motor_stays_awake" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        const vec3    none( 0, 0, 0 );
        const body_id post = s.add_ball_at( none, 0 );
        const body_id hand = s.add(
          geo::make_box( vec3( 0.5, 0, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) ), 1000
        );
        joint &j      = *find_joint( s.w, add_hinge( s.w, post, hand, none, vec3( 0, 0, 1 ) ) );
        j.motor_speed = 0.02;
        j.friction    = 2 * 10 * 0.5 / s.at( hand ).inverse_mass;
        j.limit       = true;
        j.lower       = -1;
        j.upper       = 0.06;
        for( uint32 k = 0; k < 120; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        CHECK_FALSE( s.at( hand ).asleep );
        CHECK( hinge_angle( s.w, j ) == Approx( 0.04 ).epsilon( 0.03 ) );
        for( uint32 k = 0; k < 180; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CHECK( s.at( hand ).asleep );
        CHECK( hinge_angle( s.w, j ) == Approx( 0.06 ).epsilon( 0.03 ) );
      }
    }

    // A ball joint's axis stays within its cone and its twist within the limits, whatever turns it:
    // the bar falls or is spun until it comes to rest against one.
    TEST_CASE( "physics_step_ball_limits" ) {
      const vec3 up( 0, 1, 0 ), none( 0, 0, 0 );
      for( uint32 i = 0; i < 12; ++i ) {
        step_scene     s( 2 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        // 0: falls over against the cone, 1: spun against the upper twist limit, 2: the lower
        const uint32  kind = i / 2 % 3;
        const bool    both = i >= 6; // friction as well
        const body_id post = s.add_ball_at( none, 0 );
        const quat    q    = quat::rotation( norm( vec3( 1, 0, 0.5 ) ), 0.1 );
        const body_id bar  = s.add(
          geo::make_box( rotate( vec3( 0, 0.6, 0 ), q ), q, vec3( 0.15, 0.4, 0.05 ) ), 1000
        );
        const vec3 along = rotate( up, q );
        joint     &j     = *find_joint( s.w, add_ball( s.w, post, bar, none, along, up ) );
        j.limit = j.tilt_limit = true;
        j.lower                = -0.4;
        j.upper                = 0.7;
        j.most_tilt            = 0.8;
        j.friction             = both ? 5 : 0;
        fp64 tilted = 0, least = 0, most = 0, apart = 0, back = 0;
        for( uint32 k = 0; k < 240; ++k ) {
          if( kind > 0 && k < 60 ) {
            s.at( bar ).angular_velocity =
              s.at( bar ).angular_velocity + along * ( kind == 1 ? 0.3 : -0.3 );
          }
          step( s.w, &state, s.dt, s.o, s.scratch );
          tilted = std::fmax( tilted, tilt_angle( s.w, j ) );
          least  = std::fmin( least, twist_angle( s.w, j ) );
          most   = std::fmax( most, twist_angle( s.w, j ) );
          apart  = std::fmax( apart, len( anchor_b( s.w, j ) ) );
          back   = tilted > 0.79 ? std::fmax( back, tilted - tilt_angle( s.w, j ) ) : 0;
        }
        CAPTURE( i );
        CAPTURE( least );
        CAPTURE( most );
        CHECK( tilted < 0.83 );
        CHECK( most < 0.73 );
        CHECK( least > -0.43 );
        CHECK( apart < 5e-3 );
        CHECK( back < 0.05 ); // it stops there and hardly bounces
        CHECK( ( kind == 1 ? most > 0.68 : kind == 2 ? least < -0.38 : true ) );
        // it rests against the cone, which carries what friction doesn't
        CHECK( tilt_angle( s.w, j ) == Approx( 0.8 ).epsilon( 0.01 ) );
        const fp64 holds = 0.6 * std::sin( 0.8 ) * 10 / s.at( bar ).inverse_mass * s.dt;
        CHECK( j.impulse.tilt < holds * 1.05 );
        CHECK( j.impulse.tilt > ( both ? 0 : 0.95 ) * holds );
      }
    }

    // A chain drawn out nearly level pulls with many times its links' weight, from the first step
    // on: its joints hold at once, and it hangs still instead of falling into a deeper curve.
    TEST_CASE( "physics_step_level_chain" ) {
      constexpr uint32 links = 16;
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( links + 1 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        const body_id post   = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        body_id       last   = post;
        // a parabola 0.6 m deep over 16 m, about what a chain hangs in
        vec3 from( -8, 0, 0 );
        for( uint32 k = 0; k < links; ++k ) {
          const fp64    x = k + 1 - 8.0;
          const vec3    to( x, 0.6 * ( x * x / 64 - 1 ), 0 );
          const vec3    d = to - from;
          const quat    q = quat::rotation_z( std::atan2( d.y, d.x ) );
          const body_id link =
            s.add( geo::make_box( ( from + to ) * 0.5, q, vec3( 0.4, 0.1, 0.1 ) ), 1000 );
          add_ball( s.w, last, link, from );
          last = link;
          from = to;
        }
        add_ball( s.w, last, post, from );
        fp64 apart = 0, lowest = 0;
        for( uint32 k = 0; k < 120; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          for( uint32 n = 0; n < s.w.joint_count; ++n ) {
            const joint &j = s.w.joints[n];
            apart          = std::fmax( apart, len( anchor_a( s.w, j ) - anchor_b( s.w, j ) ) );
          }
          for( uint32 n = 1; n <= links; ++n ) {
            lowest = std::fmin( lowest, s.w.bodies[n].position.y );
          }
        }
        CAPTURE( i );
        CHECK( apart < 5e-4 );
        CHECK( lowest > -0.65 );
      }
    }

    // An arm of three bars falls until each hangs at the most that its joint lets it tilt, where
    // the first joint carries all three, and comes to rest.
    TEST_CASE( "physics_step_ball_limits_chain" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        const vec3 along( 1, 0, 0 );
        body_id    last = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        body_id    bars[3];
        for( uint32 k = 0; k < 3; ++k ) {
          bars[k] = s.add(
            geo::make_box( vec3( k + 0.5, 0, 0 ), quat::identity(), vec3( 0.4, 0.1, 0.1 ) ), 1000
          );
          joint &j =
            *find_joint( s.w, add_ball( s.w, last, bars[k], vec3( k, 0, 0 ), along, along ) );
          j.limit = j.tilt_limit = true;
          j.lower                = -0.1;
          j.upper                = 0.1;
          j.most_tilt            = 0.2;
          last                   = bars[k];
        }
        for( uint32 k = 0; k < 240; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CAPTURE( i );
        fp64 load = 0; // what the bars from k on weigh on joint k, N m
        for( uint32 k = 3; k-- > 0; ) {
          const joint &j = s.w.joints[k];
          const vec3   d = rotate( along, s.at( bars[k] ).rotation );
          load += ( 2 - k ) * d.x + 0.5 * d.x;
          CHECK( std::fabs( tilt_angle( s.w, j ) - 0.2 ) < 0.004 );
          CHECK(
            j.impulse.tilt ==
            Approx( load * 10 / s.at( bars[k] ).inverse_mass * s.dt ).epsilon( 0.04 )
          );
          CHECK( len( s.at( bars[k] ).velocity ) < 0.01 );
        }
      }
    }

    // Light links with a heavy one at the end fall until their joints tilt no further, hard, and a
    // little out of their plane. Sideways along its cone a limit holds as firmly as it is pushed,
    // which a solver that converges has to know of, or the hose thrashes faster and faster.
    TEST_CASE( "physics_step_heavy_hose" ) {
      constexpr uint32 links = 6;
      for( uint32 i = 0; i < 6; ++i ) {
        step_scene     s( links + 1 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        s.o.sleep.enabled    = false;
        s.o.avbd.iterations  = i == 5 ? 40 : 6;
        s.dt                 = i == 3 ? 1 / 30.0 : i == 4 ? 1 / 20.0 : 1 / 60.0;
        s.w.gravity          = vec3( 0, -9.81, i == 1 ? 1e-4 : 0.02 );
        const vec3 along( 1, 0, 0 );
        body_id    last = s.add_ball_at( vec3( 0, 0, 0 ), 0 );
        for( uint32 k = 0; k < links; ++k ) {
          const quat    q      = quat::rotation_z( -styx::helpers::pi / 2 );
          const fp64    radius = k + 1 == links ? 0.25 : 0.1;
          const body_id link =
            s.add( geo::make_segment( vec3( 0.6 * k + 0.3, 0, 0 ), q, 0.2, radius ), 3000 );
          s.at( link ).group = 1;
          joint &j =
            *find_joint( s.w, add_ball( s.w, last, link, vec3( 0.6 * k, 0, 0 ), along, along ) );
          j.limit = j.tilt_limit = true;
          j.lower                = -0.2;
          j.upper                = 0.2;
          j.most_tilt            = 0.35;
          j.friction             = 20;
          last                   = link;
        }
        fp64 apart = 0, fastest = 0;
        for( uint32 k = 0; k * s.dt < 4; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          for( uint32 n = 0; n < s.w.joint_count; ++n ) {
            const joint &j = s.w.joints[n];
            apart          = std::fmax( apart, len( anchor_a( s.w, j ) - anchor_b( s.w, j ) ) );
          }
          for( uint32 n = 1; n <= links; ++n ) {
            fastest = std::fmax( fastest, len( s.w.bodies[n].velocity ) );
          }
        }
        CAPTURE( i );
        CHECK( apart < 0.03 );
        CHECK( fastest < 9 ); // a free fall by the hose's length ends at 8.4 m/s
      }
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

    // How many of the lists of contacts set aside don't add up.
    inline uint32 faults_of_resting( const world &w ) {
      const resting_set &r    = w.resting;
      uint32             held = 0, ends = 0, wrong = 0;
      for( uint32 i = 0; i < r.count; ++i ) {
        if( r.items[i].held ) {
          const contact_key &c = r.items[i].contact.key;
          ++held;
          ends += ( w.bodies[c.a].asleep ? 1 : 0 ) + ( w.bodies[c.b].asleep ? 1 : 0 );
          wrong += w.bodies[c.a].asleep || is_static( w.bodies[c.a] ) ? 0 : 1;
          wrong += w.bodies[c.b].asleep || is_static( w.bodies[c.b] ) ? 0 : 1;
        }
      }
      wrong += held != r.held ? 1 : 0;
      for( uint32 i = 0; i < w.body_count; ++i ) {
        for( uint32 at = r.first[i]; at != no_contact; at = ph::next_resting( w, at, i ) ) {
          wrong += !r.items[at].held ||
                       ( r.items[at].contact.key.a != i && r.items[at].contact.key.b != i ) ?
                     1 :
                     0;
          --ends;
        }
      }
      return wrong + ( ends != 0 ? 1 : 0 );
    }

    // Heaps that sleep, are hit, woken, taken from and added to, some bodies put to sleep by hand:
    // whatever a search wakes has all its contacts in that search, and none with a sleeping body.
    inline void resting_contacts_hold( uint32 steps ) {
      split_mix::Rng64   rng( 5 );
      step_scene         s( 60 );
      mem::growing_arena found( 1 << 16, 1 << 16, 1 << 26 );
      s.o.sleep.time        = 0.1;
      s.o.sleep.gentle_wait = 0; // many fall asleep on their own
      s.add_ground();
      uint32 missing = 0, split = 0, faults = 0, rested = 0, woken = 0, unsorted = 0;
      for( uint32 k = 0; k < steps; ++k ) {
        if( k < 40 || k % 8 == 0 ) {
          const uint32 slot = uint32( rng.next() % s.w.body_count );
          const uint64 what = k < 40 ? 0 : rng.next() % 5;
          body        &b    = s.w.bodies[slot];
          const bool   any  = slot != 0 && b.used;
          if( what == 0 && ( s.w.body_count < 60 || s.w.free_body_count > 0 ) ) {
            const vec3 at( 2 * rng.drand( -1, 1 ), 0.5 + 0.1 * ( k % 40 ), 2 * rng.drand( -1, 1 ) );
            const body_id id = k % 2 == 0 ? s.add_cube( at ) : s.add_ball_at( at, 1000 );
            if( k >= 40 && rng.next() % 2 == 0 ) {
              ph::sleep_body( s.at( id ) ); // where it is, inside others or in the air
            }
          } else if( what == 1 && any ) {
            remove_body( s.w, id_of_body( s.w, slot ) );
          } else if( what == 2 && any ) {
            wake( s.w, id_of_body( s.w, slot ) );
          } else if( what == 3 && any ) {
            wake( s.w, id_of_body( s.w, slot ) );
            b.velocity = 4.0 * random_vec3( rng );
          }
        }
        uint32 slept = 0;
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          slept += s.w.bodies[i].asleep ? 1 : 0;
        }
        const usize           mark = s.scratch.pos();
        const contact_options o    = s.o.contacts;
        find_contacts( s.w, find_pairs( s.w, o.reach, 0, s.scratch ), o, 0, s.scratch );
        const uint32 *island = wake_islands( s.w, s.scratch );
        faults += faults_of_resting( s.w );
        rested += s.w.resting.held;
        for( uint32 j = 1; j < s.w.contacts.count; ++j ) { // by a, then b, and none twice
          const contact_key &c = s.w.contacts.keys[j];
          unsorted +=
            ph::comes_before( s.w.contacts.keys[j - 1], ph::body_parts{ c.a, c.b, 0, 0 } ) ? 0 : 1;
        }
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          const body &b = s.w.bodies[i];
          slept -= b.asleep ? 1 : 0;
          if( !b.used || b.asleep || is_static( b ) ) {
            continue;
          }
          const usize from = found.pos();
          uint32      have = 0;
          for( uint32 j = 0; j < s.w.contacts.count; ++j ) {
            const contact_key &c = s.w.contacts.keys[j];
            if( c.a == i || c.b == i ) {
              ++have;
              split += s.w.bodies[c.a == i ? c.b : c.a].asleep && ph::disturbs( s.w, i ) ? 1 : 0;
            }
          }
          const body_id id = id_of_body( s.w, i );
          missing += find_contacts_of( s.w, id, o, found, s.scratch ).count != have ? 1 : 0;
          found.pop( found.pos() - from );
        }
        woken += slept;
        soft_step( s.w, s.dt, s.o.soft, s.scratch );
        sleep_islands( s.w, island, s.dt, s.o.sleep, s.scratch );
        s.scratch.pop( s.scratch.pos() - mark );
      }
      CHECK( missing == 0 );
      CHECK( split == 0 );
      CHECK( faults == 0 );
      CHECK( unsorted == 0 );
      CHECK( woken > steps / 20 );
      CHECK( rested > steps * 5 / 2 );
      CHECK( s.w.resting.count < 400 ); // the places are used again
    }
    TEST_CASE( "physics_step_resting_contacts" ) { resting_contacts_hold( 200 ); }

    // An island that is touched in many places is walked round once: again only for a hit, after it
    // was woken, or with a shorter time. Else a large one would take the square of its size.
    TEST_CASE( "physics_step_island_raised_once" ) {
      step_scene s( 8 );
      s.add_ground();
      for( uint32 i = 0; i < 6; ++i ) {
        s.add_cube( vec3( i, 0.5, 0 ) );
      }
      s.run( 120 );
      uint8             up[8] = {}, raised[8] = {};
      uint32            slots[8];
      fp64              with[8];
      ph::raised_bodies r = { up, slots, 0, 0, raised, with };
      REQUIRE( ( s.w.bodies[1].asleep && s.w.bodies[1].next_asleep != no_island ) );
      ph::raise_island( s.w, r, 1, false );
      const uint32 count = r.count;
      CHECK( count > 1 );
      const uint32 last = slots[count - 1];
      CHECK( up[last] == 2 );
      ph::raise_island( s.w, r, last, true );
      CHECK( r.count == count );
      CHECK( up[1] == 3 );
      up[1] = 2; // a third walk would set it again
      ph::raise_island( s.w, r, last, true );
      ph::raise_island( s.w, r, last, false );
      CHECK( up[1] == 2 );
      CHECK( r.count == count );
    }

    // How many bodies differ in anything that a step reads.
    inline uint32 bodies_apart( const world &a, const world &b ) {
      uint32 n = a.body_count != b.body_count || a.free_body_count != b.free_body_count ? 1 : 0;
      for( uint32 i = 0; i < a.body_count; ++i ) {
        const body &p = a.bodies[i], &q = b.bodies[i];
        const bool  same = p.used == q.used && p.generation == q.generation &&
                           p.asleep == q.asleep && p.next_asleep == q.next_asleep &&
                           p.sleep_time == q.sleep_time && p.inverse_mass == q.inverse_mass &&
                           p.position == q.position && p.velocity == q.velocity;
        n += same ? 0 : 1;
      }
      return n;
    }

    // A soft step, with the lists of contacts looked at after the search: what the end of a step
    // wakes has its contacts set aside until the next one.
    inline uint32 faults_in_step( step_scene &s ) {
      const usize           mark = s.scratch.pos();
      const contact_options o    = s.o.contacts;
      find_contacts( s.w, find_pairs( s.w, o.reach, 0, s.scratch ), o, 0, s.scratch );
      const uint32 *island = wake_islands( s.w, s.scratch );
      const uint32  faults = faults_of_resting( s.w );
      soft_step( s.w, s.dt, s.o.soft, s.scratch );
      sleep_islands( s.w, island, s.dt, s.o.sleep, s.scratch );
      s.scratch.pop( s.scratch.pos() - mark );
      return faults;
    }

    // Many bodies removed at once leave the same world as one after another: from heaps and chains
    // that move, that sleep whole and in part, with the ground under them, and with ids that are
    // stale or given twice.
    inline void removed_as_one_by_one( uint32 worlds, uint32 steps ) {
      uint32 apart = 0, faults = 0, wrong = 0, sleeping = 0, ringed = 0;
      for( uint32 k = 0; k < worlds; ++k ) {
        split_mix::Rng64 rng( k );
        step_scene       s[2] = { step_scene( 70 ), step_scene( 70 ) };
        for( uint32 i = 0; i < 2; ++i ) {
          s[i].o.sleep.time        = 0.2;
          s[i].o.sleep.gentle_wait = k % 3 == 0 ? 0 : 0.2;
          for( uint32 j = 0; j < 4; ++j ) {
            const vec3 at( j % 2 * 6.0, -0.5, j / 2 * 6.0 );
            s[i].add( geo::make_box( at, quat::identity(), vec3( 3, 0.5, 3 ) ), 0 );
          }
          for( uint32 j = 0; j < 60; ++j ) { // in heaps over the tiles and their borders
            const vec3    at( j % 5 * 1.5, 0.5 + j / 15 * 1.01, j / 5 % 3 * 1.02 + 2 );
            const body_id id = s[i].add_cube( at );
            if( j >= 15 && j % 5 == 4 ) { // chains
              add_ball( s[i].w, body_id{ id.slot - 15, 1 }, id, at - vec3( 0, 0.505, 0 ) );
            }
          }
          s[i].run( k % 4 == 0 ? 5 : 60 );
        }
        for( uint32 round = 0; round < 4; ++round ) {
          body_id gone[20];
          uint32  one_by_one = 0;
          for( uint32 i = 0; i < 20; ++i ) { // now and then the ground, a free slot or a twin
            const uint32 slot = uint32( rng.next() % s[0].w.body_count );
            gone[i] = slot < 4 && round < 2 ? body_id{ 9, 1 } : id_of_body( s[0].w, slot );
          }
          sleeping += s[0].w.resting.held > 0 ? 1 : 0;
          for( uint32 i = 0; i < s[0].w.body_count; ++i ) {
            ringed += s[0].w.bodies[i].next_asleep != no_island ? 1 : 0;
          }
          for( uint32 i = 0; i < 20; ++i ) {
            one_by_one += remove_body( s[0].w, gone[i] ) ? 1 : 0;
          }
          const usize mark = s[1].scratch.pos();
          wrong += remove_bodies( s[1].w, gone, 20, s[1].scratch ) != one_by_one ? 1 : 0;
          wrong += s[1].scratch.pos() != mark ? 1 : 0;
          wrong += one_by_one == 20 && round == 3 ? 1 : 0; // all of them were there
          apart += bodies_apart( s[0].w, s[1].w );
          for( uint32 i = 0; i < steps; ++i ) {
            faults += faults_in_step( s[0] ) + faults_in_step( s[1] );
            apart += bodies_apart( s[0].w, s[1].w );
          }
        }
      }
      CHECK( apart == 0 );
      CHECK( faults == 0 );
      CHECK( wrong == 0 );
      CHECK( sleeping > worlds * 5 / 3 );
      CHECK( ringed > worlds * 16 );
    }
    TEST_CASE( "physics_step_remove_bodies" ) { removed_as_one_by_one( 2, 8 ); }

    // One that fell asleep upon another falls when that goes away, also if both slept in between.
    TEST_CASE( "physics_step_support_slept" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = k == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const body_id below    = s.add_cube( vec3( 0, 0.5, 0 ) );
        const body_id above    = s.add_cube( vec3( 0, 1.5, 0 ) );
        const body_id ball     = s.add_ball_at( vec3( 0.75, 0.25, 0 ), 1000 );
        s.at( below ).friction = 0;
        s.at( ball ).friction  = 0; // it turns on, and keeps the lower one awake
        for( uint32 i = 0; i < 90; ++i ) {
          s.at( ball ).velocity         = vec3( -0.02, 0, 0 );
          s.at( ball ).angular_velocity = vec3( 0, 0.6, 0 );
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        REQUIRE( ( s.at( above ).asleep && !s.at( below ).asleep ) );
        s.at( ball ).position = vec3( 5, 0.25, 0 );
        s.at( ball ).velocity = vec3( 0, 0, 0 );
        for( uint32 i = 0; i < 60; ++i ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        REQUIRE( ( s.at( above ).asleep && s.at( below ).asleep ) );
        wake( s.w, below );
        REQUIRE( s.at( above ).asleep );
        for( uint32 i = 0; i < 480; ++i ) {
          s.at( below ).velocity.x = 0.15;
          step( s.w, &state, s.dt, s.o, s.scratch );
        }
        CHECK( s.at( above ).position.y < 0.6 );
      }
    }

    // A wall that comes to rest falls asleep, and its parts don't push each other awake as they do.
    TEST_CASE( "physics_step_wall_sleeps" ) {
      step_scene s( 41 );
      s.add_ground();
      for( uint32 i = 0; i < 40; ++i ) { // 8 rows of 5 that land unevenly
        const uint32 row = i / 5, along = i % 5;
        const vec3   at( along + 0.5 * ( row % 2 ), 0.25 + 0.5 * row + 0.02 * along * row, 0 );
        s.add( geo::make_box( at, quat::identity(), vec3( 0.498, 0.25, 0.25 ) ), 1800 );
      }
      s.run( 300 ); // most sleep after 200
      uint32 awake = 0;
      for( uint32 i = 1; i < s.w.body_count; ++i ) {
        awake += s.w.bodies[i].asleep ? 0 : 1;
      }
      CHECK( awake == 0 );
    }

    // One body that moves keeps awake what it touches and what is joined to that, and the rest
    // sleeps, but wakes when its support goes away, or when it is pushed or hit. What moves is
    // given its speed anew in each step.
    TEST_CASE( "physics_step_gentle_touch" ) {
      for( uint32 k = 0; k < 6; ++k ) {
        const uint32   what = k / 2; // 0 turns beside a stack, 1 goes from under it, 2 pushes it
        step_scene     s( 7 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = k % 2 == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const body_id still = s.add_cube( vec3( 0, what == 1 ? 1.5 : 0.5, 0 ) );
        const body_id upon  = s.add_cube( vec3( 0, what == 1 ? 2.5 : 1.5, 0 ) );
        const body_id slow =
          what == 0 ?
            s.add_ball_at( vec3( 0.75, 0.25, 0 ), 1000 ) :
          what == 1 ?
            s.add_cube( vec3( 0, 0.5, 0 ) ) :
            s.add( geo::make_box( vec3( -1.25, 0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 5000 );
        if( what == 1 ) {
          s.at( still ).friction = 0; // it is not taken along
        }
        const body_id linked = s.add_cube( vec3( 0, 0.5, -3 ) );
        if( what == 0 ) {
          add_ball( s.w, still, linked, vec3( 0, 0.5, -1.5 ) );
        }
        s.at( slow ).friction = 0; // or the ground would stop it
        const fp64   speed    = 0.15;
        uint32       slept = 0, hung = 0, stopped = 0, apart = 0;
        const uint32 steps = what == 1 ? 480 : 200;
        for( uint32 i = 0; i < steps; ++i ) {
          body &b            = s.at( slow );
          b.angular_velocity = vec3( 0, what == 0 ? speed / b.bound : 0, 0 );
          b.velocity =
            vec3( what == 0 ? -0.02 : speed, b.velocity.y, 0 ); // the ball leans a little
          step( s.w, &state, s.dt, s.o, s.scratch );
          stopped += s.at( slow ).asleep ? 1 : 0;
          slept += s.at( upon ).asleep ? 1 : 0;
          apart += what == 0 && ( s.at( still ).asleep || s.at( linked ).asleep ) ? 1 : 0;
          // the upper one a step after the lower one has left it
          const fp64 below = s.at( still ).position.y;
          hung += s.at( upon ).asleep && s.at( upon ).position.y > below + 1.03 ? 1 : 0;
        }
        const uint32 enough[3] = { 100, 1, 30 };
        CHECK( slept > enough[what] );
        CHECK( hung == 0 );
        CHECK( stopped == 0 );
        CHECK( apart == 0 );
        const vec3 at = s.at( still ).position;
        if( what == 0 ) {
          CHECK( len( at - vec3( 0, 0.5, 0 ) ) < 0.01 );
          // one that fell asleep against them later is hit with them
          const body_id later   = s.add_cube( vec3( 0, 0.5, 1.001 ) );
          s.at( slow ).position = vec3( 3, 0.25, 0 ); // it sleeps on its own there
          s.at( slow ).velocity = s.at( slow ).angular_velocity = vec3( 0, 0, 0 );
          for( uint32 i = 0; i < 60; ++i ) {
            step( s.w, &state, s.dt, s.o, s.scratch );
          }
          REQUIRE( ( s.at( still ).asleep && s.at( later ).asleep ) );
          wake( s.w, slow );
          s.at( slow ).position = vec3( 0.75, 0.25, 0 );
          s.at( slow ).velocity = vec3( -2, 0, 0 );
          step( s.w, &state, s.dt, s.o, s.scratch );
          CHECK_FALSE( s.at( later ).asleep );
          CHECK_FALSE( ( s.at( still ).asleep || s.at( upon ).asleep ) );
        } else if( what == 1 ) {
          CHECK( at.y < 0.6 );
        } else {
          CHECK( at.x == Approx( s.at( slow ).position.x + 1 ).margin( 0.02 ) );
        }
      }
    }

    inline bool between( const contact_key &key, body_id a, body_id b ) {
      return ( key.a == a.slot && key.b == b.slot ) || ( key.a == b.slot && key.b == a.slot );
    }

    // The middle of the points where a sleeper leans jumps as points come and go, and that alone
    // doesn't wake it, or heaps of rubble never come to rest: what it leans on must have moved too.
    TEST_CASE( "physics_step_jumping_points" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = k == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const body_id below    = s.add_cube( vec3( 0, 0.5, 0 ) );
        const body_id above    = s.add_cube( vec3( 0, 1.5, 0 ) );
        const body_id ball     = s.add_ball_at( vec3( 0.75, 0.25, 0 ), 1000 );
        s.at( below ).friction = 0;
        s.at( ball ).friction  = 0; // it turns on, and keeps the lower one awake
        for( uint32 i = 0; i < 120; ++i ) {
          if( i == 90 || i == 110 ) {
            REQUIRE( ( s.at( above ).asleep && !s.at( below ).asleep ) );
            uint32 found = 0;
            for( uint32 c = 0; c < s.w.contacts.count; ++c ) {
              const contact_key &key  = s.w.contacts.keys[c];
              contact_sleep     &held = s.w.contacts.sleeps[c];
              if( between( key, above, below ) ) {
                ++found;
                CHECK( held.slot == above.slot );
                if( i == 90 ) { // as if the points had been elsewhere on both
                  held.middle = held.middle + vec3f( 0.4f, 0, 0 );
                  held.under  = held.under + vec3f( 0.4f, 0, 0 );
                } else { // and as if the lower one had moved from there
                  held.under = held.under + vec3f( 0, 0, 0.4f );
                }
              }
            }
            REQUIRE( found == 1 );
          }
          s.at( ball ).velocity         = vec3( -0.02, 0, 0 );
          s.at( ball ).angular_velocity = vec3( 0, 0.6, 0 );
          step( s.w, &state, s.dt, s.o, s.scratch );
          if( i >= 90 && i < 110 ) {
            CHECK( s.at( above ).asleep );
          } else if( i == 110 ) {
            CHECK_FALSE( s.at( above ).asleep );
          }
        }
      }
    }

    // A heavy plate lies pressed into four light feet, and they fall asleep under it. The spring
    // between them stays as weak as it was, and doesn't push the plate off or wake the feet.
    TEST_CASE( "physics_step_light_sleepers" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        step_scene     s( 8 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = k == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        body_id foot[4];
        for( uint32 i = 0; i < 4; ++i ) {
          const vec3 at( i & 1 ? 0.4 : -0.4, 0.02, i & 2 ? 0.4 : -0.4 );
          foot[i] = s.add( geo::make_box( at, quat::identity(), vec3( 0.02 ) ), 1000 );
        }
        const shape slab =
          geo::make_box( vec3( 0, 0.14, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.5 ) );
        const body_id plate   = s.add( slab, 2400 );
        const body_id ball    = s.add_ball_at( vec3( 0, 0.49, 0 ), 100 );
        s.at( ball ).friction = 0;      // it turns on, and keeps the plate awake
        fp64   before = 1, fastest = 0; // m, and m in a step
        uint32 slept = 0;
        for( uint32 i = 0; i < 180; ++i ) {
          s.at( ball ).angular_velocity = vec3( 0, 0.6, 0 );
          step( s.w, &state, s.dt, s.o, s.scratch );
          const fp64 y = s.at( plate ).position.y;
          if( i >= 30 ) { // it has landed
            fastest = std::fmax( fastest, y - before );
          }
          before = y;
          slept += s.at( foot[0] ).asleep;
        }
        CHECK_FALSE( s.at( plate ).asleep );
        CHECK( slept > 70 );
        // AVBD lets it rise out of them slowly. With the spring for the plate's mass at once it was
        // 0.004 by the soft solver and 0.008 by AVBD, whose feet never slept for long.
        CHECK( fastest < 0.001 );
      }
    }

    // The largest force between two while both lay still is what a sleeper bears later, and not the
    // last one: forces in a heap wander. One that moves in between forgets it.
    TEST_CASE( "physics_step_borne_force" ) {
      for( uint32 k = 0; k < 4; ++k ) {
        const bool     moves = k >= 2;
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = k % 2 == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const body_id below    = s.add_cube( vec3( 0, 0.5, 0 ) );
        const body_id above    = s.add_cube( vec3( 0, 1.5, 0 ) );
        const body_id ball     = s.add_ball_at( vec3( 0.75, 0.25, 0 ), 1000 );
        s.at( below ).friction = 0;
        s.at( ball ).friction  = 0; // it turns on, and keeps the lower one awake
        uint32 slept           = 0;
        for( uint32 i = 0; i < 200 && slept == 0; ++i ) {
          for( uint32 c = 0; c < s.w.contacts.count; ++c ) {
            const contact_key &key  = s.w.contacts.keys[c];
            contact_sleep     &held = s.w.contacts.sleeps[c];
            const bool         ours = between( key, above, below );
            if( ours && i == 45 ) {
              CHECK( held.force < -9000 ); // the weight
              held.force = -1e6;
            }
          }
          if( moves && i == 50 ) {
            s.at( above ).velocity = vec3( 0, 0.5, 0 ); // up, and down again
          }
          s.at( ball ).velocity         = vec3( -0.02, 0, 0 );
          s.at( ball ).angular_velocity = vec3( 0, 0.6, 0 );
          step( s.w, &state, s.dt, s.o, s.scratch );
          slept = s.at( above ).asleep ? i : 0;
        }
        REQUIRE( slept > 50 );
        REQUIRE_FALSE( s.at( below ).asleep );
        uint32 found = 0;
        for( uint32 c = 0; c < s.w.contacts.count; ++c ) {
          if( between( s.w.contacts.keys[c], above, below ) ) {
            ++found;
            const fp64 force = s.w.contacts.sleeps[c].force;
            CAPTURE( k );
            CAPTURE( force );
            CHECK( ( moves ? force > 5000 && force < 1e5 : force == 1e6 ) );
          }
        }
        CHECK( found == 1 );
      }
    }

    // A pyramid that slept for long goes on as one that was woken at once: what the solver knew of
    // its contacts was kept.
    TEST_CASE( "physics_step_wakes_as_it_slept" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        step_scene     s( 40 ), t( 40 );
        contact_arenas kept_s, kept_t;
        avbd_state     ss = make_avbd_state( s.w, s.memory, kept_s.a, kept_s.b, kept_s.resting );
        avbd_state     st = make_avbd_state( t.w, t.memory, kept_t.a, kept_t.b, kept_t.resting );
        s.o.solver        = k == 0 ? solver_soft : solver_avbd;
        t.o.solver        = s.o.solver;
        s.add_ground();
        t.add_ground();
        for( uint32 row = 0; row < 7; ++row ) {
          for( uint32 i = 0; i < 7 - row; ++i ) {
            const vec3 at( 1.1 * i + 0.55 * row, 0.5 + row, 0 );
            s.add_cube( at );
            t.add_cube( at );
          }
        }
        uint32 steps = 0;
        while( !s.w.bodies[1].asleep && steps < 300 ) {
          step( s.w, &ss, s.dt, s.o, s.scratch );
          step( t.w, &st, t.dt, t.o, t.scratch );
          ++steps;
        }
        REQUIRE( s.w.bodies[1].asleep );
        for( uint32 i = 0; i < 20; ++i ) {
          step( t.w, &st, t.dt, t.o, t.scratch );
        }
        CHECK( t.w.resting.held > 30 );
        CHECK( t.w.contacts.count == 0 );
        wake( s.w, id_of_body( s.w, 1 ) );
        wake( t.w, id_of_body( t.w, 1 ) );
        fp64 apart = 0;
        for( uint32 i = 0; i < 5; ++i ) {
          step( s.w, &ss, s.dt, s.o, s.scratch );
          step( t.w, &st, t.dt, t.o, t.scratch );
          for( uint32 j = 1; j < s.w.body_count; ++j ) {
            CHECK_FALSE( t.w.bodies[j].asleep );
            apart = std::fmax( apart, len( s.w.bodies[j].velocity - t.w.bodies[j].velocity ) );
          }
        }
        CHECK( apart < 1e-9 );
      }
    }

    // A static body that a sleeper rests on is taken away without waking it, as the grid does with
    // what leaves, and another body gets its slot. The contact that was set aside with the one
    // that is gone is no contact with the newcomer: a hit on the sleeper doesn't wake the newcomer,
    // which is far away, and gives the contact back.
    TEST_CASE( "physics_step_removed_support_is_not_the_newcomer" ) {
      step_scene s( 8 );
      s.add_ground();
      const body_id shelf =
        s.add( geo::make_box( vec3( 0, 3, 0 ), quat::identity(), vec3( 1, 0.1, 1 ) ), 0 );
      const body_id cube = s.add_cube( vec3( 0, 3.6, 0 ) );
      s.run( 60 );
      REQUIRE( s.at( cube ).asleep );
      REQUIRE( s.w.resting.held == 1 );
      ph::remove_listed( s.w, &shelf, 1, false, s.scratch );
      const body_id away = s.add_cube( vec3( 20, 0.5, 0 ) );
      REQUIRE( away.slot == shelf.slot );
      s.run( 60 );
      REQUIRE( s.at( away ).asleep );
      REQUIRE( s.at( cube ).asleep );
      const body_id ball    = s.add_ball_at( vec3( 0, 4.5, 0 ), 1000 );
      s.at( ball ).velocity = vec3( 0, -8, 0 );
      bool woke = false, both = false;
      for( uint32 i = 0; i < 10; ++i ) {
        s.run( 1 );
        woke = woke || !s.at( cube ).asleep;
        both = both || !s.at( away ).asleep;
      }
      CHECK( woke );
      CHECK_FALSE( both );
      CHECK( s.w.resting.held == 1 ); // the newcomer's with the ground
      CHECK( len( s.at( away ).position - vec3( 20, 0.5, 0 ) ) < 1e-3 );
    }
  } // namespace physics_test
} // namespace styx
