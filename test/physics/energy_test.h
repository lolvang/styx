#pragma once

namespace styx {
  namespace physics_test {
    // Boxes on the ground or in the air, given speeds and moves by hand after a step that gave
    // them none: the check at the end of a step takes back what they couldn't have.
    struct energy_scene : avbd_scene {
      const physics::helpers::energy_start *start;

      energy_scene( uint32 bodies ) : avbd_scene( bodies ) {}

      // The contacts as they are, and the energies before the step.
      void begin() {
        const col::slice<body_pair> pairs = find_pairs( w, 0.02, 0, scratch );
        find_contacts( w, pairs, o.contacts, 0, scratch );
        physics::helpers::list_touched( w, scratch );
        start                  = physics::helpers::note_energy( w, dt, scratch );
        styx_test_energy.times = 0;
      }

      // The energy that is left of what the bodies may have, J.
      fp64 end( bool cap ) {
        const uint32 *root = physics::helpers::find_islands( w, scratch );
        physics::helpers::check_energy( w, start, root, dt, cap, nullptr, scratch );
        fp64 left = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          left += b.inverse_mass > 0 ? 0.5 * dot( b.velocity, b.velocity ) / b.inverse_mass : 0;
        }
        return left;
      }
    };

    // A ball that came at 70 m/s against a block that leaves at 5,000.
    TEST_CASE( "physics_energy_cap" ) {
      for( int held = 0; held < 2; ++held ) {
        for( int cap = 0; cap < 2; ++cap ) {
          energy_scene s( 3 );
          if( held == 1 ) {
            s.add_ground();
          }
          body &block =
            s.add( geo::make_box( vec3( 0, 1, 0 ), quat::identity(), vec3( 1 ) ), 5000 );
          body &ball     = s.add( geo::make_sphere( vec3( 0, 1, 1.2 ), 0.2 ), 1500 );
          ball.velocity  = vec3( 0, 0, -70 );
          const fp64 had = 0.5 * 70 * 70 / ball.inverse_mass;
          s.begin();
          block.velocity   = vec3( 0, 0, -5000 );
          block.position.z = -5000 * s.dt;
          ball.velocity    = vec3( 0, 0, 0 );
          const fp64 left  = s.end( cap == 1 );
          CAPTURE( held, cap, left, had );
          CHECK( styx_test_energy.times == 1 );
          CHECK( styx_test_energy.count == 2 );
          CHECK( styx_test_energy.has > 1e5 * styx_test_energy.had );
          CHECK( styx_test_energy.moved > 1e5 * styx_test_energy.had );
          if( cap == 0 ) {
            CHECK( block.velocity.z == -5000 );
            CHECK( block.position.z == -5000 * s.dt );
          } else {
            CHECK( left < 1.5 * had );
            CHECK( left > 0.5 * had );
            CHECK( std::fabs( block.position.z ) < 0.1 );
          }
        }
      }
    }

    // What isn't a number is put back where the bodies would have gone by themselves.
    TEST_CASE( "physics_energy_cap_nan" ) {
      energy_scene s( 2 );
      body &box    = s.add( geo::make_box( vec3( 0, 5, 0 ), quat::identity(), vec3( 1 ) ), 1000 );
      box.velocity = vec3( 3, 0, 0 );
      s.begin();
      const fp64 none      = std::numeric_limits<fp64>::quiet_NaN();
      box.velocity         = vec3( none, 0, 0 );
      box.angular_velocity = vec3( 0, none, 0 );
      box.position         = vec3( 0, none, 0 );
      s.end( true );
      CHECK( styx_test_energy.times == 1 );
      CHECK( len( box.velocity - vec3( 3, s.w.gravity.y * s.dt, 0 ) ) < 1e-12 );
      CHECK( len( box.angular_velocity ) == 0 );
      CHECK( len( box.position - vec3( 3 * s.dt, 5 + s.w.gravity.y * s.dt * s.dt, 0 ) ) < 1e-12 );
    }

    // Overlaps that are pushed apart, bounces, motors and steps with nothing wrong in them.
    TEST_CASE( "physics_energy_quiet" ) {
      for( int solver = 0; solver < 2; ++solver ) {
        styx_test_energy.times = 0;
        avbd_scene s( 16 );
        s.o.solver = solver == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const fp64 layer = solver == 0 ? 1 : 0.95;
        for( int i = 0; i < 8; ++i ) { // a leaning tower, under AVBD with overlaps of 5 cm
          s.add(
            geo::make_box(
              vec3( 0.05 * i, layer * ( i + 0.5 ), 0 ), quat::identity(), vec3( 0.5 )
            ),
            500
          );
        }
        body &ball       = s.add( geo::make_sphere( vec3( 5, 8, 0 ), 0.5 ), 1000 );
        ball.restitution = 0.9;
        s.run( 180 );
        CAPTURE( solver, styx_test_energy.had, styx_test_energy.has, styx_test_energy.moved );
        CHECK( styx_test_energy.times == 0 );
      }
    }

    // Long planks that turn fast and hit fixed boxes: they turn far in a step, so what the solvers
    // take of them from its start mustn't give them energy.
    TEST_CASE( "physics_energy_turning_planks" ) {
      for( const int hz : { 20, 60 } ) {
        for( int solver = 0; solver < 2; ++solver ) {
          split_mix::Rng64 rng( 7 );
          fp64             worst = 0;
          uint32           hits  = 0;
          for( int n = 0; n < 200; ++n ) {
            avbd_scene s( 3 );
            s.dt              = 1.0 / hz;
            s.o.solver        = solver == 0 ? solver_soft : solver_avbd;
            s.o.soft.substeps = hz == 20 ? 12 : 4;
            s.w.gravity       = vec3( 0, 0, 0 );
            quat q[2];
            for( quat &turn : q ) {
              const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
              turn = norm( quat( x, y, z, 1.0 ) );
            }
            body &plank =
              s.add( geo::make_box( vec3( 0, 0, 0 ), q[0], vec3( 4, 0.05, 0.1 ) ), 500 );
            const fp64 x = rng.drand( -8, 8 ), y = rng.drand( -8, 8 ), z = rng.drand( -8, 8 );
            plank.angular_velocity = vec3( x, y, z );
            const vec3 at          = rotate( vec3( rng.drand( -4, 4 ), 0, 0 ), q[0] );
            const vec3 way         = cross( plank.angular_velocity, at );
            if( len( way ) < 0.5 ) {
              continue;
            }
            // the box is just ahead of a place on the plank
            s.add( geo::make_box( at + way * ( 1.0 / len( way ) ), q[1], vec3( 0.5 ) ), 0 );
            const fp64 had = physics::helpers::spin_energy( plank, q[0], plank.angular_velocity );
            for( int i = 0; i < 3; ++i ) {
              s.run( 1 );
              const fp64 has =
                0.5 * dot( plank.velocity, plank.velocity ) / plank.inverse_mass +
                physics::helpers::spin_energy( plank, plank.rotation, plank.angular_velocity );
              worst = std::fmax( worst, has / had );
              hits += s.w.contacts.count > 0 ? 1 : 0;
            }
          }
          CAPTURE( hz, solver, worst, hits );
          CHECK( hits > 100 );
          CHECK( worst < 1.1 );
        }
      }
    }
  } // namespace physics_test
} // namespace styx
