#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    constexpr fp64 half_turn = 3.14159265358979323846;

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
        w( make_world( bodies, bodies, memory, contacts.a, contacts.b, contacts.resting ) ),
        state( make_avbd_state( w, memory, kept.a, kept.b, kept.resting ) ) {
        o.solver        = solver_avbd;
        o.sleep.enabled = false;
      }

      body &add( const shape &s, fp64 density ) {
        return *find_body( w, add_body( w, s, density, scratch ) );
      }
      // A chain along x from a still ball at `from`, of 0.8 m long capsules joined every metre by
      // balls, or by hinges about z.
      void add_chain( const vec3 &from, uint32 links, bool hinges = false ) {
        const quat level = quat::rotation_z( 0.5 * half_turn );
        body_id    last  = add_body( w, geo::make_sphere( from, 0.05 ), 0, scratch );
        for( uint32 i = 0; i < links; ++i ) {
          const vec3    at = from + vec3( i + 0.5, 0, 0 );
          const body_id next =
            add_body( w, geo::make_segment( at, level, 0.3, 0.1 ), 1000, scratch );
          if( hinges ) {
            add_hinge( w, last, next, from + vec3( i, 0, 0 ), vec3( 0, 0, 1 ) );
          } else {
            add_ball( w, last, next, from + vec3( i, 0, 0 ) );
          }
          last = next;
        }
      }
      // The largest distance between joined points, and between hinges' axes, m and radians.
      fp64 worst_joint() const {
        fp64 worst = 0;
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( !j.used ) {
            continue;
          }
          const body &a = w.bodies[j.a];
          const body &b = w.bodies[j.b];
          worst         = std::fmax(
            worst, len(
                     a.position + rotate( j.local_a, a.rotation ) - b.position -
                     rotate( j.local_b, b.rotation )
                   )
          );
          if( j.hinge ) {
            worst = std::fmax(
              worst, len( cross( rotate( j.axis_a, a.rotation ), rotate( j.axis_b, b.rotation ) ) )
            );
          }
        }
        return worst;
      }
      // What moves, turns and falls, J.
      fp64 energy() const {
        fp64 total = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          if( b.inverse_mass > 0 ) {
            total += ( 0.5 * dot( b.velocity, b.velocity ) - dot( w.gravity, b.position ) ) /
                     b.inverse_mass;
            total += physics::helpers::turning_energy( b );
          }
        }
        return total;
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
        fp64 total = 0;
        for( uint32 k = 0; k < w.contacts.keys[contact].count; ++k ) {
          total += w.contacts.blows[contact].given[k];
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

    // A taller one with shorter steps comes to rest too. With what a step of 1/60 s corrects taken
    // in each of these, it went on trembling at 29 mm/s.
    TEST_CASE( "physics_avbd_stack_rests_in_short_steps" ) {
      avbd_scene s( 12 );
      s.dt = 1.0 / 240;
      s.add_ground();
      for( uint32 i = 0; i < 10; ++i ) {
        s.add_cube( vec3( 0, i + 0.5, 0 ), 1000 );
      }
      s.run( 960 );
      fp64 speed = 0;
      for( uint32 k = 0; k < 8; ++k ) {
        s.run( 1 );
        for( uint32 i = 1; i < 11; ++i ) {
          speed = std::fmax( speed, len( s.w.bodies[i].velocity ) );
        }
      }
      CHECK( speed < 1e-3 );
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

    // A ball of 15 tonnes hits a loose brick of 450 kg, or a row of five, and what momentum it
    // loses they get. One pass per iteration is too few for it to get down the row: that keeps
    // 66 %, and with the ball's side of the hit stiffer than the brick's it was 18 %.
    TEST_CASE( "physics_avbd_heavy_hit" ) {
      for( int bricks = 1; bricks <= 5; bricks += 4 ) {
        CAPTURE( bricks );
        avbd_scene s( 6 );
        s.w.gravity = vec3( 0, 0, 0 );
        for( int i = 0; i < bricks; ++i ) {
          s.add( geo::make_box( vec3( 0.5 * i, 0, 0 ), quat::identity(), vec3( 0.25 ) ), 3600 );
        }
        body &ball    = s.add( geo::make_sphere( vec3( -2, 0, 0 ), 0.9 ), 5000 );
        ball.velocity = vec3( 10, 0, 0 );
        s.run( 20 );
        fp64 momentum = 0;
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          momentum += s.w.bodies[i].velocity.x / s.w.bodies[i].inverse_mass;
        }
        const fp64 kept = momentum * ball.inverse_mass / 10;
        CHECK( kept > ( bricks == 1 ? 0.98 : 0.93 ) );
        CHECK( kept < 1.02 );
        CHECK( s.w.bodies[bricks - 1].velocity.x > ball.velocity.x );
      }
    }

    // A box of 57 kg is thrown at a block of 16 tonnes on the ground at 70 m/s, off its centre. The
    // iterations are far from done after such a hit and leave forces that are much too large. What
    // the bodies get from them mustn't fling the box away: one in five left faster than it came,
    // some at over 100 km/s. In a long step the box may turn by several radians.
    // Nor may the step of the hit itself move either of them far: the block went up to 6 m.
    TEST_CASE( "physics_avbd_light_fast_hit" ) {
      split_mix::Rng64 rng( 9 );
      int              flung = 0, jumped = 0;
      styx_test_energy.times = 0;
      for( int i = 0; i < 400; ++i ) {
        avbd_scene s( 3 );
        s.dt = i % 2 == 0 ? 1.0 / 60 : 1.0 / 20;
        s.add_ground();
        const body &block = s.add(
          geo::make_box( vec3( 0, 1, 0 ), quat::identity(), vec3( 1 ) ), i % 4 < 2 ? 2000 : 0
        );
        const vec3 to( rng.drand( -0.9, 0.9 ), rng.drand( 0.2, 1.8 ), 1 );
        const vec3 from( rng.drand( -2, 2 ), rng.drand( 0.5, 4 ), rng.drand( 2.5, 4 ) );
        const quat turned = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        body &box    = s.add( geo::make_box( from, turned, vec3( 0.097 ) ), 7800 );
        box.velocity = norm( to - from ) * 70;
        fp64 fastest = 0, furthest = 0;
        for( int k = 0; k < 10; ++k ) {
          const vec3 box_at = box.position, block_at = block.position;
          s.run( 1 );
          furthest = std::fmax( furthest, len( box.position - box_at ) - 70 * s.dt );
          furthest = std::fmax( furthest, len( block.position - block_at ) );
          fastest  = std::fmax( fastest, len( box.velocity ) );
          fastest  = std::fmax( fastest, len( box.angular_velocity ) * box.bound );
        }
        flung += fastest < 80 ? 0 : 1;
        jumped += furthest < 0.5 ? 0 : 1;
      }
      CHECK( flung == 0 );
      CHECK( jumped == 0 );
      CHECK( styx_test_energy.times == 0 ); // and not for the energy cap taking it back
    }

    // The contacts of the same two bodies share what one of them alone would have.
    TEST_CASE( "physics_avbd_contacts_share_stiffness" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 20 );
      const algo::edge   ends[6] = { { 0, 1 }, { 0, 2 }, { 0, 2 }, { 0, 2 }, { 1, 2 }, { 1, 2 } };
      const fp64         want[6] = { 1, 1.0 / 3, 1.0 / 3, 1.0 / 3, 0.5, 0.5 };
      const fp64 *part = physics::helpers::parts_of( { 6, ends, nullptr, nullptr, {} }, scratch );
      for( uint32 i = 0; i < 6; ++i ) {
        CHECK( part[i] == want[i] );
      }
    }

    // Blocks of many parts touch with many contacts. Each with the stiffness of a whole pair threw
    // such a stack apart.
    TEST_CASE( "physics_avbd_stack_of_many_parts" ) {
      for( uint32 lanes = 4; lanes <= 8; lanes += 4 ) {
        avbd_scene s( 12 );
        s.o.avbd.lanes = lanes;
        s.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 20, 1, 20 ) ), 0 );
        geo::shape parts[64];
        for( uint32 i = 0; i < 64; ++i ) {
          const vec3 at( i % 4 * 0.25 - 0.375, i / 4 % 4 * 0.25 - 0.375, i / 16 * 0.25 - 0.375 );
          parts[i] = geo::make_box( at, quat::identity(), vec3( 0.125 ) );
        }
        geo::shape block = geo::make_combined( parts, 64, s.memory, s.scratch );
        for( uint32 i = 0; i < 10; ++i ) {
          block.position = vec3( 0, 0.5 + 1.02 * i, 0 );
          s.add( block, 1000 );
        }
        fp64 most = 0, last = 0;
        for( uint32 i = 0; i < 150; ++i ) {
          s.run( 1 );
          last = 0;
          for( uint32 k = 1; k < s.w.body_count; ++k ) {
            last = std::fmax( last, len( s.w.bodies[k].velocity ) );
          }
          most = std::fmax( most, last );
        }
        CHECK( most < 2.5 );
        CHECK( last < 0.01 );
        CHECK( std::fabs( s.w.bodies[10].position.y - 9.5 ) < 0.01 );
      }
    }

    // Boxes that touch only each other can't change what they have together: a small one pressed on
    // a floating slab, off its middle, and two that hit a third in the air. The slab, 281 times
    // heavier, used to be pushed away with 200 times the momentum that the small one gave it, and
    // of two alike the pair got 1.8 times what it should.
    TEST_CASE( "physics_avbd_floating_keeps_momentum" ) {
      for( uint32 k = 0; k < 8; ++k ) {
        CAPTURE( k );
        avbd_scene s( 4 );
        s.o.avbd.lanes        = k % 2 == 0 ? 4 : 8;
        s.w.gravity           = vec3( 0, 0, 0 );
        const fp64 density[3] = { 2000, 100, 7 };
        if( k / 2 < 3 ) {
          const vec3 slab( 3, 0.5, 3 ), crate( 0.4, 0.2, 0.4 );
          s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), slab ), density[k / 2] );
          s.add( geo::make_box( vec3( -1, 0.7, 0.13 ), quat::identity(), crate ), 1000 );
        } else {
          s.add_cube( vec3( 0, 0, 0 ), 1000 );
          s.add_cube( vec3( 0.3, 1.2, 0 ), 300 ).velocity  = vec3( 0, -5, 1 );
          s.add_cube( vec3( 1.3, 0.1, 0.2 ), 50 ).velocity = vec3( -9, 0, 0 );
        }
        vec3 given( 0, 0, 0 );
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          given = given + s.w.bodies[i].velocity / s.w.bodies[i].inverse_mass;
        }
        fp64 most = len( given );
        for( uint32 n = 0; n < 60; ++n ) {
          body &pressed = s.w.bodies[1];
          pressed.velocity.y -= 10.0 / 60;
          given.y -= 10.0 / 60 / pressed.inverse_mass;
          most = std::fmax( most, len( given ) );
          s.run( 1 );
        }
        vec3 have( 0, 0, 0 );
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          have = have + s.w.bodies[i].velocity / s.w.bodies[i].inverse_mass;
        }
        CHECK( len( have - given ) < 1e-9 * most );
        // The small one is hardly pushed sideways, and stays on the slab.
        if( k / 2 == 0 ) {
          CHECK( std::fabs( s.w.bodies[1].velocity.x ) < 0.02 );
          CHECK( len( s.w.bodies[1].position - s.w.bodies[0].position ) < 1.3 );
        }
      }
    }

    // What something static holds at one end turns as fast as it should when a crate presses on the
    // other: a floating slab 4 to 12 times as heavy as the crate turned 3 to 4 times too fast, and
    // a plank as heavy as it, that tips over an edge, a third too slowly.
    TEST_CASE( "physics_avbd_pressed_lever_turns_right" ) {
      for( uint32 k = 0; k < 6; ++k ) {
        CAPTURE( k );
        fp64 speed[2]; // by AVBD, and by the soft step with many substeps
        for( int soft = 0; soft < 2; ++soft ) {
          avbd_scene s( 4 );
          s.o.avbd.lanes    = k % 2 == 0 ? 4 : 8;
          const bool floats = k / 2 < 2;
          const vec3 crate( 0.4, 0.2, 0.4 );
          if( soft == 1 ) {
            s.o.solver        = solver_soft;
            s.o.soft.substeps = 64;
          }
          if( floats ) {
            s.w.gravity = vec3( 0, 0, 0 );
            const vec3 slab( 3, 0.5, 3 ), foot( 0.2, 0.2, 0.2 );
            s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), slab ), k / 2 == 0 ? 28 : 85 );
            s.add( geo::make_box( vec3( -1, 0.7, 0.13 ), quat::identity(), crate ), 1000 );
            s.add( geo::make_box( vec3( 2.5, -0.7, 0 ), quat::identity(), foot ), 1000 );
            s.add( geo::make_box( vec3( 2.5, -1.9, 0 ), quat::identity(), vec3( 1, 1, 1 ) ), 0 );
          } else {
            const vec3 plank( 3, 0.1, 0.5 ), edge( 0.15, 0.4, 0.5 );
            s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), plank ), 213 );
            s.add( geo::make_box( vec3( 2.5, 0.3, 0 ), quat::identity(), crate ), 1000 );
            s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), edge ), 0 );
          }
          for( uint32 n = 0; n < 40; ++n ) {
            s.w.bodies[1].velocity.y -= floats ? 10.0 / 60 : 0;
            s.run( 1 );
          }
          speed[soft] = s.w.bodies[0].angular_velocity.z;
        }
        CHECK( std::fabs( speed[0] / speed[1] - 1 ) < 0.15 );
      }
    }

    // Such a lever moves the same whether or not something hits the ground far away. In a step with
    // a hit anywhere the forces of a group without one were noted only for the bodies swept before
    // one of them moved, which on threads went by their timing.
    TEST_CASE( "physics_avbd_hit_elsewhere_changes_nothing" ) {
      for( uint32 k = 0; k < 4; ++k ) {
        CAPTURE( k );
        avbd_scene calm( 8 ), other( 8 );
        for( avbd_scene *s : { &calm, &other } ) {
          s->o.avbd.lanes = k % 2 == 0 ? 4 : 8;
          const vec3 plank( 3, 0.1, 0.5 ), edge( 0.15, 0.4, 0.5 ), crate( 0.4, 0.2, 0.4 );
          s->add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), plank ), k < 2 ? 213 : 60 );
          s->add( geo::make_box( vec3( 2.5, 0.3, 0 ), quat::identity(), crate ), 1000 );
          s->add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), edge ), 0 );
          s->add( geo::make_box( vec3( 50, -0.5, 0 ), quat::identity(), vec3( 0.5 ) ), 0 );
          s->add_cube( vec3( 50, 5, 0 ), 1000 );
        }
        uint32 different = 0;
        for( uint32 n = 0; n < 40; ++n ) {
          calm.w.bodies[4].position  = vec3( 50, 5, 0 );
          calm.w.bodies[4].velocity  = vec3( 0, 0, 0 );
          other.w.bodies[4].position = vec3( 50, 0.51, 0 );
          other.w.bodies[4].velocity = vec3( 0, -8, 0 );
          calm.run( 1 );
          other.run( 1 );
          for( uint32 i = 0; i < 2; ++i ) {
            const body &a = calm.w.bodies[i], &b = other.w.bodies[i];
            different += len( a.position - b.position ) + len( a.velocity - b.velocity ) > 0;
          }
        }
        CHECK( different == 0 );
      }
    }

    // A crate thrown at a hanging chain neither pulls its joints apart nor gets energy from them.
    TEST_CASE( "physics_avbd_chain_is_hit" ) {
      avbd_scene s( 8 );
      s.w.gravity = vec3( 0, 0, 0 );
      s.add_chain( vec3( 0, 0, 0 ), 4 );
      body &crate =
        s.add( geo::make_box( vec3( 2.5, 1, 0 ), quat::identity(), vec3( 0.4 ) ), 1000 );
      crate.velocity    = vec3( 0, -10, 0 );
      const fp64 thrown = s.energy();
      fp64       worst  = 0;
      for( int i = 0; i < 30; ++i ) {
        s.run( 1 );
        worst = std::fmax( worst, s.worst_joint() );
      }
      CHECK( worst < 0.05 );
      CHECK( s.energy() < 1.02 * thrown );
      CHECK( len( s.w.bodies[3].velocity ) > 0.5 );
    }

    // A pile of boxes, some joined to the next, that balls hit: nothing is flung away. After a step
    // with a hit the joined ones' forces are added up once more, from none.
    TEST_CASE( "physics_avbd_joined_hit" ) {
      avbd_scene s( 40 );
      s.o.solver  = solver_avbd;
      s.w.gravity = vec3( 0, -10, 0 );
      s.add( geo::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 30, 1, 30 ) ), 0 );
      for( uint32 i = 0; i < 24; ++i ) {
        const vec3 at( i % 4 * 1.05 - 1.6, 0.5 + i / 8 * 1.02, i / 4 % 2 * 1.05 - 0.5 );
        s.add( geo::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000 );
        if( i % 4 == 3 ) {
          add_ball( s.w, id_of_body( s.w, i ), id_of_body( s.w, i + 1 ), at - vec3( 0.525, 0, 0 ) );
        }
      }
      fp64 fastest = 0;
      for( uint32 i = 0; i < 240; ++i ) {
        if( i % 40 == 10 ) {
          const fp64 to                                                     = i / 40 * 0.6 - 1.5;
          s.add( geo::make_sphere( vec3( to, 5, 0 ), 0.3 ), 1000 ).velocity = vec3( to, -5, 1 );
        }
        s.run( 1 );
        for( uint32 j = 0; j < s.w.body_count; ++j ) {
          fastest = std::fmax( fastest, len( s.w.bodies[j].velocity ) );
        }
      }
      CHECK( fastest < 12 );
    }

    // A ball of 7.6 tonnes rolls at 6.5 m/s over a leg that lies on the ground, two limbs of a few
    // kg and a joint: it may drag them along, but not shoot them out. What the iterations leave on
    // a limb pressed between the two is much too large, and gave one in 40 more than 40 m/s, up to
    // 270. A few still get 20 to 35, as the ball climbs them.
    TEST_CASE( "physics_avbd_rolled_over_leg" ) {
      split_mix::Rng64 rng( 5 );
      int              flung = 0;
      for( int i = 0; i < 200; ++i ) {
        avbd_scene s( 4 );
        s.dt = i % 2 == 0 ? 1.0 / 60 : 1.0 / 20;
        s.add_ground();
        const fp64 angle = rng.drand( 0, half_turn );
        const vec3 along( std::cos( angle ), 0, std::sin( angle ) );
        const quat lying =
          norm( quat::rotation( vec3( 0, 1, 0 ), -angle ) ) * quat::rotation_z( 0.5 * half_turn );
        const vec3  knee( rng.drand( -0.3, 0.3 ), 0.06, rng.drand( -0.4, 0.4 ) );
        const body &thigh =
          s.add( geo::make_segment( knee - along * 0.2, lying, 0.15, 0.06 ), 1000 );
        const body &shin =
          s.add( geo::make_segment( knee + along * 0.2, lying, 0.15, 0.05 ), 1000 );
        add_ball( s.w, id_of_body( s.w, 1 ), id_of_body( s.w, 2 ), knee );
        body &ball            = s.add( geo::make_sphere( vec3( -1.6, 0.9, 0 ), 0.9 ), 2500 );
        ball.velocity         = vec3( 6.5, 0, 0 );
        ball.angular_velocity = vec3( 0, 0, -6.5 / 0.9 );
        fp64 fastest          = 0;
        for( fp64 t = 0; t < 1; t += s.dt ) {
          s.run( 1 );
          fastest = std::fmax( fastest, std::fmax( len( thigh.velocity ), len( shin.velocity ) ) );
        }
        flung += fastest < 40 ? 0 : 1;
      }
      CHECK( flung == 0 );
    }

    // Plates that land flat on the ground while they slide, one or a stack, lose the speed that
    // friction can take: its share of what they weigh and of the speed they land with. Forces
    // raised too often in the landing would pass what it needs, fall back to none, and leave the
    // plates their speed.
    TEST_CASE( "physics_avbd_landing" ) {
      for( int plates = 1; plates <= 3; ++plates ) {
        // from four heights over a step's fall: what a step makes of it depends on the way left
        fp64 taken = 0;
        for( int height = 0; height < 4; ++height ) {
          avbd_scene s( 6 );
          s.add_ground();
          for( int i = 0; i < plates; ++i ) {
            const vec3 at( 0, 0.11 + 0.02 * height + 0.2 * i, 0 );
            body      &b = s.add( geo::make_box( at, quat::identity(), vec3( 1, 0.1, 1 ) ), 1000 );
            b.velocity   = vec3( 12, -5, 0 );
          }
          s.run( 20 );
          fp64 speed = 0;
          for( uint32 i = 1; i < s.w.body_count; ++i ) {
            speed += s.w.bodies[i].velocity.x / plates;
          }
          const fp64 friction = std::sqrt( s.w.bodies[0].friction * s.w.bodies[1].friction );
          taken += ( 12 - speed ) / ( friction * ( 5 + 9.81 * 20 / 60.0 ) ) / 4;
        }
        CAPTURE( plates, taken );
        CHECK( std::fabs( taken - 1 ) < 0.18 );
      }
    }

    // Cubes that slide, bounce and tumble down a slope get no more friction than their pushes
    // allow, though the push comes and goes from step to step. Going by the last step's push as
    // well gave them up to 5 % more over the way.
    TEST_CASE( "physics_avbd_tumbling_down" ) {
      const quat tilt = quat::rotation_z( -0.63 );
      const vec3 up = rotate( vec3( 0, 1, 0 ), tilt ), down = rotate( vec3( 1, 0, 0 ), tilt );
      avbd_scene s( 13 );
      s.add( geo::make_box( up * -0.5, tilt, vec3( 60, 0.5, 60 ) ), 0 );
      for( int i = 0; i < 12; ++i ) {
        const quat turn = quat::rotation_z( 0.5 * i ) * quat::rotation_x( 0.7 * i );
        const vec3 at   = up * 0.8 + vec3( 0, 0, 4 * i - 22 );
        s.add( geo::make_box( at, turn, vec3( 0.4 ) ), 2500 ).velocity = down * 3;
      }
      fp64 pushed = 0, held = 0;
      for( int i = 0; i < 180; ++i ) {
        s.run( 1 );
        for( uint32 k = 0; k < s.w.contacts.count; ++k ) {
          const contact_impulse &gave = s.w.contacts.impulses[k];
          for( uint32 q = 0; q < s.w.contacts.keys[k].count; ++q ) {
            pushed += gave.normal[q];
          }
          held += len( gave.friction );
        }
      }
      const fp64 share = held / ( s.w.bodies[1].friction * pushed );
      CHECK( share > 0.9 );
      CHECK( share < 1.005 );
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

    // A cylinder on its side rolls on without rolling resistance, and stops with it. Once the
    // resistance is taken away, the contact gives no torque of it.
    TEST_CASE( "physics_avbd_rolling" ) {
      fp64 speed[2] = {};
      for( uint32 i = 0; i < 2; ++i ) {
        avbd_scene s( 3 );
        s.add_ground();
        s.w.bodies[0].rolling = i * 0.5; // the larger of the two bodies' counts
        const quat side       = quat::rotation_x( 1.5707963267948966 );
        body      &c       = s.add( geo::make_cylinder( vec3( 0, 0.5, 0 ), side, 0.5, 0.5 ), 1000 );
        c.velocity         = vec3( 1, 0, 0 );
        c.angular_velocity = vec3( 0, 0, -2 );
        s.run( 60 );
        speed[i] = c.velocity.x;
        CHECK( ( len( s.w.contacts.impulses[0].rolling ) > 0 ) == ( i == 1 ) );
        s.w.bodies[0].rolling = 0;
        s.run( 1 );
        CHECK( len( s.w.contacts.impulses[0].rolling ) == 0 );
      }
      CHECK( speed[0] > 0.9 );
      // the torque share x mu x N x 0.05, the lever's bound, slows it by torque / ( 1.5 m r )
      CHECK( std::fabs( speed[1] - ( speed[0] - 0.5 * 0.6 * 10 * 0.05 / ( 1.5 * 0.5 ) ) ) < 0.05 );
    }

    // A ball breaks through a loose wall in empty space, six bricks deep. Nothing outside pushes
    // them, so together they keep its momentum. With each body's speed from its own moves alone,
    // the sides of a contact weren't pushed equally and 9 % of it came or went.
    inline void wall_keeps_momentum( int aims ) {
      fp64 off = 0;
      for( int aim = 0; aim < aims; ++aim ) {
        avbd_scene s( 73 );
        s.w.gravity = vec3( 0, 0, 0 );
        for( int i = 0; i < 72; ++i ) {
          const int  y = i / 3 % 4, z = i % 3;
          const vec3 at( 0.5 * ( i / 12 ), 0.5 * y, z + 0.5 * ( y % 2 ) );
          s.add( geo::make_box( at, quat::identity(), vec3( 0.25, 0.25, 0.5 ) ), 1800 );
        }
        const vec3 from( -1.3, 0.45 + 0.2 * aim, 0.9 + 0.15 * aim );
        body      &ball  = s.add( geo::make_sphere( from, 0.9 ), 8000 );
        ball.velocity    = vec3( 12, 0, 0 );
        const fp64 whole = 12 / ball.inverse_mass;
        s.run( 12 );
        vec3 sum( 0, 0, 0 );
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          sum = sum + s.w.bodies[i].velocity / s.w.bodies[i].inverse_mass;
        }
        off += len( sum - vec3( whole, 0, 0 ) ) / whole / aims;
      }
      CHECK( off < 0.04 );
    }
    TEST_CASE( "physics_avbd_wall_keeps_momentum" ) { wall_keeps_momentum( 2 ); }

    // A cube's leading corner hits the ground at a slant. Without restitution it doesn't bounce
    // off, though friction, which trips the cube, lifts that corner too. With the last word in a
    // substep friction made it leave at 0.6 m/s on average in the soft step.
    TEST_CASE( "physics_trips_without_a_bounce" ) {
      for( int solver = 0; solver < 2; ++solver ) {
        fp64 left = 0;
        for( int i = 0; i < 6; ++i ) {
          avbd_scene s( 3 );
          s.o.solver  = solver == 0 ? solver_soft : solver_avbd;
          s.w.gravity = vec3( 0, 0, 0 );
          s.add_ground();
          const fp64 turn = -0.35 - 0.1 * ( i % 3 ), c = 0.4 * std::cos( turn ),
                     d = -0.4 * std::sin( turn );
          const vec3 at( 0, c + d + 0.1, 0 );
          body &cube    = s.add( geo::make_box( at, quat::rotation_z( turn ), vec3( 0.4 ) ), 2500 );
          cube.velocity = vec3( i < 3 ? 2 : 4, -4, 0 );
          for( int k = 0; k < 9 && cube.velocity.y < -3.9; ++k ) {
            s.run( 1 );
          }
          s.run( 1 );
          left += ( cube.velocity.y + cube.angular_velocity.z * ( c - d ) ) / 6;
        }
        CAPTURE( solver, left );
        CHECK( std::fabs( left ) < 0.2 );
      }
    }

    // Cubes that spin fast land on a floor without friction and bounce all the way. Such a bounce
    // keeps the energy, also when the body turns 19 degrees in the step.
    TEST_CASE( "physics_avbd_spinning_bounce_keeps_energy" ) {
      xor_shift::Rng32 rng( 3 );
      uint32           hits = 0, gained = 0;
      fp64             total = 0;
      for( uint32 k = 0; k < 60; ++k ) {
        avbd_scene s( 2 );
        s.w.gravity = vec3( 0, 0, 0 );
        s.add_ground();
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const vec3 at( 0, 1.2 + rng.drand( 0, 1 ), 0 );
        body &cube    = s.add( geo::make_box( at, norm( quat( x, y, z, 1 ) ), vec3( 0.5 ) ), 1000 );
        cube.velocity = vec3( 0, rng.drand( -8, -4 ), 0 );
        cube.angular_velocity  = norm( vec3( y, z, x ) ) * 20;
        cube.restitution       = 1;
        cube.friction          = 0;
        s.w.bodies[0].friction = 0;
        const fp64 before      = s.energy();
        s.run( 40 );
        const fp64 kept = s.energy() / before;
        hits += cube.velocity.y > 0 ? 1 : 0;
        gained += kept > 1.1 ? 1 : 0;
        total += kept;
      }
      CHECK( hits == 60 );
      CHECK( gained == 0 );
      CHECK( std::fabs( total / 60 - 1 ) < 0.03 );
    }

    // The threshold is the world's: a ball that lands at 3 m/s bounces only when it is lower.
    TEST_CASE( "physics_restitution_threshold" ) {
      for( int solver = 0; solver < 2; ++solver ) {
        for( int i = 0; i < 2; ++i ) {
          avbd_scene s( 3 );
          s.o.solver                = solver == 0 ? solver_soft : solver_avbd;
          s.w.restitution_threshold = i == 0 ? 1 : 4;
          s.add_ground();
          body &ball       = s.add( geo::make_sphere( vec3( 0, 0.52, 0 ), 0.5 ), 1000 );
          ball.restitution = 0.5;
          ball.velocity    = vec3( 0, -3, 0 );
          s.run( 3 );
          CAPTURE( solver, i, ball.velocity.y );
          CHECK( ( ball.velocity.y > 1 ) == ( i == 0 ) );
        }
      }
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
        const vec3 at = low.position;
        REQUIRE( s.w.resting.held > 0 );
        const fp64 held = s.w.resting.items[0].contact.impulse.normal[0];
        CHECK( held > 0 );
        s.run( 10 );
        CHECK( len( low.position - at ) == 0 );
        CHECK( s.w.resting.items[0].contact.impulse.normal[0] == held );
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

    // The arrays by slot are set only for the bodies that a step looks at. With stacks and chains
    // that sleep between those that move, what scratch held before doesn't matter.
    TEST_CASE( "physics_steps_set_what_they_read_beside_sleepers" ) {
      constexpr uint32 places = 9, room = 9 * places + 1;
      for( const solver_kind solver : { solver_avbd, solver_soft } ) {
        vec3 ended[2][room];
        for( uint32 run = 0; run < 2; ++run ) {
          avbd_scene s( room );
          s.add_ground();
          for( uint32 i = 0; i < places; ++i ) {
            const vec3 at( 6.0 * i, 0.5, 0 );
            for( uint32 k = 0; k < 3; ++k ) {
              s.add_cube( at + vec3( 0, k, 0 ), k == 1 ? 1000 : 100 );
            }
            s.add_chain( at + vec3( 0.2, 3.5, 0 ), 5, i % 2 == 0 );
          }
          s.o.solver                = solver;
          s.o.sleep.enabled         = true;
          const sleep_options usual = s.o.sleep;
          s.o.sleep.time            = 0; // all at once
          s.o.sleep.speed           = 1e9;
          s.run( 1 );
          s.o.sleep    = usual;
          uint32 sleep = 0;
          for( uint32 i = 0; i < s.w.body_count; ++i ) {
            sleep += s.w.bodies[i].asleep ? 1 : 0;
          }
          REQUIRE( sleep == 8 * places );
          for( uint32 i = 1; i < places; i += 3 ) {
            const uint32 first = 1 + 9 * i;
            wake( s.w, id_of_body( s.w, first + 2 ) );
            wake( s.w, id_of_body( s.w, first + 4 ) );
            s.w.bodies[first + 2].velocity = vec3( 2, 0, 0 );
          }
          const usize mark = s.scratch.pos(), bytes = 1 << 20;
          for( uint32 i = 0; i < 90; ++i ) {
            std::memset( s.scratch.push_bytes( bytes, 16 ), run == 0 ? 0 : 0xCD, bytes );
            s.scratch.pop( s.scratch.pos() - mark );
            s.run( 1 );
          }
          for( uint32 i = 0; i < s.w.body_count; ++i ) {
            ended[run][i] = s.w.bodies[i].position;
          }
          CHECK( s.w.bodies[1].asleep );
          CHECK_FALSE( s.w.bodies[1 + 9 + 4].asleep );
        }
        uint32 differ = 0;
        for( uint32 i = 0; i < room; ++i ) {
          differ += len( ended[0][i] - ended[1][i] ) == 0 ? 0 : 1;
        }
        CHECK( differ == 0 );
      }
    }

    TEST_CASE( "physics_avbd_pendulum" ) {
      avbd_scene s( 2 );
      s.add_chain( vec3( 0, 5, 0 ), 1 );
      const body &b     = s.w.bodies[1];
      const fp64  mass  = 1 / b.inverse_mass;
      const fp64  about = b.inertia_local( 0, 0 ) + 0.25 * mass; // about the joint
      fp64        angle = 0, speed = 0, off = 0;                 // from level, in fine steps
      for( uint32 i = 0; i < 120; ++i ) {
        s.run( 1 );
        for( uint32 k = 0; k < 1000; ++k ) {
          speed += std::cos( angle ) * 0.5 * mass * 10 / about * s.dt / 1000;
          angle += speed * s.dt / 1000;
        }
        const vec3 at = vec3( 0, 5, 0 ) + vec3( std::cos( angle ), -std::sin( angle ), 0 ) * 0.5;
        off           = std::fmax( off, len( b.position - at ) );
      }
      CHECK( off < 0.03 );
      CHECK( s.worst_joint() < 1e-3 );
    }

    TEST_CASE( "physics_avbd_chain_keeps_energy" ) {
      for( uint32 hinges = 0; hinges < 2; ++hinges ) {
        avbd_scene s( 8 );
        s.add_chain( vec3( 0, 10, 0 ), 6, hinges > 0 );
        const fp64 before = s.energy();
        fp64       worst = 0, least = before, most = before;
        for( uint32 i = 0; i < 180; ++i ) {
          s.run( 1 );
          worst = std::fmax( worst, s.worst_joint() );
          least = std::fmin( least, s.energy() );
          most  = std::fmax( most, s.energy() );
        }
        CHECK( worst < 0.02 );
        CHECK( most < before * 1.002 );
        CHECK( least > before * 0.98 );
      }
    }

    // A swinging chain picks up a heavy ball that was at rest. The jerk takes energy, as in steps
    // of 1/15360 s, and must not be given back as what the steps lose is.
    TEST_CASE( "physics_avbd_chain_picks_up_ball" ) {
      avbd_scene s( 9 );
      s.add_chain( vec3( 0, 10, 0 ), 6 );
      s.run( 60 );
      const body    end   = s.w.bodies[6];
      const vec3    at    = end.position - rotate( s.w.joints[5].local_b, end.rotation );
      const body_id last  = { 6, end.generation };
      const shape   ball  = geo::make_sphere( at - vec3( 0, 0.5, 0 ), 0.3 );
      const body_id held  = add_body( s.w, ball, 10000, s.scratch );
      s.w.bodies[6].group = s.w.bodies[held.slot].group = 1; // they don't touch
      add_ball( s.w, last, held, at );
      const fp64 before = s.energy();
      fp64       moving = 0;
      for( uint32 i = 1; i < 7; ++i ) {
        const body &b = s.w.bodies[i];
        moving += 0.5 * dot( b.velocity, b.velocity ) / b.inverse_mass;
        moving += physics::helpers::turning_energy( b );
      }
      s.run( 1 );
      CHECK( before - s.energy() > 0.25 * moving );
      // and from there it swings on without loss
      const fp64 after = s.energy();
      s.run( 120 );
      CHECK( std::fabs( s.energy() - after ) < 0.001 * moving );
    }

    // Links that spin about their own length keep that speed while the chain swings, as nothing
    // twists them: the energy that the swing gets back is not theirs.
    TEST_CASE( "physics_avbd_chain_links_keep_twist" ) {
      avbd_scene s( 8 );
      s.add_chain( vec3( 0, 10, 0 ), 6 );
      for( uint32 i = 1; i < 7; ++i ) {
        s.w.bodies[i].angular_velocity = vec3( i % 2 == 0 ? 5 : -10, 0, 0 );
      }
      const fp64 before = s.energy();
      s.run( 600 );
      for( uint32 i = 1; i < 7; ++i ) {
        const body &b     = s.w.bodies[i];
        const fp64  twist = dot( b.angular_velocity, rotate( vec3( 0, 1, 0 ), b.rotation ) );
        CHECK( std::fabs( twist ) == Approx( i % 2 == 0 ? 5 : 10 ).epsilon( 0.1 ) );
      }
      CHECK( s.energy() == Approx( before ).epsilon( 0.02 ) );
    }

    // The bodies that most of a step goes over: those on a contact or a joint, and no others.
    TEST_CASE( "physics_avbd_touched_slots" ) {
      namespace help = physics::helpers;
      avbd_scene s( 40 );
      s.add_ground();
      for( uint32 i = 0; i < 20; ++i ) { // every third on the ground, the others in the air
        const vec3 at( 3.0 * i - 30, i % 3 == 0 ? 0.49 : 50, 0 );
        s.add( geo::make_box( at, quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000 );
      }
      s.add_chain( vec3( 0, 20, 0 ), 2 );
      world &w = s.w;
      find_contacts( w, find_pairs( w, 0.02, 0, s.scratch ), s.o.contacts, 0, s.scratch );
      help::list_touched( w, s.scratch );
      const col::slice<const uint32> touched = help::touched_slots( w, s.scratch );
      usize                          at      = 0;
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const bool in_air = i >= 1 && i <= 20 && ( i - 1 ) % 3 != 0;
        if( !in_air ) {
          REQUIRE( at < touched.count );
          CHECK( touched[at++] == i );
        }
      }
      CHECK( at == touched.count );
    }

    // A chain on the ground, its ends joined: trees that touch things, and loops.
    TEST_CASE( "physics_avbd_ring_rests" ) {
      for( uint32 hinges = 0; hinges < 2; ++hinges ) {
        avbd_scene s( 8 );
        s.add_ground();
        body_id ids[6];
        for( uint32 i = 0; i < 6; ++i ) {
          const fp64 turn = i * half_turn / 3;
          const quat q    = quat::rotation_y( -turn );
          ids[i]          = add_body(
            s.w, geo::make_box( rotate( vec3( 0, 0.3, 1.5 ), q ), q, vec3( 0.7, 0.25, 0.25 ) ),
            1000, s.scratch
          );
        }
        for( uint32 i = 0; i < 6; ++i ) {
          const quat q  = quat::rotation_y( -( i + 0.5 ) * half_turn / 3 );
          const vec3 at = rotate( vec3( 0, 0.3, 1.7 ), q );
          if( hinges > 0 ) {
            add_hinge( s.w, ids[i], ids[( i + 1 ) % 6], at, vec3( 0, 1, 0 ) );
          } else {
            add_ball( s.w, ids[i], ids[( i + 1 ) % 6], at );
          }
        }
        s.run( 120 );
        fp64 off = 0, speed = 0;
        for( uint32 i = 1; i < 7; ++i ) {
          off   = std::fmax( off, std::fabs( s.w.bodies[i].position.y - 0.25 ) );
          speed = std::fmax( speed, len( s.w.bodies[i].velocity ) );
        }
        CHECK( off < 0.005 );
        CHECK( speed < 0.01 );
        CHECK( s.worst_joint() < 1e-3 );
      }
    }

    TEST_CASE( "physics_avbd_hinge_limit" ) {
      avbd_scene s( 2 );
      s.add_chain( vec3( 0, 5, 0 ), 1, true );
      joint &j = s.w.joints[0];
      j.limit  = true;
      j.lower  = -0.5;
      j.upper  = 1;
      // it stops there without a bounce
      fp64 least = 0, back = 0;
      for( uint32 k = 0; k < 180; ++k ) {
        s.run( 1 );
        const fp64 angle = hinge_angle( s.w, j );
        least            = std::fmin( least, angle );
        back             = least < -0.49 ? std::fmax( back, angle - least ) : 0;
      }
      CHECK( back < 0.01 );
      // it hangs from the lower limit, which gives the weight's torque
      const fp64 weight = 10 / s.w.bodies[1].inverse_mass;
      CHECK( std::fabs( hinge_angle( s.w, j ) + 0.5 ) < 0.005 );
      CHECK( std::fabs( j.impulse.limit / s.dt / ( weight * 0.5 * std::cos( 0.5 ) ) + 1 ) < 0.02 );
      CHECK( std::fabs( j.impulse.force.y / s.dt ) > weight * 0.98 );
      CHECK( std::fabs( j.impulse.force.y / s.dt ) < weight * 1.02 );
    }

    // Three bars in a row that tumble with nothing around them, their hinges held at the limits.
    // Resting on a limit takes no energy. As implicit Euler steps this kept 0.4 of it.
    TEST_CASE( "physics_avbd_held_limits_keep_energy" ) {
      avbd_scene s( 3 );
      s.w.gravity = vec3( 0, 0, 0 );
      for( uint32 i = 0; i < 3; ++i ) {
        body &b = s.add(
          geo::make_box( vec3( i - 1.0, 0, 0 ), quat::identity(), vec3( 0.45, 0.1, 0.15 ) ), 1000
        );
        b.velocity         = vec3( 0, 6 * ( i - 1.0 ), 0 );
        b.angular_velocity = vec3( 0, 0, 6 );
      }
      for( uint32 i = 0; i < 2; ++i ) {
        const joint_id id = add_hinge(
          s.w, id_of_body( s.w, i ), id_of_body( s.w, i + 1 ), vec3( i - 0.5, 0, 0 ),
          vec3( 0, 0, 1 )
        );
        joint &j = s.w.joints[id.slot];
        j.limit  = true;
        j.lower  = i == 0 ? 0 : -2;
        j.upper  = i == 0 ? 2 : 0;
      }
      s.run( 2 );
      const fp64 before = s.energy();
      s.run( 120 );
      CHECK( s.energy() > before * 0.8 );
      CHECK( s.energy() < before * 1.001 );
      CHECK( s.worst_joint() < 2e-3 );
    }

    // Two joined balls land. They stop, or bounce by their restitution, and what the contacts
    // report is what stopped them. BDF2 alone would send them up again at half the speed.
    TEST_CASE( "physics_avbd_joined_landing" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        avbd_scene s( 3 );
        s.add_ground();
        for( uint32 k = 0; k < 2; ++k ) {
          body &ball       = s.add( geo::make_sphere( vec3( k * 1.0, 0.62, 0 ), 0.5 ), 1000 );
          ball.velocity    = vec3( 0, -4, 0 );
          ball.restitution = i * 0.5;
          ball.group       = 1;
        }
        add_ball( s.w, id_of_body( s.w, 1 ), id_of_body( s.w, 2 ), vec3( 0.5, 0.62, 0 ) );
        const fp64 mass  = 1 / s.w.bodies[1].inverse_mass;
        fp64       given = 0, up = 0;
        for( uint32 k = 0; k < 6; ++k ) {
          s.run( 1 );
          up = std::fmax( up, s.w.bodies[1].velocity.y );
          for( uint32 c = 0; c < s.w.contacts.count; ++c ) {
            given += s.w.contacts.blows[c].given[0];
          }
        }
        CAPTURE( i, up, given / mass );
        const fp64 change = s.w.bodies[1].velocity.y + 4 + 6 * 10 * s.dt;
        // it goes as high as half the speed that it reaches the ground with takes it
        const fp64 y = s.w.bodies[1].position.y - 0.5, v = s.w.bodies[1].velocity.y;
        CHECK( ( i == 0 ? up < 0.05 : std::fabs( ( y + v * v / 20 ) / 0.23 - 1 ) < 0.05 ) );
        CHECK( std::fabs( given / ( 2 * mass * change ) - 1 ) < 0.05 );
        CHECK( s.worst_joint() < 1e-3 );
      }
    }

    TEST_CASE( "physics_avbd_spring" ) {
      avbd_scene s( 2 );
      s.add( geo::make_sphere( vec3( 0, 5, 0 ), 0.2 ), 0 );
      body &ball = s.add( geo::make_sphere( vec3( 0, 5, 0 ), 0.2 ), 1000 );
      add_spring( s.w, id_of_body( s.w, 0 ), id_of_body( s.w, 1 ), vec3( 0, 5, 0 ), 2, 1 );
      s.run( 180 );
      const fp64 omega = 4 * half_turn;
      CHECK( std::fabs( ball.position.y - ( 5 - 10 / ( omega * omega ) ) ) < 1e-3 );
      CHECK( len( ball.velocity ) < 1e-3 );
    }

    // What the caller adds to a velocity comes out as it is, also where a spring keeps the bodies
    // from going as a free chain.
    TEST_CASE( "physics_avbd_push" ) {
      for( uint32 kind = 0; kind < 4; ++kind ) {
        avbd_scene    s( 2 );
        const body_id a =
          add_body( s.w, geo::make_sphere( vec3( 0, 0, 0 ), 0.4 ), 1000, s.scratch );
        const body_id b =
          add_body( s.w, geo::make_sphere( vec3( 1, 0, 0 ), 0.4 ), 1000, s.scratch );
        s.w.gravity = vec3( 0, 0, 0 );
        if( kind < 2 ) {
          add_ball( s.w, a, b, vec3( 0.5, 0, 0 ) );
        } else {
          add_spring( s.w, a, b, vec3( 0.5, 0, 0 ), 5, 0.7 );
        }
        s.run( 5 );
        const uint32 pushes = kind % 2 == 0 ? 1 : 30;
        for( uint32 i = 0; i < pushes; ++i ) {
          for( uint32 k = 0; k < 2; ++k ) {
            s.w.bodies[k].velocity = s.w.bodies[k].velocity + vec3( 1.0 / pushes, 0, 0 );
          }
          s.run( 1 );
        }
        CHECK( std::fabs( s.w.bodies[0].velocity.x - 1 ) < 1e-9 );
        s.run( 30 );
        CHECK( std::fabs( s.w.bodies[1].velocity.x - 1 ) < 1e-9 );
        // nor does a change of the step's length throw them
        const fp64 from = s.w.bodies[1].position.x;
        s.dt            = 1.0 / 120;
        s.run( 12 );
        CHECK( std::fabs( s.w.bodies[1].position.x - from - 0.1 ) < 1e-9 );
      }
    }

    // A hanging chain stays as it hangs while the solvers take turns, and with one iteration.
    TEST_CASE( "physics_avbd_joints_taken_over" ) {
      avbd_scene s( 5 );
      s.add_chain( vec3( 0, 9, 0 ), 4 );
      s.w.gravity = vec3( 10, 0, 0 ); // along it
      s.run( 60 );
      const fp64 pull  = 4 * 10 / s.w.bodies[1].inverse_mass;
      fp64       moved = 0, worst = 0;
      for( uint32 i = 0; i < 90; ++i ) {
        s.o.solver          = ( i / 15 ) % 2 == 0 ? solver_soft : solver_avbd;
        s.o.avbd.iterations = i < 60 ? 6 : 1;
        s.run( 1 );
        moved = std::fmax( moved, len( s.w.bodies[4].position - vec3( 3.5, 9, 0 ) ) );
        if( s.o.solver == solver_avbd ) {
          worst = std::fmax(
            worst, std::fabs( std::fabs( s.w.joints[0].impulse.force.x ) / s.dt / pull - 1 )
          );
        }
      }
      CHECK( moved < 0.01 );
      CHECK( worst < 0.15 );
    }

    // A chain whose joints have limits swings as fast when it is hit after the soft step had it as
    // after AVBD had: limits taken over don't brake what they let through.
    TEST_CASE( "physics_avbd_limits_taken_over" ) {
      fp64 fastest[2] = { 0, 0 };
      for( uint32 k = 0; k < 2; ++k ) {
        avbd_scene s( 5 );
        s.add_chain( vec3( 0, 9, 0 ), 4, true );
        for( uint32 i = 0; i < s.w.joint_count; ++i ) {
          s.w.joints[i].limit = true;
          s.w.joints[i].lower = -0.3;
          s.w.joints[i].upper = 0.3;
        }
        s.w.gravity = vec3( 10, 0, 0 ); // along it
        s.run( 30 );
        s.o.solver = k == 0 ? solver_avbd : solver_soft;
        s.run( 1 );
        s.o.solver             = solver_avbd;
        s.w.bodies[4].velocity = vec3( 0, 20, 0 );
        for( uint32 i = 0; i < 30; ++i ) {
          s.run( 1 );
          fastest[k] = std::fmax( fastest[k], len( s.w.bodies[4].velocity ) );
        }
      }
      CHECK( std::fabs( fastest[1] / fastest[0] - 1 ) < 0.1 );
    }

    TEST_CASE( "physics_avbd_joint_slot_reused" ) {
      avbd_scene s( 3 );
      s.add_chain( vec3( 0, 9, 0 ), 1 );
      s.run( 60 );
      const fp64 held = len( s.w.joints[0].impulse.force );
      CHECK( held > 0 );
      CHECK( remove_joint( s.w, joint_id{ 0, s.w.joints[0].generation } ) );
      s.run( 1 );
      const fp64 fall = s.w.bodies[1].velocity.y;
      s.run( 1 );
      // nothing holds it any more
      CHECK( std::fabs( s.w.bodies[1].velocity.y - fall + 10 * s.dt ) < 1e-12 );
      const uint32 before    = s.state.joints[0].generation;
      s.w.bodies[1].velocity = vec3( 0, 0, 0 );
      s.w.gravity            = vec3( 0, 0, 0 );
      add_ball( s.w, id_of_body( s.w, 0 ), id_of_body( s.w, 1 ), s.w.bodies[1].position );
      s.w.bodies[1].angular_velocity = vec3( 0, 0, 0 );
      s.run( 1 );
      // the new one starts with no force of the old one's
      CHECK( s.state.joints[0].generation != before );
      CHECK( len( s.w.joints[0].impulse.force ) < 1e-6 * held );
    }

    // How far x is from what it should be, beside its own size and `unit`.
    inline fp64 off_by( fp64 x, fp64 want, fp64 unit = 1 ) {
      return std::fabs( x - want ) / ( std::fabs( want ) + unit );
    }

    template <class V> fp64 off_by( const V &v, uint32 i, const vec3 &want ) {
      using batch::wide::lane;
      return std::fmax(
        std::fmax( off_by( lane( v.x, i ), want.x ), off_by( lane( v.y, i ), want.y ) ),
        off_by( lane( v.z, i ), want.z )
      );
    }

    // Bodies in lanes have their pairs' rows built several at a time, and others one by one. Both
    // must come to the same, seen from either body.
    TEST_CASE( "physics_avbd_rows_in_lanes" ) {
      namespace help = physics::helpers;
      using F        = help::f64x4;
      using batch::wide::lane;
      using batch::wide::set_lane;
      avbd_scene       s( 41 );
      split_mix::Rng64 rng( 5 );
      s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
      for( uint32 i = 0; i < 40; ++i ) {
        const vec3 at( i % 3 * 0.9, 0.6 + 1.1 * ( i / 9 ), i / 3 % 3 * 0.9 );
        body      &b = s.add(
          i % 3 == 0 ? geo::make_sphere( at, 0.5 ) :
                       geo::make_box( at, quat::rotation_y( 0.1 * i ), vec3( 0.4 ) ),
          i % 5 == 0 ? 5000 : 500
        );
        b.rolling          = i % 2 == 0 ? 0.3 : 0;
        b.friction         = rng.drand( 0.2, 1 );
        b.angular_velocity = vec3( rng.drand( -3, 3 ), rng.drand( -3, 3 ), rng.drand( -3, 3 ) );
      }
      fp64   worst = 0;
      uint32 seen = 0, hit = 0;
      for( uint32 step = 0; step < 60; ++step ) {
        s.run( 1 );
        const world       &w     = s.w;
        const uint32       count = w.contacts.count;
        const usize        mark  = s.scratch.pos();
        mem::arena_ref     room  = s.scratch;
        const avbd_options o     = s.o.avbd;
        algo::edge        *ends  = room.push_array<algo::edge>( count );
        uint32            *self  = room.push_array<uint32>( count );
        help::avbd_start   start;
        start.position = room.push_array<vec3>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          start.position[i] = w.bodies[i].position;
        }
        for( uint32 i = 0; i < count; ++i ) {
          const contact_key &c = w.contacts.keys[i];
          ends[i] =
            c.count > 0 ? algo::edge{ c.a, c.b } : algo::edge{ algo::no_group, algo::no_group };
          self[i] = i;
        }
        const algo::key_groups by_body = algo::edges_by_node( { ends, count }, w.body_count, room );
        help::step_rows        rows    = {};
        rows.pairs                     = { count, ends, self, nullptr, by_body };
        help::row_source from          = {};
        from.w                         = &w;
        from.o                         = &o;
        from.h                         = s.dt;
        from.start                     = &start;
        from.rows                      = &rows;
        from.memory                    = s.state.contacts.items;
        from.loads                     = help::add_loads(
          w, help::touched_slots( w, room ), rows.pairs, nullptr, from.memory, o.tuning, room
        );
        from.part   = help::parts_of( rows.pairs, room );
        from.spares = help::make_spares( room );
        from.marks  = room.push_array<uint8>( count + 1 );
        for( uint32 first = 0; first + F::width <= count; ++first ) {
          // the contacts from `first`, every other lane seen from B
          help::wide_pair<F>      p;
          help::wide_push<F>      push[geometric::manifold_point_room];
          help::wide_push_rest<F> push_rest[geometric::manifold_point_room];
          help::wide_taken<F>     of;
          const body             *bodies[2][F::width];
          const vec3             *at[2][F::width];
          p.push      = push;
          p.push_rest = push_rest;
          p.count     = 0;
          for( uint32 i = 0; i < F::width; ++i ) {
            const contact_key     &c      = w.contacts.keys[first + i];
            const uint32           side   = ( first + i ) % 2;
            const uint32           own    = side == 0 ? c.a : c.b;
            const uint32           other  = side == 0 ? c.b : c.a;
            const help::pair_share mine   = help::share_of( from, own, other, first + i );
            const help::pair_share theirs = help::share_of( from, other, own, first + i );
            of.normal[i]                  = &w.contacts.manifolds[first + i].normal;
            of.points[i]                  = w.contacts.manifolds[first + i].points;
            of.memory[i]                  = &from.memory[first + i];
            of.count[i]                   = c.count;
            p.count                       = c.count > p.count ? c.count : p.count;
            set_lane( p.side, i, side );
            set_lane( of.calm_own, i, mine.calm );
            set_lane( of.calm_other, i, theirs.calm );
            set_lane( of.hit_own, i, mine.hit );
            set_lane( of.hit_other, i, theirs.hit );
            set_lane( of.per_step, i, 1 / ( s.dt * s.dt ) );
            bodies[0][i] = &w.bodies[own];
            bodies[1][i] = &w.bodies[other];
            at[0][i]     = &start.position[own];
            at[1][i]     = &start.position[other];
          }
          const uint32 hits = help::set_rows(
            p, of, help::take_end<F>( bodies[0], at[0] ), help::take_end<F>( bodies[1], at[1] ),
            from
          );
          for( uint32 i = 0; i < F::width; ++i ) {
            const uint32 contact = first + i;
            if( of.count[i] == 0 ) {
              continue;
            }
            help::avbd_contact c;
            help::set_contact( c, w, of.points[i], start, *of.memory[i], contact, o );
            help::share_stiffness( c, from, contact );
            const int  b       = int( contact % 2 );
            const fp64 sign    = b == 0 ? 1 : -1;
            const fp64 ramp[2] = { o.tuning.ramp, o.tuning.ramp * o.tuning.friction_ramp };
            const fp64 slid    = 1 - o.tuning.slip_left;
            const help::avbd_line *one[5] =
              { &c.drag[0], &c.drag[1], &c.twist, &c.roll[0], &c.roll[1] };
            const help::wide_line<F> *lanes[5] =
              { &p.drag[0], &p.drag[1], &p.twist, &p.roll[0], &p.roll[1] };
            const help::wide_line_rest<F> *rests[5] =
              { &p.drag_rest[0], &p.drag_rest[1], &p.twist_rest, &p.roll_rest[0], &p.roll_rest[1] };
            for( uint32 k = 0; k < 5 + c.count; ++k ) {
              const help::avbd_line         &want = k < 5 ? *one[k] : c.point[k - 5].push;
              const help::wide_line<F>      &got  = k < 5 ? *lanes[k] : push[k - 5].line;
              const help::wide_line_rest<F> &rest = k < 5 ? *rests[k] : push_rest[k - 5].line;
              const fp64 share = k < 5 ? slid : want.c0 < 0 ? 1 - o.tuning.overlap_left : 1;
              worst = std::fmax( worst, off_by( lane( got.start, i ), want.c0 * share ) );
              worst = std::fmax( worst, off_by( lane( got.lambda, i ), want.lambda ) );
              worst = std::fmax( worst, off_by( lane( got.own, i ), want.penalty[b] ) );
              worst = std::fmax( worst, off_by( lane( rest.other, i ), want.penalty[1 - b] ) );
              const fp64 by = ramp[k < 3 ? 1 : 0];
              worst = std::fmax( worst, off_by( lane( rest.soft_own, i ) * by, want.ramp[b] ) );
              worst =
                std::fmax( worst, off_by( lane( rest.soft_other, i ) * by, want.ramp[1 - b] ) );
              worst = std::fmax(
                worst, off_by( lane( rest.soft_own, i ) * o.tuning.most, want.most[b] )
              );
            }
            for( uint32 k = 0; k < c.count; ++k ) {
              worst = std::fmax( worst, off_by( push[k].turn_own, i, c.point[k].turn[b] ) );
              worst = std::fmax( worst, off_by( push[k].turn_other, i, c.point[k].turn[1 - b] ) );
              worst = std::fmax( worst, off_by( lane( push_rest[k].last, i ), c.point[k].last ) );
              worst = std::fmax( worst, off_by( lane( push_rest[k].lever, i ), c.point[k].lever ) );
            }
            for( int x = 0; x < 2; ++x ) {
              worst = std::fmax( worst, off_by( p.tangent[x], i, c.tangent[x] * sign ) );
              worst = std::fmax( worst, off_by( p.slide_own[x], i, c.slide[x][b] ) );
              worst = std::fmax( worst, off_by( p.slide_other[x], i, c.slide[x][1 - b] ) );
            }
            worst                   = std::fmax( worst, off_by( lane( p.bound_t, i ), c.bound_t ) );
            worst                   = std::fmax( worst, off_by( lane( p.bound_w, i ), c.bound_w ) );
            worst                   = std::fmax( worst, off_by( lane( p.bound_r, i ), c.bound_r ) );
            const uint32 hits_alone = from.marks[contact] & help::mark_hit ? 1 : 0;
            worst = std::fmax( worst, hits_alone != ( hits >> i & 1 ) ? 1.0 : 0.0 );
            hit += hits_alone;
            ++seen;
          }
        }
        s.scratch.pop( s.scratch.pos() - mark );
      }
      CHECK( seen > 1000 );
      CHECK( hit > 10 );
      CHECK( worst < 1e-8 );
    }

    // Jointed bodies in the ground are pushed out of it with their joints held, in one pass (and
    // one to see it) also where a light chain holds a heavy ball, or where two joints hold each
    // pair. A ring takes many.
    TEST_CASE( "physics_avbd_machines_pushed_apart" ) {
      namespace help = physics::helpers;
      for( uint32 kind = 0; kind < 4; ++kind ) {
        avbd_scene s( 20 );
        s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
        const vec3 from( 0, 0.08, 0 ); // the chain's radius is 0.1
        if( kind < 2 ) {
          s.add_chain( from, 8, kind == 1 );
          const body_id last = id_of_body( s.w, s.w.body_count - 1 );
          const body_id ball =
            add_body( s.w, geo::make_sphere( vec3( 8.5, 0.48, 0 ), 0.5 ), 2000, s.scratch );
          add_ball( s.w, last, ball, vec3( 8, 0.08, 0 ) );
        } else {
          // planks with a joint at each side, or four of them in a ring
          body_id      first = {}, last = {};
          const uint32 count = kind == 2 ? 8 : 4;
          for( uint32 i = 0; i < count; ++i ) {
            const fp64 turn = kind == 2 ? 0 : 0.5 * half_turn * i;
            const quat q    = quat::rotation_y( turn );
            const vec3 at =
              kind == 2 ? vec3( i + 0.5, 0.08, 0 ) : rotate( vec3( 0, 0, 0.5 ), q ) + from;
            const body_id next =
              add_body( s.w, geo::make_box( at, q, vec3( 0.4, 0.1, 0.05 ) ), 500, s.scratch );
            if( i > 0 && kind == 2 ) {
              add_ball( s.w, last, next, vec3( i, 0.08, 0.04 ) );
              add_ball( s.w, last, next, vec3( i, 0.08, -0.04 ) );
            } else if( i > 0 ) {
              const quat half = quat::rotation_y( turn - 0.25 * half_turn );
              add_ball( s.w, last, next, rotate( vec3( 0, 0, 0.7 ), half ) + from );
            }
            first = i == 0 ? next : first;
            last  = next;
          }
          if( kind == 3 ) {
            const quat half = quat::rotation_y( -0.25 * half_turn );
            add_ball( s.w, last, first, rotate( vec3( 0, 0, 0.7 ), half ) + from );
          }
        }
        world                      &w     = s.w;
        const col::slice<body_pair> pairs = find_pairs( w, 0.02, 0, s.scratch );
        find_contacts( w, pairs, s.o.contacts, 0, s.scratch );
        help::list_touched( w, s.scratch ); // the still bodies too, as a step does
        const usize        count = w.contacts.count;
        mem::arena_ref     room  = s.scratch;
        avbd_options       o     = s.o.avbd;
        help::moved_points points;
        points.copies               = room.push_array<help::contact_points>( count );
        points.copied               = room.push_array_zeroed<uint8>( count );
        avbd_contact_memory *memory = room.push_array<avbd_contact_memory>( count );
        std::memset( static_cast<void *>( memory ), 0, count * sizeof( avbd_contact_memory ) );
        fp64 *depth   = room.push_array<fp64>( count );
        fp64  deepest = 0, left = 0;
        for( uint32 i = 0; i < count; ++i ) {
          depth[i] = help::depth_of(
            w.contacts.manifolds[i].points, w.contacts.keys[i].count, memory[i], 0
          );
          deepest = std::fmin( deepest, depth[i] );
        }
        CHECK( deepest < -0.015 );
        o.tuning.push_apart   = 1;
        o.tuning.joint_passes = kind == 3 ? 200 : 2;
        help::push_overlaps_apart(
          w, help::touched_slots( w, room ), points, depth, memory, o, s.dt, room
        );
        for( uint32 i = 0; i < count; ++i ) {
          const geometric::manifold_point *at = help::points_of( w.contacts, points, i );
          for( uint32 k = 0; k < w.contacts.keys[i].count; ++k ) {
            left = std::fmin( left, at[k].distance );
          }
        }
        CHECK( left > -1.1e-4 );
        CHECK( s.worst_joint() < 1.1e-4 );
      }
    }

    // A ball hung from a static, in the side of the top box of two stacks side by side: the boxes
    // below stay up, and the top box doesn't end inside its neighbour.
    TEST_CASE( "physics_avbd_hung_machine_in_a_stack" ) {
      namespace help = physics::helpers;
      avbd_scene s( 20 );
      s.add( geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 20, 0.5, 20 ) ), 0 );
      const fp64 sunk = 0.02; // each box into the one below
      for( uint32 i = 0; i < 8; ++i ) {
        const vec3 at( 1.0 * ( i / 4 ), 0.5 + ( 1 - sunk ) * ( i % 4 ), 0 );
        const fp64 wide = i > 3 && i < 7 ? 0.4 : 0.5; // only the top boxes touch
        s.add( geo::make_box( at, quat::identity(), vec3( wide, 0.5, 0.5 ) ), 500 );
      }
      const fp64    top = 0.5 + 3 * ( 1 - sunk );
      const body_id hook =
        add_body( s.w, geo::make_sphere( vec3( -0.95, 6, 0 ), 0.1 ), 0, s.scratch );
      const body_id ball =
        add_body( s.w, geo::make_sphere( vec3( -0.95, top, 0 ), 0.5 ), 8000, s.scratch );
      add_ball( s.w, hook, ball, vec3( -0.95, 6, 0 ) );
      world                      &w     = s.w;
      const col::slice<body_pair> pairs = find_pairs( w, 0.02, 0, s.scratch );
      find_contacts( w, pairs, s.o.contacts, 0, s.scratch );
      help::list_touched( w, s.scratch ); // the still bodies too, as a step does
      const usize        count = w.contacts.count;
      mem::arena_ref     room  = s.scratch;
      avbd_options       o     = s.o.avbd;
      help::moved_points points;
      points.copies               = room.push_array<help::contact_points>( count );
      points.copied               = room.push_array_zeroed<uint8>( count );
      avbd_contact_memory *memory = room.push_array<avbd_contact_memory>( count );
      std::memset( static_cast<void *>( memory ), 0, count * sizeof( avbd_contact_memory ) );
      fp64 *depth = room.push_array<fp64>( count );
      for( uint32 i = 0; i < count; ++i ) {
        depth[i] =
          help::depth_of( w.contacts.manifolds[i].points, w.contacts.keys[i].count, memory[i], 0 );
      }
      o.tuning.push_apart = 1;
      vec3 from[9];
      for( uint32 i = 1; i < 9; ++i ) {
        from[i] = w.bodies[i].position;
      }
      help::push_overlaps_apart(
        w, help::touched_slots( w, room ), points, depth, memory, o, s.dt, room
      );
      for( uint32 i = 1; i < 9; ++i ) {
        CHECK( w.bodies[i].position.y > from[i].y - 1e-9 );
      }
      fp64 left = 0;
      for( uint32 i = 0; i < count; ++i ) {
        const contact_key &c = w.contacts.keys[i];
        for( uint32 k = 0; k < c.count && c.a < 9 && c.b < 9; ++k ) {
          left = std::fmin( left, help::points_of( w.contacts, points, i )[k].distance );
        }
      }
      CHECK( left > -1e-4 );
      CHECK( w.bodies[4].position.x > 1e-3 ); // the ball did push it
      CHECK( s.worst_joint() < 1e-3 );
    }
  } // namespace physics_test
} // namespace styx
