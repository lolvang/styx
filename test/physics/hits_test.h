#pragma once
#include <cmath>

// After step_test.h, whose scene these use.
namespace styx {
  namespace physics_test {
    // Counts the blows over some steps, and keeps the first with all that it came to.
    struct hit_count {
      uint32 count = 0;
      hit    first;

      void take( step_scene &s, const hit_options &o ) {
        const usize           mark = s.scratch.pos();
        const col::slice<hit> hits = find_hits( s.w, o, s.scratch );
        for( usize i = 0; i < hits.count; ++i ) {
          count += hits.data[i].again ? 0 : 1;
          if( count == 1 ) {
            first = hits.data[i];
          }
        }
        s.scratch.pop( s.scratch.pos() - mark );
      }
    };

    // A ball that lands is one hit, wherever in a step it comes down: at the speed it fell with,
    // the impulse that took it, where it landed. Lying there is none, but has its weight's impulse.
    TEST_CASE( "physics_hits_landing" ) {
      for( uint32 i = 0; i < 16; ++i ) {
        step_scene     s( 4 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i % 2 == 0 ? solver_soft : solver_avbd;
        const fp64    v      = 5;
        const body_id ground = s.add_ground();
        const body_id ball = s.add_ball_at( vec3( 3, 0.3 + v * s.dt * ( i / 2 ) / 8.0, 0 ), 1000 );
        s.at( ball ).velocity = vec3( 0, -v, 0 );
        const fp64  mass      = 1 / s.at( ball ).inverse_mass;
        hit_count   hits;
        hit_options which;
        for( uint32 k = 0; k < 20; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          hits.take( s, which );
        }
        CAPTURE( i );
        REQUIRE( hits.count == 1 );
        const hit &h = hits.first;
        CHECK( h.a.slot == ground.slot );
        CHECK( h.b.slot == ball.slot );
        CHECK( find_body( s.w, h.b ) != nullptr );
        CHECK( std::fabs( h.speed - v ) < 2 * 10 * s.dt );
        // and what it fell in up to three steps
        CHECK( h.impulse > mass * v * 0.99 );
        CHECK( h.impulse < mass * ( v + 3 * 10 * s.dt ) * 1.001 );
        CHECK( len( h.point - vec3( 3, 0, 0 ) ) < 0.02 );
        CHECK( len( h.normal - vec3( 0, -1, 0 ) ) < 1e-9 );

        which.speed = 0;
        hit_count lying;
        lying.take( s, which );
        REQUIRE( lying.count == 1 );
        CHECK( std::fabs( lying.first.impulse / ( mass * 10 * s.dt ) - 1 ) < 0.02 );
        which.impulse = mass * 10 * s.dt * 1.1;
        lying.take( s, which );
        CHECK( lying.count == 1 );
      }
    }

    // The blow of a box that falls on a pile is felt under it, without a speed.
    TEST_CASE( "physics_hits_through_pile" ) {
      for( uint32 i = 0; i < 2; ++i ) {
        step_scene     s( 5 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        s.o.solver           = i == 0 ? solver_soft : solver_avbd;
        s.add_ground();
        const body_id low    = s.add_cube( vec3( 0, 0.5, 0 ) );
        const body_id top    = s.add_cube( vec3( 0, 1.55, 0 ) );
        s.at( top ).velocity = vec3( 0, -4, 0 );
        hit_options which;
        which.speed = 2;
        hit_count   fast, hard;
        hit_options pressed;
        pressed.speed   = 0;
        pressed.impulse = 1000;
        uint32 ground   = 0;
        for( uint32 k = 0; k < 10; ++k ) {
          step( s.w, &state, s.dt, s.o, s.scratch );
          fast.take( s, which );
          const col::slice<hit> all = find_hits( s.w, pressed, s.scratch );
          for( usize q = 0; q < all.count; ++q ) {
            ground += all.data[q].a.slot == 0 && all.data[q].b.slot == low.slot ? 1 : 0;
          }
          s.scratch.pop( all.count * sizeof( hit ) );
        }
        CAPTURE( i );
        REQUIRE( fast.count == 1 );
        CHECK( fast.first.a.slot == low.slot );
        CHECK( fast.first.b.slot == top.slot );
        CHECK( ground > 0 );
      }
    }

    // The speed is that of the point, spin and all: a bar that turns hits the harder the further
    // out.
    TEST_CASE( "physics_hits_turning" ) {
      step_scene s( 2 );
      s.w.gravity = vec3( 0, 0, 0 );
      const body_id bar =
        s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 2, 0.1, 0.1 ) ), 1000 );
      const body_id ball           = s.add_ball_at( vec3( 1.5, 0.4, 0 ), 1000 );
      s.at( bar ).angular_velocity = vec3( 0, 0, 3 );
      hit_count hits;
      for( uint32 k = 0; k < 6; ++k ) {
        s.run( 1 );
        hits.take( s, hit_options() );
      }
      REQUIRE( hits.count == 1 );
      CHECK( hits.first.b.slot == ball.slot );
      CHECK( std::fabs( hits.first.speed - 3 * 1.5 ) < 0.1 );
    }

    // Where ground in pieces gives a contact another normal, the speed is along that one.
    TEST_CASE( "physics_hits_seams" ) {
      step_scene s( 5 );
      for( uint32 i = 0; i < 4; ++i ) {
        const vec3 middle( i % 2 == 0 ? -1 : 1, -0.5, i / 2 == 0 ? -1 : 1 );
        s.add( geo::make_box( middle, quat::identity(), vec3( 1, 0.5, 1 ) ), 0 );
      }
      const body_id ball                = s.add_ball_at( vec3( 0, 0.255, 0 ), 1000 );
      s.at( ball ).velocity             = vec3( 2, -3, 1 );
      const col::slice<body_pair> pairs = find_pairs( s.w, s.o.contacts.reach, s.dt, s.scratch );
      find_contacts( s.w, pairs, s.o.contacts, s.dt, s.scratch );
      drop_covered_contacts( s.w, s.o.seams, s.scratch );
      REQUIRE( s.w.contacts.count == 1 );
      const vec3 &normal = s.w.contacts.manifolds[0].normal;
      CHECK( s.w.contacts.keys[0].b == ball.slot );
      CHECK( normal.y < -0.99 );
      CHECK(
        std::fabs( s.w.contacts.blows[0].closing[0] - dot( s.at( ball ).velocity, normal ) ) < 1e-9
      );
    }

    // A contact that a caller empties between the search and the solver, going by how fast it
    // closes, doesn't push.
    TEST_CASE( "physics_hits_break_through" ) {
      for( uint32 i = 0; i < 4; ++i ) {
        step_scene     s( 3 );
        contact_arenas kept;
        avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
        const body_id  plate =
          s.add( geo::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 2, 0.05, 2 ) ), 0 );
        const body_id ball    = s.add_ball_at( vec3( 0, 0.6, 0 ), 1000 );
        const fp64    v       = i / 2 == 0 ? 8 : 2; // the plate holds at 2
        s.at( ball ).velocity = vec3( 0, -v, 0 );
        bool broken           = false;
        for( uint32 k = 0; k < 20; ++k ) {
          const col::slice<body_pair> pairs =
            find_pairs( s.w, s.o.contacts.reach, s.dt, s.scratch );
          find_contacts( s.w, pairs, s.o.contacts, s.dt, s.scratch );
          bool breaks = false;
          for( uint32 c = 0; c < s.w.contacts.count; ++c ) {
            if( s.w.contacts.blows[c].closing[0] > 5 ) {
              s.w.contacts.keys[c].count = 0;
              breaks                     = true;
            }
          }
          if( i % 2 == 0 ) {
            soft_step( s.w, s.dt, s.o.soft, s.scratch );
          } else {
            avbd_step( s.w, state, s.dt, s.o.avbd, s.scratch );
          }
          if( breaks ) {
            broken = remove_body( s.w, plate );
          }
          update_boxes( s.w, s.scratch );
        }
        CAPTURE( i );
        CHECK( broken == ( v > 5 ) );
        if( v > 5 ) {
          CHECK( std::fabs( s.at( ball ).velocity.y + v + 20 * 10 * s.dt ) < 1e-9 );
        } else {
          CHECK( std::fabs( s.at( ball ).position.y - 0.3 ) < 0.01 );
        }
      }
    }
  } // namespace physics_test
} // namespace styx
