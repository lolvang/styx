#pragma once
#include <cmath>
#include <cstring>

namespace styx {
  namespace physics_test {
    enum seam_ground : uint32 {
      seam_ground_row     = 0, // pieces 1 m long
      seam_ground_gaps    = 1, // with 2 mm between them
      seam_ground_heights = 2, // with tops up to 1 mm off
      // two rows of uneven length whose joint runs under the body, so that corners meet edges
      seam_ground_bricks = 3,
      seam_ground_hulls  = 4, // the row, of hulls
      seam_ground_tiles  = 5, // 1 m squares
    };
    enum seam_slider : uint32 {
      seam_slider_box     = 0,
      seam_slider_turned  = 1,
      seam_slider_rounded = 2,
      seam_slider_ball    = 3,
      seam_slider_capsule = 4,
      seam_slider_hull    = 5,
    };

    inline body_id add_piece( step_scene &s, const vec3 &top, fp64 half_x, fp64 half_z ) {
      const vec3 at( top.x, top.y - 1, top.z );
      return s.add( geo::make_box( at, quat::identity(), vec3( half_x, 1, half_z ) ), 0 );
    }

    // Static pieces from x = 0 to `length`, whole m, with their tops at y = 0.
    inline void add_seam_ground( step_scene &s, seam_ground g, uint32 length ) {
      split_mix::Rng64 rng( 3 );
      switch( g ) {
        case seam_ground_row:
        case seam_ground_gaps:
        case seam_ground_heights: {
          for( uint32 i = 0; i < length; ++i ) {
            const fp64 y = g == seam_ground_heights ? rng.drand( -0.001, 0.001 ) : 0;
            add_piece( s, vec3( i + 0.5, y, 0 ), g == seam_ground_gaps ? 0.499 : 0.5, 3 );
          }
        } break;
        case seam_ground_hulls: {
          vec3 corners[8];
          for( uint32 i = 0; i < 8; ++i ) {
            corners[i] = vec3( i & 1 ? 0.5 : -0.5, i & 2 ? 1 : -1, i & 4 ? 3 : -3 );
          }
          const geo::hull_data *h = geo::make_hull_data( corners, 8, s.memory, s.scratch ).hull;
          for( uint32 i = 0; i < length; ++i ) {
            s.add( geo::make_hull( vec3( i + 0.5, -1, 0 ), quat::identity(), h ), 0 );
          }
        } break;
        case seam_ground_bricks: {
          for( uint32 side = 0; side < 2; ++side ) {
            for( fp64 x = 0; x < length; ) {
              const fp64 half = rng.drand( 0.3, 0.7 );
              add_piece( s, vec3( x + half, 0, side == 0 ? 1.5 : -1.5 ), half, 1.5 );
              x += 2 * half;
            }
          }
        } break;
        case seam_ground_tiles: {
          for( uint32 i = 0; i < length * length; ++i ) {
            add_piece( s, vec3( i % length + 0.5, 0, i / length + 0.5 ), 0.5, 0.5 );
          }
        } break;
      }
    }

    inline body_id add_seam_slider( step_scene &s, seam_slider k, fp64 x ) {
      const fp64 pi = 3.14159265358979324;
      const quat no = quat::identity();
      switch( k ) {
        case seam_slider_box: {
          return s.add_cube( vec3( x, 0.5, 0 ) );
        }
        case seam_slider_turned: {
          const quat q = quat::rotation_y( 0.4 );
          return s.add( geo::make_box( vec3( x, 0.5, 0.1 ), q, vec3( 0.5 ) ), 1000 );
        }
        case seam_slider_rounded: {
          return s.add( geo::make_box( vec3( x, 0.5, 0 ), no, vec3( 0.45 ), 0.05 ), 1000 );
        }
        case seam_slider_ball: {
          return s.add( geo::make_sphere( vec3( x, 0.5, 0.1 ), 0.5 ), 1000 );
        }
        case seam_slider_capsule: {
          const quat q = quat::rotation_x( pi / 2 );
          return s.add( geo::make_segment( vec3( x, 0.2, 0 ), q, 0.4, 0.2 ), 1000 );
        }
        case seam_slider_hull: {
          vec3 points[12]; // a prism on six sides, a flat side down
          for( uint32 i = 0; i < 6; ++i ) {
            points[i]     = vec3( 0.5 * std::cos( i * pi / 3 ), 0.4, 0.5 * std::sin( i * pi / 3 ) );
            points[i + 6] = points[i] - vec3( 0, 0.8, 0 );
          }
          const geo::hull_data *h = geo::make_hull_data( points, 12, s.memory, s.scratch ).hull;
          return s.add( geo::make_hull( vec3( x, 0.4, 0 ), no, h ), 1000 );
        }
      }
      return body_id{ 0, 0 };
    }

    // A body sliding without friction over the ground, by either solver.
    struct seam_slide {
      fp64 lost; // the share of its speed gone where it was slowest
      fp64 lift; // m
    };
    inline seam_slide slide_over(
      seam_ground g, seam_slider k, fp64 speed, uint32 length, bool avbd, bool enabled
    ) {
      step_scene     s( 200 );
      contact_arenas kept;
      avbd_state     state = make_avbd_state( s.w, s.memory, kept.a, kept.b, kept.resting );
      s.o.solver           = avbd ? solver_avbd : solver_soft;
      s.o.seams.enabled    = enabled;
      add_seam_ground( s, g, length );
      const body_id id = add_seam_slider( s, k, 1.2 );
      body         &b  = s.at( id );
      b.velocity       = vec3( speed, 0, 0 );
      b.friction       = 0;
      const fp64 y     = b.position.y;
      seam_slide r{ 0, 0 };
      for( uint32 i = 0; i < 240 && b.position.x < length - 1.5; ++i ) {
        step( s.w, &state, s.dt, s.o, s.scratch );
        r.lost = std::fmax( r.lost, 1 - b.velocity.x / speed );
        r.lift = std::fmax( r.lift, b.position.y - y );
      }
      return r;
    }

    // Bodies slide over seams as over one piece, and would not without the pass.
    TEST_CASE( "physics_seams_slide" ) {
      const seam_ground grounds[] =
        { seam_ground_row, seam_ground_gaps, seam_ground_bricks, seam_ground_hulls };
      const seam_slider sliders[] = { seam_slider_box, seam_slider_ball, seam_slider_hull };
      for( uint32 i = 0; i < 12; ++i ) {
        const seam_ground g    = grounds[i / 3];
        const seam_slider k    = sliders[i % 3];
        const seam_slide  with = slide_over( g, k, 2, 5, i % 2 == 1, true );
        CAPTURE( g, k, i % 2, with.lost, with.lift );
        CHECK( with.lost < 0.005 );
        CHECK( with.lift < 0.002 );
      }
      CHECK( slide_over( seam_ground_row, seam_slider_box, 2, 5, false, false ).lost > 0.2 );
    }

    // What a body should hit it still hits, to the bit: a wall that stands on the ground beside the
    // piece the body is on, and a step of 6 mm. One of 2 mm it slides over, unless the option
    // says not to.
    TEST_CASE( "physics_seams_real_edges" ) {
      const fp64 heights[] = { 1, 0.006, 0.002, 0.002 };
      for( uint32 i = 0; i < 4; ++i ) {
        vec3   end[2];
        uint32 hits = 0;
        for( uint32 on = 0; on < 2; ++on ) {
          step_scene s( 3 );
          s.o.seams.enabled = on == 1;
          if( i == 3 ) {
            s.o.seams.step = 0.001;
          }
          add_piece( s, vec3( 2, 0, 0 ), 2, 3 );
          add_piece( s, vec3( 5, heights[i], 0 ), 1, 3 );
          const body_id id    = s.add_cube( vec3( 2.8, 0.5, 0 ) );
          s.at( id ).velocity = vec3( 2, 0, 0 );
          s.at( id ).friction = 0;
          for( uint32 k = 0; k < 40; ++k ) {
            s.run( 1 );
            hits += s.at( id ).velocity.x < 1.5 ? 1 : 0;
          }
          end[on] = s.at( id ).position;
        }
        CAPTURE( i, end[0].x, end[1].x, hits );
        CHECK( hits > 0 );
        if( i == 2 ) {
          CHECK( end[1].x == Approx( 2.8 + 2 * 40.0 / 60 ).epsilon( 0.01 ) );
        } else {
          CHECK( len( end[0] - end[1] ) == 0 );
        }
      }
    }

    // A ball right where four pieces meet touches all four, and each contact covers the others. One
    // stays, straight up, and holds it.
    TEST_CASE( "physics_seams_corner" ) {
      step_scene s( 5 );
      add_seam_ground( s, seam_ground_tiles, 2 );
      const body_id ball = s.add( geo::make_sphere( vec3( 1, 0.5, 1 ), 0.5 ), 1000 );
      search( s.w, s.o.contacts, s.scratch );
      REQUIRE( s.w.contacts.count == 4 );
      const usize mark = mem::arena_ref( s.scratch ).pos();
      CHECK( drop_covered_contacts( s.w, s.o.seams, s.scratch ) == 3 );
      CHECK( mem::arena_ref( s.scratch ).pos() == mark );
      REQUIRE( s.w.contacts.count == 1 );
      CHECK( s.w.contacts.arena.pos() == s.w.contacts.bytes );
      const contact_pair c = contact_at( s.w.contacts, 0 );
      CHECK( -c.m.normal.y > 0.9999 );
      CHECK( len( rotate( c.anchors.normal_b, s.at( ball ).rotation ) - c.m.normal ) < 1e-12 );
      s.run( 60 );
      CHECK( s.at( ball ).position.y == Approx( 0.5 ).margin( 0.002 ) );
      CHECK( len( s.at( ball ).velocity ) < 0.01 );
    }

    // A body at rest over a seam falls asleep, and what was taken out stays out while it sleeps
    // and after it wakes.
    TEST_CASE( "physics_seams_sleep" ) {
      step_scene s( 3 );
      add_piece( s, vec3( 1, 0, 0 ), 1, 3 );
      add_piece( s, vec3( 3, 0, 0 ), 1, 3 );
      // reaches 4 mm short of the second piece: near enough for a contact, all of it at the edge
      const body_id id = s.add_cube( vec3( 1.496, 0.5, 0 ) );
      s.run( 1 );
      CHECK( s.w.contacts.count == 1 );
      s.run( 59 );
      REQUIRE( s.at( id ).asleep );
      s.run( 2 );
      CHECK( s.at( id ).asleep );
      CHECK( s.w.contacts.count == 0 );
      CHECK( s.w.resting.held == 1 );
      wake( s.w, id );
      search( s.w, s.o.contacts, s.scratch );
      CHECK( s.w.contacts.count == 2 );
      CHECK( s.w.resting.held == 0 );
      drop_covered_contacts( s.w, s.o.seams, s.scratch );
      s.run( 1 );
      CHECK( s.w.contacts.count == 1 );
      CHECK( s.at( id ).position.y == Approx( 0.5 ).margin( 0.001 ) );
    }
  } // namespace physics_test
} // namespace styx
