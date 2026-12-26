#pragma once
#include <cmath>

// The soft step and AVBD taking over from each other.
namespace styx {
  namespace physics_test {
    // A pyramid, a stack and a hanging chain, each standing or hanging still from the start.
    struct turns_scene : avbd_scene {
      uint32 rows, tall, links;

      turns_scene( uint32 pyramid_rows, uint32 stack, uint32 chain )
      : avbd_scene( pyramid_rows * ( pyramid_rows + 1 ) / 2 + stack + chain + 2 ),
        rows( pyramid_rows ), tall( stack ), links( chain ) {
        add_ground();
        for( uint32 r = 0; r < rows; ++r ) {
          for( uint32 k = 0; k < rows - r; ++k ) {
            add_cube( vec3( k - ( rows - 1.0 - r ) * 0.5, r + 0.5, 0 ), 1000 );
          }
        }
        for( uint32 i = 0; i < tall; ++i ) {
          add_cube( vec3( 0, i + 0.5, 5 ), 1000 );
        }
        const vec3 hook( 0, links + 1.0, 10 );
        body_id    last = add_body( w, geo::make_sphere( hook, 0.05 ), 0, scratch );
        for( uint32 i = 0; i < links; ++i ) {
          const vec3    at = hook - vec3( 0, i + 0.5, 0 );
          const body_id next =
            add_body( w, geo::make_segment( at, quat::identity(), 0.3, 0.1 ), 1000, scratch );
          add_ball( w, last, next, hook - vec3( 0, i, 0 ) );
          last = next;
        }
      }
    };

    struct turns_result {
      fp64 drift;  // the furthest a box got sideways from where it started, m
      fp64 lowest; // the least that a box's up points up, 1 being upright
      fp64 gap;    // the largest between joined points, m
    };

    // The solvers take turns, `every` steps each, for `steps` steps.
    inline turns_result take_turns(
      uint32 rows, uint32 tall, uint32 links, uint32 steps, uint32 every, uint32 lanes
    ) {
      turns_scene  s( rows, tall, links );
      const uint32 boxes = rows * ( rows + 1 ) / 2 + tall;
      vec3        *from  = s.memory.push_array<vec3>( boxes + 1 );
      for( uint32 i = 1; i <= boxes; ++i ) {
        from[i] = s.w.bodies[i].position;
      }
      s.o.soft.lanes = s.o.avbd.lanes = lanes;
      turns_result r                  = { 0, 1, 0 };
      for( uint32 i = 0; i < steps; ++i ) {
        s.o.solver = i / every % 2 == 0 ? solver_soft : solver_avbd;
        s.run( 1 );
        r.gap = std::fmax( r.gap, s.worst_joint() );
        for( uint32 k = 1; k <= boxes; ++k ) {
          const body &b = s.w.bodies[k];
          const vec3  d = b.position - from[k];
          r.drift       = std::fmax( r.drift, std::sqrt( d.x * d.x + d.z * d.z ) );
          r.lowest      = std::fmin( r.lowest, rotate( vec3( 0, 1, 0 ), b.rotation ).y );
        }
      }
      return r;
    }

    // validations/physics runs this for a minute with larger piles.
    TEST_CASE( "physics_turns_stand" ) {
      const turns_result r = take_turns( 4, 5, 4, 90, 15, 4 );
      CHECK( r.drift < 0.005 );
      CHECK( r.lowest > 0.9999 );
      CHECK( r.gap < 0.005 );
    }

    // The fastest that anything moves in the half second after `into` took over, m/s: from the
    // other solver when all is awake, or while all slept and are then woken.
    inline fp64 speed_after_change( solver_kind into, bool slept ) {
      turns_scene s( 3, 4, 3 );
      s.o.solver        = into == solver_soft ? solver_avbd : solver_soft;
      s.o.sleep.enabled = slept;
      s.o.sleep.time    = 0.9; // all asleep just before the change, as settled as the awake ones
      s.run( 60 );
      s.o.solver = into;
      if( slept ) {
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          REQUIRE( ( s.w.bodies[i].asleep || is_static( s.w.bodies[i] ) ) );
        }
        s.run( 5 );
        for( uint32 i = 0; i < s.w.body_count; ++i ) {
          wake( s.w, id_of_body( s.w, i ) );
        }
      }
      fp64 speed = 0;
      for( uint32 i = 0; i < 30; ++i ) {
        s.run( 1 );
        for( uint32 k = 0; k < s.w.body_count; ++k ) {
          speed = std::fmax( speed, len( s.w.bodies[k].velocity ) );
        }
      }
      return speed;
    }

    // What sleeps through a change wakes no harder than it would have moved awake.
    TEST_CASE( "physics_turns_asleep" ) {
      for( uint32 k = 0; k < 2; ++k ) {
        const solver_kind into  = k == 0 ? solver_soft : solver_avbd;
        const fp64        awake = speed_after_change( into, false );
        const fp64        slept = speed_after_change( into, true );
        CHECK( awake < 0.05 );
        CHECK( slept < 1.1 * awake );
      }
    }
  } // namespace physics_test
} // namespace styx
