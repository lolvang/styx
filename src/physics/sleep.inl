#pragma once

#include "helpers/sleep_helpers.inl"

namespace styx {
  namespace physics {
    inline const uint32 *wake_islands( world &w, mem::arena_ref scratch ) {
      const uint32 *island = helpers::find_islands( w, scratch );
      uint8        *awake  = scratch.push_array<uint8>( w.body_count );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        awake[i] = 0;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        if( !is_static( w.bodies[i] ) && !w.bodies[i].asleep ) {
          awake[island[i]] = 1;
        }
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        if( w.bodies[i].asleep && awake[island[i]] ) {
          helpers::wake_body( w.bodies[i] );
        }
      }
      return island;
    }

    inline void sleep_islands(
      world &w, const uint32 *island, fp64 dt, const sleep_options &o, mem::arena_ref scratch
    ) {
      const usize mark  = scratch.pos();
      fp64       *least = scratch.push_array<fp64>( w.body_count );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        least[i] = 1e300;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        body &b = w.bodies[i];
        if( is_static( b ) || b.asleep ) {
          continue;
        }
        const fp64 fastest = len( b.velocity ) + b.bound * len( b.angular_velocity );
        b.sleep_time       = fastest < o.speed ? b.sleep_time + dt : 0;
        least[island[i]]   = std::fmin( least[island[i]], b.sleep_time );
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        body &b = w.bodies[i];
        if( !is_static( b ) && !b.asleep && least[island[i]] >= o.time ) {
          helpers::sleep_body( b );
          b.island = island[i];
        }
      }
      scratch.pop( scratch.pos() - mark );
    }
  } // namespace physics
} // namespace styx
