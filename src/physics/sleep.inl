#pragma once

#include "helpers/sleep_helpers.inl"

namespace styx {
  namespace physics {
    inline const uint32 *wake_islands( world &w, mem::arena_ref scratch ) {
      helpers::wake_joined_islands( w );
      helpers::sort_active( w, scratch );
      return helpers::find_islands( w, scratch );
    }

    inline void sleep_islands(
      world &w, const uint32 *island, fp64 dt, const sleep_options &o, mem::arena_ref scratch
    ) {
      const usize mark = scratch.pos();
      w.gentle_speed   = o.gentle_speed;
      fp64 *least      = scratch.push_array<fp64>( w.body_count );
      for( uint32 at = 0; at < w.active.count; ++at ) {
        least[w.active.slots[at]] = 1e300;
      }
      for( uint32 at = 0; at < w.active.count; ++at ) {
        const uint32 i = w.active.slots[at];
        body        &b = w.bodies[i];
        if( b.inverse_mass == 0 ) {
          continue;
        }
        const fp64 fastest = helpers::speed_of( b );
        b.sleep_time       = fastest < o.speed ? b.sleep_time + dt : 0;
        b.slept_at         = 0;
        least[island[i]]   = std::fmin( least[island[i]], b.sleep_time );
      }
      helpers::keep_driven_awake( w, island, dt, least );
      helpers::sleepers now = helpers::find_sleepers( w, island, least, o, scratch );
      for( uint32 at = 0; at < w.active.count; ++at ) {
        const uint32 i = w.active.slots[at];
        if( !now.sleeps[i] ) {
          continue;
        }
        const uint32 first = algo::find( now.rings, i );
        body        &b     = w.bodies[i];
        helpers::sleep_body( b );
        b.slept_at = w.searches;
        // the island's first body comes first, and the ring grows from it
        if( i != first ) {
          body &head       = w.bodies[first];
          b.next_asleep    = head.next_asleep == no_island ? first : head.next_asleep;
          head.next_asleep = i;
        }
      }
      helpers::wake_leaned_on( w, dt, o, scratch );
      scratch.pop( scratch.pos() - mark );
    }
  } // namespace physics
} // namespace styx
