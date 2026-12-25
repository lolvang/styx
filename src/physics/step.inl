#pragma once

namespace styx {
  namespace physics {
    inline void step( world &w, fp64 dt, const step_options &o, mem::arena_ref scratch ) {
      const usize                 mark  = scratch.pos();
      const col::slice<body_pair> pairs = find_pairs( w, o.contacts.reach, scratch );
      find_contacts( w, pairs, o.contacts, scratch );
      scratch.pop( scratch.pos() - mark );
      if( o.sleep.enabled ) {
        const uint32 *island = wake_islands( w, scratch );
        soft_step( w, dt, o.soft, scratch );
        sleep_islands( w, island, dt, o.sleep, scratch );
      } else {
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].asleep ) {
            helpers::wake_body( w.bodies[i] );
          }
        }
        soft_step( w, dt, o.soft, scratch );
      }
      scratch.pop( scratch.pos() - mark );
    }
  } // namespace physics
} // namespace styx
