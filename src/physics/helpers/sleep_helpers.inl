#pragma once

#include "../../algo/algo.h"
#include "world_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      // Each body's island (the root of its set; static bodies their own), from the contact points
      // and joints; statics join nothing, or the ground would make one island of everything.
      inline const uint32 *find_islands( const world &w, mem::arena_ref scratch ) {
        const contact_set  &cs      = w.contacts;
        algo::disjoint_sets islands = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_pair &c = cs.items[i];
          if( c.m.count > 0 && !is_static( w.bodies[c.a] ) && !is_static( w.bodies[c.b] ) ) {
            algo::join( islands, c.a, c.b );
          }
        }
        // the contacts between sleepers aren't there to join them
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].asleep && w.bodies[i].island != no_island ) {
            algo::join( islands, i, w.bodies[i].island );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && !is_static( w.bodies[j.a] ) && !is_static( w.bodies[j.b] ) ) {
            algo::join( islands, j.a, j.b );
          }
        }
        algo::flatten( islands );
        return islands.root.data;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
