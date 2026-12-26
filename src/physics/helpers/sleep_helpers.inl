#pragma once

#include "../../algo/algo.h"
#include "active_helpers.inl"
#include "world_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      inline bool both_move( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass != 0 && w.bodies[b].inverse_mass != 0;
      }

      // Wakes the island of the one that sleeps if the other is awake.
      inline bool wake_other( world &w, uint32 a, uint32 b ) {
        const uint32 slot = w.bodies[a].asleep ? a : b, other = slot == a ? b : a;
        if( !w.bodies[slot].asleep || w.bodies[other].inverse_mass == 0 ) {
          return false;
        }
        wake_island( w, slot );
        return true;
      }

      // Wakes the islands that something awake touches, is joined to or belongs to.
      inline void wake_touched_islands( world &w ) {
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          if( !w.bodies[i].asleep && w.bodies[i].next_asleep != no_island ) {
            wake_island( w, i );
          }
        }
        bool more = true;
        while( more ) {
          more = false;
          for( uint32 i = 0; i < w.contacts.count; ++i ) {
            const contact_pair &c = w.contacts.items[i];
            more                  = ( c.m.count > 0 && wake_other( w, c.a, c.b ) ) || more;
          }
          for( uint32 i = 0; i < w.joint_count; ++i ) {
            const joint &j = w.joints[i];
            more           = ( j.used && wake_other( w, j.a, j.b ) ) || more;
          }
        }
      }

      // Each awake body's island (the root of its set), from the contact points and joints; statics
      // join nothing, or the ground would make one island of everything. Only the active slots'
      // places are set.
      inline const uint32 *find_islands( const world &w, mem::arena_ref scratch ) {
        const contact_set  &cs = w.contacts;
        algo::disjoint_sets islands;
        islands.root =
          col::slice<uint32>{ scratch.push_array<uint32>( w.body_count ), w.body_count };
        for( uint32 at = 0; at < w.active.count; ++at ) {
          islands.root[w.active.slots[at]] = w.active.slots[at];
        }
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_pair &c = cs.items[i];
          if( c.m.count > 0 && both_move( w, c.a, c.b ) ) {
            algo::join( islands, c.a, c.b );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && both_move( w, j.a, j.b ) ) {
            algo::join( islands, j.a, j.b );
          }
        }
        // rising, so each one's root is known by the time it is reached
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i  = w.active.slots[at];
          islands.root[i] = islands.root[islands.root[i]];
        }
        return islands.root.data;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
