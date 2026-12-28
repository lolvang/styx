#pragma once

#include "active_helpers.inl"
#include "broad_phase_helpers.inl"
#include "resting_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      // remove_bodies (world.h). When it `wakes`, what the bodies touched and that stays is woken;
      // move_grid has no need, as that is outside what is loaded and sleeps on until it is back.
      inline uint32 remove_listed(
        world &w, const body_id *ids, uint32 count, bool wakes, mem::arena_ref scratch
      ) {
        const usize mark    = scratch.pos();
        uint8      *leaving = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 i = 0; i < count; ++i ) {
          if( find_body( w, ids[i] ) != nullptr ) {
            leaving[ids[i].slot] = 1;
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && ( leaving[j.a] || leaving[j.b] ) ) {
            free_joint( w, i );
          }
        }
        for( uint32 i = 0; i < w.contacts.count && wakes; ++i ) {
          wake_left( w, w.contacts.keys[i], leaving );
        }
        for( uint32 i = 0; i < w.resting.count && wakes; ++i ) {
          if( w.resting.items[i].held ) {
            wake_left( w, w.resting.items[i].contact.key, leaving );
          }
        }
        uint32 removed = 0;
        for( uint32 i = 0; i < count; ++i ) {
          if( find_body( w, ids[i] ) != nullptr ) {
            leave_island( w, ids[i].slot, leaving );
            free_slot( w, ids[i].slot );
            ++removed;
          }
        }
        scratch.pop( scratch.pos() - mark );
        return removed;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
