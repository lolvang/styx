#pragma once

#include "active_helpers.inl"
#include "broad_phase_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      inline bool has_borders( const geometric::axis_box &b ) {
        bool any = false;
        for( uint32 k = 0; k < 3; ++k ) {
          any = any || b.lower.a[k] != -unbounded || b.upper.a[k] != unbounded;
        }
        return any;
      }

      // Whether any of the body's shape is outside what is loaded.
      inline bool reaches_out( const world &w, const body &b ) {
        const geometric::axis_box &in    = w.loaded;
        const fp64                 at[3] = { b.position.x, b.position.y, b.position.z };
        bool                       well  = true; // the ball round it is inside, which most are
        for( uint32 k = 0; k < 3; ++k ) {
          well = well && at[k] - b.bound >= in.lower.a[k] && at[k] + b.bound <= in.upper.a[k];
        }
        if( well ) {
          return false;
        }
        const geometric::axis_box box = box_of( b, 0 );
        for( uint32 k = 0; k < 3; ++k ) {
          if( box.lower.a[k] < in.lower.a[k] || box.upper.a[k] > in.upper.a[k] ) {
            return true;
          }
        }
        return false;
      }

      // Marks all that is joined to something marked, straight or through others, of the bodies
      // that move or are frozen; only such may be marked. 4 bytes per slot from scratch.
      inline void spread_over_joints( const world &w, uint8 *marked, mem::arena_ref scratch ) {
        // only the places of bodies on joints are set, as the world may be large
        algo::disjoint_sets sets = algo::make_disjoint_sets( w.body_count, {}, scratch );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          sets.root[j.a] = j.a;
          sets.root[j.b] = j.b;
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          const body  &a = w.bodies[j.a], &b = w.bodies[j.b];
          if(
            j.used && ( a.inverse_mass != 0 || a.frozen ) && ( b.inverse_mass != 0 || b.frozen )
          ) {
            // the first of a set has the mark of them all
            const uint8 mark = marked[algo::find( sets, j.a )] | marked[algo::find( sets, j.b )];
            algo::join( sets, j.a, j.b );
            marked[algo::find( sets, j.a )] = mark;
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          marked[j.a]    = marked[algo::find( sets, j.a )];
          marked[j.b]    = marked[algo::find( sets, j.b )];
        }
      }

      inline void freeze_body( world &w, uint32 slot ) {
        body &b = w.bodies[slot];
        leave_island( w, slot ); // it may have woken alone, and what it slept with sleeps on
        b.frozen          = true;
        b.frozen_velocity = b.velocity;
        b.frozen_angular  = b.angular_velocity;
        b.slept_at        = 0; // AVBD must not take it to have come to rest
        sleep_body( b );
      }

      // Takes those out of the list that are frozen no longer, or gone.
      inline void drop_released( world &w ) {
        uint32 kept = 0;
        for( uint32 at = 0; at < w.frozen.count; ++at ) {
          if( w.bodies[w.frozen.slots[at]].frozen ) {
            w.frozen.slots[kept++] = w.frozen.slots[at];
          }
        }
        w.frozen.count = kept;
      }

      inline void release_body( world &w, uint32 slot ) {
        body &b  = w.bodies[slot];
        b.frozen = false;
        wake_body( w, slot );
        b.velocity         = b.frozen_velocity;
        b.angular_velocity = b.frozen_angular;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
