#pragma once

#include "helpers/borders_helpers.inl"

namespace styx {
  namespace physics {
    inline void freeze_outside( world &w, mem::arena_ref scratch ) {
      frozen_slots &f = w.frozen;
      if( f.count == 0 && !helpers::has_borders( w.loaded ) ) {
        return;
      }
      const usize mark = scratch.pos();
      uint8      *out  = scratch.push_array_zeroed<uint8>( w.body_count );
      bool        any  = false;
      uint32      kept = 0;
      for( uint32 at = 0; at < f.count; ++at ) {
        const uint32 i = f.slots[at];
        if( w.bodies[i].frozen ) { // else it was removed
          f.slots[kept++] = i;
          out[i]          = helpers::reaches_out( w, w.bodies[i] ) ? 1 : 0;
          any             = any || out[i] != 0;
        }
      }
      f.count = kept;
      for( uint32 at = 0; at < w.active.count; ++at ) {
        const uint32 i = w.active.slots[at];
        if( w.bodies[i].inverse_mass != 0 && helpers::reaches_out( w, w.bodies[i] ) ) {
          out[i] = 1;
          any    = true;
        }
      }
      if( any ) {
        helpers::spread_over_joints( w, out );
      }
      kept = 0;
      for( uint32 at = 0; at < f.count; ++at ) {
        const uint32 i = f.slots[at];
        if( out[i] ) {
          f.slots[kept++] = i;
        } else {
          helpers::release_body( w, i );
        }
      }
      f.count = kept;
      for( uint32 at = 0; at < w.active.count && any; ++at ) {
        const uint32 i = w.active.slots[at];
        if( w.bodies[i].inverse_mass != 0 && out[i] ) {
          helpers::freeze_body( w, i );
          f.slots[f.count++] = i;
        }
      }
      scratch.pop( scratch.pos() - mark );
    }

    inline col::slice<body_id> find_outside(
      const world &w, const geometric::axis_box &box, mem::arena_ref arena, mem::arena_ref scratch
    ) {
      const usize         mark   = scratch.pos();
      uint8              *stays  = scratch.push_array_zeroed<uint8>( w.body_count );
      algo::disjoint_sets joined = algo::make_disjoint_sets( w.body_count, scratch );
      for( uint32 i = 0; i < w.joint_count; ++i ) {
        if( w.joints[i].used ) {
          algo::join( joined, w.joints[i].a, w.joints[i].b );
        }
      }
      algo::flatten( joined );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( w.broad.options.enabled && w.broad.trees.items[i].tree != geometric::no_tree ) {
          stays[joined.root[i]] |= geometric::boxes_meet( w.broad.exact[i], box ) ? 1 : 0;
        } else if( b.used ) {
          stays[joined.root[i]] |= geometric::boxes_meet( helpers::box_of( b, 0 ), box ) ? 1 : 0;
        }
      }
      col::slice<body_id> found{ nullptr, 0 };
      for( uint32 i = 0; i < w.body_count; ++i ) {
        if( !stays[joined.root[i]] && w.bodies[i].used ) {
          body_id *place = arena.push_array<body_id>( 1 );
          *place         = id_of_body( w, i );
          found.data     = found.count == 0 ? place : found.data;
          ++found.count;
        }
      }
      scratch.pop( scratch.pos() - mark );
      return found;
    }
  } // namespace physics
} // namespace styx
