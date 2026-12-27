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
  } // namespace physics
} // namespace styx
