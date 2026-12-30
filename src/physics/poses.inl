#pragma once

#include "helpers/world_helpers.inl"

namespace styx {
  namespace physics {
    inline body_poses make_poses( uint32 bodies, mem::arena_ref memory ) {
      return body_poses{ memory.push_array<body_pose>( bodies ), 0, bodies, vec3( 0, 0, 0 ) };
    }

    inline void copy_poses( const world &w, body_poses &to ) {
      if( to.capacity < w.body_count ) {
        helpers::world_full( "poses", to.capacity );
      }
      to.count   = w.body_count;
      to.shifted = w.shifted;
      for( uint32 i = 0; i < to.count; ++i ) {
        const body &b = w.bodies[i];
        body_pose  &p = to.bodies[i];
        p.at          = pose{ b.position, b.rotation };
        p.lasting_id  = b.lasting_id;
        p.generation  = b.used ? b.generation : 0;
        p.asleep      = b.asleep;
        p.moves       = b.inverse_mass != 0;
      }
    }

    inline pose pose_between( const pose &from, const pose &to, fp64 along ) {
      if( from.position == to.position && from.rotation == to.rotation ) {
        return to; // to the bit, so that what lies still does so on the screen
      }
      return pose{
        from.position + ( to.position - from.position ) * along,
        nlerp( from.rotation, to.rotation, along )
      };
    }

    inline pose pose_between(
      const body_poses &from, const body_poses &to, uint32 slot, fp64 along
    ) {
      const body_pose &b = to.bodies[slot];
      if( slot >= from.count || from.bodies[slot].generation != b.generation ) {
        return b.at;
      }
      pose a = from.bodies[slot].at;
      if( !( from.shifted == to.shifted ) ) {
        a.position += to.shifted - from.shifted;
      }
      return pose_between( a, b.at, along );
    }
  } // namespace physics
} // namespace styx
