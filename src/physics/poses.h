#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // Where the bodies were after a step, copied out of the world for what draws them. A step can
    // then be under way while the last ones are drawn: the world must be left alone meanwhile, but
    // the copies needn't.
    //
    //   body_poses a = make_poses( capacity, memory ), b = make_poses( capacity, memory );
    //   // for each step:
    //   swap a and b;
    //   step( w, state, dt, o, scratch );
    //   copy_poses( w, b );
    //   // for each frame, `along` the way from the step before the latest to the latest, 0 to 1:
    //   for( uint32 i = 0; i < b.count; ++i ) {
    //     if( b.bodies[i].generation != 0 ) {
    //       draw( b.bodies[i].lasting_id, pose_between( a, b, i, along ) );
    //     }
    //   }
    //
    // How many copies there are, when they are taken and on which thread is up to the caller. To
    // draw while a step runs takes three: the two that are drawn between, and one for the step to
    // be copied to.

    // A body as it was when copied.
    struct body_pose {
      pose   at;
      uint64 lasting_id; // the caller's own number for it (body)
      uint32 generation; // the id's, with the slot as its place in the copy; 0 in a free slot
      bool   asleep;
      bool   moves; // neither asleep nor static
    };

    struct body_poses {
      body_pose *bodies; // by slot
      uint32     count;  // slots, free ones included
      uint32     capacity;
      vec3       shifted; // the world's own, which pose_between goes by
    };

    // Room for a world of so many bodies, 96 bytes for each, and none in it yet.
    body_poses make_poses( uint32 bodies, mem::arena_ref memory );

    // Copies all bodies' poses: 0.04 ms for 10,000. The room must be for as many as the world's:
    // less is reported through STYX_MEM_FAIL, then abort.
    void copy_poses( const world &w, body_poses &to );

    // Where the body in a slot of `to` is `along` the way there from `from`, 0 to 1. One that
    // wasn't there then, perhaps as another had the slot, is where it is in `to`.
    //
    // When the origin moved in between (move_origin), as it does in a grid, the way starts where
    // that put it: all is relative to the origin that `to` has, and so must the camera be. A body
    // that the caller moved by hand slides there; to have it jump, write its new pose into `from`
    // too.
    pose pose_between( const body_poses &from, const body_poses &to, uint32 slot, fp64 along );

    // The same for two poses. The turn goes the shorter way, about its axis (nlerp), so a body that
    // turns by more than half a round in a step seems to turn the other way.
    pose pose_between( const pose &from, const pose &to, fp64 along );
  } // namespace physics
} // namespace styx

#include "poses.inl"
