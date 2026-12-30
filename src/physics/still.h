#pragma once

#include "poses.h"

namespace styx {
  namespace physics {
    // A world that stands still: where the bodies were after a step, with their shapes and the
    // trees of boxes that the searches go through, and nothing of what moves them. The searches in
    // queries.h take one in the place of a world, so a game can ask what a shot hits or how far a
    // character can walk while the next step is under way.
    //
    //   still_world still = make_still_world( capacity, memory );
    //   // for each step:
    //   step( w, state, dt, o, scratch );
    //   copy_world( w, still );
    //   // while the next one runs:
    //   ray_body shot = cast_ray( still, muzzle, 200 * aim, body_filter() );
    //
    // copy_world takes the poses too, so what draws needs no copy_poses beside it: pose_between
    // goes from the poses of one still world to those of the next (poses.h). As with those, how
    // many there are, when they are taken and on which thread is up to the caller. Many threads may
    // search one at the same time.
    //
    // Ids are the world's own, so one from id_of_body here finds the body in the world once the
    // step is done, unless it was removed.
    //
    // Hulls and the parts of combined shapes are not copied. They must live until the last copy
    // with a body that has them is taken anew.

    struct still_shape {
      geometric::shape_core core;
      fp64                  bound; // no point of the shape is further from the position
      uint32                group;
    };

    struct still_world {
      body_poses           poses;
      still_shape         *shapes;    // by slot, as the poses; not set in a free slot
      geometric::box_trees trees;     // only what a search reads: the roots and the nodes
      bool                 has_trees; // else, as the world had none, each search tries every body
    };

    // Room for a world of so many bodies, 392 bytes for each, and none in it yet.
    still_world make_still_world( uint32 bodies, mem::arena_ref memory );

    // Copies the bodies and the trees: 0.06 ms for 10,000. As a search of the world itself it
    // goes by where update_boxes (world.h) or the last step found the bodies. The room must be for
    // as many as the world's: less is reported through STYX_MEM_FAIL, then abort.
    void copy_world( const world &w, still_world &to );

    // The body as it was, or nullptr for an id that was stale then or is of a later body. The
    // caller's own number for it is its lasting_id. Valid until the next copy.
    const body_pose *find_body( const still_world &s, body_id id );

    // The id of the body in a slot in use, such as one that a search found.
    body_id id_of_body( const still_world &s, uint32 slot );

    // One of a body's shapes where it was. A free slot has none: its generation in the poses is 0.
    geometric::shape shape_of( const still_world &s, uint32 slot, uint32 part = 0 );
  } // namespace physics
} // namespace styx

#include "still.inl"
