#pragma once

#include "contacts.h"
#include "still.h"

namespace styx {
  namespace physics {
    // Searches of the world from one body, or from a shape that need not be a body, for between
    // steps or inside one. They read where the bodies are now and change nothing. Sleeping bodies
    // are found as awake ones are.
    //
    // They ask the broad phase which bodies are close, so call update_boxes (world.h) first if you
    // moved any since the last step. In a world without one they look at every body there is, and
    // the time grows with their number.
    //
    // All but the last two also search a still world (still.h), which gives what the world would
    // have given when it was copied.
    //
    // The shape can be a combined one too: part_a in the results says which of its parts it was.

    enum body_kinds : uint32 {
      body_kinds_static = 1,
      body_kinds_moving = 2, // asleep or awake
      body_kinds_all    = 3,
    };

    // Which bodies a search from a shape looks at.
    struct body_filter {
      body_kinds kinds  = body_kinds_all;
      uint32     except = no_body; // a slot to leave out: the body that asks, for example
      uint32     group  = 0;       // other than 0, the bodies of this group are left out
    };

    // The bodies that may be within `reach` of the shape: those whose bounding spheres are, and
    // whose boxes along the world's axes are along each axis. Their slots, rising, in the arena,
    // for the caller to give back: 4 bytes each. While it runs it takes up to 8 for each body close
    // by, whatever the filter says of it, and 256 more.
    col::slice<uint32> find_near(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    );
    col::slice<uint32> find_near(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    );

    // The bodies that are within `reach` of the shape, by the distance between the shapes; at 0
    // those that touch or overlap it: is there room for it here? Their slots as find_near's.
    col::slice<uint32> find_within(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    );
    col::slice<uint32> find_within(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    );

    // The body closest to a shape, and how it lies to it.
    struct closest_body {
      uint32                  slot; // no_body when none is within the reach
      uint32                  part; // which of the body's shapes it is (shape_of)
      geometric::distance_res d;    // geometric::distance( shape, body ): its normal is towards
                                    // the shape, its point_b on the body
    };

    // The body closest to the shape, of those within `reach` of it; the lowest slot of equally
    // close ones. A body whose core overlaps the shape's is closer than any that doesn't
    // (d.status is then gjk_deep, and only that is known of it).
    closest_body find_closest(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    );
    closest_body find_closest(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    );

    // The first body that a ray or a moving shape meets. The bodies are taken to stand still where
    // they are now.
    struct ray_body {
      uint32             slot; // no_body when it meets none
      uint32             part; // which of the body's shapes it meets
      geometric::ray_res hit;
    };
    struct cast_body {
      uint32              slot; // no_body when it meets none
      uint32              part; // which of the body's shapes it meets
      geometric::cast_res hit;  // the shape is its A, so the normal is towards the shape
    };

    // The first body on the way from `from` to `from + move`; the lowest slot of those that are met
    // at the same time. One that the ray starts in is met at time 0. No memory.
    ray_body cast_ray( const world &w, const vec3 &from, const vec3 &move, const body_filter &f );
    ray_body cast_ray(
      const still_world &w, const vec3 &from, const vec3 &move, const body_filter &f
    );

    // The same for a shape that moves, and may turn. One that it overlaps where it starts is met at
    // time 0, whichever way it goes. No memory.
    cast_body cast_shape(
      const world &w, const geometric::shape &s, const geometric::shape_motion &m,
      const body_filter &f, const geometric::cast_options &o = geometric::cast_options()
    );
    cast_body cast_shape(
      const still_world &w, const geometric::shape &s, const geometric::shape_motion &m,
      const body_filter &f, const geometric::cast_options &o = geometric::cast_options()
    );

    // One body's pairs: those that find_pairs gives with the body in them when it doesn't look
    // ahead (`ahead` 0), in the same order. So
    // the body itself is not in them, nor are those that it can't collide with. None for a stale
    // id. The list lies in the arena, 8 bytes per pair, for the caller to give back; it runs in as
    // much as find_near does.
    col::slice<body_pair> find_pairs_of(
      const world &w, body_id id, fp64 reach, mem::arena_ref arena
    );

    // One body's contacts with everything else in the world: those that find_contacts gives with
    // the body in them when it has no contacts to continue and doesn't look ahead, in the same
    // order. Which side the body is on follows from the slots, as there. The world's own contacts
    // stay as they are.
    //
    // They lie in `memory`, for the caller to give back: sizeof( contact_pair ) each. Scratch,
    // another arena, holds the pairs and one manifold at a time (find_contacts) and is given back.
    col::slice<contact_pair> find_contacts_of(
      const world &w, body_id id, const contact_options &o, mem::arena_ref memory,
      mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "queries.inl"
