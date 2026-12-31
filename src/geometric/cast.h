#pragma once
#include "gjk.h"

namespace styx {
  namespace geometric {
    // Casts: when shapes that move first touch, and where. cast() takes two shapes that both may
    // move and turn, cast_ray() a point that moves past a shape.
    //
    // Time runs from 0 to 1 over the whole motion. The answer is found by conservative advancement:
    // GJK gives the distance and the normal, the shapes go on for as long as they can't have met
    // along that normal, and so on until they touch. So a fast shape never slips through another,
    // however thin, and a shape that doesn't turn takes a few rounds. Misses are cheap, as GJK
    // knows the motion and stops at the first direction that shows them to pass each other.

    enum cast_status : uint32 {
      cast_missed    = 0, // they don't touch
      cast_touches   = 1, // they first touch at `time`
      cast_overlaps  = 2, // they overlap at the start: time is 0, and contact() tells how
      cast_undecided = 3, // the rounds ran out: they don't touch before `time`. Only shapes that
                          // turn far while they are close come to this
    };

    // How a shape moves over a cast: its position goes straight by `move`, while it turns about its
    // position by the vector `turn` (its axis, as long as the angle in radians), at even speeds.
    //
    // A part of something larger turns about that one's middle instead: `about` says where that is,
    // from the shape's position at the start. It is then what goes straight by `move`.
    struct shape_motion {
      vec3 move;
      vec3 turn;
      fp64 arm; // no point of the core is further from what it turns about than this
      vec3 about = vec3( 0, 0, 0 );
    };

    // The arm comes from the core, a search through all points of a hull. One that is kept, such as
    // bound_of() less the radius, can be filled in instead.
    shape_motion make_motion(
      const shape &s, const vec3 &move, const vec3 &turn = vec3( 0, 0, 0 )
    );

    // The shape where the motion has taken it at a time.
    shape shape_at( const shape &s, const shape_motion &m, fp64 time );

    struct cast_options {
      // Shapes this close touch, m. The answer lies between half of it and all of it apart, short
      // of the exact touch, so that the normal is good.
      fp64 touch = 1e-4;
      // Shapes that can't come to overlap by more than this before the end, as seen from where they
      // are, pass each other. Above 0, m, it leaves out those that barely meet.
      fp64   overlap     = 0;
      uint32 most_rounds = 32;
    };

    struct cast_res {
      cast_status status;
      uint16      part_a, part_b; // of combined shapes, the parts that touch; else 0
      fp64        time;           // of the touch, 0 to 1; 1 when missed
      fp64        distance;       // at that time, radii included
      vec3        point_a;        // the closest points then, in the world
      vec3        point_b;        //
      vec3        normal;         // length 1, from B towards A; 0 when missed or overlapping
      uint32      rounds;         // distance queries
      uint32      iterations;     // support calls on each shape, all rounds together
    };

    // When A and B first touch. An overlap deeper than the options' is never missed, and shapes
    // that never come within `touch` are never reported; those between the two may be either.
    // `direction` is a guess of the normal at the start; 0 starts from the shapes' positions. No
    // memory.
    //
    // Of combined shapes it is the first two parts to touch, the lowest of those that do at once;
    // `direction` isn't read for them. With two, each part of A is cast against the tree of B.
    cast_res cast(
      const shape &a, const shape_motion &move_a, const shape &b, const shape_motion &move_b,
      const cast_options &o = cast_options(), const vec3 &direction = vec3( 0, 0, 0 )
    );

    struct ray_res {
      cast_status status;
      uint16      part;   // of a combined shape, the one hit; else 0
      fp64        time;   // of the hit as a share of the ray, 0 to 1; 1 when missed
      vec3        at;     // the point where it enters the shape
      vec3        normal; // the shape's there, length 1; 0 when missed or started inside
    };

    // Where a ray from `from` to `from + move` enters a shape, radius included. A ray that starts
    // inside overlaps. Exact to rounding for flat sides and spheres, within about 1e-9 m on other
    // curved ones, and as much more for each metre between `from` and the shape's position. Rays
    // that only graze a shape may go either way.
    // Of a combined shape it is the part met first, the lowest of those met at once.
    ray_res cast_ray( const vec3 &from, const vec3 &move, const shape &s );
  } // namespace geometric
} // namespace styx

#include "cast.inl"
