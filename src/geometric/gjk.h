#pragma once
#include "shape.h"

namespace styx {
  namespace geometric {
    // Distance and intersection of two convex shapes with GJK (Gilbert, Johnson and Keerthi),
    // using the signed-volume method of Montanari, Petrinic and Barbieri (2017) for the point of
    // the simplex closest to the origin. GJK runs on the cores; the radii are added afterwards,
    // which is exact (the shape is the core plus a sphere), so rounded shapes converge as fast as
    // their cores and an overlap within the radii is still measured.
    //
    // Every query works on the shapes' support functions alone, so every shape kind pairs with
    // every other. The results are bit-identical across the CPU levels of one FMA family.
    //
    // Accuracy: GJK stops when the distance is known within 1e-12 of itself. On curved shapes
    // (ellipsoids, cylinders, discs, frustums, rounding doesn't count) the last support points
    // cluster and rounding can end the progress before that; such a distance is still an upper
    // bound, and was within 1e-8 of itself in the tests (mostly 1e-10). Polyhedra and capsules
    // come out within a few ulps of the exact distance.

    // How a distance query ended.
    enum gjk_status : uint32 {
      gjk_separated = 0, // the shapes are apart: distance > 0, beyond rounding
      gjk_shallow   = 1, // the cores are apart but the radii touch or overlap: distance <= 0 is
                         // minus the depth (an exact touch may come out a few ulps above 0), and
                         // the points and normal hold as when separated
      gjk_deep = 2,      // the cores touch or overlap: only the status is known (the depth needs
                         // EPA); distance is 0 and the points and normal are 0
      gjk_beyond = 3,    // from distance_within only: the shapes are further apart than its reach.
                         // Only that is known; distance is the reach, the points and normal are 0
    };

    // The result of distance(). point_a - point_b == normal * distance, up to rounding.
    struct distance_res {
      gjk_status status;
      bool       converged;  // false: stopped at the iteration limit; distance is an upper bound
      uint32     iterations; // support calls on each shape
      uint16     part_a, part_b; // of combined shapes, the closest parts; else 0
      fp64       distance;       // between the shapes, radii included; minus the depth when shallow
      vec3       point_a;        // the closest point on A's surface (radius included), world space
      vec3       point_b;        // the closest point on B's surface
      vec3       normal;         // length 1, from B towards A: moving A by -distance * normal along
                                 // it makes the shapes touch
    };

    // The distance between two shapes, their closest points and the normal. `direction` is a
    // guess of the normal (last frame's, for example); 0 starts from the shapes' positions.
    distance_res distance(
      const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 )
    );

    // The same for shapes no further than `reach` apart, to the bit. Of others it only finds that
    // they are (gjk_beyond), which takes fewer steps. For the closest of many shapes, with the
    // distance of the closest so far.
    //
    // Of combined shapes it is the distance of the closest two parts, or of the first two found
    // whose cores overlap, and part_a and part_b say which. `direction` isn't read for those. With
    // two combined ones, each part that A's tree leaves goes through the tree of B.
    distance_res distance_within(
      const shape &a, const shape &b, fp64 reach, const vec3 &direction = vec3( 0, 0, 0 )
    );

    // How two shapes will move, for a contact query to say more about shapes that are apart: not
    // only that they are, but how far, when that matters to how they move. They come together
    // along a direction by what the two moves close along it, plus `room`. With a stop_reach above
    // 0 they may also be stopped, one at a time, while the other moves on: then they come together
    // by what one of them closes, plus `stop_room`, and that counts up to stop_reach apart. The
    // rooms are for what else brings them together, such as turning; below 0 they leave out shapes
    // that barely meet.
    struct contact_motion {
      vec3 move_a, move_b;
      fp64 room;
      fp64 stop_room;
      fp64 stop_reach;
    };

    // How far apart two shapes are along a direction of length 1, from B towards A, radii included;
    // below 0 where they overlap along it. The shapes are at least this far apart, and overlap
    // no deeper than minus this, whatever the direction, so it rules pairs out without GJK,
    // for two support points. Along distance()'s normal it is the distance.
    fp64 distance_along( const shape &a, const shape &b, const vec3 &direction );

    // The distance from a point to a shape, 0 inside, and the shape's nearest point, there the
    // point itself.
    struct surface_point {
      fp64 distance;
      vec3 at;
    };

    surface_point nearest_surface( const vec3 &p, const shape &s );

    // Whether two shapes touch or overlap, radii included. Stops as soon as a separating
    // direction is found, so it is cheaper than distance() for shapes that are apart.
    bool gjk_intersect( const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 ) );

    // Whether two shapes are at most `reach` (0 or more) apart, up to rounding: gjk_intersect with
    // one of them that much larger all round. Stops as soon as that is known, either way.
    bool gjk_within(
      const shape &a, const shape &b, fp64 reach, const vec3 &direction = vec3( 0, 0, 0 )
    );
  } // namespace geometric
} // namespace styx

#include "gjk.inl"
