#pragma once
#include "shape.h"

namespace styx {
  namespace geometric {
    // Minkowski portal refinement (MPR, Snethen's XenoCollide), an alternative to GJK and EPA.
    // It casts a ray in A - B from an interior point (the difference of the shapes' positions)
    // towards the origin and refines a triangle of support points, the portal, that the ray
    // crosses. It works on the whole shapes, radii included, needs no memory, and answers
    // whether they intersect; the penetration query also pushes the portal out to the boundary
    // for a depth along that ray.
    //
    // That depth is an estimate: the least depth (what gjk_epa_contact() finds with EPA) may be
    // along another direction, so it is at least the true depth. It suits shapes whose positions
    // are near their middles, where the ray points roughly the right way. When A - B has no volume
    // (flat cores without radius) MPR can't cast its ray and GJK answers instead.

    struct penetration_res {
      bool   intersect;
      bool   converged;  // false: stopped at the iteration limit
      uint32 iterations; // support pairs fetched, besides the first three
      fp64   distance;   // minus the depth along the normal; 0 when apart
      vec3   point_a;    // A's and B's points where the ray meets the boundary, each on its
      vec3   point_b;    // shape and its supporting plane; point_a - point_b matches normal *
                         // distance along the normal, not sideways (the ray isn't the normal)
      vec3 normal;       // length 1, from B towards A: moving A by -distance * normal makes them
                         // touch along it (0 when apart)
    };

    bool            mpr_intersect( const shape &a, const shape &b );
    penetration_res mpr_penetration( const shape &a, const shape &b );
  } // namespace geometric
} // namespace styx

#include "mpr.inl"
