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

    // Whether two shapes touch or overlap, by MPR on the whole shapes, radii included: exact,
    // with no other algorithm except for flat differences (GJK). Against intersect(), measured
    // on the thesis's shapes and on volume cores with radii 0.15 to 0.4 (explorations/collision,
    // hybrid.cpp, v3): with no or small radii it is about 6 ns faster when the shapes are apart
    // and up to 16% faster where many pairs come within the radii (156 against 181 ns); with
    // large radii intersect() is about twice as fast for shapes mostly apart (58 against 114
    // ns) and up to three times near contact (66 against 200), though mpr_intersect won one
    // row of overlapping shapes by 22%. Prefer it for shapes with small or no radii. Neither of
    // these two takes combined shapes, which are reported through STYX_MEM_FAIL, then abort.
    bool            mpr_intersect( const shape &a, const shape &b );
    penetration_res mpr_penetration( const shape &a, const shape &b );

    // Whether two shapes touch or overlap, radii included: the default intersection test. MPR
    // runs on the cores and adds the radii in one comparison, at the support point that shows
    // the origin outside the cores; when that doesn't prove the shapes apart (the cores within
    // the radii, flat cores, the origin on MPR's ray), GJK's intersect mode decides, started
    // from MPR's support points. Faster than gjk_intersect() in most cases and than
    // mpr_intersect() for shapes with large radii (the numbers are at mpr_intersect);
    // gjk_intersect() wins for overlapping shapes with large radii, where it stops as soon as
    // the cores come within the radii. Of combined shapes: whether any of their parts do.
    bool intersect( const shape &a, const shape &b );
  } // namespace geometric
} // namespace styx

#include "mpr.inl"
