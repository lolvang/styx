#pragma once

#include "../collections/collections.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // The convex hull of `count` points, written to `out` (the work memory goes to `scratch`,
    // which may be the same arena). Quickhull, with a tolerance that scales with the points'
    // coordinates: points within it of the hull are left out, and neighbouring triangles in one
    // plane are merged into one polygon face, so a box's corners give six square faces.
    //
    // Points that span no volume give a flat hull (a convex polygon), a segment or a point, as
    // hull_data::dimension says. nullptr when count is 0. The vertices are moved onto the
    // hull's centre of mass, hull_data::centroid in the input's space; place a shape of it with
    // make_hull at that point to cover the input points.
    //
    // Memory, for n points: `out` gets at most 164 * n + 256 bytes, reached when every point
    // ends up on the hull (fewer hull vertices, less). `scratch` has no bound as tight: it grows
    // with the faces Quickhull keeps alive on the way, which depends on the points. As measured:
    // about 25 KB at least (its lists grow in 1 and 4 KB blocks), then about 490 bytes per point
    // when every point ends up on the hull, 430 for points on two rings and 50 when most points lie
    // inside. A growing arena, or a fixed one with room to spare, is the safe choice; a fixed
    // arena that runs out stops through STYX_MEM_FAIL.
    const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch
    );

  } // namespace geometric
} // namespace styx

#include "hull.inl"
