#pragma once

#include "../collections/collections.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // What a caller knows of its points, for make_hull_data: whether some may lie inside the
    // hull (a cloud, a mesh's vertices with inner ones) or none do (points sampled on a
    // surface). It changes only the speed, never the hull: a wrong answer costs time, no more.
    enum hull_interior : uint32 {
      hull_interior_unknown = 0, // decided by the point count: from a few hundred points the
                                 // passes that drop inside points run, and stop early where
                                 // they drop little
      hull_interior_none = 1,    // every point is on the hull: those passes are skipped, as on
                                 // such input they are pure cost
      hull_interior_some = 2,    // some points lie inside; as unknown so far (no input measured
                                 // yet runs faster with other choices)
    };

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
    // Memory, for n points: `out` gets at most 164 * n + 352 bytes, reached when every point
    // ends up on the hull (fewer hull vertices, less). `scratch` has no bound as tight: it grows
    // with the faces Quickhull keeps alive on the way, which depends on the points. As measured:
    // about 25 KB at least (its lists grow in 1 and 4 KB blocks), then about 490 bytes per point
    // when every point ends up on the hull, 430 for points on two rings and 50 when most points lie
    // inside. From 500 points, unless `interior` is hull_interior_none, a pass that drops
    // points inside the hull first adds 60 to 80 bytes per point (room for the survivors and
    // its lists), kept through the build. A growing arena, or a fixed one with room to spare,
    // is the safe choice; a fixed arena that runs out stops through STYX_MEM_FAIL.
    //
    // `interior`: whether some points may lie inside the hull (hull_interior above).
    const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown
    );

  } // namespace geometric
} // namespace styx

#include "hull.inl"
