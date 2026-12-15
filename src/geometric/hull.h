#pragma once

#include "../collections/collections.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // What a caller knows of its points, for make_convex_hull and make_hull_data: whether some may
    // lie inside the hull (a cloud, a mesh's vertices with inner ones) or none do (points sampled
    // on a surface). It changes only the speed, never the hull: a wrong answer costs time, no more.
    enum hull_interior : uint32 {
      hull_interior_unknown = 0, // decided by the point count: from a few hundred points the
                                 // passes that drop inside points run, and stop early where
                                 // they drop little
      hull_interior_none = 1,    // every point is on the hull: those passes are skipped, as on
                                 // such input they are pure cost
      hull_interior_some = 2,    // some points lie inside; as unknown so far (no input measured
                                 // yet runs faster with other choices)
    };

    // A convex hull with its faces, made by make_convex_hull in an arena. The vertices are kept
    // as separate x, y and z arrays, padded to a multiple of 4 with copies of vertex 0, and moved
    // onto the hull's centre of mass (its volume centroid; the centroid of its area for a flat
    // hull, the middle for a segment): an input point p is at p - centroid.
    //
    // Faces are convex polygons (coplanar triangles merged), counter-clockwise seen from
    // outside, each with its outward normal and its plane. A flat hull has two faces, the
    // polygon seen from each side; a segment or a point has none. Each vertex has its neighbours
    // along the edges.
    struct convex_hull {
      const fp64   *x;                 // padded_count each
      const fp64   *y;                 //
      const fp64   *z;                 //
      const vec3   *normals;           // face_count, outward, length 1
      const fp64   *offsets;           // face_count: dot( normal, p ) == offset on the face
      const uint32 *face_first;        // face_count + 1: face f's vertices are the entries
      const uint32 *face_vertices;     // face_first[f] up to face_first[f + 1] here
      const uint32 *vertex_first;      // vertex_count + 1: vertex v's neighbours along edges are
      const uint32 *vertex_neighbours; // the entries vertex_first[v] up to vertex_first[v + 1]
      uint32        vertex_count;
      uint32        padded_count; // vertex_count rounded up to a multiple of 4
      uint32        face_count;
      uint32        dimension; // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      fp64          volume;    // 0 unless dimension is 3
      vec3          centroid;  // the centre of mass, in the input's space
    };

    // The convex hull of `count` points, written to `out` (the work memory goes to `scratch`,
    // which may be the same arena). Quickhull, with a tolerance that scales with the points'
    // coordinates: points within it of the hull are left out, and neighbouring triangles in one
    // plane are merged into one polygon face, so a box's corners give six square faces.
    //
    // Points that span no volume give a flat hull (a convex polygon), a segment or a point, as
    // convex_hull::dimension says. nullptr when count is 0.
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
    const convex_hull *make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown
    );

    // make_hull_data's default tolerance, relative to half the points' bounding box diagonal.
    constexpr fp64 hull_default_tolerance = 1e-3;

    // The lean hull a shape keeps (hull_data, shape.h) of `count` points: only the parts a
    // shape reads (no face lists and no planes), built without the steps only those need. Place
    // a shape of it with make_hull at hull_data::centroid to cover the input points.
    //
    // Unlike make_convex_hull's, it is simplified within a tolerance: `tolerance` (1e-3 by
    // default) times half the points' bounding box diagonal. While Quickhull grows the hull, a
    // point within the tolerance of a face (not only of its plane: past a sharp edge a point
    // can be far from the hull and still near every plane) counts as inside and is never added;
    // the hull only grows, so it stays within the tolerance of the final hull. Then faces within
    // the tolerance of one plane, all facing its way, are merged into one polygon, and vertices
    // inside such a polygon dropped. Last, each merged face is made flat: its corners move
    // outward onto the plane through its group's highest point (a corner on two or three merged
    // faces to where their planes meet), by no more than the tolerance; a corner that can't is
    // split into points where three of its planes meet, or stays. When every corner moved, the
    // merged faces with their moved corners are the lean hull; otherwise the hull of the moved
    // points, with the vertices the merge dropped (kept where they stand above a corner that
    // stayed). Its faces are flat to rounding, so that the edges are its own and a support climb
    // over them is exact. A mesh whose flat sides are a little noisy (scanned, remeshed, meshed
    // in float) keeps each side as one face rather than many slivers, so a contact manifold
    // rests on the whole side, and the hull is smaller. It lies within the tolerance of the full
    // hull both ways, on thin and few-point inputs too. Measured against the merge alone,
    // without the flat faces: about twice the build time for points on a sphere (1.8 times at
    // 40 points), half again for 1,000 to 5,000 points on a box, and up to 4% more vertices on
    // curved shapes.
    //
    // Memory, for n points: `out` gets at most 132 bytes per hull vertex plus 352; the vertices
    // can number a few more than n where corners are split. `scratch` as make_convex_hull's,
    // plus the face lists and the merge's lists (about 80 bytes per hull vertex), then the moved
    // points (up to ten per hull vertex, plus the vertices the merge dropped) and a second build
    // of their hull. `interior` as make_convex_hull's.
    //
    // `tolerance`: relative to half the bounding box's diagonal, as above. The default,
    // hull_default_tolerance, joins a side with noise of 1e-4 on a unit box. 0 turns the
    // simplification off: the hull then has make_convex_hull's vertices and faces, only coplanar
    // triangles merged.
    const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown, fp64 tolerance = hull_default_tolerance
    );

  } // namespace geometric
} // namespace styx

#include "hull.inl"
