#pragma once

#include "../collections/collections.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // A triangle mesh that approximates a shape, for drawing (debug rendering). It is in the
    // core's local space: draw it with the placed shape's rotation and position. Positions and
    // normals are floats, as renderers want them.
    struct debug_mesh {
      col::slice<vec3f>  positions;
      col::slice<vec3f>  normals; // length 1, one per position
      col::slice<uint32> indices; // three per triangle, counter-clockwise seen from outside
    };

    // Builds the mesh by sampling the support function: the vertices of a sphere mesh are
    // directions, each maps to the shape's furthest point in it, and the sphere's triangles are
    // kept. The sphere starts as an octahedron, so every local axis is sampled, and is split
    // evenly, a level at a time, until the shape's point at every edge's middle direction lies
    // within max_error of the segment between its ends' points. Points that land on the same spot
    // are merged, so a box's corners collapse their triangles onto its faces. Flat faces with a
    // curved rim (discs, ellipses, the caps of cylinders and frustums without rounding) are
    // rebuilt as a fan from their centre over their rim points. Smooth parts get the sampling
    // direction as their normal. At sharp points (edges, corners, flat faces, rims) each
    // triangle's corner gets the mean of the normals of the triangles there within 30 degrees
    // of its own, weighted by their angles: a box's faces keep their own normals, and the side
    // of a cylinder or cone, between two sharp rims, is smooth round the axis. At the tip of an
    // unrounded cone each triangle keeps its own normal.
    //
    // A combined core has no mesh of its own (it stops through STYX_MEM_FAIL): draw its parts.
    //
    // max_error is in the shape's units and must be above 0. max_triangles caps the sphere mesh,
    // so the mesh may stay coarser than max_error. The mesh goes to `out`; the work memory to
    // `scratch`, which must be another arena (the same one fails through STYX_MEM_FAIL) and
    // gets everything back before returning.
    //
    // Memory, with T = max_triangles (or 128, the fewest it starts from, if that is more): the
    // mesh has at most T triangles, and `out` gets at most 84 * T + 256 bytes (every corner a
    // vertex of its own); shared vertices make it about 28 bytes per triangle. An unrounded hull's
    // mesh is its faces: at most 36 bytes per entry of its face lists, plus 256. `scratch`, as
    // measured: about 25 KB at least (its lists grow in 4 KB blocks), then up to about 350
    // bytes per triangle of T when the error makes it refine to the budget.
    debug_mesh make_debug_mesh(
      const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
      uint32 max_triangles = 1 << 16
    );

  } // namespace geometric
} // namespace styx

#include "debug_mesh.inl"
