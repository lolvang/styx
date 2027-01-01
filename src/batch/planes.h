#pragma once

#include "../helpers/compiler.inl"
#include "../vecmath/vecmath.h"

// Operations of points against planes.

namespace styx {
  namespace batch {

    // For each of n points, the plane among m that it lies furthest above, if more than floor.
    // Point i is xyz[i s], xyz[i s + 1] and xyz[i s + 2], where s is the stride in doubles (4
    // for vec3s, and for records that start with x, y and z like them). Plane k is nx[k], ny[k],
    // nz[k] and no[k]: a point's distance above it is ( nx x + ny y ) + nz z - no, with separate
    // multiplies and additions at every level. Writes the plane to plane[i] (m for none) and the
    // distance to distance[i] (floor for none); on a tie the first plane wins. Quickhull hands
    // its points to faces this way.
    //
    // few_above is a hint that changes the speed, not the results: with it, each group of points
    // first only asks whether a point lies above a plane, 8 planes at a time, and looks for the
    // furthest plane from the first 8 where one does. That is faster when most points lie below
    // every plane (the input against a first polytope, say) and slower when most lie above one.
    void furthest_planes(
      const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
      const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above = false
    );
  } // namespace batch
} // namespace styx

#include "planes.inl"
