#pragma once

#include "../helpers/compiler.inl"
#include "../vecmath/vecmath.h"

// Extremes along the 26 directions with components in { -1, 0, 1 }: for each, the first point
// furthest along it. Used for the first simplex of a convex hull, the start table of a hull's
// support function, and bounding boxes along those directions.
//
// In all of these a point whose value is NaN is passed over, wherever it lies. When every point's
// is, an index is 0, and extents_along's least is above its most (plus and minus infinity).

namespace styx {
  namespace batch {

    // The 13 pairs of opposite directions with components in { -1, 0, 1 }, pair k along d[k] and
    // against it, in this order: the axes and the corner diagonals first, then the edge
    // diagonals.
    //    0 z         1 y         2 x
    //    3 x-y-z     4 x-y+z     5 x+y-z     6 x+y+z
    //    7 y-z       8 y+z       9 x-y      10 x-z      11 x+z      12 x+y
    // A point's value along d[k] is the plain sum or difference of its coordinates written
    // there, in that order, which is also its dot product with d[k] (exact for those
    // components).
    constexpr uint32 direction_pairs = 13;
    vec3             direction_of_pair( uint32 k );

    // For each pair, the first point furthest along its direction and the first furthest
    // against it (the lowest index on a tie).
    struct direction_extremes_res {
      uint32 along[direction_pairs];
      uint32 against[direction_pairs];
    };

    // Point i is points[i], n > 0. Only the first `pairs` pairs are computed (3: the axes, 7:
    // with the corner diagonals, or 13); the others are left 0.
    direction_extremes_res direction_extremes(
      const vec3 *points, usize n, uint32 pairs = direction_pairs
    );

    // Point i is ( x[i], y[i], z[i] ), n > 0; otherwise as above.
    direction_extremes_res direction_extremes(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, uint32 pairs = direction_pairs
    );

    // The index i of the point ( x[i], y[i], z[i] ) furthest along d, among n points: the one
    // with the largest ( x[i] d.x + y[i] d.y ) + z[i] d.z, computed with separate multiplies and
    // additions at every level. If several points tie, the lowest i wins. 0 for n = 0. A support
    // function's search over a convex shape's vertices.
    uint32 furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d );

    // The same over fp32 arrays, each value widened to fp64 as it loads: the answer is exactly
    // the fp64 arrays' answer on the widened values, at every level. A float hull's support.
    uint32 furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d );

    // The same answer computed mostly in fp32: bound is at least every |x[i]|, |y[i]| and |z[i]|
    // (a hull's largest coordinate). From the level's threshold on (320 points at avx and up, 112
    // at v1 and v2, 40 in the scalar build) it finds in fp32 every point that could be the
    // furthest, with a margin from bound, and decides those in fp64; below, the widened scan.
    // Either way the answer is the overload above's, exactly; from a few hundred points it takes a
    // third to a half of the time (explorations/mixed_precision). Many points within fp32's
    // resolution of the furthest, as on a large flat face seen along its normal, are each decided
    // in fp64 and slow it down.
    uint32 furthest_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    );

    // EXPERIMENT (explorations/fp32_support): the same computed in fp32 only, in one pass; where
    // values tie to within fp32's rounding it may pick a point a little short of the furthest.
    uint32 furthest_along_in_fp32(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    );

    // The same over points[0] to points[n - 1], with the same formula and answer. Slower than the
    // arrays above (about 1.75 times at avx, the transpose's shuffles), but for data that comes as
    // vec3s it saves building them; at AVX-512 it takes 8 points a register.
    uint32 furthest_along( const vec3 *points, usize n, const vec3 &d );

    // How far points reach along three directions and against them: the least and the most of
    // ( x[i] d.x + y[i] d.y ) + z[i] d.z over the points, with d the rows of m in turn. So the
    // points turned by m lie in the box from least to most. One pass for all six, computed as
    // furthest_along does; n > 0. A zero is always +0. The fp32 arrays are widened as they load.
    struct extents_res {
      vec3 least, most;
    };
    extents_res extents_along(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const mat3 &m
    );
    extents_res extents_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const mat3 &m
    );
    // The same over points[0] to points[n - 1], with the same result; vec3f is widened too.
    extents_res extents_along( const vec3 *points, usize n, const mat3 &m );
    extents_res extents_along( const vec3f *points, usize n, const mat3 &m );
  } // namespace batch
} // namespace styx

#include "extremes.inl"
