#pragma once

#include "../helpers/compiler.inl"
#include "../vecmath/vecmath.h"

// The point furthest from a line, a plane or a point, among many points. Quickhull finds
// its first tetrahedron with these when it doesn't start from the 26 directions' extremes.
//
// Each comes in two layouts with the same answers: an array of vec3s, and separate x, y and z
// arrays (point i is x[i], y[i], z[i]). The arrays are up to half as fast again at v3 and v4 from
// about 64 points, and about the same for few points; copying vec3s into arrays for one or two
// scans costs more than it saves.

namespace styx {
  namespace batch {

    // The first point (the lowest index on a tie) at the largest distance, and that distance.
    // Index 0 and distance -1 when there is none: n = 0, or points that aren't numbers.
    struct furthest_point {
      uint32 index;
      fp64   distance;
    };

    // The point furthest from the line through a with direction u (length 1): the distance of p
    // is len( d - u * dot( d, u ) ) with d = p - a. With `distances`, every point's distance is
    // written there too (n values), at about the same speed.
    furthest_point furthest_from_line(
      const vec3 *points, usize n, const vec3 &a, const vec3 &u, fp64 *distances = nullptr
    );
    furthest_point furthest_from_line(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &u,
      fp64 *distances = nullptr
    );

    // The point furthest from the plane through a with this normal (length 1), on either side:
    // the distance of p is fabs( dot( p - a, normal ) ). `distances` as above.
    furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &a, const vec3 &normal, fp64 *distances = nullptr
    );
    furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &normal,
      fp64 *distances = nullptr
    );

    // The point furthest from the plane dot( normal, p ) = offset, on either side: the distance of
    // p is fabs( dot( normal, p ) - offset ).
    furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &normal, fp64 offset
    );
    furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &normal, fp64 offset
    );

    // The point p that makes the largest triangle with a and b, which is the one furthest from
    // their line. The distance returned is that of p from the line, squared, times | b - a |^2:
    // len_sqr( cross( b - a, p - a ) ), which takes no division or square root.
    furthest_point largest_triangle( const vec3 *points, usize n, const vec3 &a, const vec3 &b );
    furthest_point largest_triangle(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &b
    );

    // The point furthest from c among those whose value (values[i]) is at least floor. The
    // distance returned is squared: dot( p - c, p - c ).
    furthest_point furthest_from_point(
      const vec3 *points, usize n, const vec3 &c, const fp64 *values, fp64 floor
    );
    furthest_point furthest_from_point(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *values,
      fp64 floor
    );

    // For each side of a box, the point furthest from c (the first on a tie) among those on the
    // side or beyond it: x <= side[0], x >= side[1], y <= side[2], y >= side[3], z <= side[4],
    // z >= side[5]. from[k] is a point to start side k from: it stays unless another stands
    // strictly further from c.
    struct side_points {
      uint32 index[6];
    };
    side_points furthest_at_sides(
      const vec3 *points, usize n, const vec3 &c, const fp64 *side, const uint32 *from
    );
    side_points furthest_at_sides(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *side,
      const uint32 *from
    );
  } // namespace batch
} // namespace styx

#include "distances.inl"
