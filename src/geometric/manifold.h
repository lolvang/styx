#pragma once
#include "contact.h"

namespace styx {
  namespace geometric {
    // A contact manifold: up to four points that together hold two shapes resting on each other,
    // where contact() gives one. It starts from contact()'s normal, takes the feature of each core
    // that faces the other (a point, an edge, or a polygon: a box face, a cap, a hull face), clips
    // one feature against the other on the contact plane, and keeps the clipped points that are
    // within the margin of touching, reduced to four that keep the deepest and span the largest
    // area. Round features (spheres, ellipsoids, a tilted cylinder's rim) give one point, the
    // contact's.
    //
    // The reference feature, the one clipped against, is the polygon whose normal is closest to
    // the contact normal, A's unless B's is clearly closer, so equal faces don't swap between
    // frames. Caps, discs and ellipses are polygons of 8 vertices, the first at the deepest point.
    // The features are those of the shapes the margin makes (contact.h), so on a box with a
    // radius below the margin the points sit the margin in from the corners.
    //
    // Face against face (the other feature a polygon within about 11.5 degrees of the normal),
    // the clipped polygon is also cut where it leaves the margin, so a face tilted on a larger
    // one keeps the part of it within the margin, not only the corners there. Edges and steeper
    // faces keep only their points within the margin.
    //
    // A hull's face may be a group make_hull_data merged, its corners up to the merge
    // tolerance off one plane (hull.h): they are moved onto the plane through the outermost of
    // them, so the points may lie that far off the hull.

    // One point: point_a - point_b == normal * distance, except where two edges lie side by side
    // (capsules, a cylinder on its side against an edge), where the points are the edges'
    // closest and may also differ across the normal, by at most the margin.
    struct manifold_point {
      vec3 point_a;  // on A's surface
      vec3 point_b;  // on B's surface
      fp64 distance; // along the normal; minus the depth where they overlap
    };

    struct manifold_res {
      contact_res    contact; // the contact it grew from
      vec3           normal;  // from B towards A: contact.normal, or the snapped face normal
      uint32         count;   // 0 when the shapes are apart, else 1 to 4
      manifold_point points[4];
    };

    // margin and direction as contact(). snap_angle (radians): when the reference face's normal
    // is within this angle of the contact normal, the manifold uses the face normal, so a box
    // resting on a face has an exact normal; 0 turns it off. Points that are more than the margin
    // apart are dropped. Memory: scratch as contact(), plus a few hundred bytes for the features
    // (a hull's face 4 bytes per hull vertex more), all given back before returning.
    manifold_res manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 ), fp64 snap_angle = 0
    );
  } // namespace geometric
} // namespace styx

#include "manifold.inl"
