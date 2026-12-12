#pragma once

#include "../vecmath/vecmath.h"

namespace styx {
  namespace geometric {

    // The kinds of convex shape. Each is a core in its own local space, with its centre of mass
    // at the origin and its axis along y; a shape's radius rounds the core (the shape is the core
    // plus a sphere of that radius). The values are fixed, so a debugger's number maps to a name.
    // The names carry a shape_ prefix since a plain enum's names live in namespace geometric.
    enum shape_type : uint32 {
      shape_point     = 0, // a single point; with a radius, a sphere
      shape_segment   = 1, // a segment along y; with a radius, a capsule
      shape_rectangle = 2, // a rectangle in the xz-plane; with a radius, a lozenge
      shape_disc      = 3, // a disc in the xz-plane; with a radius, a wheel
      shape_ellipse   = 4, // an ellipse in the xz-plane
      shape_box       = 5, // a box; with a radius, a rounded box
      shape_ellipsoid = 6, // an ellipsoid
      shape_cylinder  = 7, // a cylinder along y
      shape_frustum   = 8, // a cone with its top cut off, along y; a cone when one radius is 0
    };

    // The core's parameters, one member per shape_type. No member assumes where the origin is
    // relative to the geometry beyond what its comment says, so a generator can move the origin
    // (the frustum stores both cap heights).
    union shape_params {
      fp64 values[4]; // every parameter at once; shape_params p = {} zeroes them all
      struct {
        fp64 half_length; // the ends are at y = +-half_length
      } segment;
      struct {
        fp64 half_x, half_z;
      } rectangle;
      struct {
        fp64 radius;
      } disc;
      struct {
        fp64 radius_x, radius_z;
      } ellipse;
      struct {
        fp64 half_x, half_y, half_z;
      } box;
      struct {
        fp64 radius_x, radius_y, radius_z;
      } ellipsoid;
      struct {
        fp64 half_height, radius; // the caps are at y = +-half_height
      } cylinder;
      struct {
        // the caps' heights, bottom_y < top_y; make_frustum sets them from one height, so
        // that the origin is the centre of mass
        fp64 bottom_y, top_y;
        fp64 bottom_radius, top_radius; // either may be 0 (a cone)
      } frustum;
    };

    // A shape in its own local space: what kind it is, its parameters (read the member type
    // names) and its rounding radius. Fill it through the generator functions below, so the type
    // and the parameters agree.
    struct shape_core {
      shape_type   type;
      fp64         radius;
      shape_params params;
    };

    // A shape placed in the world: its core turned by rotation and moved to position. position is
    // where the core's origin, its centre of mass, ends up. rotation must have length 1.
    struct shape {
      vec3       position;
      quat       rotation;
      shape_core core;
    };

    // Generator functions. They take the natural parameters, with position at the middle of the
    // shape's extent along its axis, and move the core onto its centre of mass themselves (only
    // the frustum moves; the other shapes are symmetric). Sizes must not be negative.
    shape make_point( const vec3 &position, fp64 radius = 0 );
    shape make_sphere( const vec3 &position, fp64 radius );
    shape make_segment(
      const vec3 &position, const quat &rotation, fp64 half_length, fp64 radius = 0
    );
    shape make_rectangle(
      const vec3 &position, const quat &rotation, fp64 half_x, fp64 half_z, fp64 radius = 0
    );
    shape make_disc(
      const vec3 &position, const quat &rotation, fp64 disc_radius, fp64 radius = 0
    );
    shape make_ellipse(
      const vec3 &position, const quat &rotation, fp64 radius_x, fp64 radius_z, fp64 radius = 0
    );
    shape make_box(
      const vec3 &position, const quat &rotation, const vec3 &half_extents, fp64 radius = 0
    );
    shape make_ellipsoid(
      const vec3 &position, const quat &rotation, const vec3 &radii, fp64 radius = 0
    );
    shape make_cylinder(
      const vec3 &position, const quat &rotation, fp64 half_height, fp64 cylinder_radius,
      fp64 radius = 0
    );
    // height must be above 0. position is the middle of the axis, half the height above the
    // bottom cap; the core moves so that the origin is the centre of mass, rounding included.
    shape make_frustum(
      const vec3 &position, const quat &rotation, fp64 height, fp64 bottom_radius, fp64 top_radius,
      fp64 radius = 0
    );

    // The point of the shape furthest in direction d (support mapping): a point p of the shape
    // with dot( p, d ) as large as possible. d need not have length 1; for d = 0 the result is
    // some point of the core. The core version works in the core's local space.
    vec3 support( const shape_core &core, const vec3 &d );
    vec3 support( const shape &s, const vec3 &d );

  } // namespace geometric
} // namespace styx

#include "shape.inl"
