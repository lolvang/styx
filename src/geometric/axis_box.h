#pragma once
#include "shape.h"

namespace styx {
  namespace geometric {
    // A box along the world's axes that holds a shape.
    struct axis_box {
      vec3 lower, upper;
    };
    // The same in floats, rounded outwards, for comparing many at once.
    struct axis_boxf {
      vec3f lower, upper;
    };

    // The smallest box that holds the shape. For a combined one it is the box round the eight boxes
    // at the top of its tree, which can be a little larger.
    axis_box box_of( const vec3 &position, const quat &rotation, const shape_core &core );
    axis_box box_of( const shape &s );

    // The box with `by` more to every side.
    axis_box grown( axis_box b, fp64 by );
    // A box with all it passes over as it goes d.
    axis_box swept( axis_box b, const vec3 &d );
    // The smallest box that holds both. Where a side of b isn't a number, neither is the result's.
    axis_box  joined( const axis_box &a, const axis_box &b );
    axis_boxf joined( const axis_boxf &a, const axis_boxf &b );
    void      shift_box( axis_box &b, const vec3 &by );
    void      shift_box( axis_boxf &b, const vec3 &by ); // rounded outwards

    // Whether they touch or overlap.
    bool boxes_meet( const axis_box &a, const axis_box &b );
    // Whether the point is within `gap` of the box.
    bool in_box( const vec3 &p, const axis_box &b, fp64 gap );
    // Whether a holds b, and so also b rounded outwards. Never when b has a coordinate that isn't
    // a number.
    bool holds( const axis_boxf &a, const axis_box &b );

    // To floats, outwards. Anything further out than 1e18 is moved in to it, which keeps the
    // order of any two numbers, so boxes that met still do; and no area is more than a float
    // holds. A box with a coordinate that isn't a number meets nothing, so where it lies is no
    // matter.
    axis_boxf rounded_out( const axis_box &b );
    // Lower above upper: it meets nothing, and joined to a box it adds nothing.
    axis_boxf empty_box();
    // Half the surface; 0 for an empty box.
    fp32 area_of( const axis_boxf &b );
  } // namespace geometric
} // namespace styx

#include "axis_box.inl"
