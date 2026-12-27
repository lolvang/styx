#pragma once

#include "../batch/batch.h"
#include "../vecmath/vecmath.h"

// No implicit fusion in the geometric code either, as in vecmath (see the pragma there): the
// collision algorithms branch on floating-point results, so a level must not change them by
// contracting a * b + c where the compiler chooses.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_GEOMETRIC_CONTRACT_OFF
#endif

#include "axis_box.h"
#include "box_tree.h"
#include "contact.h"
#include "debug_mesh.h"
#include "gjk.h"
#include "hull.h"
#include "layout.h"
#include "manifold.h"
#include "mpr.h"
#include "scene_file.h"
#include "shape.h"
#include "shape_bytes.h"

namespace styx {
  namespace geometric {

    inline vec3 barycentric( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c ) {
      fp64 abc = 1 / dot( a, cross( b, c ) );
      fp64 bcp = dot( b, cross( c, p ) );
      fp64 cap = dot( c, cross( a, p ) );
      fp64 abp = dot( a, cross( b, p ) );
      fp64 u   = bcp * abc;
      fp64 v   = cap * abc;
      fp64 w   = abp * abc;
      return vec3( u, v, w );
    }

    inline vec3 maxsupport( const vec3 &dir, const vec3 &sup1, const vec3 &sup2 ) {
      return dot( dir, sup1 ) > dot( dir, sup2 ) ? sup1 : sup2;
    }

    // Result of line_triangle_test. point and barycentric are only meaningful when hit is true
    // (otherwise they are 0).
    struct line_triangle_res {
      bool hit;         // the line crosses the triangle
      vec3 point;       // the intersection point
      vec3 barycentric; // the point's barycentric coordinates for ( a, b, c )
    };

    // Intersection of the line through p with direction d and the triangle a, b, c.
    inline line_triangle_res line_triangle_test(
      const vec3 &p, const vec3 &d, const vec3 &a, const vec3 &b, const vec3 &c
    ) {
      line_triangle_res res;
      res.hit         = false;
      res.point       = vec3( 0, 0, 0 );
      res.barycentric = vec3( 0, 0, 0 );

      vec3 ab = b - a;
      vec3 ac = c - a;
      vec3 n  = cross( d, ac );
      fp64 g  = dot( ab, n );
      if( close( g, 0.0 ) ) {
        return res; // line parallel to the triangle
      }
      fp64 f = 1.0 / g;
      vec3 s = p - a;
      fp64 u = f * dot( s, n );
      if( u < 0.0 || u > 1.0 ) {
        return res;
      }
      vec3 q = cross( s, ab );
      fp64 v = f * dot( d, q );
      if( v < 0.0 || ( u + v ) > 1.0 ) {
        return res;
      }
      fp64 t          = f * dot( ac, q );
      res.hit         = true;
      res.point       = p + d * t;
      res.barycentric = vec3( 1 - u - v, u, v );
      return res;
    }
  } // namespace geometric
} // namespace styx

#if defined( STYX_GEOMETRIC_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_GEOMETRIC_CONTRACT_OFF
#endif
