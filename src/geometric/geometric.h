#pragma once

#include "../vecmath/vecmath.h"

namespace styx {
  namespace geometric {
    using vecmath::vec3;


    inline vec3 barycentric( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c ) {
      auto abc = 1 / dot( a, cross( b, c ) );
      auto bcp = dot( b, cross( c, p ) );
      auto cap = dot( c, cross( a, p ) );
      auto abp = dot( a, cross( b, p ) );
      auto u   = bcp * abc;
      auto v   = cap * abc;
      auto w   = abp * abc;
      return vec3( u, v, w );
    }

    inline vec3 maxsupport( const vec3 &dir, const vec3 &sup1, const vec3 &sup2 ) {
      return dot( dir, sup1 ) > dot( dir, sup2 ) ? sup1 : sup2;
    }

    // p is a point on the ray
    // d is the direction of the ray
    // a,b,c are the vertices of the triangle
    // if line_triangle_test returns 1 result will be the point of intersection
    inline int line_triangle_test( const vec3 &p, const vec3 &d, const vec3 &a, const vec3 &b,
                                   const vec3 &c, vec3 *result, vec3 *barycent ) {
      vec3 ab, ac, n, s, q;
      fp64 f, g, t, u, v;
      ab = b - a;
      ac = c - a;
      n  = cross( d, ac );
      g  = dot( ab, n );
      if( math::close( g, 0 ) ) {
        return 0;
      }
      f = 1.f / g;
      s = p - a;
      u = f * dot( s, n );
      if( u < 0 || u > 1.f ) {
        return 0;
      }
      q = cross( s, ab );
      v = f * dot( d, q );
      if( v < 0.f || ( u + v ) > 1.f ) {
        return 0;
      }
      t = f * dot( ac, q );
      if( result ) *result = p + d * t;
      if( barycent ) *barycent = vec3( 1 - u - v, u, v );
      return 1;
    }
  } // namespace geometric
} // namespace styx