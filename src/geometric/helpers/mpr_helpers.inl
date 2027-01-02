#pragma once

// The portal discovery and refinement below were written after libccd's src/mpr.c
// (github.com/danfis/libccd), whose licence asks for its notice to be kept:
//
// libccd
// -------
//
// Copyright (c)2010-2012 Daniel Fiser <danfis@danfis.cz>,
// Intelligent and Mobile Robotics Group, Department of Cybernetics,
// Faculty of Electrical Engineering, Czech Technical University in Prague.
// All rights reserved.
//
//
// This work was supported by SYMBRION and REPLICATOR projects.
// The SYMBRION project is funded by European Commission within the work
// "Future and Emergent Technologies Proactive" under grant agreement no.
// 216342.
// The REPLICATOR project is funded within the work programme "Cognitive
// Systems, Interaction, Robotics" under grant agreement no. 216240.
// http://www.symbrion.eu/
// http://www.replicators.eu/
//
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//  - Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
//
//  - Redistributions in binary form must reproduce the above copyright
//    notice, this list of conditions and the following disclaimer in the
//    documentation and/or other materials provided with the distribution.
//
//  - Neither the name of the University nor the names of its contributors
//    may be used to endorse or promote products derived from this software
//    without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <cfloat>

#include "gjk_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      // MPR stops refining when the support point in the portal's normal is within this of the
      // portal, relative to the size of A - B there.
      constexpr fp64   mpr_relative_tolerance = 1e-9;
      constexpr uint32 mpr_max_iterations     = 128;

      // The prepared shape with its radius: MPR works on the whole shape, not the core.
      inline gjk_shape mpr_prepare( const shape &s ) {
        gjk_shape p   = gjk_prepare( s );
        p.core.radius = s.core.radius;
        return p;
      }

      inline vec3 mpr_unit( const vec3 &v ) { return v / len( v ); }

      // Whether value h in direction n (any length), a dot product with n, is more than the
      // distance d >= 0: compared in squares, without the length of n.
      inline bool mpr_beyond( fp64 h, const vec3 &n, fp64 d ) {
        return h > 0 && h * h > d * d * dot( n, n );
      }

      // What portal discovery found.
      enum mpr_found : uint32 {
        mpr_apart  = 0, // the origin is outside A - B
        mpr_portal = 1, // v[1], v[2], v[3] form a portal the ray from v[0] to the origin crosses
        mpr_on_ray = 2, // the origin lies on the segment v[0] to v[1]
        mpr_flat   = 3, // A - B has no extent across v[0], v[1]: MPR can't decide
      };

      // The state of one query: v[0] the interior point, v[1..3] the portal, v[4] the support point
      // that refinement tries next.
      struct mpr_state {
        gjk_vertex v[5];
        vec3       n; // the last direction searched in (not of length 1): one in which A - B has
                      // no extent when it is flat
        fp64   eps;   // rounding at the size of A - B: the shapes' touch_slack
        uint32 iterations;
        uint32 held; // when discovery or refinement ends, v[1..held] are support points, and
                     // v[held + 1] is the one that leaves the origin outside when it is
      };

      // The portal's normal, away from v[0] (not of length 1).
      inline vec3 mpr_portal_normal( const mpr_state &s ) {
        return cross( s.v[2].w - s.v[1].w, s.v[3].w - s.v[1].w );
      }

      // Replaces a portal vertex with v4 so that the ray from v[0] through the origin still
      // crosses the portal.
      inline void mpr_expand( mpr_state &s, const gjk_vertex &v4 ) {
        const vec3 x = cross( v4.w, s.v[0].w );
        if( dot( s.v[1].w, x ) > 0 ) {
          if( dot( s.v[2].w, x ) > 0 ) {
            s.v[1] = v4;
          } else {
            s.v[3] = v4;
          }
        } else {
          if( dot( s.v[3].w, x ) > 0 ) {
            s.v[2] = v4;
          } else {
            s.v[1] = v4;
          }
        }
      }

      // Whether v4 lies no further out along the unit normal n than the portal does (within the
      // tolerance): then the portal is on the boundary of A - B.
      inline bool mpr_reached( const mpr_state &s, const gjk_vertex &v4, const vec3 &n ) {
        const fp64 d4  = dot( v4.w, n );
        fp64       gap = d4 - dot( s.v[1].w, n );
        const fp64 g2  = d4 - dot( s.v[2].w, n );
        const fp64 g3  = d4 - dot( s.v[3].w, n );
        gap            = g2 < gap ? g2 : gap;
        gap            = g3 < gap ? g3 : gap;
        const fp64 tol = mpr_relative_tolerance * ( d4 > 0 ? d4 : -d4 );
        return gap <= ( tol > s.eps ? tol : s.eps );
      }

      // Ends discovery or refinement, with what it leaves in the state.
      inline mpr_found mpr_end( mpr_state &s, mpr_found found, const vec3 &n, uint32 held ) {
        s.n    = n;
        s.held = held;
        return found;
      }

      // Finds a portal: three support points whose triangle the ray from the interior point v[0]
      // towards the origin crosses (the first phase of MPR).
      inline mpr_found mpr_discover( const gjk_shape &a, const gjk_shape &b, mpr_state &s ) {
        s.iterations       = 0;
        s.v[0].a           = a.position;
        s.v[0].b           = b.position;
        s.v[0].w           = a.position - b.position;
        s.eps              = touch_slack( a.position, b.position );
        const bool centred = dot( s.v[0].w, s.v[0].w ) <= s.eps * s.eps;
        if( centred ) {
          // The centres coincide, so the origin is inside: a nearby point serves as the interior
          // point, unless A - B has no extent towards it.
          s.v[0].w = vec3( 16 * s.eps, 0, 0 );
        }

        vec3 n = -s.v[0].w;
        s.v[1] = minkowski_support( a, b, n );
        if( dot( s.v[1].w, n ) <= 0 ) {
          if( centred ) {
            return mpr_end( s, mpr_flat, vec3( 1, 0, 0 ), 1 );
          }
          return mpr_end( s, mpr_apart, n, 0 );
        }
        n              = cross( s.v[0].w, s.v[1].w );
        const vec3 ray = s.v[1].w - s.v[0].w;
        if( dot( n, n ) <= s.eps * s.eps * dot( ray, ray ) ) {
          return mpr_end( s, mpr_on_ray, n, 1 ); // v[0], the origin and v[1] are in line, v[1]
                                                 // beyond the origin
        }
        s.v[2] = minkowski_support( a, b, n );
        // Within rounding of the plane counts as nothing beyond it, or A - B without volume (a
        // point and a segment) could pass for a portal on rounding errors.
        if( !mpr_beyond( dot( s.v[2].w, n ), n, s.eps ) ) {
          // Nothing beyond the plane through v[0], v[1] and the origin: the origin is outside,
          // unless A - B is flat in that plane.
          const gjk_vertex o = minkowski_support( a, b, -n );
          if(
            !mpr_beyond( dot( o.w, -n ), n, s.eps ) && !mpr_beyond( dot( s.v[2].w, -n ), n, s.eps )
          ) {
            return mpr_end( s, mpr_flat, n, 2 );
          }
          return mpr_end( s, mpr_apart, n, 1 );
        }
        n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        if( dot( n, s.v[0].w ) > 0 ) {
          const gjk_vertex t = s.v[1];
          s.v[1]             = s.v[2];
          s.v[2]             = t;
          n                  = -n;
        }
        for( ;; ) {
          if( s.iterations == mpr_max_iterations ) {
            return mpr_end( s, mpr_flat, n, 2 ); // no portal found: rounding, let GJK decide
          }
          ++s.iterations;
          s.v[3] = minkowski_support( a, b, n );
          if( !mpr_beyond( dot( s.v[3].w, n ), n, s.eps ) ) {
            return mpr_end( s, mpr_apart, n, 2 );
          }
          if( dot( cross( s.v[1].w, s.v[3].w ), s.v[0].w ) < 0 ) {
            s.v[2] = s.v[3]; // the origin is outside the face v0, v1, v3
          } else if( dot( cross( s.v[3].w, s.v[2].w ), s.v[0].w ) < 0 ) {
            s.v[1] = s.v[3]; // the origin is outside the face v0, v3, v2
          } else {
            return mpr_end( s, mpr_portal, n, 3 );
          }
          n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        }
      }

      // Refines a portal until the origin is on its inner side, so inside the tetrahedron with v[0]
      // (mpr_portal), or the support plane beyond it or the boundary of A - B leaves the origin
      // out (mpr_apart); mpr_flat at the iteration limit.
      inline mpr_found mpr_refine( const gjk_shape &a, const gjk_shape &b, mpr_state &s ) {
        for( ;; ) {
          const vec3 n = mpr_portal_normal( s );
          if( dot( s.v[1].w, n ) >= 0 ) {
            return mpr_end( s, mpr_portal, n, 3 );
          }
          if( s.iterations == mpr_max_iterations ) {
            return mpr_end( s, mpr_flat, n, 3 );
          }
          ++s.iterations;
          s.v[4]       = minkowski_support( a, b, n );
          const fp64 l = len( n );
          if( dot( s.v[4].w, n ) < 0 || l == 0 || mpr_reached( s, s.v[4], n / l ) ) {
            return mpr_end( s, mpr_apart, n, 3 );
          }
          mpr_expand( s, s.v[4] );
        }
      }

      // The answer when MPR can't decide (A - B without volume): GJK's.
      inline bool mpr_fallback( const gjk_shape &a, const gjk_shape &b ) {
        gjk_shape ca   = a;
        gjk_shape cb   = b;
        ca.core.radius = 0;
        cb.core.radius = 0;
        return gjk( ca, cb, vec3( 0, 0, 0 ), a.core.radius + b.core.radius ).intersect;
      }

      // Whether the shapes intersect.
      inline bool mpr_intersect( const gjk_shape &a, const gjk_shape &b ) {
        mpr_state s;
        mpr_found f = mpr_discover( a, b, s );
        if( f == mpr_portal ) {
          f = mpr_refine( a, b, s );
        }
        if( f == mpr_flat ) {
          return mpr_fallback( a, b );
        }
        return f != mpr_apart;
      }

      // The depth estimate and its points.
      struct mpr_run {
        bool   intersect;
        bool   converged;
        uint32 iterations;
        fp64   depth;   // along the normal, >= 0
        vec3   normal;  // length 1, from B towards A
        vec3   point_a; // A's and B's points: point_a - point_b == -normal * depth
        vec3   point_b;
      };

      // The result at the portal, which lies on the boundary of A - B: its plane is a supporting
      // plane there, so the depth is the origin's distance to it along its normal. The points
      // come from the point of the portal closest to the origin's projection onto it, as weights
      // of the corners, so they stay on their shapes; when the projection falls outside the
      // portal, point_a - point_b differs from normal * distance sideways by that much.
      inline mpr_run mpr_at_portal( const mpr_state &s, mpr_run r ) {
        const vec3 n = mpr_unit( mpr_portal_normal( s ) );
        r.depth      = dot( s.v[1].w, n );
        r.depth      = r.depth > 0 ? r.depth : 0;
        r.normal     = -n;
        gjk_vertex t[3];
        for( uint32 k = 0; k < 3; ++k ) {
          t[k]   = s.v[k + 1];
          t[k].w = s.v[k + 1].w - n * r.depth; // moved so that the projection is the origin
        }
        const gjk_sub w = gjk_triangle( t, 0, 1, 2 );
        r.point_a       = t[w.index[0]].a * w.weight[0];
        r.point_b       = t[w.index[0]].b * w.weight[0];
        for( uint32 k = 1; k < w.count; ++k ) {
          r.point_a += t[w.index[k]].a * w.weight[k];
          r.point_b += t[w.index[k]].b * w.weight[k];
        }
        return r;
      }

      // Whether the shapes intersect and, if they do, a depth: the portal the ray from the
      // interior point (the centres' difference) through the origin crosses is pushed out to the
      // boundary of A - B, and the depth is along its normal. An estimate: the least depth may be
      // along another direction.
      inline mpr_run mpr_penetration( const gjk_shape &a, const gjk_shape &b ) {
        mpr_run r;
        r.intersect  = false;
        r.converged  = true;
        r.iterations = 0;
        r.depth      = 0;
        r.normal     = vec3( 0, 0, 0 );
        r.point_a    = vec3( 0, 0, 0 );
        r.point_b    = vec3( 0, 0, 0 );

        mpr_state  s;
        mpr_found  f     = mpr_discover( a, b, s );
        const bool found = f == mpr_portal;
        if( found ) {
          f = mpr_refine( a, b, s );
        }
        r.iterations = s.iterations;
        if( f == mpr_apart ) {
          return r;
        }
        if( f == mpr_on_ray ) {
          r.intersect = true;
          r.depth     = len( s.v[1].w );
          r.normal    = -s.v[1].w / r.depth;
          r.point_a   = s.v[1].a;
          r.point_b   = s.v[1].b;
          return r;
        }
        if( f == mpr_flat ) {
          r.intersect = mpr_fallback( a, b );
          r.converged = !found;
          if( r.intersect && !found ) {
            r.normal  = mpr_unit( s.n ); // no extent across it: no depth
            r.point_a = s.v[1].a;        // any support point lies in that plane
            r.point_b = s.v[1].b;
          }
          return r;
        }
        r.intersect = true;
        for( ;; ) { // the origin is inside: the portal only moves out to the boundary
          const vec3 n = mpr_portal_normal( s );
          const fp64 l = len( n );
          if( s.iterations == mpr_max_iterations || l == 0 ) {
            r.converged = false;
            break;
          }
          ++s.iterations;
          const gjk_vertex v4 = minkowski_support( a, b, n );
          if( mpr_reached( s, v4, n / l ) ) {
            break;
          }
          mpr_expand( s, v4 );
        }
        r.iterations = s.iterations;
        return mpr_at_portal( s, r );
      }

      // How MPR on the cores ended (mpr_core).
      enum mpr_core_end : uint32 {
        mpr_core_far    = 0, // the shapes, radii included, are apart
        mpr_core_inside = 1, // the cores overlap: s.v[0..3] holds the origin
        mpr_core_near   = 2, // the cores are apart but maybe within the radii, or MPR couldn't
                             // decide (flat A - B, the origin on its ray, the iteration limit)
      };

      // MPR on the cores, what the MPR-first queries start with. seed() is the support points
      // found (never the interior point v[0], which is not one), to start GJK from when near.
      struct mpr_core_run {
        mpr_core_end end;
        uint32       seeds;
        mpr_state    s;

        const gjk_vertex *seed() const { return s.v + 1; }
      };

      // MPR on the cores a and b (prepared with radius 0), into the run. Where the origin turns out
      // to lie outside the cores, the support point that shows it is tested against the radii: far
      // when it proves the shapes apart, and too far for the motion when there is one; else near.
      // radius is the sum of the shapes' radii.
      inline mpr_core_end mpr_core_walk(
        mpr_core_run &r, const gjk_shape &a, const gjk_shape &b, fp64 radius,
        const contact_motion *motion
      ) {
        mpr_state &s = r.s;
        mpr_found  f = mpr_discover( a, b, s );
        if( f == mpr_portal ) {
          f = mpr_refine( a, b, s );
        }
        // EPA needs a tetrahedron with volume. When A - B is flat (two crossing segments with one
        // centre), the interior point was moved a hair off its plane and the tetrahedron is flat
        // to rounding: GJK decides, and hands EPA its own simplex.
        if( f == mpr_portal && mpr_beyond( dot( s.v[1].w - s.v[0].w, s.n ), s.n, 64 * s.eps ) ) {
          return mpr_core_inside;
        }
        if( f == mpr_apart ) {
          const fp64 h     = dot( s.v[s.held + 1].w, s.n );
          const fp64 touch = radius + s.eps; // within rounding of touching is never far
          bool       apart = mpr_beyond( -h, s.n, touch );
          if( apart && motion != nullptr ) {
            const fp64 l = len( s.n );
            apart        = -h > touch * l + motion_reach( *motion, -s.n, l );
          }
          if( apart ) {
            return mpr_core_far;
          }
        }
        r.seeds = f == mpr_apart ? s.held + 1 : s.held;
        return mpr_core_near;
      }

      // The walk fills the run in place, as its 400 bytes are too many to copy at every exit.
      inline mpr_core_run mpr_core(
        const gjk_shape &a, const gjk_shape &b, fp64 radius, const contact_motion *motion = nullptr
      ) {
        mpr_core_run r;
        r.end = mpr_core_walk( r, a, b, radius, motion );
        return r;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
