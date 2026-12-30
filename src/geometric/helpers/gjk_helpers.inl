#pragma once
#include <cfloat>

#include "../shape.h"
#include "hooks.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      // GJK stops when the distance's relative error is below this: |v|^2 - v.w <= it * |v|^2
      // bounds the gap between |v| (an upper bound) and v.w / |v| (a lower bound).
      constexpr fp64 gjk_relative_tolerance = 1e-12;
      // The cores count as touching when |v| is below this times the largest simplex vertex,
      // where rounding keeps |v| from reaching 0 (the square of 1e-12).
      constexpr fp64   gjk_touch_tolerance = 1e-24;
      constexpr uint32 gjk_max_iterations  = 128;

      // How far apart two shapes at positions pa and pb may be computed and still count as
      // touching: the rounding in their support values, at MPR's scale (64 ulps of the
      // positions' size). An exact touch lands within it on either side, so without it a resting
      // pair whose rounding happens to fall outside would read as apart, with no normal.
      inline fp64 touch_slack( const vec3 &pa, const vec3 &pb ) {
        return 64 * DBL_EPSILON * ( len( pa ) + len( pb ) + 1 );
      }

      // A shape prepared for a query: its core without the radius, and its rotation as a matrix,
      // made once (the support function turns the direction in and the point out).
      struct gjk_shape {
        mat3       rotation;
        vec3       position;
        shape_core core;
        fp64       _pad[6]; // unused: makes the padding to mat3's 64-byte alignment explicit
                            // (MSVC warns about implicit padding)
      };

      inline gjk_shape gjk_prepare( const shape &s ) {
        gjk_shape g;
        g.core        = s.core;
        g.core.radius = 0;
        g.rotation    = mat3( s.rotation );
        g.position    = s.position;
        return g;
      }

      // The core's furthest point in world direction d: d * rotation is the direction in the
      // core's local space (the transpose turns it back).
      inline vec3 gjk_support( const gjk_shape &s, const vec3 &d ) {
        STYX_HOOK_SUPPORT_CALL();
        return s.position + s.rotation * support( s.core, d * s.rotation );
      }

      // A simplex vertex: the point of the Minkowski difference A - B and the points of A and
      // B it came from, for the witness points.
      struct gjk_vertex {
        vec3 w, a, b;
      };

      // The signed-volume step's answer: which simplex vertices span the closest point, their
      // barycentric weights in the order given, and the closest point itself. The point is the
      // origin's projection onto the segment or the triangle's plane, not the weighted sum of
      // the vertices: on a long, thin simplex (a flat part of A - B, where supports jump between
      // the ends of an edge) the weights carry rounding times the vertices' length, which tilts
      // the sum by far more than the projection's error.
      struct gjk_sub {
        uint32 count;
        uint32 index[4];
        fp64   weight[4];
        vec3   point;
      };

      inline bool gjk_same_sign( fp64 a, fp64 b ) {
        return ( a > 0 && b > 0 ) || ( a < 0 && b < 0 );
      }

      inline gjk_sub gjk_one( uint32 i ) {
        gjk_sub r;
        r.count     = 1;
        r.index[0]  = i;
        r.weight[0] = 1;
        return r;
      }

      inline gjk_sub gjk_one( const gjk_vertex *s, uint32 i ) {
        gjk_sub r = gjk_one( i );
        r.point   = s[i].w;
        return r;
      }

      inline vec3 gjk_point( const gjk_vertex *, const gjk_sub &r ) { return r.point; }

      // The axis along which |a| is largest (the first, on a tie).
      inline uint32 gjk_largest_axis( const vec3 &a ) {
        const fp64 x = a.x < 0 ? -a.x : a.x;
        const fp64 y = a.y < 0 ? -a.y : a.y;
        const fp64 z = a.z < 0 ? -a.z : a.z;
        if( x >= y && x >= z ) {
          return 0;
        }
        return y >= z ? 1 : 2;
      }

      // The closest point to the origin on segment i, j. The origin is projected onto the
      // line, and the weights come from the coordinate along which the segment is longest,
      // which keeps them accurate (Montanari et al.'s S1D).
      inline gjk_sub gjk_segment( const gjk_vertex *s, uint32 i, uint32 j ) {
        const vec3 a  = s[i].w;
        const vec3 b  = s[j].w;
        const vec3 t  = b - a;
        const fp64 tt = dot( t, t );
        if( tt == 0 ) {
          return gjk_one( s, i );
        }
        const vec3   p  = a - t * ( dot( a, t ) / tt );
        const uint32 k  = gjk_largest_axis( t );
        const fp64   mu = a( k ) - b( k );
        const fp64   ca = p( k ) - b( k ); // a's weight times mu
        const fp64   cb = a( k ) - p( k ); // b's weight times mu
        if( gjk_same_sign( mu, ca ) && gjk_same_sign( mu, cb ) ) {
          gjk_sub r;
          r.count     = 2;
          r.index[0]  = i;
          r.index[1]  = j;
          r.weight[0] = ca / mu;
          r.weight[1] = cb / mu;
          r.point     = p;
          return r;
        }
        return gjk_one( s, gjk_same_sign( mu, ca ) ? i : j );
      }

      // Twice the signed area of p, q, r projected onto the plane of axes k and l.
      inline fp64 gjk_area( const vec3 &p, const vec3 &q, const vec3 &r, uint32 k, uint32 l ) {
        return ( q( k ) - p( k ) ) * ( r( l ) - p( l ) ) -
               ( q( l ) - p( l ) ) * ( r( k ) - p( k ) );
      }

      // The best of the candidates so far: the one closest to the origin, the first on a tie.
      struct gjk_best {
        gjk_sub sub; // count 0 until a candidate came
        fp64    dd;  // its squared distance
      };

      inline gjk_best gjk_none() {
        gjk_best b;
        b.sub.count = 0;
        b.dd        = 0;
        return b;
      }

      inline gjk_best gjk_closer( const gjk_vertex *s, const gjk_best &best, const gjk_sub &r ) {
        const vec3 v = gjk_point( s, r );
        const fp64 d = dot( v, v );
        if( best.sub.count == 0 || d < best.dd ) {
          gjk_best b;
          b.sub = r;
          b.dd  = d;
          return b;
        }
        return best;
      }

      // The closest point to the origin on triangle i, j, k. The origin is projected onto the
      // plane, and its weights come from signed areas in the coordinate plane where the
      // triangle's projection is largest (S2D). When a weight isn't positive, the origin lies
      // beyond the opposite edge, and the answer is on one of those edges. The plane's normal is
      // the cross product of the two shortest edges, from the corner opposite the longest: on a
      // sliver (two corners close, one far) the two long edges are nearly parallel, and their
      // cross product would lose the short edge's digits to rounding of the long ones.
      inline gjk_sub gjk_triangle( const gjk_vertex *s, uint32 i, uint32 j, uint32 k ) {
        const vec3 a   = s[i].w;
        const vec3 b   = s[j].w;
        const vec3 c   = s[k].w;
        const vec3 ab  = b - a;
        const vec3 bc  = c - b;
        const vec3 ca_ = a - c;
        const fp64 lab = dot( ab, ab ), lbc = dot( bc, bc ), lca = dot( ca_, ca_ );
        vec3       n, apex; // either way round: the projection and the axes don't depend on it
        if( lab >= lbc && lab >= lca ) {
          n    = cross( bc, ca_ ); // apex c
          apex = c;
        } else if( lbc >= lca ) {
          n    = cross( ca_, ab ); // apex a
          apex = a;
        } else {
          n    = cross( ab, bc ); // apex b
          apex = b;
        }
        const fp64 nn = dot( n, n );
        fp64       ca = 0, cb = 0, cc = 0, mu = 0;
        if( nn > 0 ) {
          const vec3   p = n * ( dot( apex, n ) / nn );
          const uint32 x = gjk_largest_axis( n );
          const uint32 u = x == 2 ? 0 : x + 1;
          const uint32 w = u == 2 ? 0 : u + 1;
          mu             = gjk_area( a, b, c, u, w );
          ca             = gjk_area( p, b, c, u, w );
          cb             = gjk_area( a, p, c, u, w );
          cc             = gjk_area( a, b, p, u, w );
          if( gjk_same_sign( mu, ca ) && gjk_same_sign( mu, cb ) && gjk_same_sign( mu, cc ) ) {
            gjk_sub r;
            r.count     = 3;
            r.index[0]  = i;
            r.index[1]  = j;
            r.index[2]  = k;
            r.weight[0] = ca / mu;
            r.weight[1] = cb / mu;
            r.weight[2] = cc / mu;
            r.point     = p;
            return r;
          }
        }
        gjk_best best = gjk_none();
        if( !gjk_same_sign( mu, ca ) ) {
          best = gjk_closer( s, best, gjk_segment( s, j, k ) );
        }
        if( !gjk_same_sign( mu, cb ) ) {
          best = gjk_closer( s, best, gjk_segment( s, i, k ) );
        }
        if( !gjk_same_sign( mu, cc ) ) {
          best = gjk_closer( s, best, gjk_segment( s, i, j ) );
        }
        return best.sub;
      }

      // The closest point to the origin in tetrahedron 0..3. The weights are the cofactors of
      // the 4x4 system [w0 w1 w2 w3; 1 1 1 1] * weights = [0 0 0 1] (Cramer's rule, S3D). All of
      // the determinant's sign: the origin is inside. Otherwise the faces whose opposite vertex
      // has a weight of the other sign face the origin, and the answer is on one of them.
      inline gjk_sub gjk_tetrahedron( const gjk_vertex *s ) {
        const vec3 w0 = s[0].w, w1 = s[1].w, w2 = s[2].w, w3 = s[3].w;
        const fp64 c0 = -dot( w1, cross( w2, w3 ) );
        const fp64 c1 = dot( w0, cross( w2, w3 ) );
        const fp64 c2 = -dot( w0, cross( w1, w3 ) );
        const fp64 c3 = dot( w0, cross( w1, w2 ) );
        const fp64 m  = c0 + c1 + c2 + c3;
        if(
          gjk_same_sign( m, c0 ) && gjk_same_sign( m, c1 ) && gjk_same_sign( m, c2 ) &&
          gjk_same_sign( m, c3 )
        ) {
          gjk_sub r;
          r.count = 4;
          for( uint32 k = 0; k < 4; ++k ) {
            r.index[k] = k;
          }
          r.weight[0] = c0 / m;
          r.weight[1] = c1 / m;
          r.weight[2] = c2 / m;
          r.weight[3] = c3 / m;
          r.point     = vec3( 0, 0, 0 ); // the origin is inside
          return r;
        }
        gjk_best best = gjk_none();
        if( !gjk_same_sign( m, c0 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 1, 2, 3 ) );
        }
        if( !gjk_same_sign( m, c1 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 2, 3 ) );
        }
        if( !gjk_same_sign( m, c2 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 1, 3 ) );
        }
        if( !gjk_same_sign( m, c3 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 1, 2 ) );
        }
        return best.sub;
      }

      inline gjk_sub gjk_closest( const gjk_vertex *s, uint32 count ) {
        switch( count ) {
          case 1: {
            return gjk_one( s, 0 );
          } break;
          case 2: {
            return gjk_segment( s, 0, 1 );
          } break;
          case 3: {
            return gjk_triangle( s, 0, 1, 2 );
          } break;
        }
        return gjk_tetrahedron( s );
      }

      // How far apart along n (from B towards A, of length l) two shapes may be and still come
      // together by the motion, times l. At least 0.
      inline fp64 motion_reach( const contact_motion &m, const vec3 &n, fp64 l ) {
        const fp64 by_a = -dot( m.move_a, n ), by_b = dot( m.move_b, n );
        const fp64 both = by_a + by_b + m.room * l;
        const fp64 one  = std::fmin( std::fmax( by_a, by_b ) + m.stop_room * l, m.stop_reach * l );
        return std::fmax( std::fmax( both, one ), 0.0 );
      }

      // What a GJK run found. v is the point of A - B closest to the origin (A's core point
      // minus B's), point_a and point_b the cores' closest points.
      struct gjk_run {
        bool deep;      // the cores touch or overlap
        bool intersect; // intersect mode: the shapes, radii included, touch or overlap
        bool apart;     // v shows them to be apart, too far for the motion when there is one;
                        // false when it ran on to the distance
        bool       converged;
        uint32     iterations;
        vec3       v;
        vec3       point_a;
        vec3       point_b;
        gjk_vertex simplex[4]; // the final simplex, for EPA to start from
        uint32     count;
      };

      // GJK on two prepared cores from a starting simplex of 1 to 4 support points of A - B
      // (each with the points of A and B it came from), such as the points another algorithm
      // found on the way. radius < 0 runs to convergence for the distance; radius >= 0 (the sum
      // of the shapes' radii) answers only whether the shapes intersect and stops as soon as
      // that is known, or, with a motion, that they are too far apart for it; between the two it
      // runs to the distance. With a motion and radius < 0 it runs to the distance unless the
      // cores are too far apart. iterations is the count to start from (gjk() counts its first
      // support).
      inline gjk_run gjk_seeded(
        const gjk_shape &a, const gjk_shape &b, const gjk_vertex *seed, uint32 seeds, fp64 radius,
        uint32 iterations, const contact_motion *motion = nullptr
      ) {
        gjk_run run;
        run.deep       = false;
        run.intersect  = false;
        run.apart      = false;
        run.converged  = true;
        run.iterations = iterations;

        gjk_vertex s[4];
        uint32     count      = 1;
        gjk_sub    sub        = gjk_one( 0 );
        vec3       v          = seed[0].w;
        bool       deep_start = false; // the seed already holds the origin
        s[0]                  = seed[0];
        // The seeds without repeats: a point given twice (MPR's last support point is often a
        // corner of its portal) would make a flat tetrahedron, whose signs can pass as holding
        // the origin.
        gjk_vertex u[4];
        uint32     unique = 0;
        for( uint32 k = 0; k < seeds; ++k ) {
          bool known = false;
          for( uint32 j = 0; j < unique; ++j ) {
            known = known || u[j].w == seed[k].w;
          }
          if( !known ) {
            u[unique++] = seed[k];
          }
        }
        if( unique > 1 ) {
          const gjk_sub start = gjk_closest( u, unique );
          v                   = gjk_point( u, start );
          count               = start.count;
          sub                 = start;
          for( uint32 k = 0; k < count; ++k ) {
            s[k]         = u[start.index[k]];
            sub.index[k] = k;
          }
          deep_start = count == 4;
        }
        fp64 vv      = dot( v, v );
        fp64 largest = 0; // the largest |w|^2 in the simplex
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 ww = dot( s[k].w, s[k].w );
          largest       = ww > largest ? ww : largest;
        }
        if( deep_start ) {
          run.deep      = true;
          run.intersect = true;
        }

        // In the intersect mode, shapes within rounding of touching (touch_slack) intersect.
        const fp64 reach = radius >= 0 ? radius + touch_slack( a.position, b.position ) : 0;
        const fp64 rr    = reach * reach;
        while( !deep_start ) {
          if( vv <= gjk_touch_tolerance * largest ) {
            run.deep      = true;
            run.intersect = true;
            break;
          }
          if( radius >= 0 && vv <= rr ) {
            run.intersect = true; // within the radii already
            break;
          }
          if( run.iterations == gjk_max_iterations ) {
            run.converged = false;
            run.intersect = vv <= rr;
            break;
          }
          gjk_vertex n;
          n.a = gjk_support( a, -v );
          n.b = gjk_support( b, v );
          n.w = n.a - n.b;
          ++run.iterations;
          const fp64 vw = dot( v, n.w );
          if( ( radius >= 0 || motion != nullptr ) && vw > 0 && vw * vw > rr * vv ) {
            // v separates the cores by more than the radii
            const fp64 l = motion == nullptr ? 0 : std::sqrt( vv );
            if( motion == nullptr || vw > reach * l + motion_reach( *motion, v, l ) ) {
              run.apart = true;
              break;
            }
          }
          if( vv - vw <= gjk_relative_tolerance * vv ) {
            run.intersect = vv <= rr;
            break; // converged
          }
          bool known = false;
          for( uint32 k = 0; k < count; ++k ) {
            known = known || ( s[k].w == n.w );
          }
          if( known ) {
            run.intersect = vv <= rr;
            break; // no progress: v is as close as rounding allows
          }

          // The new simplex: the vertices the closest point needs, with the new one.
          gjk_vertex t[4];
          for( uint32 k = 0; k < count; ++k ) {
            t[k] = s[k];
          }
          t[count]           = n;
          const gjk_sub next = gjk_closest( t, count + 1 );
          const vec3    nv   = gjk_point( t, next );
          const fp64    nvv  = dot( nv, nv );
          if( next.count == 4 ) {
            for( uint32 k = 0; k < 4; ++k ) {
              s[k] = t[k];
            }
            count         = 4;
            sub           = next;
            run.deep      = true;
            run.intersect = true;
            break;
          }
          if( nvv >= vv ) {
            run.intersect = vv <= rr;
            break; // rounding stopped the progress: keep the last simplex
          }
          for( uint32 k = 0; k < next.count; ++k ) {
            s[k] = t[next.index[k]];
          }
          count   = next.count;
          sub     = next;
          v       = nv;
          vv      = nvv;
          largest = 0;
          for( uint32 k = 0; k < count; ++k ) {
            const fp64 ww = dot( s[k].w, s[k].w );
            largest       = ww > largest ? ww : largest;
          }
          for( uint32 k = 0; k < count; ++k ) {
            sub.index[k] = k;
          }
        }

        run.v     = v;
        run.count = count;
        for( uint32 k = 0; k < count; ++k ) {
          run.simplex[k] = s[k];
        }
        run.point_a = s[0].a * sub.weight[0];
        run.point_b = s[0].b * sub.weight[0];
        for( uint32 k = 1; k < count; ++k ) {
          run.point_a += s[k].a * sub.weight[k];
          run.point_b += s[k].b * sub.weight[k];
        }
        return run;
      }

      // The support point in -direction (the shapes' offset when direction is 0), to start from.
      inline gjk_vertex gjk_first( const gjk_shape &a, const gjk_shape &b, const vec3 &direction ) {
        vec3 d = direction;
        if( d.x == 0 && d.y == 0 && d.z == 0 ) {
          d = a.position - b.position;
          if( d.x == 0 && d.y == 0 && d.z == 0 ) {
            d = vec3( 1, 0, 0 );
          }
        }
        gjk_vertex first;
        first.a = gjk_support( a, -d );
        first.b = gjk_support( b, d );
        first.w = first.a - first.b;
        return first;
      }

      // GJK from that point.
      inline gjk_run gjk(
        const gjk_shape &a, const gjk_shape &b, const vec3 &direction, fp64 radius,
        const contact_motion *motion = nullptr
      ) {
        const gjk_vertex first = gjk_first( a, b, direction );
        return gjk_seeded( a, b, &first, 1, radius, 1, motion );
      }

      // What distance() gives after a run to the distance.
      // For the queries that have no answer for combined shapes: reported through STYX_MEM_FAIL,
      // then abort.
      inline void need_convex( const shape &a, const shape &b, const char *what ) {
        if( is_combined( a.core ) || is_combined( b.core ) ) {
          mem::helpers::fail( what );
        }
      }

      inline distance_res distance_of(
        const shape &a, const shape &b, const gjk_shape &sa, const gjk_shape &sb, const gjk_run &run
      ) {
        distance_res res;
        res.part_a = res.part_b = 0;
        res.converged           = run.converged;
        res.iterations          = run.iterations;
        res.distance            = 0;
        res.point_a             = vec3( 0, 0, 0 );
        res.point_b             = vec3( 0, 0, 0 );
        res.normal              = vec3( 0, 0, 0 );
        if( run.deep ) {
          res.status = gjk_deep;
          return res;
        }
        const fp64 d = len( run.v );
        res.normal   = run.v / d;
        res.point_a  = run.point_a - res.normal * a.core.radius;
        res.point_b  = run.point_b + res.normal * b.core.radius;
        res.distance = d - ( a.core.radius + b.core.radius );
        res.status =
          res.distance > touch_slack( sa.position, sb.position ) ? gjk_separated : gjk_shallow;
        return res;
      }

      inline surface_point nearest_on_box( const vec3 &p, const shape &s ) {
        const fp64 *half = s.core.params.values;
        const vec3  l    = rotate( p - s.position, conj( s.rotation ) );
        const vec3  c(
          std::fmin( std::fmax( l.x, -half[0] ), half[0] ),
          std::fmin( std::fmax( l.y, -half[1] ), half[1] ),
          std::fmin( std::fmax( l.z, -half[2] ), half[2] )
        );
        const vec3 d    = l - c;
        const fp64 away = len( d );
        if( away <= s.core.radius ) {
          return surface_point{ 0, p };
        }
        const vec3 at = c + d * ( s.core.radius / away );
        return surface_point{ away - s.core.radius, s.position + rotate( at, s.rotation ) };
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
