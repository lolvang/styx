#pragma once
#include "epa_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      // A feature is flat (a cap, a face of a flat shape) when its normal is within 25 degrees of
      // the direction asked for, and a segment or a cylinder's side gives its whole length when
      // the direction is within 25 degrees of square to it. Generous on purpose: the points the
      // wider choice adds are dropped later unless they are within the margin of the other shape.
      const fp64 feature_cos = 0.90630778703664994; // cos( 25 degrees )
      const fp64 feature_sin = 0.42261826174069944; // sin( 25 degrees )

      // B's face is the reference only when its normal is closer to the contact normal than A's by
      // this much (as cosines), so that two equal faces don't swap from one frame to the next.
      const fp64 reference_hysteresis = 0.02;

      // Caps, discs and ellipses are polygons of this many vertices, the first at the support
      // point, so the deepest point of a tilted cap is a vertex.
      const uint32 ring_vertices = 8;

      // The part of a shape's core that faces a direction: a point, an edge (2 points) or a convex
      // polygon (3 or more, in order around it). Points and normal are in world space; the normal
      // is a polygon's outward normal, length 1, and 0 for points and edges.
      struct manifold_feature {
        uint32 count;
        vec3   normal;
        vec3  *points;
      };

      // ring_vertices points of the ellipse with radii rx, rz in the plane y, starting at angle t
      // given as ( cos t, sin t ) = ( ux, uz ): the point ( rx cos t, y, rz sin t ), then on in
      // steps of 45 degrees.
      inline void ring( vec3 *out, fp64 y, fp64 rx, fp64 rz, fp64 ux, fp64 uz ) {
        const fp64 h = 0.70710678118654752; // cos and sin of 45 degrees
        for( uint32 k = 0; k < ring_vertices; ++k ) {
          out[k]        = vec3( rx * ux, y, rz * uz );
          const fp64 nx = ux * h - uz * h;
          const fp64 nz = ux * h + uz * h;
          ux            = nx;
          uz            = nz;
        }
      }

      // ( cos t, sin t ) of the ellipse point with radii rx, rz furthest in direction d (xz part).
      inline vec3 ring_start( fp64 rx, fp64 rz, const vec3 &d ) {
        const vec3 u = xz_unit( vec3( rx * d.x, 0, rz * d.z ) );
        return u.x == 0 && u.z == 0 ? vec3( 1, 0, 0 ) : u;
      }

      // The core's support point without the radius.
      inline vec3 core_support( const shape_core &c, const vec3 &d ) {
        shape_core k = c;
        k.radius     = 0;
        return support( k, d );
      }

      struct local_feature_res {
        uint32 count;
        vec3   normal;
      };

      // The feature of a core that is not a hull, in local space, facing d (length 1), into out
      // (room for ring_vertices).
      inline local_feature_res local_feature( const shape_core &c, const vec3 &d, vec3 *out ) {
        const shape_params &p = c.params;
        local_feature_res   r;
        r.count  = 1;
        r.normal = vec3( 0, 0, 0 );
        out[0]   = core_support( c, d );
        switch( c.type ) {
          case shape_point:
          case shape_ellipsoid:
          case shape_hull:
          case shape_polygon_hull:
          case shape_bundled_hull:
          case shape_half_edge_hull: {
          } break;
          case shape_segment: {
            if( fabs( d.y ) <= feature_sin ) {
              out[0]  = vec3( 0, -p.segment.half_length, 0 );
              out[1]  = vec3( 0, p.segment.half_length, 0 );
              r.count = 2;
            }
          } break;
          case shape_rectangle: {
            // As a box without height: the face when y leads, else the edge across x or z.
            const fp64 hx = p.rectangle.half_x, hz = p.rectangle.half_z;
            const fp64 ax = fabs( d.x ), ay = fabs( d.y ), az = fabs( d.z );
            if( ay >= ax && ay >= az ) {
              out[0]   = vec3( hx, 0, hz );
              out[1]   = vec3( -hx, 0, hz );
              out[2]   = vec3( -hx, 0, -hz );
              out[3]   = vec3( hx, 0, -hz );
              r.count  = 4;
              r.normal = vec3( 0, sgn( d.y ), 0 );
            } else if( ax >= az ) {
              out[0]  = vec3( sgn( d.x ) * hx, 0, -hz );
              out[1]  = vec3( sgn( d.x ) * hx, 0, hz );
              r.count = 2;
            } else {
              out[0]  = vec3( -hx, 0, sgn( d.z ) * hz );
              out[1]  = vec3( hx, 0, sgn( d.z ) * hz );
              r.count = 2;
            }
          } break;
          case shape_disc:
          case shape_ellipse: {
            if( fabs( d.y ) >= feature_cos ) {
              const fp64 rx = c.type == shape_disc ? p.disc.radius : p.ellipse.radius_x;
              const fp64 rz = c.type == shape_disc ? p.disc.radius : p.ellipse.radius_z;
              const vec3 u  = ring_start( rx, rz, d );
              ring( out, 0, rx, rz, u.x, u.z );
              r.count  = ring_vertices;
              r.normal = vec3( 0, sgn( d.y ), 0 );
            }
          } break;
          case shape_box: {
            const fp64 hx = p.box.half_x, hy = p.box.half_y, hz = p.box.half_z;
            const fp64 ax = fabs( d.x ), ay = fabs( d.y ), az = fabs( d.z );
            r.count = 4;
            if( ax >= ay && ax >= az ) {
              const fp64 x = sgn( d.x ) * hx;
              out[0]       = vec3( x, hy, hz );
              out[1]       = vec3( x, -hy, hz );
              out[2]       = vec3( x, -hy, -hz );
              out[3]       = vec3( x, hy, -hz );
              r.normal     = vec3( sgn( d.x ), 0, 0 );
            } else if( ay >= az ) {
              const fp64 y = sgn( d.y ) * hy;
              out[0]       = vec3( hx, y, hz );
              out[1]       = vec3( -hx, y, hz );
              out[2]       = vec3( -hx, y, -hz );
              out[3]       = vec3( hx, y, -hz );
              r.normal     = vec3( 0, sgn( d.y ), 0 );
            } else {
              const fp64 z = sgn( d.z ) * hz;
              out[0]       = vec3( hx, hy, z );
              out[1]       = vec3( -hx, hy, z );
              out[2]       = vec3( -hx, -hy, z );
              out[3]       = vec3( hx, -hy, z );
              r.normal     = vec3( 0, 0, sgn( d.z ) );
            }
          } break;
          case shape_cylinder: {
            const fp64 h = p.cylinder.half_height, rc = p.cylinder.radius;
            if( fabs( d.y ) >= feature_cos ) {
              const vec3 u = ring_start( rc, rc, d );
              ring( out, sgn( d.y ) * h, rc, rc, u.x, u.z );
              r.count  = ring_vertices;
              r.normal = vec3( 0, sgn( d.y ), 0 );
            } else if( fabs( d.y ) <= feature_sin ) {
              const vec3 u = xz_unit( d ) * rc;
              out[0]       = vec3( u.x, -h, u.z );
              out[1]       = vec3( u.x, h, u.z );
              r.count      = 2;
            }
          } break;
          case shape_frustum: {
            // The cap or the side line whose normal is closest to d, if within 25 degrees.
            const fp64 y0 = p.frustum.bottom_y, y1 = p.frustum.top_y;
            const fp64 r0 = p.frustum.bottom_radius, r1 = p.frustum.top_radius;
            const fp64 ud = sqrt( d.x * d.x + d.z * d.z ); // d's part away from the axis
            const fp64 sr = y1 - y0, sy = r0 - r1;         // the side's normal, across and up
            const fp64 sl     = sqrt( sr * sr + sy * sy );
            const fp64 side   = ( sr * ud + sy * d.y ) / sl;
            fp64       best   = feature_cos;
            uint32     choice = 0; // 1 the top cap, 2 the bottom cap, 3 the side
            if( r1 > 0 && d.y >= best ) {
              best   = d.y;
              choice = 1;
            }
            if( r0 > 0 && -d.y >= best ) {
              best   = -d.y;
              choice = 2;
            }
            if( ud > 0 && side >= best ) {
              choice = 3;
            }
            if( choice == 1 || choice == 2 ) {
              const fp64 rr = choice == 1 ? r1 : r0;
              const vec3 u  = ring_start( rr, rr, d );
              ring( out, choice == 1 ? y1 : y0, rr, rr, u.x, u.z );
              r.count  = ring_vertices;
              r.normal = vec3( 0, choice == 1 ? 1 : -1, 0 );
            } else if( choice == 3 ) {
              const vec3 u = xz_unit( d );
              out[0]       = vec3( u.x * r0, y0, u.z * r0 );
              out[1]       = vec3( u.x * r1, y1, u.z * r1 );
              r.count      = 2;
            }
          } break;
        }
        return r;
      }

      // The feature of shape s (its core) facing d (world, length 1), its points pushed to
      // scratch.
      inline manifold_feature feature( const shape &s, const vec3 &d, mem::arena_ref scratch ) {
        const vec3       l = rotate( d, conj( s.rotation ) );
        manifold_feature f;
        vec3             normal( 0, 0, 0 );
        if( s.core.type == shape_hull ) {
          // A solid hull's face whose normal is closest to d; a flat hull's side when within 25
          // degrees, else the support point.
          const hull_data &h    = *s.core.params.hull.data;
          uint32           best = 0;
          fp64             most = -2;
          for( uint32 k = 0; k < h.face_count; ++k ) {
            const fp64 a = dot( h.normals[k], l );
            if( a > most ) {
              most = a;
              best = k;
            }
          }
          if( hull_has_faces( h ) && ( h.dimension == 3 || most >= feature_cos ) ) {
            // The face walked into room for every vertex, the rest given back.
            uint32 *ids = scratch.push_array<uint32>( h.vertex_count );
            f.count     = hull_face( h, best, ids );
            scratch.pop( ( h.vertex_count - f.count ) * sizeof( uint32 ) );
            normal   = h.normals[best];
            f.points = scratch.push_array<vec3>( f.count );
            for( uint32 k = 0; k < f.count; ++k ) {
              const uint32 v = ids[k];
              f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
            }
          } else {
            f.count     = 1;
            f.points    = scratch.push_array<vec3>( 1 );
            f.points[0] = core_support( s.core, l );
          }
        } else if( s.core.type == shape_polygon_hull || s.core.type == shape_bundled_hull ) {
          // As a hull's, the face read from its list; the bundled hull finds it with the SIMD
          // scan (the lowest index among equals, as the loop).
          polygon_view h    = s.core.type == shape_polygon_hull ?
                                polygon_view_of( *s.core.params.polygon_hull.data ) :
                                polygon_view_of( *s.core.params.bundled_hull.data );
          uint32       best = 0;
          if( s.core.type == shape_bundled_hull ) {
            const bundled_hull &b = *s.core.params.bundled_hull.data;
            best = b.face_count > 0 ?
                     batch::furthest_along( b.nx, b.ny, b.nz, b.face_padded_count, l ) :
                     0;
          } else {
            // The scan's formula (as hull_dot), so both hulls choose the same face.
            fp64 most = -DBL_MAX;
            for( uint32 k = 0; k < h.face_count; ++k ) {
              const vec3 n = h.normals[k];
              const fp64 a = n.x * l.x + n.y * l.y + n.z * l.z;
              if( a > most ) {
                most = a;
                best = k;
              }
            }
          }
          if(
            h.face_count > 0 &&
            ( h.dimension == 3 || dot( polygon_normal( h, best ), l ) >= feature_cos )
          ) {
            const uint32 b = h.face_first[best];
            f.count        = h.face_first[best + 1] - b;
            normal         = polygon_normal( h, best );
            f.points       = scratch.push_array<vec3>( f.count );
            for( uint32 k = 0; k < f.count; ++k ) {
              const uint32 v = h.face_vertices[b + k];
              f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
            }
          } else {
            f.count     = 1;
            f.points    = scratch.push_array<vec3>( 1 );
            f.points[0] = core_support( s.core, l );
          }
        } else if( s.core.type == shape_half_edge_hull ) {
          // The face as the bundled hull finds it, its corners walked round its half-edges.
          const half_edge_hull &h = *s.core.params.half_edge_hull.data;
          const uint32 best = h.face_count > 0 ?
                                batch::furthest_along( h.nx, h.ny, h.nz, h.face_padded_count, l ) :
                                0;
          if(
            h.face_count > 0 &&
            ( h.dimension == 3 ||
              dot( vec3( h.nx[best], h.ny[best], h.nz[best] ), l ) >= feature_cos )
          ) {
            const uint32 e0 = h.face_edge[best];
            uint32       e  = e0;
            f.count         = 0;
            do {
              ++f.count;
              e = h.edge_next[e];
            } while( e != e0 );
            normal   = vec3( h.nx[best], h.ny[best], h.nz[best] );
            f.points = scratch.push_array<vec3>( f.count );
            for( uint32 k = 0; k < f.count; ++k ) {
              const uint32 v = h.edge_origin[e];
              f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
              e              = h.edge_next[e];
            }
          } else {
            f.count     = 1;
            f.points    = scratch.push_array<vec3>( 1 );
            f.points[0] = core_support( s.core, l );
          }
        } else {
          f.points                  = scratch.push_array<vec3>( ring_vertices );
          const local_feature_res r = local_feature( s.core, l, f.points );
          f.count                   = r.count;
          normal                    = r.normal;
        }
        for( uint32 k = 0; k < f.count; ++k ) {
          f.points[k] = s.position + rotate( f.points[k], s.rotation );
        }
        f.normal = rotate( normal, s.rotation );
        return f;
      }

      // The part of in (count points: a polygon, a segment when 2, a point when 1) where
      // dot( m, p ) <= c, into out, which has room for count + 1. Returns the new count.
      inline uint32 clip( const vec3 *in, uint32 count, const vec3 &m, fp64 c, vec3 *out ) {
        if( count == 0 ) {
          return 0;
        }
        if( count == 1 ) {
          if( dot( m, in[0] ) <= c ) {
            out[0] = in[0];
            return 1;
          }
          return 0;
        }
        if( count == 2 ) {
          const fp64 da = dot( m, in[0] ) - c, db = dot( m, in[1] ) - c;
          if( da > 0 && db > 0 ) {
            return 0;
          }
          const vec3 x = in[0] + ( in[1] - in[0] ) * ( da / ( da - db ) );
          out[0]       = da <= 0 ? in[0] : x;
          out[1]       = db <= 0 ? in[1] : x;
          return 2;
        }
        uint32 n = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const vec3 &p  = in[i];
          const vec3 &q  = in[i + 1 == count ? 0 : i + 1];
          const fp64  dp = dot( m, p ) - c, dq = dot( m, q ) - c;
          if( dp <= 0 ) {
            out[n++] = p;
          }
          if( ( dp <= 0 ) != ( dq <= 0 ) ) {
            out[n++] = p + ( q - p ) * ( dp / ( dp - dq ) );
          }
        }
        return n;
      }

      // Picks at most 4 of the count points (count > 4) that keep the deepest point and span the
      // largest area seen along n: the deepest, the one furthest from it, the one making the
      // largest triangle with those, and the one furthest outside that triangle. Writes their
      // indices to pick and returns how many.
      inline uint32 reduce(
        const manifold_point *pts, uint32 count, const vec3 &n, uint32 pick[4]
      ) {
        uint32 i0 = 0;
        for( uint32 k = 1; k < count; ++k ) {
          if( pts[k].distance < pts[i0].distance ) {
            i0 = k;
          }
        }
        const vec3 p0       = pts[i0].point_b;
        uint32     i1       = i0;
        fp64       furthest = 0;
        for( uint32 k = 0; k < count; ++k ) {
          const vec3 e  = pts[k].point_b - p0;
          const vec3 t  = e - n * dot( e, n );
          const fp64 ll = dot( t, t );
          if( ll > furthest ) {
            furthest = ll;
            i1       = k;
          }
        }
        pick[0] = i0;
        if( i1 == i0 ) {
          return 1;
        }
        pick[1]         = i1;
        const vec3 p1   = pts[i1].point_b;
        uint32     i2   = i0;
        fp64       area = 0;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 a = dot( cross( p1 - p0, pts[k].point_b - p0 ), n );
          if( fabs( a ) > area ) {
            area = fabs( a );
            i2   = k;
          }
        }
        if( i2 == i0 ) {
          return 2;
        }
        pick[2]        = i2;
        const vec3 p2  = pts[i2].point_b;
        const fp64 o   = dot( cross( p1 - p0, p2 - p0 ), n ) > 0 ? 1 : -1; // the triangle's turn
        uint32     i3  = i0;
        fp64       out = 0;
        for( uint32 k = 0; k < count; ++k ) {
          const vec3 q = pts[k].point_b;
          fp64       a = o * dot( cross( p1 - p0, q - p0 ), n );
          const fp64 b = o * dot( cross( p2 - p1, q - p1 ), n );
          const fp64 c = o * dot( cross( p0 - p2, q - p2 ), n );
          a            = b < a ? b : a;
          a            = c < a ? c : a;
          if( -a > out ) {
            out = -a;
            i3  = k;
          }
        }
        if( i3 == i0 ) {
          return 3;
        }
        pick[3] = i3;
        return 4;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
