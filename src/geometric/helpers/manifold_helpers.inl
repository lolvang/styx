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

      // Caps, discs and ellipses are polygons of this many vertices, the first at the support
      // point, so the deepest point of a tilted cap is a vertex.
      const uint32 ring_vertices = 8;

      // The part of a shape's core that faces a direction: a point, an edge (2 points) or a convex
      // polygon (3 or more, in order around it). Points and normal are in world space; the normal
      // is a polygon's outward normal, length 1, and 0 for points and edges.
      // ids is a lean hull's face (hull_data, hull_dataf) as corner indices, for refine_feature,
      // and null for every other feature.
      struct manifold_feature {
        uint32  count;
        vec3    normal;
        vec3   *points;
        uint32 *ids;
        uint32  face = 0; // the hull's face it is, when it is one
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
          case shape_hullf:
          case shape_polygon_hullf: {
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

      // EXPERIMENT (explorations/hull_apex): when set, gives the face the manifold uses for hull
      // face f in place of the walk, with its normal: the apex's ring when f is a triangle of an
      // apex's fan. ids has room for vertex_count.
      struct temp_feature_face_res {
        uint32 count;
        vec3   normal;
      };
      inline temp_feature_face_res ( *temp_feature_face )(
        const hull_data &h, uint32 f, uint32 *ids
      ) = nullptr;
      inline temp_feature_face_res ( *temp_feature_facef )(
        const hull_dataf &h, uint32 f, uint32 *ids
      ) = nullptr;

      // A hull core's feature facing l (local, length 1), in local space, its points pushed to
      // scratch. The float hulls' overloads are in manifold_helpersf.inl.
      inline manifold_feature hull_feature(
        const hull_data &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      ) {
        manifold_feature f;
        f.normal = vec3( 0, 0, 0 );
        f.ids    = nullptr;
        // A solid hull's face whose normal is closest to l; a flat hull's side when within 25
        // degrees, else the support point. The pieces of a split face share its normal and tie,
        // and the lowest index wins a tie: the face's first piece (helpers::hull_split_form),
        // which manifold() grows where the other feature reaches (refine_feature).
        const uint32 best = batch::furthest_along( h.normals, h.face_count, l );
        if(
          hull_has_faces( h ) &&
          ( h.dimension == 3 || ( h.face_count > 0 && dot( h.normals[best], l ) >= feature_cos ) )
        ) {
          // The face walked into room for every vertex, the rest given back.
          f.face      = best;
          uint32 *ids = scratch.push_array<uint32>( h.vertex_count );
          if( temp_feature_face != nullptr ) {
            const temp_feature_face_res r = temp_feature_face( h, best, ids );
            f.count                       = r.count;
            f.normal                      = r.normal;
          } else {
            f.count  = hull_face( h, best, ids );
            f.normal = h.normals[best];
          }
          scratch.pop( ( h.vertex_count - f.count ) * sizeof( uint32 ) );
          f.ids    = ids;
          f.points = scratch.push_array<vec3>( f.count );
          for( uint32 k = 0; k < f.count; ++k ) {
            const uint32 v = ids[k];
            f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
          }
        } else {
          f.count     = 1;
          f.points    = scratch.push_array<vec3>( 1 );
          f.points[0] = core_support( core, l );
        }
        return f;
      }

      inline manifold_feature hull_feature(
        const polygon_hull &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      ) {
        manifold_feature f;
        f.normal = vec3( 0, 0, 0 );
        f.ids    = nullptr;
        // As a hull's, the face read from its list, found with the SIMD scan on the normals (the
        // lowest index among equals).
        const uint32 best =
          h.face_count > 0 ? batch::furthest_along( h.nx, h.ny, h.nz, h.face_padded_count, l ) : 0;
        if(
          h.face_count > 0 &&
          ( h.dimension == 3 || dot( polygon_normal( h, best ), l ) >= feature_cos )
        ) {
          const uint32 b = h.face_first[best];
          f.face         = best;
          f.count        = h.face_first[best + 1] - b;
          f.normal       = polygon_normal( h, best );
          f.points       = scratch.push_array<vec3>( f.count );
          for( uint32 k = 0; k < f.count; ++k ) {
            const uint32 v = h.face_vertices[b + k];
            f.points[k]    = vec3( h.x[v], h.y[v], h.z[v] );
          }
        } else {
          f.count     = 1;
          f.points    = scratch.push_array<vec3>( 1 );
          f.points[0] = core_support( core, l );
        }
        return f;
      }

      // The float hulls' (manifold_helpersf.inl).
      inline manifold_feature hull_feature(
        const hull_dataf &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      );
      inline manifold_feature hull_feature(
        const polygon_hullf &h, const shape_core &core, const vec3 &l, mem::arena_ref scratch
      );

      // The feature of shape s (its core) facing d (world, length 1), its points pushed to
      // scratch.
      inline manifold_feature feature( const shape &s, const vec3 &d, mem::arena_ref scratch ) {
        const vec3       l = rotate( d, conj( s.rotation ) );
        manifold_feature f;
        vec3             normal( 0, 0, 0 );
        manifold_feature hf;
        hf.count = 0;
        hf.ids   = nullptr;
        f.ids    = nullptr;
        switch( s.core.type ) {
          case shape_hull: {
            hf = hull_feature( *s.core.params.hull.data, s.core, l, scratch );
          } break;
          case shape_polygon_hull: {
            hf = hull_feature( *s.core.params.polygon_hull.data, s.core, l, scratch );
          } break;
          case shape_hullf: {
            hf = hull_feature( *s.core.params.hullf.data, s.core, l, scratch );
          } break;
          case shape_polygon_hullf: {
            hf = hull_feature( *s.core.params.polygon_hullf.data, s.core, l, scratch );
          } break;
          default: {
          } break;
        }
        if( hf.count > 0 ) {
          f.count  = hf.count;
          f.points = hf.points;
          f.ids    = hf.ids;
          normal   = hf.normal;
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

      // ---- A split face refined where the other feature reaches -------------------------------

      // A lean hull's corners and adjacency, read the same way from either storage: the fp64
      // hull's coordinates or the fp32 hull's, the other null.
      struct lean_view {
        const fp64   *x, *y, *z;
        const fp32   *xf, *yf, *zf;
        const uint32 *vertex_first, *vertex_neighbours;
        fp64          flat; // a corner this far under the face's plane, over its size, is on it
      };

      inline vec3 lean_point( const lean_view &h, uint32 v ) {
        return h.x != nullptr ? vec3( h.x[v], h.y[v], h.z[v] ) :
                                vec3( fp64( h.xf[v] ), fp64( h.yf[v] ), fp64( h.zf[v] ) );
      }

      // The neighbour after u round v: the face of the edge u -> v goes on to it (hull_after).
      inline uint32 lean_after( const lean_view &h, uint32 v, uint32 u ) {
        const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
        for( uint32 k = b; k < e; ++k ) {
          if( h.vertex_neighbours[k] == u ) {
            return h.vertex_neighbours[k + 1 < e ? k + 1 : b];
          }
        }
        return u;
      }

      inline lean_view lean_of( const hull_data &d ) {
        lean_view h;
        h.x                 = d.x;
        h.y                 = d.y;
        h.z                 = d.z;
        h.xf                = nullptr;
        h.yf                = nullptr;
        h.zf                = nullptr;
        h.vertex_first      = d.vertex_first;
        h.vertex_neighbours = d.vertex_neighbours;
        h.flat              = 1e-10;
        return h;
      }

      inline lean_view lean_of( const hull_dataf &d ) {
        lean_view h;
        h.x                 = nullptr;
        h.y                 = nullptr;
        h.z                 = nullptr;
        h.xf                = d.x;
        h.yf                = d.y;
        h.zf                = d.z;
        h.vertex_first      = d.vertex_first;
        h.vertex_neighbours = d.vertex_neighbours;
        h.flat              = 1e-5;
        return h;
      }


      // What piece_across reads: the face's normal (local), the side that is out, and the other
      // feature's points (local).
      struct refine_state {
        vec3        normal;
        fp64        turn; // 1 when the ring runs counterclockwise seen from the normal, else -1
        const vec3 *other;
        uint32      other_count;
      };

      // The corners between p and q of the piece across the edge p -> q of the face, into c
      // (room for hull_piece_most - 2), when a point of the other feature lies beyond the edge
      // and the face across it lies in the face's plane: a piece of the same split face. 0
      // otherwise: no point beyond, or a real edge of the face, with a face across at an angle.
      inline uint32 piece_across(
        const lean_view &h, const refine_state &st, uint32 p, uint32 q, uint32 *c
      ) {
        const vec3 pp = lean_point( h, p ), pq = lean_point( h, q );
        const vec3 m      = cross( pq - pp, st.normal ) * st.turn; // out of the face across p -> q
        bool       beyond = false;
        for( uint32 k = 0; k < st.other_count && !beyond; ++k ) {
          beyond = dot( m, st.other[k] - pp ) > 0;
        }
        if( !beyond ) {
          return 0;
        }
        // The face of q -> p: q, p, then on round it back to q.
        const fp64 size = 1 + len( pp ) + len( pq );
        uint32     u = q, v = p, n = 0;
        while( true ) {
          const uint32 w = lean_after( h, v, u );
          if( w == q ) {
            return n;
          }
          if(
            w == u || n == hull_piece_most - 2 ||
            dot( st.normal, lean_point( h, w ) - pp ) < -h.flat * size
          ) {
            return 0;
          }
          c[n++] = w;
          u      = v;
          v      = w;
        }
      }

      // refine_feature's answer: whether the face grew, and whether it would have grown further
      // had depth allowed: an edge left with a point of the other feature beyond it and a piece
      // of the same face across it, with room for its corners under the corner limit.
      struct refine_res {
        bool grew;
        bool wants_deeper;
      };

      // Grows f, shape s's face of a lean hull, where the other feature reaches past its edges:
      // the manifold gets a split face's first piece (helpers::hull_split_form), and an object
      // resting on the face off that piece would clip to nothing. Each edge with a point of the
      // other feature beyond it gives way to the piece across it, if that is a piece of the same
      // face, level by level, depth levels at most, up to corners_most corners: the face stays
      // one convex polygon, whole where the other feature is and coarse elsewhere. An edge that
      // stays is not looked at again. Its new ids and points are in scratch when it grew. Other
      // features are left as they are. With depth 0 it only tells whether growing would help.
      inline refine_res refine_feature(
        const shape &s, manifold_feature &f, const manifold_feature &other, uint32 depth,
        uint32 corners_most, mem::arena_ref scratch
      ) {
        refine_res r = { false, false };
        if( f.ids == nullptr || f.count < 3 || other.count == 0 ) {
          return r;
        }
        lean_view h;
        if( s.core.type == shape_hull ) {
          const hull_data &d = *s.core.params.hull.data;
          if( d.dimension != 3 || d.piece_first == 0 ) {
            return r; // a flat hull's two faces share its edges, in one plane; or nothing is split
          }
          h = lean_of( d );
        } else if( s.core.type == shape_hullf ) {
          const hull_dataf &d = *s.core.params.hullf.data;
          if( d.dimension != 3 || d.piece_first == 0 ) {
            return r;
          }
          h = lean_of( d );
        } else {
          return r;
        }
        const usize  mark = scratch.pos();
        const quat   back = conj( s.rotation );
        refine_state st;
        st.normal = rotate( f.normal, back );
        // The other's points in local space and the rings stay in scratch with f's.
        vec3 *other_local = scratch.push_array<vec3>( other.count );
        for( uint32 k = 0; k < other.count; ++k ) {
          other_local[k] = rotate( other.points[k] - s.position, back );
        }
        const vec3 p0 = lean_point( h, f.ids[0] ), p1 = lean_point( h, f.ids[1] );
        const vec3 p2     = lean_point( h, f.ids[2] );
        st.turn           = dot( cross( p1 - p0, p2 - p0 ), st.normal ) >= 0 ? 1 : -1;
        st.other          = other_local;
        st.other_count    = other.count;
        const uint32 most = corners_most > f.count ? corners_most : f.count;
        uint32      *ring = scratch.push_array<uint32>( most );
        uint32      *next = scratch.push_array<uint32>( most );
        uint8       *open = scratch.push_array<uint8>( most ); // the edge from it may still grow
        uint8       *open_next = scratch.push_array<uint8>( most );
        uint32       count     = f.count;
        for( uint32 k = 0; k < count; ++k ) {
          ring[k] = f.ids[k];
          open[k] = 1;
        }
        bool grew = true;
        for( uint32 level = 0; level < depth && grew; ++level ) {
          grew     = false;
          uint32 n = 0;
          for( uint32 k = 0; k < count; ++k ) {
            next[n]      = ring[k];
            open_next[n] = 0;
            ++n;
            if( !open[k] ) {
              continue;
            }
            uint32       c[hull_piece_most];
            const uint32 m = piece_across( h, st, ring[k], ring[k + 1 < count ? k + 1 : 0], c );
            if( m == 0 || n + m + ( count - k - 1 ) > most ) {
              continue;
            }
            open_next[n - 1] = 1;
            for( uint32 j = 0; j < m; ++j ) {
              next[n]      = c[j];
              open_next[n] = 1;
              ++n;
            }
            grew = true;
          }
          uint32 *t = ring;
          ring      = next;
          next      = t;
          uint8 *o  = open;
          open      = open_next;
          open_next = o;
          count     = n;
        }
        // Edges still open: the last level's, or the face's own at depth 0. One that would grow
        // and fit asks for more depth.
        for( uint32 k = 0; k < count && grew && !r.wants_deeper; ++k ) {
          uint32 c[hull_piece_most];
          if( open[k] ) {
            const uint32 m = piece_across( h, st, ring[k], ring[k + 1 < count ? k + 1 : 0], c );
            r.wants_deeper = m > 0 && count + m <= most;
          }
        }
        if( count == f.count ) {
          scratch.pop( scratch.pos() - mark );
          return r;
        }
        f.ids    = ring;
        f.count  = count;
        f.points = scratch.push_array<vec3>( count );
        for( uint32 k = 0; k < count; ++k ) {
          f.points[k] = s.position + rotate( lean_point( h, ring[k] ), s.rotation );
        }
        r.grew = true;
        return r;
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
      //
      // far_pick weights the second pick by depth (the depth below zero distance): Jolt's
      // distance squared times depth squared, or Box3D's distance squared plus 4 depth squared.
      // With old (per point: last frame's point is here) and keep below 1, each pick is
      // Box3D's pecking order: an old point's score counts as divided by keep, so it is only
      // displaced by a point better by more than that.
      inline uint32 reduce(
        const manifold_point *pts, uint32 count, const vec3 &n, uint32 pick[4],
        manifold_far_pick far_pick = far_pick_distance, const bool *old = nullptr, fp64 keep = 1
      ) {
        const bool favour = old != nullptr && keep < 1;
        uint32     i0     = 0;
        if( !favour ) {
          for( uint32 k = 1; k < count; ++k ) {
            if( pts[k].distance < pts[i0].distance ) {
              i0 = k;
            }
          }
        } else {
          fp64 top = pts[0].distance;
          for( uint32 k = 1; k < count; ++k ) {
            top = pts[k].distance > top ? pts[k].distance : top;
          }
          fp64 best = -1;
          for( uint32 k = 0; k < count; ++k ) {
            const fp64 sc = ( top - pts[k].distance ) / ( old[k] ? keep : 1 );
            if( sc > best ) {
              best = sc;
              i0   = k;
            }
          }
        }
        const vec3 p0       = pts[i0].point_b;
        uint32     i1       = i0;
        fp64       furthest = 0;
        for( uint32 pass = 0; pass < 2 && i1 == i0; ++pass ) {
          // Jolt's weighting gives nothing when no point is below zero distance: then distance.
          const manifold_far_pick fp = pass == 0 ? far_pick : far_pick_distance;
          for( uint32 k = 0; k < count; ++k ) {
            const vec3 e  = pts[k].point_b - p0;
            const vec3 t  = e - n * dot( e, n );
            fp64       sc = dot( t, t );
            const fp64 d  = pts[k].distance < 0 ? -pts[k].distance : 0;
            if( fp == far_pick_jolt ) {
              sc *= d * d;
            } else if( fp == far_pick_box3d && sc > 0 ) {
              sc += 4 * d * d;
            }
            if( favour && old[k] ) {
              sc /= keep;
            }
            if( sc > furthest ) {
              furthest = sc;
              i1       = k;
            }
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
          fp64 a = fabs( dot( cross( p1 - p0, pts[k].point_b - p0 ), n ) );
          if( favour && old[k] ) {
            a /= keep;
          }
          if( a > area ) {
            area = a;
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
          a            = -a;
          if( favour && old[k] ) {
            a /= keep;
          }
          if( a > out ) {
            out = a;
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

#include "manifold_helpersf.inl"
