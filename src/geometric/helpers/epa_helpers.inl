#pragma once
#include <cfloat>

#include "../hull.h" // the face mesh, shared with Quickhull
#include "gjk_helpers.inl"
#include "hooks.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      // EPA stops when the support point in the closest face's normal is within this of the
      // face, relative to the face's distance (or the size, for a distance near 0).
      constexpr fp64   epa_relative_tolerance = 1e-9;
      constexpr uint32 epa_max_iterations     = 128;

      // The scale of a shape's stored values, which EPA allows in its bound checks: half of
      // fp32's spacing at a float hull's largest coordinate, 0 for every other shape. A float
      // hull's faces are bent by its rounding up to about that, so a support or a face may miss
      // the true one by it. EPA still converges at fp64's tolerance: converging at this scale
      // saved resting stacks of float hulls their 15 to 30% extra iterations but turned normals
      // against curved shapes by up to 0.04 degrees, ten times a 1e-7 turn's, and the fractions
      // that kept the normals (1/32 and below) saved nothing in median time
      // (explorations/float_builds, "EPA's scale on today's float hulls").
      inline fp64 epa_storage_scale( const shape_core &c ) {
        switch( c.type ) {
          case shape_hullf: {
            return fp64( c.params.hullf.data->bound ) * ( 1.0 / 16777216.0 );
          } break;
          case shape_polygon_hullf: {
            return fp64( c.params.polygon_hullf.data->bound ) * ( 1.0 / 16777216.0 );
          } break;
          default: {
            return 0;
          } break;
        }
      }

      // The most points EPA can add: the 4 of the starting tetrahedron and one per iteration.
      constexpr usize epa_max_points = 4 + epa_max_iterations;

      // What EPA found about the cores' overlap. point_a - point_b == -normal * depth.
      struct epa_res {
        bool   volume;    // false: A - B has no volume, and the normal was chosen
        bool   converged; // false: stopped at the iteration limit, or the polytope broke down
        uint32 iterations;
        fp64   depth;   // how far A must move along normal for the cores to touch, >= 0
        vec3   normal;  // length 1, from B towards A
        vec3   point_a; // A's core point and B's core point at the deepest place
        vec3   point_b;
      };

      // The point of A - B furthest in direction d, with the points of A and B it came from.
      inline gjk_vertex epa_support( const gjk_shape &a, const gjk_shape &b, const vec3 &d ) {
        gjk_vertex v;
        v.a = gjk_support( a, d );
        v.b = gjk_support( b, -d );
        v.w = v.a - v.b;
        return v;
      }

      // The result when A - B has no volume (two points, segments or flat cores that overlap):
      // along `n`, a direction in which A - B has no extent, the cores need no move at all, so the
      // depth is 0 and the radii make the whole overlap. n is turned to point from B towards A.
      inline epa_res epa_flat( const gjk_vertex &any, vec3 n, const vec3 &hint ) {
        if( dot( n, hint ) < 0 ) {
          n = -n;
        }
        epa_res r;
        r.volume     = false;
        r.converged  = true;
        r.iterations = 0;
        r.depth      = 0;
        r.normal     = n;
        r.point_a    = any.a;
        r.point_b    = any.b;
        return r;
      }

      // A unit vector perpendicular to t (not 0): t crossed with the axis it is least along.
      inline vec3 epa_perpendicular( const vec3 &t ) {
        const fp64 x = t.x < 0 ? -t.x : t.x;
        const fp64 y = t.y < 0 ? -t.y : t.y;
        const fp64 z = t.z < 0 ? -t.z : t.z;
        vec3       axis( 0, 0, 1 );
        if( x <= y && x <= z ) {
          axis = vec3( 1, 0, 0 );
        } else if( y <= z ) {
          axis = vec3( 0, 1, 0 );
        }
        const vec3 p = cross( t, axis );
        return p / len( p );
      }

      // The part of `want` perpendicular to unit t, or another perpendicular when there is none.
      inline vec3 epa_perpendicular_to( const vec3 &t, const vec3 &want ) {
        const vec3 p = want - t * dot( want, t );
        const fp64 l = len( p );
        return l > 1e-9 * len( want ) && l > 0 ? p / l : epa_perpendicular( t );
      }

      // The faces of the tetrahedron on points 0 to 3, all turned outward by the side of the first
      // three that the fourth is on. That is one choice for the whole of it, so each edge is always
      // shared by two faces that run along it opposite ways, as the horizon search needs. GJK may
      // end with a flat tetrahedron, whose sides rounding decides: chosen face by face they came to
      // disagree. Flat, it is still a closed surface, two sides of a polygon, and EPA goes on from
      // there.
      inline void epa_tetrahedron( fm_mesh &m ) {
        const vec3 &p  = m.points[0];
        const bool  up = dot( cross( m.points[1] - p, m.points[2] - p ), m.points[3] - p ) > 0;
        m.add_face( 0, up ? 2 : 1, up ? 1 : 2 );
        m.add_face( 0, up ? 1 : 3, up ? 3 : 1 );
        m.add_face( 0, up ? 3 : 2, up ? 2 : 3 );
        m.add_face( 1, up ? 2 : 3, up ? 3 : 2 );
      }

      // Links each face's edges to the face across them (the starting polytope is small).
      inline void epa_link( fm_mesh &m ) {
        const uint32 n = uint32( m.faces.count );
        for( uint32 f = 0; f < n; ++f ) {
          for( uint32 e = 0; e < 3; ++e ) {
            const uint32 a = m.faces[f].v[e];
            const uint32 b = m.faces[f].v[( e + 1 ) % 3];
            for( uint32 g = 0; g < n; ++g ) {
              for( uint32 k = 0; k < 3; ++k ) {
                if( m.faces[g].v[k] == b && m.faces[g].v[( k + 1 ) % 3] == a ) {
                  m.faces[f].n[e] = g;
                }
              }
            }
          }
        }
      }

      // EPA's polytope: the face mesh over the points of A - B, with the points of A and B each
      // came from.
      struct epa_polytope {
        col::fixed_array<vec3> points; // those of A - B, the mesh's
        fm_mesh                mesh;
        col::fixed_array<vec3> pa;
        col::fixed_array<vec3> pb;

        explicit epa_polytope( mem::arena_ref a )
        : points( a, epa_max_points ), mesh( a, points.data, epa_max_points ),
          pa( a, epa_max_points ), pb( a, epa_max_points ) {}

        uint32 add_point( const gjk_vertex &v ) {
          points.push( v.w );
          pa.push( v.a );
          pb.push( v.b );
          return uint32( points.count - 1 );
        }
      };

      // A face's distance from the origin, or DBL_MAX when it is dead or has no normal.
      inline fp64 epa_offset( const fm_face &x ) {
        const bool counts = x.alive && ( x.normal.x != 0 || x.normal.y != 0 || x.normal.z != 0 );
        return counts ? x.offset : DBL_MAX;
      }

      // From how many faces on the offsets are kept in an array of their own, which is faster to
      // look through than the face records but has to be kept up to date. Boxes and other simple
      // hulls mostly end in 1 to 3 rounds and never get there; round shapes take 10 to 50, and are
      // 7-14% faster for it with clang and 2-5% with MSVC (Zen 5, 2027-01-01).
      constexpr usize epa_array_faces = 16;

      inline fp64 *epa_offsets( const fm_mesh &m, mem::arena_ref scratch ) {
        fp64 *offsets = scratch.push_array<fp64>( m.faces.cap );
        for( usize f = 0; f < m.faces.count; ++f ) {
          offsets[f] = epa_offset( m.faces[f] );
        }
        return offsets;
      }

      // After add_cone: the faces that died, then the new ones, which may have taken their slots.
      inline void renew_offsets( const fm_mesh &m, fp64 *offsets ) {
        for( usize i = 0; i < m.visible.count; ++i ) {
          offsets[m.visible[i]] = DBL_MAX;
        }
        for( usize i = 0; i < m.cone.count; ++i ) {
          offsets[m.cone[i]] = epa_offset( m.faces[m.cone[i]] );
        }
      }

      // The live face closest to the origin (the first, on a tie), qh_none if none is left.
      // offsets: null, or what epa_offsets() gave.
      inline uint32 epa_closest( const fm_mesh &m, const fp64 *offsets ) {
        uint32 best  = qh_none;
        fp64   least = DBL_MAX;
        for( uint32 f = 0; f < uint32( m.faces.count ); ++f ) {
          const fp64 d = offsets != nullptr ? offsets[f] : epa_offset( m.faces[f] );
          if( d < least ) {
            best  = f;
            least = d;
          }
        }
        return best;
      }

      // The origin projected onto a face, as weights of its corners (the signed-volume triangle
      // step).
      inline gjk_sub epa_weights( const epa_polytope &poly, const fm_face &face ) {
        gjk_vertex t[3];
        for( uint32 k = 0; k < 3; ++k ) {
          t[k].w = poly.mesh.points[face.v[k]];
        }
        return gjk_triangle( t, 0, 1, 2 );
      }

      // The origin projected onto the plane of a face, as the corners' weights (some negative when
      // the projection lies outside the triangle).
      inline gjk_sub epa_plane_weights( const epa_polytope &poly, const fm_face &face ) {
        const vec3 &w0  = poly.mesh.points[face.v[0]];
        const vec3 &w1  = poly.mesh.points[face.v[1]];
        const vec3 &w2  = poly.mesh.points[face.v[2]];
        const vec3  q   = face.normal * face.offset;
        const fp64  all = dot( face.normal, cross( w1 - w0, w2 - w0 ) );
        gjk_sub     w;
        w.count     = 3;
        w.index[0]  = 0;
        w.index[1]  = 1;
        w.index[2]  = 2;
        w.weight[0] = dot( face.normal, cross( w1 - q, w2 - q ) ) / all;
        w.weight[1] = dot( face.normal, cross( w2 - q, w0 - q ) ) / all;
        w.weight[2] = 1 - w.weight[0] - w.weight[1];
        return w;
      }

      // The result at face b, a copy of the face that was closest: its depth and normal, and the
      // points of A and B at the origin's projection. A flat part of A - B is split into coplanar
      // triangles with the same offset, and the projection may lie in another of them than b:
      // then that one gives the points. On a curved flat part (a cylinder's cap) the triangles
      // only fill a polygon inside it, and the projection may lie in none of them: then the
      // plane's weights give the points (exact when one side's points are the same at every
      // corner, as against a cap). `slot` is b's slot when the mesh is as it was then, else
      // qh_none: after EPA went on, the coplanar faces are those alive now.
      inline epa_res epa_at_face(
        const epa_polytope &poly, const fm_face &b, uint32 slot, fp64 eps
      ) {
        const fm_mesh &m    = poly.mesh;
        const fm_face *face = &b;
        gjk_sub        w    = epa_weights( poly, b );
        if( w.count < 3 ) {
          for( uint32 g = 0; g < uint32( m.faces.count ); ++g ) {
            const fm_face &x = m.faces[g];
            if(
              g == slot || !x.alive || x.offset > b.offset + eps ||
              dot( x.normal, b.normal ) < 1 - 1e-12
            ) {
              continue;
            }
            const gjk_sub wg = epa_weights( poly, x );
            if( wg.count == 3 ) {
              face = &x;
              w    = wg;
              break;
            }
          }
          if( w.count < 3 ) {
            w = epa_plane_weights( poly, b );
          }
        }
        epa_res r;
        r.volume     = true;
        r.converged  = false;
        r.iterations = 0;
        r.depth      = b.offset;
        r.normal     = -b.normal;
        r.point_a    = poly.pa[face->v[w.index[0]]] * w.weight[0];
        r.point_b    = poly.pb[face->v[w.index[0]]] * w.weight[0];
        for( uint32 k = 1; k < w.count; ++k ) {
          r.point_a += poly.pa[face->v[w.index[k]]] * w.weight[k];
          r.point_b += poly.pb[face->v[w.index[k]]] * w.weight[k];
        }
        return r;
      }

      // EPA on two prepared cores that overlap, from GJK's final simplex. The simplex is first
      // blown up to a polytope with volume around the origin (more support points, as thesis
      // section 2.5 does); then the face of the polytope closest to the origin is pushed out to
      // the support point in its normal until that point is no further out than the face. The
      // polytope lives in `scratch`, which is rewound before returning. `hint` is the direction
      // to use when A - B has no volume (made perpendicular to it as needed).
      inline epa_res epa(
        const gjk_shape &a, const gjk_shape &b, const gjk_run &run, const vec3 &hint,
        mem::arena_ref scratch
      ) {
        gjk_vertex p[4];
        uint32     count = run.count;
        for( uint32 k = 0; k < count; ++k ) {
          p[k] = run.simplex[k];
        }

        // The tolerance for "no extent": rounding in the world coordinates of the shapes' points.
        fp64 size = 0;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 s = len( p[k].a ) + len( p[k].b );
          size         = s > size ? s : size;
        }
        const fp64 eps = 64 * DBL_EPSILON * ( size > 1 ? size : 1 );

        // Blow up a point to a segment.
        if( count == 1 ) {
          const vec3 axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                                 vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
          for( uint32 k = 0; k < 6 && count == 1; ++k ) {
            const gjk_vertex v = epa_support( a, b, axes[k] );
            if( len( v.w - p[0].w ) > eps ) {
              p[count++] = v;
            }
          }
          if( count == 1 ) {
            const vec3 h = len( hint ) > 0 ? hint / len( hint ) : vec3( 0, 1, 0 );
            return epa_flat( p[0], h, h );
          }
        }
        // A triangle without width, which GJK may end with too, is the longest of its sides: the
        // origin is on that one.
        if( count == 3 ) {
          uint32 a_end  = 0;
          fp64   length = 0;
          for( uint32 k = 0; k < 3; ++k ) {
            const fp64 l = len( p[( k + 1 ) % 3].w - p[k].w );
            if( l > length ) {
              length = l;
              a_end  = k;
            }
          }
          const fp64 area = len( cross( p[1].w - p[0].w, p[2].w - p[0].w ) );
          if( length > eps && area <= eps * length ) {
            const gjk_vertex v = p[a_end], w = p[( a_end + 1 ) % 3];
            p[0]  = v;
            p[1]  = w;
            count = 2;
          }
        }
        // A segment to a triangle.
        if( count == 2 ) {
          const vec3 t     = ( p[1].w - p[0].w ) / len( p[1].w - p[0].w );
          const vec3 e1    = epa_perpendicular( t );
          const vec3 e2    = cross( t, e1 );
          const vec3 ds[4] = { e1, -e1, e2, -e2 };
          for( uint32 k = 0; k < 4 && count == 2; ++k ) {
            const gjk_vertex v = epa_support( a, b, ds[k] );
            const vec3       d = v.w - p[0].w;
            if( len( d - t * dot( d, t ) ) > eps ) {
              p[count++] = v;
            }
          }
          if( count == 2 ) {
            const vec3 h = len( hint ) > 0 ? hint : vec3( 0, 1, 0 );
            return epa_flat( p[0], epa_perpendicular_to( t, h ), h );
          }
        }
        // A triangle to a tetrahedron, with an apex on whichever side has extent (the origin,
        // on the triangle, is then on a face: EPA's first step pushes that face out).
        if( count == 3 ) {
          vec3 n              = cross( p[1].w - p[0].w, p[2].w - p[0].w );
          n                   = n / len( n );
          const gjk_vertex up = epa_support( a, b, n );
          if( dot( up.w - p[0].w, n ) > eps ) {
            p[count++] = up;
          } else {
            const gjk_vertex down = epa_support( a, b, -n );
            if( dot( p[0].w - down.w, n ) <= eps ) {
              return epa_flat( p[0], n, len( hint ) > 0 ? hint : n );
            }
            p[count++] = down;
          }
        }

        const usize start = scratch.pos();
        epa_res     res;
        {
          epa_polytope poly( scratch );
          poly.mesh.eps = eps;
          for( uint32 k = 0; k < 4; ++k ) {
            poly.add_point( p[k] );
          }
          epa_tetrahedron( poly.mesh );
          epa_link( poly.mesh );

          // The closest face's offset is a lower bound on the depth and never falls; the support
          // value in a face's normal is an upper bound. Rounding can break the polytope when the
          // bounds are close: then the lower bound falls or passes the upper bound, and EPA keeps
          // the last face that was right. Its result (the weights, a triangle step) is made once,
          // after the loop, from a copy of the face: most runs end at the face they last chose,
          // with the polytope as it was, so the copy and the polytope give the same result as
          // making it each iteration did (27 times a deep query in explorations/collision).
          fp64       upper      = DBL_MAX;
          bool       have       = false;
          uint32     iterations = 0;
          bool       converged  = false;
          const fp64 serr       = epa_storage_scale( a.core ) + epa_storage_scale( b.core );
          fm_face    kept;          // the last face that was right
          uint32     kept_slot = 0; // its slot while the polytope is unchanged since, else qh_none
          fp64      *offsets   = nullptr;
          for( ;; ) {
            if( offsets == nullptr && poly.mesh.faces.count > epa_array_faces ) {
              offsets = epa_offsets( poly.mesh, scratch );
            }
            const uint32 best = epa_closest( poly.mesh, offsets );
            if( best == qh_none ) {
              STYX_HOOK_EPA_EXIT( 1 );
              break;
            }
            const fm_face &face = poly.mesh.faces[best];
            if(
              have && ( face.offset < kept.offset - eps - serr || face.offset > upper + eps + serr )
            ) {
              STYX_HOOK_EPA_EXIT( face.offset < kept.offset - eps - serr ? 2 : 3 );
              break;
            }
            kept      = face;
            kept_slot = best;
            have      = true;
            if( iterations == epa_max_iterations ) {
              STYX_HOOK_EPA_EXIT( 4 );
              break;
            }
            const gjk_vertex v = epa_support( a, b, face.normal );
            ++iterations;
            const fp64 h   = dot( face.normal, v.w );
            upper          = h < upper ? h : upper;
            const fp64 tol = epa_relative_tolerance * face.offset > eps ?
                               epa_relative_tolerance * face.offset :
                               eps;
            if( h - face.offset <= tol ) {
              converged = true;
              STYX_HOOK_EPA_EXIT( 5 );
              break;
            }
            const uint32 eye = poly.add_point( v );
            poly.mesh.find_horizon( best, v.w );
            if( poly.mesh.horizon.count < 3 ) {
              STYX_HOOK_EPA_EXIT( 6 );
              break;
            }
            kept_slot = qh_none; // the cone kills kept's face, and its slot may be reused
            poly.mesh.add_cone( eye );
            if( offsets != nullptr ) {
              renew_offsets( poly.mesh, offsets );
            }
          }
          if( have ) {
            res = epa_at_face( poly, kept, kept_slot, eps );
          } else {
            // Every face collapsed: rounding left no volume after all.
            const vec3 n = len( hint ) > 0 ? hint / len( hint ) : vec3( 0, 1, 0 );
            res          = epa_flat( p[0], n, n );
          }
          res.converged  = have && converged;
          res.iterations = iterations;
        }
        scratch.pop( scratch.pos() - start );
        return res;
      }

      // ---- The contact query's margin -----------------------------------------------------------

      // A frustum's caps and radii moved in by s on every side (the inner parallel body), or
      // false when nothing is left. Where a radius would go below 0 the cone ends at its apex.
      struct frustum_inset {
        bool valid;
        fp64 bottom_y, top_y, bottom_radius, top_radius;
      };

      inline frustum_inset inset_frustum( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 s ) {
        frustum_inset f;
        f.valid      = false;
        const fp64 h = y1 - y0;
        const fp64 d = r1 - r0;
        const fp64 k = s * sqrt( h * h + d * d ) / h; // how far the side moves in, across the axis
        f.bottom_y   = y0 + s;
        f.top_y      = y1 - s;
        f.bottom_radius = r0 + ( f.bottom_y - y0 ) * d / h - k;
        f.top_radius    = r0 + ( f.top_y - y0 ) * d / h - k;
        if( f.top_y <= f.bottom_y || ( f.bottom_radius < 0 && f.top_radius < 0 ) ) {
          return f;
        }
        if( f.top_radius < 0 || f.bottom_radius < 0 ) {
          const fp64 apex = y0 + ( k - r0 ) * h / d; // where the moved side reaches the axis
          if( f.top_radius < 0 ) {
            f.top_y      = apex;
            f.top_radius = 0;
          } else {
            f.bottom_y      = apex;
            f.bottom_radius = 0;
          }
          if( f.top_y <= f.bottom_y ) {
            return f;
          }
        }
        f.valid = true;
        return f;
      }

      // The shape the contact query works on: when its radius is below `margin`, a box,
      // cylinder or frustum has its core moved in by the difference and gets it back as radius,
      // so the shape is the same but for edges and corners rounded by the margin. A core too thin
      // for the whole difference moves in as far as it can. Shapes without volume can't move in,
      // and ellipsoids and hulls are left as they are.
      inline shape contact_shape( const shape &s, fp64 margin ) {
        shape      t    = s;
        const fp64 want = margin - s.core.radius;
        if( want <= 0 ) {
          return t;
        }
        shape_params &p  = t.core.params;
        fp64          in = 0;
        switch( s.core.type ) {
          case shape_box: {
            fp64 most = p.box.half_x < p.box.half_y ? p.box.half_x : p.box.half_y;
            most      = p.box.half_z < most ? p.box.half_z : most;
            in        = want < most ? want : most;
            p.box.half_x -= in;
            p.box.half_y -= in;
            p.box.half_z -= in;
          } break;
          case shape_cylinder: {
            fp64 most = p.cylinder.half_height < p.cylinder.radius ? p.cylinder.half_height :
                                                                     p.cylinder.radius;
            in        = want < most ? want : most;
            p.cylinder.half_height -= in;
            p.cylinder.radius -= in;
          } break;
          case shape_frustum: {
            // The whole difference if it fits, else the most that fits, by bisection (a sharp
            // cone keeps little).
            const fp64 y0 = p.frustum.bottom_y, y1 = p.frustum.top_y;
            const fp64 r0 = p.frustum.bottom_radius, r1 = p.frustum.top_radius;
            in = want;
            if( !inset_frustum( y0, y1, r0, r1, in ).valid ) {
              fp64 lo = 0, hi = want;
              for( uint32 k = 0; k < 64; ++k ) {
                const fp64 mid = 0.5 * ( lo + hi );
                if( inset_frustum( y0, y1, r0, r1, mid ).valid ) {
                  lo = mid;
                } else {
                  hi = mid;
                }
              }
              in = lo;
            }
            if( in > 0 ) {
              const frustum_inset f   = inset_frustum( y0, y1, r0, r1, in );
              p.frustum.bottom_y      = f.bottom_y;
              p.frustum.top_y         = f.top_y;
              p.frustum.bottom_radius = f.bottom_radius;
              p.frustum.top_radius    = f.top_radius;
            }
          } break;
          default: {
          } break;
        }
        t.core.radius += in;
        return t;
      }

      // Two shapes as the contact query and the search for its points work on them (contact_shape),
      // so that both take the same.
      struct contact_shapes {
        shape a, b;
      };
      inline contact_shapes contact_shapes_of( const shape &a, const shape &b, fp64 margin ) {
        return contact_shapes{ contact_shape( a, margin ), contact_shape( b, margin ) };
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
