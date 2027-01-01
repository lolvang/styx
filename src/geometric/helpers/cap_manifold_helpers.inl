#pragma once
#include "manifold_helpers.inl"

// The cap manifold's internals (manifold.h). A cap is a core's part within a slab under its
// support plane: its points, the edges in it and the planes of its surface facing the other
// shape, stored on the contact plane as ( u, v, height ).

namespace styx {
  namespace geometric {
    namespace helpers {
      // ---- Polygons in a plane ----

      // The convex hull (counter-clockwise) of n points given as ( u, v ), into hu / hv; its count.
      // Also the input index of each corner, into hi unless it is null.
      // A hull vertex as a point.
      inline vec3 hull_point( const hull_data &h, uint32 v ) {
        return vec3( h.x[v], h.y[v], h.z[v] );
      }

      // A point of hull_2d's work, with its index.
      struct hull_2d_item {
        fp64   u, v;
        uint32 i;
      };

      // By u, then v, then index.
      struct hull_2d_order {
        bool before( const hull_2d_item &a, const hull_2d_item &b ) const {
          return a.u != b.u ? a.u < b.u : a.v != b.v ? a.v < b.v : a.i < b.i;
        }
      };

      // The convex hull of n points in the plane, counter-clockwise from the lowest u, then v, into
      // hu and hv, with the points' indices in hi unless it is null; its count. work has room for
      // 3 n items.
      inline uint32 hull_2d(
        const fp64 *u, const fp64 *v, uint32 n, fp64 *hu, fp64 *hv, uint32 *hi, hull_2d_item *work
      ) {
        if( n < 3 ) {
          for( uint32 i = 0; i < n; ++i ) {
            hu[i] = u[i];
            hv[i] = v[i];
            if( hi != nullptr ) {
              hi[i] = i;
            }
          }
          return n;
        }
        // Sorted by u, then v, as values with their index (no indirection in the sort).
        hull_2d_item *sorted = work, *out = work + n;
        for( uint32 i = 0; i < n; ++i ) {
          sorted[i] = hull_2d_item{ u[i], v[i], i };
        }
        algo::quick_sort( sorted, n, hull_2d_order() );
        uint32 k = 0;
        for( int pass = 0; pass < 2; ++pass ) {
          const uint32 base = k;
          for( uint32 j = 0; j < n; ++j ) {
            const hull_2d_item &c = sorted[pass == 0 ? j : n - 1 - j];
            while( k >= base + 2 ) {
              const hull_2d_item &p = out[k - 2], &q = out[k - 1];
              if( ( q.u - p.u ) * ( c.v - p.v ) - ( q.v - p.v ) * ( c.u - p.u ) > 1e-15 ) {
                break;
              }
              --k;
            }
            out[k++] = c;
          }
          --k;
        }
        for( uint32 i = 0; i < k; ++i ) {
          if( hi != nullptr ) {
            hi[i] = out[i].i;
          }
          hu[i] = out[i].u;
          hv[i] = out[i].v;
        }
        return k;
      }

      inline fp64 area_2d( const fp64 *u, const fp64 *v, uint32 n ) {
        fp64 a = 0;
        for( uint32 i = 0; i < n; ++i ) {
          const uint32 j = i + 1 < n ? i + 1 : 0;
          a += u[i] * v[j] - u[j] * v[i];
        }
        return a / 2;
      }

      // Whether ( x, y ) is inside the counter-clockwise polygon, by more than `in`.
      inline bool inside_2d( const fp64 *u, const fp64 *v, uint32 n, fp64 x, fp64 y, fp64 in ) {
        if( n < 3 ) {
          return false;
        }
        for( uint32 i = 0; i < n; ++i ) {
          const uint32 j  = i + 1 < n ? i + 1 : 0;
          const fp64   ex = u[j] - u[i], ey = v[j] - v[i];
          const fp64 c = ( ex * ( y - v[i] ) - ey * ( x - u[i] ) ) / std::sqrt( ex * ex + ey * ey );
          if( c < in ) {
            return false;
          }
        }
        return true;
      }

      // ---- The cap manifold ----


      // A plane of a cap's surface as its height along n over the contact plane's ( u, v ):
      // z = zu u + zv v + z0.
      struct cap_plane {
        fp64 zu, zv, z0;
      };

      // A core's cap in world space: points whose convex hull it is, and the planes of its surface
      // facing the other shape.
      struct cap {
        uint32     room = 0; // points, planes and edges it has room for
        uint32     count;
        vec3      *points;
        uint32     planes;
        cap_plane *plane;
        uint32     edges; // its edges in the slab, from edge[2 k] to edge[2 k + 1]
        vec3      *edge;
        bool      *vertex; // per point: a corner of the core, not where an edge leaves the slab
        // The points where the hull crosses the slab's floor, in turn round the cap: points
        // ring_first to ring_first + ring_count - 1 (none on a box, or a hull wholly in the slab).
        uint32 ring_first, ring_count;
        // A cylinder's or frustum's cap with its side line and a flat end both in the slab: between
        // them the surface is curved and its planes (the end's and the side's tangent plane) are
        // only a lower bound of its height, exact on the pieces themselves. Points piece_first[k]
        // to piece_first[k] + piece_count[k] - 1 are piece k's, in order round it (2 for a line).
        bool   curved         = false;
        uint32 pieces         = 0;
        uint32 piece_first[4] = {};
        uint32 piece_count[4] = {};
      };

      // Whether the surface height of c from its planes is exact over ( u, v ): always but on a
      // curved cap, where ( u, v ) must lie on one of its pieces (within tol).
      inline bool exact_at( const cap &c, fp64 u, fp64 v, fp64 tol ) {
        if( !c.curved ) {
          return true;
        }
        for( uint32 k = 0; k < c.pieces; ++k ) {
          const vec3  *p = c.points + c.piece_first[k];
          const uint32 n = c.piece_count[k];
          if( n == 2 ) {
            const fp64 du = p[1].x - p[0].x, dv = p[1].y - p[0].y, ll = du * du + dv * dv;
            const fp64 t  = ll > 0 ? ( ( u - p[0].x ) * du + ( v - p[0].y ) * dv ) / ll : 0;
            const fp64 tc = t < 0 ? 0 : ( t > 1 ? 1 : t );
            const fp64 eu = p[0].x + du * tc - u, ev = p[0].y + dv * tc - v;
            if( eu * eu + ev * ev <= tol * tol ) {
              return true;
            }
            continue;
          }
          // A convex polygon in either turn: inside when no edge has the point on its other side.
          fp64 area = 0;
          for( uint32 i = 0; i < n; ++i ) {
            const uint32 j = i + 1 < n ? i + 1 : 0;
            area += p[i].x * p[j].y - p[j].x * p[i].y;
          }
          const fp64 o  = area >= 0 ? 1 : -1;
          bool       in = n >= 3;
          for( uint32 i = 0; i < n && in; ++i ) {
            const uint32 j  = i + 1 < n ? i + 1 : 0;
            const fp64   du = p[j].x - p[i].x, dv = p[j].y - p[i].y;
            const fp64   cr = o * ( du * ( v - p[i].y ) - dv * ( u - p[i].x ) );
            in              = cr >= 0 || cr * cr <= tol * tol * ( du * du + dv * dv );
          }
          if( in ) {
            return true;
          }
        }
        return false;
      }

      // The cap's outline from its ring, counter-clockwise into hu / hv with the points' indices in
      // hi; its count, or 0 when the ring can't give it: fewer than 3 points, or not convex. The
      // floor is parallel to the contact plane, so the ring is a plane section of the hull seen
      // straight on: convex. A corner of the cap outside it (a cap that reaches past the hull's
      // silhouette, as a box's bottom corners whose sides lean out) replaces the ring's edges it
      // sees.
      inline uint32 ring_outline(
        const cap &c, fp64 *hu, fp64 *hv, uint32 *hi, mem::arena_ref scratch
      ) {
        const uint32 f0 = c.ring_first;
        uint32       n  = c.ring_count;
        if( n < 3 ) {
          return 0;
        }
        fp64 area = 0;
        for( uint32 i = 0; i < n; ++i ) {
          const vec3 &p = c.points[f0 + i], &q = c.points[f0 + ( i + 1 < n ? i + 1 : 0 )];
          area += p.x * q.y - q.x * p.y;
        }
        if( area == 0 ) {
          return 0;
        }
        for( uint32 i = 0; i < n; ++i ) {
          const uint32 k = area > 0 ? f0 + i : f0 + n - 1 - i;
          hu[i]          = c.points[k].x;
          hv[i]          = c.points[k].y;
          hi[i]          = k;
        }
        const fp64 eps = 1e-12 * std::fabs( area );
        bool       ok  = true;
        for( uint32 i = 0; i < n; ++i ) {
          const uint32 j = i + 1 < n ? i + 1 : 0, m = j + 1 < n ? j + 1 : 0;
          ok =
            ok &&
            ( hu[j] - hu[i] ) * ( hv[m] - hv[j] ) - ( hv[j] - hv[i] ) * ( hu[m] - hu[j] ) >= -eps;
        }
        if( !ok ) {
          return 0;
        }
        if( f0 == 0 ) {
          return n;
        }
        // Each point before the ring adds at most one corner.
        const usize  mark = scratch.pos();
        const uint32 room = n + f0;
        bool        *sees = scratch.push_array<bool>( room );
        fp64        *tu   = scratch.push_array<fp64>( room );
        fp64        *tv   = scratch.push_array<fp64>( room );
        uint32      *ti   = scratch.push_array<uint32>( room );
        for( uint32 k = 0; k < f0; ++k ) {
          const fp64 qu = c.points[k].x, qv = c.points[k].y;
          bool       out = false;
          for( uint32 i = 0; i < n; ++i ) {
            const uint32 j = i + 1 < n ? i + 1 : 0;
            sees[i] =
              ( hu[j] - hu[i] ) * ( qv - hv[i] ) - ( hv[j] - hv[i] ) * ( qu - hu[i] ) < -eps;
            out = out || sees[i];
          }
          if( !out ) {
            continue;
          }
          // The edges it sees are a run, from the one after an unseen edge: keep the corners from
          // the run's end round to its start, then the point.
          uint32 start = 0;
          while( start < n && !( sees[start] && !sees[start == 0 ? n - 1 : start - 1] ) ) {
            ++start;
          }
          if( start == n ) {
            scratch.pop( scratch.pos() - mark );
            return 0; // it sees them all: a sliver, its area lost in rounding
          }
          uint32 end = start;
          while( sees[end + 1 < n ? end + 1 : 0] ) {
            end = end + 1 < n ? end + 1 : 0;
          }
          uint32 m = 0;
          for( uint32 i = end + 1 < n ? end + 1 : 0;; i = i + 1 < n ? i + 1 : 0 ) {
            tu[m]   = hu[i];
            tv[m]   = hv[i];
            ti[m++] = hi[i];
            if( i == start ) {
              break;
            }
          }
          tu[m]   = qu;
          tv[m]   = qv;
          ti[m++] = k;
          for( uint32 i = 0; i < m; ++i ) {
            hu[i] = tu[i];
            hv[i] = tv[i];
            hi[i] = ti[i];
          }
          n = m;
        }
        scratch.pop( scratch.pos() - mark );
        return n;
      }

      // The frame of the contact plane: origin o, axes e1 and e2, normal n (from B towards A).
      struct cap_frame {
        vec3 o, e1, e2, n;
      };

      // The frame f in s's own space, so a cap is built from the hull's points without rotating
      // them.
      inline cap_frame local_frame( const shape &s, const cap_frame &f ) {
        const quat iq = conj( s.rotation );
        cap_frame  l;
        l.o  = rotate( f.o - s.position, iq );
        l.e1 = rotate( f.e1, iq );
        l.e2 = rotate( f.e2, iq );
        l.n  = rotate( f.n, iq );
        return l;
      }

      // A point of s's own space on the contact plane: ( u, v, height along n ).
      inline vec3 on_plane( const cap_frame &l, const vec3 &p ) {
        const vec3 d = p - l.o;
        return vec3( dot( d, l.e1 ), dot( d, l.e2 ), dot( d, l.n ) );
      }

      inline cap_frame make_frame( const vec3 &o, const vec3 &n ) {
        cap_frame f;
        f.o  = o;
        f.n  = n;
        f.e1 = norm( cross( std::fabs( n.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ), n ) );
        f.e2 = cross( n, f.e1 );
        return f;
      }

      // The plane with normal m (world, of any length, outward or inward) through point p, as a
      // height over the contact plane. m must not lie in the contact plane.
      inline cap_plane height_plane( const cap_frame &f, const vec3 &m, const vec3 &p ) {
        const fp64 mn = dot( m, f.n );
        cap_plane  c;
        c.zu = -dot( m, f.e1 ) / mn;
        c.zv = -dot( m, f.e2 ) / mn;
        c.z0 = dot( m, p - f.o ) / mn;
        return c;
      }

      // Adds the plane unless one within rounding of it is there already. is_new: the caller knows
      // that none is.
      inline void add_plane( cap &c, const cap_plane &p, bool is_new = false ) {
        for( uint32 k = is_new ? c.planes : 0; k < c.planes; ++k ) {
          const cap_plane &q = c.plane[k];
          if(
            std::fabs( q.zu - p.zu ) < 1e-9 && std::fabs( q.zv - p.zv ) < 1e-9 &&
            std::fabs( q.z0 - p.z0 ) < 1e-9
          ) {
            return;
          }
        }
        if( c.planes < c.room ) {
          c.plane[c.planes++] = p;
        }
      }

      inline void add_edge( cap &c, const vec3 &p, const vec3 &q ) {
        if( c.edges < c.room ) {
          c.edge[2 * c.edges]     = p;
          c.edge[2 * c.edges + 1] = q;
          ++c.edges;
        }
      }

      inline void add_point( cap &c, const vec3 &p, bool vertex ) {
        if( c.count < c.room ) {
          c.vertex[c.count]   = vertex;
          c.points[c.count++] = p;
        }
      }

      // Where a core ends in a direction.
      struct core_end {
        vec3   along;  // the direction, in the core's space, length 1
        vec3   point;  // the support point, in the core's space and without the radius
        fp64   height; // the point's along it: no point of the core has more
        uint32 vertex; // of a hull with neighbours, else hull_no_warm
      };

      // Of s along e (world, length 1).
      inline core_end core_end_of( const shape &s, const vec3 &e ) {
        core_end end;
        end.along  = rotate( e, conj( s.rotation ) );
        end.vertex = hull_no_warm;
        switch( s.core.type ) {
          case shape_hull: {
            const hull_support_res r =
              hull_support_from( *s.core.params.hull.data, end.along, hull_no_warm );
            end.point  = r.point;
            end.vertex = r.vertex;
          } break;
          case shape_hullf: {
            const hull_support_res r =
              hull_support_from( *s.core.params.hullf.data, end.along, hull_no_warm );
            end.point  = r.point;
            end.vertex = r.vertex;
          } break;
          default: {
            end.point = core_support( s.core, end.along );
          } break;
        }
        end.height = dot( end.point, end.along );
        return end;
      }

      // A hull core's cap at its end, at depth w: the walk from the support vertex
      // over the neighbours that lie in the slab, the edges that leave it cut at its floor, and the
      // planes of the triangles round each vertex in the slab that face that way.
      inline cap hull_cap(
        const hull_data &h, const shape &s, const core_end &end, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      ) {
        const vec3     &l  = end.along;
        const cap_frame fl = local_frame( s, f );
        cap             c;
        c.room                 = 4 * h.vertex_count + 16;
        c.count                = 0;
        c.planes               = 0;
        c.points               = scratch.push_array<vec3>( c.room );
        c.plane                = scratch.push_array<cap_plane>( c.room );
        c.edges                = 0;
        c.edge                 = scratch.push_array<vec3>( 2 * c.room );
        c.vertex               = scratch.push_array<bool>( c.room );
        uint32      *in        = scratch.push_array<uint32>( c.room );
        const uint32 v0        = end.vertex;
        const fp64   floor     = end.height - w;
        uint32       n_in      = 1;
        in[0]                  = v0;
        const uint32 seen_bits = 8, seen_slots = 1u << seen_bits;
        uint32      *seen_set = scratch.push_array<uint32>( seen_slots );
        for( uint32 k = 0; k < seen_slots; ++k ) {
          seen_set[k] = ~0u;
        }
        seen_set[( v0 * 2654435761u ) >> ( 32 - seen_bits )] = v0;

        bool   has_exit = false;
        uint32 exit_in = 0, exit_out = 0;
        for( uint32 i = 0; i < n_in; ++i ) {
          const uint32 v     = in[i];
          const vec3   pv    = hull_point( h, v );
          const uint32 first = h.vertex_first[v], last = h.vertex_first[v + 1];
          const vec3   qv = on_plane( fl, pv );
          add_point( c, qv, true );

          for( uint32 k = first; k < last; ++k ) {
            const uint32 u  = h.vertex_neighbours[k];
            const vec3   pu = hull_point( h, u );
            const fp64   du = dot( pu, l );
            if( du >= floor ) {
              // Seen before: a small hash set of the walked vertices, a scan once it is half full.
              bool seen = false;
              if( n_in < seen_slots / 2 ) {
                uint32 hs = ( u * 2654435761u ) >> ( 32 - seen_bits );
                while( seen_set[hs] != ~0u && !seen ) {
                  seen = seen_set[hs] == u;
                  hs   = ( hs + 1 ) & ( seen_slots - 1 );
                }
                if( !seen ) {
                  seen_set[hs] = u;
                }
              } else {
                for( uint32 j = 0; j < n_in && !seen; ++j ) {
                  seen = in[j] == u;
                }
              }
              if( !seen && n_in < c.room ) {
                in[n_in++] = u;
              }
              if( v < u ) {
                add_edge( c, qv, on_plane( fl, pu ) );
              }
            } else if( !has_exit ) {
              has_exit = true; // where the boundary walk below starts
              exit_in  = v;
              exit_out = u;
            }
            // The triangle v, u, next neighbour lies in one of v's faces. Each triangle is taken
            // once, from its lowest-numbered corner in the slab.
            const uint32 u2 = h.vertex_neighbours[k + 1 < last ? k + 1 : first];
            if( ( u < v && du >= floor ) || ( u2 < v && dot( hull_point( h, u2 ), l ) >= floor ) ) {
              continue;
            }
            const vec3 m  = cross( pu - pv, hull_point( h, u2 ) - pv );
            const fp64 ml = dot( m, l ), up = dot( m, pv ) < 0 ? -ml : ml;
            if( up <= 0 || up * up <= 1e-18 * dot( m, m ) ) {
              continue; // not facing the other shape, or no triangle
            }
            // A face of 4 corners or more gives its plane from several of its triangles.
            add_plane( c, height_plane( fl, m, pv ), h.vertex_across == nullptr );
          }
        }
        // The boundary: from an edge x -> y leaving the slab, go round the face after y round x
        // (corners x, then the neighbour after the one before, ...) to its first corner below the
        // floor; the edge into it is the next crossing. The slab's part of a convex hull is a disc,
        // so this goes once round the cap, in turn.
        c.ring_first = c.count;
        c.ring_count = 0;
        if( has_exit ) {
          uint32 x = exit_in, y = exit_out;
          for( uint32 steps = 0; steps < c.room; ++steps ) {
            const vec3 px = hull_point( h, x ), py = hull_point( h, y );
            const fp64 dx = dot( px, l ), dy = dot( py, l );
            const vec3 wx = on_plane( fl, px + ( py - px ) * ( ( dx - floor ) / ( dx - dy ) ) );
            add_point( c, wx, false );
            add_edge( c, on_plane( fl, px ), wx );
            ++c.ring_count;
            uint32 a = x, b = hull_after( h, x, y );
            for( uint32 t = 0; t < h.vertex_count && dot( hull_point( h, b ), l ) >= floor; ++t ) {
              const uint32 next = hull_after( h, b, a );
              a                 = b;
              b                 = next;
            }
            x = a;
            y = b;
            if( x == exit_in && y == exit_out ) {
              break;
            }
          }
        }
        return c;
      }

      // Box corner k's neighbour after j (j = k ^ 1, k ^ 2 or k ^ 4) in turn round it, seen from
      // outside.
      inline uint32 box_after( uint32 k, uint32 j ) {
        const uint32 bits = ( k & 1 ) + ( ( k >> 1 ) & 1 ) + ( ( k >> 2 ) & 1 );
        const uint32 b    = k ^ j;
        const uint32 xyz  = b == 1 ? 2 : b == 2 ? 4 : 1; // x, y, z
        const uint32 xzy  = b == 1 ? 4 : b == 4 ? 2 : 1; // x, z, y
        return k ^ ( bits & 1 ? xyz : xzy );
      }

      // A box core's cap at its end, at depth w: its corners in the slab, its edges cut at the
      // floor, and every face that faces that way (the envelope of all of them is the box's surface
      // on that side).
      inline cap box_cap(
        const shape &s, const core_end &end, fp64 w, const cap_frame &f, mem::arena_ref scratch
      ) {
        const shape_params &p  = s.core.params;
        const vec3         &l  = end.along;
        const cap_frame     fl = local_frame( s, f );
        const vec3          hx( p.box.half_x, p.box.half_y, p.box.half_z );
        cap                 c;
        c.room       = 24; // 8 corners and 12 edges' exits; 6 planes; 12 edges
        c.count      = 0;
        c.planes     = 0;
        c.points     = scratch.push_array<vec3>( c.room );
        c.plane      = scratch.push_array<cap_plane>( c.room );
        c.edges      = 0;
        c.edge       = scratch.push_array<vec3>( 2 * c.room );
        c.vertex     = scratch.push_array<bool>( c.room );
        c.ring_first = 0;
        c.ring_count = 0;
        vec3 corner[8], wc[8]; // the corners, and on the contact plane
        fp64 d[8];
        for( uint32 k = 0; k < 8; ++k ) {
          corner[k] = vec3( k & 1 ? hx.x : -hx.x, k & 2 ? hx.y : -hx.y, k & 4 ? hx.z : -hx.z );
          d[k]      = dot( corner[k], l );
        }
        const fp64 floor = end.height - w;
        for( uint32 k = 0; k < 8; ++k ) {
          if( d[k] >= floor ) {
            wc[k] = on_plane( fl, corner[k] );
          }
        }
        for( uint32 k = 0; k < 8; ++k ) {
          if( d[k] < floor ) {
            continue;
          }
          add_point( c, wc[k], true );
          for( uint32 b = 1; b < 8; b <<= 1 ) {
            const uint32 j = k ^ b;
            if( j > k && d[j] >= floor ) {
              add_edge( c, wc[k], wc[j] );
            }
          }
        }
        // The ring, walked as on a hull. Corner k's neighbours differ in one bit; seen from outside
        // they go round it in the order x, y, z when an odd number of its coordinates are positive
        // (one or three bits set), else x, z, y.
        c.ring_first = c.count;
        uint32 x = 8, y = 8;
        for( uint32 k = 0; k < 8 && x == 8; ++k ) {
          for( uint32 b = 1; b < 8 && x == 8; b <<= 1 ) {
            if( d[k] >= floor && d[k ^ b] < floor ) {
              x = k;
              y = k ^ b;
            }
          }
        }
        if( x < 8 ) {
          const uint32 sx = x, sy = y;
          for( uint32 steps = 0; steps < 12; ++steps ) {
            const uint32 lo = x < y ? x : y, hi = x < y ? y : x;
            const vec3   xp =
              corner[lo] + ( corner[hi] - corner[lo] ) * ( ( d[lo] - floor ) / ( d[lo] - d[hi] ) );
            const vec3 wx = on_plane( fl, xp );
            add_point( c, wx, false );
            add_edge( c, wc[x], wx );
            ++c.ring_count;
            uint32 a = x, b = box_after( x, y );
            for( uint32 t = 0; t < 8 && d[b] >= floor; ++t ) {
              const uint32 next = box_after( b, a );
              a                 = b;
              b                 = next;
            }
            x = a;
            y = b;
            if( x == sx && y == sy ) {
              break;
            }
          }
        }
        const vec3 axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                               vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
        for( uint32 k = 0; k < 6; ++k ) {
          if( dot( axes[k], l ) > 1e-9 ) {
            const vec3 on = vec3( axes[k].x * hx.x, axes[k].y * hx.y, axes[k].z * hx.z );
            add_plane( c, height_plane( fl, axes[k], on ) );
          }
        }
        return c;
      }


      // ---- Caps of the other cores ----

      // A cap made of pieces: flat polygons (a rectangle, a disc's or a cylinder's end as the
      // face manifold's ring of 8 starting at the support point) and lines (a segment, a cylinder's
      // or a frustum's side line at the support direction), each clipped to the slab. Corners in
      // the slab and the points where an edge leaves it are the points, the parts of edges in it
      // the edges. A polygon gives its plane when it faces that way; a side line gives its tangent
      // plane, a supporting plane exact on the line. Room for 64 points, edges and planes.
      inline cap empty_cap( mem::arena_ref scratch ) {
        cap c;
        c.room       = 64;
        c.count      = 0;
        c.planes     = 0;
        c.edges      = 0;
        c.points     = scratch.push_array<vec3>( 64 );
        c.plane      = scratch.push_array<cap_plane>( 64 );
        c.edge       = scratch.push_array<vec3>( 128 );
        c.vertex     = scratch.push_array<bool>( 64 );
        c.ring_first = 0;
        c.ring_count = 0;
        return c;
      }

      // The polygon pts[0 .. n) (local, convex, in order) with normal m (local, length 1). A ring
      // (curved) that gives no plane, seen edge on, adds nothing: its chords lie inside the rim,
      // and the rim's lowest point is the support point, which the contact gives.
      inline void piece_polygon(
        cap &c, const cap_frame &fl, const vec3 *pts, uint32 n, const vec3 &m, const vec3 &l,
        fp64 floor, bool curved
      ) {
        const bool plane = dot( m, l ) > 1e-9 && std::fabs( dot( m, fl.n ) ) > 1e-6;
        if( curved && !plane ) {
          return;
        }
        fp64 d[16];
        bool any = false;
        for( uint32 k = 0; k < n; ++k ) {
          d[k] = dot( pts[k], l );
          any  = any || d[k] >= floor;
        }
        if( !any ) {
          return;
        }
        const uint32 first = c.count;
        for( uint32 k = 0; k < n; ++k ) {
          const uint32 j = k + 1 < n ? k + 1 : 0;
          if( d[k] >= floor ) {
            add_point( c, on_plane( fl, pts[k] ), true );
          }
          const bool in_k = d[k] >= floor, in_j = d[j] >= floor;
          if( in_k && in_j ) {
            add_edge( c, on_plane( fl, pts[k] ), on_plane( fl, pts[j] ) );
          } else if( in_k != in_j ) {
            const vec3 x  = pts[k] + ( pts[j] - pts[k] ) * ( ( d[k] - floor ) / ( d[k] - d[j] ) );
            const vec3 wx = on_plane( fl, x );
            add_point( c, wx, false );
            add_edge( c, on_plane( fl, in_k ? pts[k] : pts[j] ), wx );
          }
        }
        if( plane ) {
          add_plane( c, height_plane( fl, m, pts[0] ) );
        }
        if( c.pieces < 4 ) {
          c.piece_first[c.pieces]   = first;
          c.piece_count[c.pieces++] = c.count - first;
        }
      }

      // The line from a to b (local); with a tangent plane's normal m (local, length 1; 0 for
      // none).
      inline void piece_line(
        cap &c, const cap_frame &fl, const vec3 &a, const vec3 &b, const vec3 &m, const vec3 &l,
        fp64 floor
      ) {
        const fp64 da = dot( a, l ), db = dot( b, l );
        if( da < floor && db < floor ) {
          return;
        }
        vec3 p = a, q = b;
        if( da < floor ) {
          p = a + ( b - a ) * ( ( floor - da ) / ( db - da ) );
        }
        if( db < floor ) {
          q = a + ( b - a ) * ( ( da - floor ) / ( da - db ) );
        }
        if( c.pieces < 4 ) {
          c.piece_first[c.pieces]   = c.count;
          c.piece_count[c.pieces++] = 2;
        }
        add_point( c, on_plane( fl, p ), da >= floor );
        add_point( c, on_plane( fl, q ), db >= floor );
        add_edge( c, on_plane( fl, p ), on_plane( fl, q ) );
        if( dot( m, l ) > 1e-9 && std::fabs( dot( m, fl.n ) ) > 1e-6 ) {
          add_plane( c, height_plane( fl, m, a ) );
        }
      }

      // A cap with no plane lies in a plane square to the contact plane (a segment, a disc or a
      // rectangle on edge): seen along n it is a line, over which each edge's height is linear.
      // Each edge gives the plane through it that is level across the line; the envelope of those
      // is the cap's height along the line (A's lower surface is convex along it, B's upper
      // concave).
      inline void finish_cap( cap &c ) {
        if( c.planes > 0 ) {
          return;
        }
        for( uint32 k = 0; k < c.edges; ++k ) {
          const vec3 &p = c.edge[2 * k], &q = c.edge[2 * k + 1];
          const fp64  du = q.x - p.x, dv = q.y - p.y, ll = du * du + dv * dv;
          if( ll <= 1e-24 ) {
            continue;
          }
          cap_plane h;
          h.zu = du * ( q.z - p.z ) / ll;
          h.zv = dv * ( q.z - p.z ) / ll;
          h.z0 = p.z - h.zu * p.x - h.zv * p.y;
          add_plane( c, h );
        }
      }

      // The cap of a segment, rectangle, disc, ellipse, cylinder or frustum core at its end,
      // at depth w.
      inline cap shape_cap(
        const shape &s, const core_end &end, fp64 w, const cap_frame &f, mem::arena_ref scratch
      ) {
        const shape_params &p     = s.core.params;
        const vec3         &l     = end.along;
        const cap_frame     fl    = local_frame( s, f );
        const fp64          floor = end.height - w; // the slab's floor along l
        cap                 c     = empty_cap( scratch );
        const fp64          up    = l.y >= 0 ? 1 : -1;
        vec3                ring[8];
        switch( s.core.type ) {
          case shape_segment: {
            const fp64 h = p.segment.half_length;
            piece_line( c, fl, vec3( 0, -h, 0 ), vec3( 0, h, 0 ), vec3( 0, 0, 0 ), l, floor );
          } break;
          case shape_rectangle: {
            const fp64 hx = p.rectangle.half_x, hz = p.rectangle.half_z;
            const vec3 r4[4] =
              { vec3( hx, 0, hz ), vec3( -hx, 0, hz ), vec3( -hx, 0, -hz ), vec3( hx, 0, -hz ) };
            piece_polygon( c, fl, r4, 4, vec3( 0, up, 0 ), l, floor, false );
          } break;
          case shape_disc:
          case shape_ellipse: {
            const fp64 rx = s.core.type == shape_disc ? p.disc.radius : p.ellipse.radius_x;
            const fp64 rz = s.core.type == shape_disc ? p.disc.radius : p.ellipse.radius_z;
            const vec3 u  = ring_start( rx, rz, l );
            helpers::ring( ring, 0, rx, rz, u.x, u.z );
            piece_polygon( c, fl, ring, 8, vec3( 0, up, 0 ), l, floor, true );
          } break;
          case shape_cylinder: {
            const fp64 h = p.cylinder.half_height, rc = p.cylinder.radius;
            const vec3 u = ring_start( rc, rc, l );
            helpers::ring( ring, h, rc, rc, u.x, u.z );
            piece_polygon( c, fl, ring, 8, vec3( 0, 1, 0 ), l, floor, true );
            helpers::ring( ring, -h, rc, rc, u.x, u.z );
            piece_polygon( c, fl, ring, 8, vec3( 0, -1, 0 ), l, floor, true );
            const vec3 a = xz_unit( l );
            if( a.x != 0 || a.z != 0 ) {
              piece_line(
                c, fl, vec3( a.x * rc, -h, a.z * rc ), vec3( a.x * rc, h, a.z * rc ), a, l, floor
              );
            }
          } break;
          case shape_frustum: {
            const fp64 y0 = p.frustum.bottom_y, y1 = p.frustum.top_y;
            const fp64 r0 = p.frustum.bottom_radius, r1 = p.frustum.top_radius;
            const vec3 u = ring_start( 1, 1, l );
            if( r1 > 0 ) {
              helpers::ring( ring, y1, r1, r1, u.x, u.z );
              piece_polygon( c, fl, ring, 8, vec3( 0, 1, 0 ), l, floor, true );
            }
            if( r0 > 0 ) {
              helpers::ring( ring, y0, r0, r0, u.x, u.z );
              piece_polygon( c, fl, ring, 8, vec3( 0, -1, 0 ), l, floor, true );
            }
            const vec3 a = xz_unit( l );
            if( a.x != 0 || a.z != 0 ) {
              const fp64 sr = y1 - y0, sy = r0 - r1, sl = std::sqrt( sr * sr + sy * sy );
              piece_line(
                c, fl, vec3( a.x * r0, y0, a.z * r0 ), vec3( a.x * r1, y1, a.z * r1 ),
                vec3( a.x * sr / sl, sy / sl, a.z * sr / sl ), l, floor
              );
            }
          } break;
          default: {
          } break;
        }
        c.curved =
          ( s.core.type == shape_cylinder || s.core.type == shape_frustum ) && c.pieces > 1;
        // One piece is its points in order round it: its own outline, as a hull's ring is.
        if( c.pieces == 1 && c.piece_count[0] == c.count ) {
          c.ring_first = 0;
          c.ring_count = c.count;
        }
        finish_cap( c );
        return c;
      }

      // A polygon hull core's cap: it has no adjacency, so its faces are scanned. Each edge is
      // taken once, from the face that runs it from its lower vertex number; each face that faces
      // that way and has a corner in the slab gives its plane.
      inline cap hull_cap(
        const polygon_hull &h, const shape &s, const core_end &end, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      ) {
        const vec3     &l  = end.along;
        const cap_frame fl = local_frame( s, f );
        fp64           *d  = scratch.push_array<fp64>( h.vertex_count );
        bool           *in = scratch.push_array<bool>( h.vertex_count );
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          d[v] = dot( vec3( h.x[v], h.y[v], h.z[v] ), l );
        }
        const fp64 floor = end.height - w;
        cap        c;
        c.room       = 4 * h.vertex_count + 16;
        c.count      = 0;
        c.planes     = 0;
        c.edges      = 0;
        c.points     = scratch.push_array<vec3>( c.room );
        c.plane      = scratch.push_array<cap_plane>( c.room );
        c.edge       = scratch.push_array<vec3>( 2 * c.room );
        c.vertex     = scratch.push_array<bool>( c.room );
        c.ring_first = 0;
        c.ring_count = 0;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          in[v] = d[v] >= floor;
          if( in[v] ) {
            add_point( c, on_plane( fl, vec3( h.x[v], h.y[v], h.z[v] ) ), true );
          }
        }
        for( uint32 fc = 0; fc < h.face_count; ++fc ) {
          const uint32 first = h.face_first[fc], last = h.face_first[fc + 1];
          bool         touch = false;
          for( uint32 k = first; k < last; ++k ) {
            const uint32 a = h.face_vertices[k];
            const uint32 b = h.face_vertices[k + 1 < last ? k + 1 : first];
            touch          = touch || in[a];
            if( a > b || !( in[a] || in[b] ) ) {
              continue;
            }
            const vec3 pa( h.x[a], h.y[a], h.z[a] ), pb( h.x[b], h.y[b], h.z[b] );
            if( in[a] && in[b] ) {
              add_edge( c, on_plane( fl, pa ), on_plane( fl, pb ) );
            } else {
              const vec3 x  = pa + ( pb - pa ) * ( ( d[a] - floor ) / ( d[a] - d[b] ) );
              const vec3 wx = on_plane( fl, x );
              add_point( c, wx, false );
              add_edge( c, on_plane( fl, in[a] ? pa : pb ), wx );
            }
          }
          const vec3 m( h.nx[fc], h.ny[fc], h.nz[fc] );
          if( touch && dot( m, l ) > 1e-9 && std::fabs( dot( m, fl.n ) ) > 1e-12 ) {
            const uint32 a = h.face_vertices[first];
            add_plane( c, height_plane( fl, m, vec3( h.x[a], h.y[a], h.z[a] ) ) );
          }
        }
        return c;
      }

      // The float hulls' caps (cap_manifold_helpersf.inl).
      inline cap hull_cap(
        const hull_dataf &h, const shape &s, const core_end &end, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      );
      inline cap hull_cap(
        const polygon_hullf &h, const shape &s, const core_end &end, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      );

      // Round cores (a point, an ellipsoid) have no cap: their contact is the support point.
      inline bool has_cap( const shape &s ) {
        switch( s.core.type ) {
          case shape_hull: {
            return s.core.params.hull.data->dimension == 3;
          }
          case shape_polygon_hull: {
            return s.core.params.polygon_hull.data->dimension == 3;
          }
          case shape_hullf: {
            return s.core.params.hullf.data->dimension == 3;
          }
          case shape_polygon_hullf: {
            return s.core.params.polygon_hullf.data->dimension == 3;
          }
          case shape_point:
          case shape_ellipsoid: {
            return false;
          }
          default: {
            return true;
          }
        }
      }

      inline cap make_cap(
        const shape &s, const core_end &end, fp64 w, const cap_frame &f, mem::arena_ref scratch
      ) {
        switch( s.core.type ) {
          case shape_box: {
            return box_cap( s, end, w, f, scratch );
          }
          case shape_hull: {
            return hull_cap( *s.core.params.hull.data, s, end, w, f, scratch );
          }
          case shape_polygon_hull: {
            return hull_cap( *s.core.params.polygon_hull.data, s, end, w, f, scratch );
          }
          case shape_hullf: {
            return hull_cap( *s.core.params.hullf.data, s, end, w, f, scratch );
          }
          case shape_polygon_hullf: {
            return hull_cap( *s.core.params.polygon_hullf.data, s, end, w, f, scratch );
          }
          default: {
            return shape_cap( s, end, w, f, scratch );
          }
        }
      }

      // A box gives its face alone where l is within about 11.5 degrees of the face's normal.
      // Tilted more it rests on an edge, where the cap's cut along both faces counts.
      constexpr fp64 box_face_cos = 0.98;

      // The face of a box or a solid hull core facing l (local, length 1), when that face alone can
      // stand for the core's cap; count is 0 when it can't. A hull's: a corner outside the face
      // lies nearer its plane than limit times the hull's mean width and within the slab's depth w
      // (face_gap), l is steep to the face, or the hull has no gaps. A box's: l is more than
      // box_face_cos off the face, or a corner outside the face lies within the slab. Its points
      // are pushed to scratch.
      inline manifold_feature smooth_face(
        const shape &s, const vec3 &l, fp64 w, fp64 limit, mem::arena_ref scratch
      ) {
        const usize      mark  = scratch.pos();
        const fp32      *gap   = nullptr;
        fp64             width = 0;
        manifold_feature f;
        f.count = 0;
        f.ids   = nullptr;
        switch( s.core.type ) {
          case shape_box: {
            const shape_params &p  = s.core.params;
            const fp64          ax = fabs( l.x ), ay = fabs( l.y ), az = fabs( l.z );
            const fp64          most = std::fmax( ax, std::fmax( ay, az ) );
            const fp64 half = ax == most ? p.box.half_x : ay == most ? p.box.half_y : p.box.half_z;
            if( most >= box_face_cos && 2 * half * most > w ) {
              f.points                  = scratch.push_array<vec3>( ring_vertices );
              const local_feature_res r = local_feature( s.core, l, f.points );
              f.count                   = r.count;
              f.normal                  = r.normal;
            }
            return f;
          }
          case shape_hull: {
            const hull_data &h = *s.core.params.hull.data;
            gap                = h.face_gap;
            width              = h.mean_width;
            f                  = hull_feature( h, s.core, l, scratch );
          } break;
          case shape_polygon_hull: {
            const polygon_hull &h = *s.core.params.polygon_hull.data;
            gap                   = h.face_gap;
            width                 = h.mean_width;
            f                     = hull_feature( h, s.core, l, scratch );
          } break;
          case shape_hullf: {
            const hull_dataf &h = *s.core.params.hullf.data;
            gap                 = h.face_gap;
            width               = h.mean_width;
            f                   = hull_feature( h, s.core, l, scratch );
          } break;
          case shape_polygon_hullf: {
            const polygon_hullf &h = *s.core.params.polygon_hullf.data;
            gap                    = h.face_gap;
            width                  = h.mean_width;
            f                      = hull_feature( h, s.core, l, scratch );
          } break;
          default: {
            return f;
          }
        }
        bool smooth = gap != nullptr && f.count >= 3 && dot( f.normal, l ) >= 0.1;
        if( smooth ) {
          const fp64 g = gap[f.face];
          smooth       = g >= limit || g * width >= w;
        }
        if( !smooth ) {
          f.count = 0;
          scratch.pop( scratch.pos() - mark );
        }
        return f;
      }

      // A face as a cap: its plane, its edges, and its corners as the outline. Corners below the
      // slab's floor stay; the clip where the gap passes the margin cuts there.
      inline cap face_cap(
        const manifold_feature &face, const cap_frame &fl, mem::arena_ref scratch
      ) {
        const uint32 n = face.count;
        cap          c;
        c.room       = n;
        c.count      = n;
        c.points     = scratch.push_array<vec3>( n );
        c.planes     = 1;
        c.plane      = scratch.push_array<cap_plane>( 1 );
        c.edges      = n;
        c.edge       = scratch.push_array<vec3>( 2 * n );
        c.vertex     = scratch.push_array<bool>( n );
        c.ring_first = 0;
        c.ring_count = n;
        c.plane[0]   = height_plane( fl, face.normal, face.points[0] );
        for( uint32 k = 0; k < n; ++k ) {
          c.points[k] = on_plane( fl, face.points[k] );
          c.vertex[k] = true;
        }
        for( uint32 k = 0; k < n; ++k ) {
          c.edge[2 * k]     = c.points[k];
          c.edge[2 * k + 1] = c.points[k + 1 < n ? k + 1 : 0];
        }
        return c;
      }

      // The cap of s at its end, at depth w; its face instead where that is smooth, with
      // rough_limit above 0 (cap_manifold_options).
      inline cap face_or_cap(
        const shape &s, const core_end &end, fp64 w, const cap_frame &f, fp64 rough_limit,
        mem::arena_ref scratch
      ) {
        if( rough_limit > 0 ) {
          const manifold_feature face = smooth_face( s, end.along, w, rough_limit, scratch );
          if( face.count > 0 ) {
            return face_cap( face, local_frame( s, f ), scratch );
          }
        }
        return make_cap( s, end, w, f, scratch );
      }

      // A's lower surface over ( u, v ): the highest of its planes; B's upper: the lowest.
      inline fp64 cap_lower( const cap &a, fp64 u, fp64 v ) {
        fp64 z = -1e300;
        for( uint32 k = 0; k < a.planes; ++k ) {
          const fp64 h = a.plane[k].zu * u + a.plane[k].zv * v + a.plane[k].z0;
          z            = h > z ? h : z;
        }
        return z;
      }

      inline fp64 cap_upper( const cap &b, fp64 u, fp64 v ) {
        fp64 z = 1e300;
        for( uint32 k = 0; k < b.planes; ++k ) {
          const fp64 h = b.plane[k].zu * u + b.plane[k].zv * v + b.plane[k].z0;
          z            = h < z ? h : z;
        }
        return z;
      }


      // A convex polygon on the contact plane.
      struct cap_region {
        uint32 count;
        vec3  *point;
        bool  *own; // a corner of the outline it started as: a cap's point, a candidate already
      };

      // r clipped to dot( m, q ) <= c into out (room for r.count + 1). False, with out untouched,
      // when every corner is inside: nothing to cut.
      inline bool clip_region( const cap_region &r, const vec3 &m, fp64 c, cap_region &out ) {
        bool cuts = false;
        for( uint32 i = 0; i < r.count && !cuts; ++i ) {
          cuts = dot( m, r.point[i] ) - c > 0;
        }
        if( !cuts ) {
          return false;
        }
        out.count = 0;
        for( uint32 i = 0; i < r.count; ++i ) {
          const vec3 &p  = r.point[i];
          const vec3 &q  = r.point[i + 1 == r.count ? 0 : i + 1];
          const fp64  dp = dot( m, p ) - c, dq = dot( m, q ) - c;
          if( dp <= 0 ) {
            out.point[out.count] = p;
            out.own[out.count++] = r.own[i];
          }
          if( ( dp <= 0 ) != ( dq <= 0 ) ) {
            out.point[out.count] = p + ( q - p ) * ( dp / ( dp - dq ) );
            out.own[out.count++] = false;
          }
        }
        return true;
      }

      // Appends to r c's corners met going counter-clockwise round c from x on its edge e to y on
      // its edge f: none when e == f and y lies ahead of x along that edge. r's new count.
      inline uint32 corners_between(
        const fp64 *cu, const fp64 *cv, uint32 nc, uint32 e, const vec3 &x, uint32 f, const vec3 &y,
        cap_region &r
      ) {
        uint32 count = r.count;
        if( e == f ) {
          const uint32 l  = e + 1 < nc ? e + 1 : 0;
          const fp64   du = cu[l] - cu[e], dv = cv[l] - cv[e];
          if( ( y.x - x.x ) * du + ( y.y - x.y ) * dv >= 0 ) {
            return count;
          }
        }
        for( uint32 k = e + 1 < nc ? e + 1 : 0;; k = k + 1 < nc ? k + 1 : 0 ) {
          r.point[count] = vec3( cu[k], cv[k], 0 );
          r.own[count++] = false;
          if( k == f ) {
            break;
          }
        }
        return count;
      }

      // The intersection of two counter-clockwise convex outlines s and c (at least 3 corners
      // each) into r, by Bepu's interval clipping: each of s's edges is clipped against all of
      // c's edge lines at once as an interval of its length, giving its start when inside, the
      // point where it enters c and the point where it leaves; between a leaving and the next
      // entry, c's corners in between follow. s's corners are marked as the cap's own, the rest
      // not, as clip_region marks them. r needs room for ns + nc points; its count.
      inline uint32 interval_region(
        const fp64 *su, const fp64 *sv, uint32 ns, const fp64 *cu, const fp64 *cv, uint32 nc,
        cap_region &r, mem::arena_ref scratch
      ) {
        const usize mark  = scratch.pos();
        fp64       *t0    = scratch.push_array<fp64>( ns );
        fp64       *t1    = scratch.push_array<fp64>( ns );
        uint32     *in_e  = scratch.push_array<uint32>( ns );
        uint32     *out_e = scratch.push_array<uint32>( ns );
        uint32      start = ns, first = ns;
        for( uint32 i = 0; i < ns; ++i ) {
          const uint32 j  = i + 1 < ns ? i + 1 : 0;
          fp64         lo = 0, hi = 1;
          uint32       le = nc, he = nc;
          for( uint32 k = 0; k < nc && lo <= hi; ++k ) {
            const uint32 l  = k + 1 < nc ? k + 1 : 0;
            const fp64   mx = cv[l] - cv[k], my = cu[k] - cu[l];
            const fp64   dp = mx * ( su[i] - cu[k] ) + my * ( sv[i] - cv[k] );
            const fp64   dq = mx * ( su[j] - cu[k] ) + my * ( sv[j] - cv[k] );
            if( dp > 0 && dq > 0 ) {
              lo = 1;
              hi = 0;
            } else if( dp > 0 ) {
              const fp64 t = dp / ( dp - dq );
              if( t > lo ) {
                lo = t;
                le = k;
              }
            } else if( dq > 0 ) {
              const fp64 t = dp / ( dp - dq );
              if( t < hi ) {
                hi = t;
                he = k;
              }
            }
          }
          t0[i]    = lo;
          t1[i]    = hi;
          in_e[i]  = le;
          out_e[i] = he;
          if( lo <= hi ) {
            if( first == ns ) {
              first = i;
            }
            if( lo == 0 && start == ns ) {
              start = i;
            }
          }
        }
        r.count = 0;
        if( first == ns ) {
          // No edge of s within c: c lies inside s, or they are apart.
          bool in = true;
          for( uint32 i = 0; i < ns && in; ++i ) {
            const uint32 j = i + 1 < ns ? i + 1 : 0;
            in = ( su[j] - su[i] ) * ( cv[0] - sv[i] ) - ( sv[j] - sv[i] ) * ( cu[0] - su[i] ) >= 0;
          }
          if( in ) {
            for( uint32 k = 0; k < nc; ++k ) {
              r.point[r.count] = vec3( cu[k], cv[k], 0 );
              r.own[r.count++] = false;
            }
          }
          scratch.pop( scratch.pos() - mark );
          return r.count;
        }
        if( start == ns ) {
          start = first;
        }
        // c's corners after the leaving point x (on c's edge e) up to the entering point y (on
        // c's edge f): none when both lie on one edge with y after x along it, else c[e + 1] to
        // c[f].
        uint32 pending = nc, first_in = nc;
        vec3   left( 0, 0, 0 ), first_at( 0, 0, 0 );
        for( uint32 n = 0; n < ns; ++n ) {
          const uint32 i = start + n < ns ? start + n : start + n - ns;
          if( t0[i] > t1[i] ) {
            continue;
          }
          const uint32 j  = i + 1 < ns ? i + 1 : 0;
          const fp64   du = su[j] - su[i], dv = sv[j] - sv[i];
          if( t0[i] == 0 ) {
            r.point[r.count] = vec3( su[i], sv[i], 0 );
            r.own[r.count++] = true;
          } else {
            const vec3 at( su[i] + du * t0[i], sv[i] + dv * t0[i], 0 );
            if( pending < nc ) {
              r.count = corners_between( cu, cv, nc, pending, left, in_e[i], at, r );
              pending = nc;
            } else if( first_in == nc ) {
              first_in = in_e[i];
              first_at = at;
            }
            r.point[r.count] = at;
            r.own[r.count++] = false;
          }
          if( t1[i] < 1 ) {
            left             = vec3( su[i] + du * t1[i], sv[i] + dv * t1[i], 0 );
            r.point[r.count] = left;
            r.own[r.count++] = false;
            pending          = out_e[i];
          }
        }
        if( pending < nc && first_in < nc ) {
          r.count = corners_between( cu, cv, nc, pending, left, first_in, first_at, r );
        }
        scratch.pop( scratch.pos() - mark );
        return r.count;
      }

      // The face manifold's clip by interval_region: the incident face inc cut to the prism the
      // reference face ref sweeps along n, into out (room for inc.count + ref.count). Both are
      // seen along n on the contact plane, intersected there, and the corners put back on inc's
      // plane along n. ~0 when inc is too steep to see (within about 6 degrees of n) or either
      // outline has no area: then the caller clips plane by plane.
      inline uint32 interval_face(
        const manifold_feature &inc, const manifold_feature &ref, const vec3 &n, vec3 *out,
        mem::arena_ref scratch
      ) {
        const fp64 along = dot( inc.normal, n );
        if( std::fabs( along ) < 0.1 ) {
          return ~uint32( 0 );
        }
        const usize     mark = scratch.pos();
        const uint32    ns = inc.count, nc = ref.count;
        const cap_frame f  = make_frame( inc.points[0], n );
        fp64           *su = scratch.push_array<fp64>( ns );
        fp64           *sv = scratch.push_array<fp64>( ns );
        fp64           *cu = scratch.push_array<fp64>( nc );
        fp64           *cv = scratch.push_array<fp64>( nc );
        for( uint32 k = 0; k < ns; ++k ) {
          su[k] = dot( inc.points[k] - f.o, f.e1 );
          sv[k] = dot( inc.points[k] - f.o, f.e2 );
        }
        for( uint32 k = 0; k < nc; ++k ) {
          cu[k] = dot( ref.points[k] - f.o, f.e1 );
          cv[k] = dot( ref.points[k] - f.o, f.e2 );
        }
        // Both counter-clockwise on the plane, keeping corner 0 first: the reduction breaks ties
        // in depth by order, and a ring starts at its deepest point.
        const fp64 as = area_2d( su, sv, ns ), ac = area_2d( cu, cv, nc );
        if( as == 0 || ac == 0 ) {
          scratch.pop( scratch.pos() - mark );
          return ~uint32( 0 );
        }
        for( uint32 side = 0; side < 2; ++side ) {
          fp64        *u = side == 0 ? su : cu;
          fp64        *v = side == 0 ? sv : cv;
          const uint32 m = side == 0 ? ns : nc;
          if( ( side == 0 ? as : ac ) < 0 ) {
            for( uint32 i = 1, j = m - 1; i < j; ++i, --j ) {
              const fp64 tu = u[i], tv = v[i];
              u[i] = u[j];
              v[i] = v[j];
              u[j] = tu;
              v[j] = tv;
            }
          }
        }
        cap_region r;
        r.count = 0;
        r.point = scratch.push_array<vec3>( ns + nc );
        r.own   = scratch.push_array<bool>( ns + nc );
        interval_region( su, sv, ns, cu, cv, nc, r, scratch );
        // Back on inc's plane (through f.o) along n.
        for( uint32 k = 0; k < r.count; ++k ) {
          const vec3 q = f.e1 * r.point[k].x + f.e2 * r.point[k].y;
          out[k]       = f.o + q - n * ( dot( inc.normal, q ) / along );
        }
        const uint32 count = r.count;
        scratch.pop( scratch.pos() - mark );
        return count;
      }

      // r clipped to every pair's difference of heights being at most limit; r and spare swap as it
      // goes.
      // Which planes can cut r at limit, into keep_a / keep_b; their counts. The gap less a plane
      // of A, a_i - ( B's upper surface ), is convex (B's upper surface is the lowest of its
      // planes), so on the polygon r it is largest at a corner: a_i cuts r with some plane of B
      // only if at some corner a_i exceeds B's surface by more than the limit, and likewise for B's
      // planes. A plane that can't cut r can't cut any part of it either, so the clips by the other
      // planes are the same clip. All planes still make the surfaces' heights.
      struct kept_planes {
        uint32 a, b;
      };
      inline kept_planes planes_that_cut(
        const cap_region &r, const cap &ca, const cap &cb, fp64 limit, uint32 *keep_a,
        uint32 *keep_b, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        fp64       *low  = scratch.push_array<fp64>( r.count );
        fp64       *high = scratch.push_array<fp64>( r.count );
        for( uint32 c = 0; c < r.count; ++c ) {
          low[c]  = cap_lower( ca, r.point[c].x, r.point[c].y );
          high[c] = cap_upper( cb, r.point[c].x, r.point[c].y );
        }
        kept_planes n = { 0, 0 };
        for( uint32 i = 0; i < ca.planes; ++i ) {
          const cap_plane &pa  = ca.plane[i];
          bool             cut = false;
          for( uint32 c = 0; c < r.count; ++c ) {
            cut = cut || pa.zu * r.point[c].x + pa.zv * r.point[c].y + pa.z0 - high[c] > limit;
          }
          if( cut ) {
            keep_a[n.a++] = i;
          }
        }
        for( uint32 k = 0; k < cb.planes; ++k ) {
          const cap_plane &pb  = cb.plane[k];
          bool             cut = false;
          for( uint32 c = 0; c < r.count; ++c ) {
            cut = cut || low[c] - ( pb.zu * r.point[c].x + pb.zv * r.point[c].y + pb.z0 ) > limit;
          }
          if( cut ) {
            keep_b[n.b++] = k;
          }
        }
        scratch.pop( scratch.pos() - mark );
        return n;
      }

      // r clipped to every pair's difference of heights being at most limit, over the planes that
      // can cut it; r and spare swap as it goes.
      inline void clip_pairs(
        cap_region &r, cap_region &spare, const cap &ca, const cap &cb, fp64 limit, bool prune,
        bool stop, cap_manifold_counts *counts, mem::arena_ref scratch
      ) {
        if( r.count == 0 ) {
          return;
        }
        // Box3D's early stop: once a polygon is down to fewer than 3 corners, no more clips.
        const uint32 least  = stop && r.count >= 3 ? 3 : 1;
        const usize  mark   = scratch.pos();
        uint32      *keep_a = scratch.push_array<uint32>( ca.planes + 1 );
        uint32      *keep_b = scratch.push_array<uint32>( cb.planes + 1 );
        // Pruning costs about two evaluations per plane and corner; the clips' checks one per pair
        // and corner. Only prune when there are more pairs than that.
        kept_planes n;
        if( prune && ca.planes * cb.planes > 2 * ( ca.planes + cb.planes ) ) {
          n = planes_that_cut( r, ca, cb, limit, keep_a, keep_b, scratch );
        } else {
          n = { ca.planes, cb.planes };
          for( uint32 i = 0; i < ca.planes; ++i ) {
            keep_a[i] = i;
          }
          for( uint32 k = 0; k < cb.planes; ++k ) {
            keep_b[k] = k;
          }
        }
        if( counts != nullptr ) {
          counts->planes_kept += n.a + n.b;
        }
        for( uint32 ii = 0; ii < n.a && r.count >= least; ++ii ) {
          for( uint32 kk = 0; kk < n.b && r.count >= least; ++kk ) {
            const uint32     i = keep_a[ii], k = keep_b[kk];
            const cap_plane &pa = ca.plane[i], &pb = cb.plane[k];
            const vec3       m( pa.zu - pb.zu, pa.zv - pb.zv, 0 );
            const fp64       c = limit - ( pa.z0 - pb.z0 );
            if( m.x == 0 && m.y == 0 ) {
              r.count = c >= 0 ? r.count : 0;
              continue;
            }
            if( clip_region( r, m, c, spare ) ) {
              const cap_region t = r;
              r                  = spare;
              spare              = t;
            }
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // ---- The reduction that keeps last frame's points ----

      // Extends pick[0 .. s) to at most four points by the face manifold's rule from where it
      // stands: the deepest, the one furthest from the first, the largest triangle with the first
      // two, the one furthest outside that triangle. Stops when a step adds nothing.
      inline uint32 fill_pick(
        const manifold_point *pts, uint32 np, const vec3 &n, uint32 pick[4], uint32 s
      ) {
        if( s == 0 ) {
          uint32 d = 0;
          for( uint32 k = 1; k < np; ++k ) {
            if( pts[k].distance < pts[d].distance ) {
              d = k;
            }
          }
          pick[s++] = d;
        }
        if( s == 1 ) {
          const vec3 p0   = pts[pick[0]].point_b;
          fp64       most = 0;
          uint32     at   = np;
          for( uint32 k = 0; k < np; ++k ) {
            const vec3 e  = pts[k].point_b - p0;
            const vec3 t  = e - n * dot( e, n );
            const fp64 ll = dot( t, t );
            if( ll > most ) {
              most = ll;
              at   = k;
            }
          }
          if( at == np ) {
            return s;
          }
          pick[s++] = at;
        }
        const vec3 p0 = pts[pick[0]].point_b, p1 = pts[pick[1]].point_b;
        if( s == 2 ) {
          fp64   most = 0;
          uint32 at   = np;
          for( uint32 k = 0; k < np; ++k ) {
            const fp64 a = std::fabs( dot( cross( p1 - p0, pts[k].point_b - p0 ), n ) );
            if( a > most ) {
              most = a;
              at   = k;
            }
          }
          if( at == np || at == pick[0] || at == pick[1] ) { // itself by rounding, as in reduce()
            return s;
          }
          pick[s++] = at;
        }
        if( s == 3 ) {
          const vec3 p2   = pts[pick[2]].point_b;
          const fp64 o    = dot( cross( p1 - p0, p2 - p0 ), n ) > 0 ? 1 : -1;
          fp64       most = 0;
          uint32     at   = np;
          for( uint32 k = 0; k < np; ++k ) {
            const vec3 q = pts[k].point_b;
            fp64       a = o * dot( cross( p1 - p0, q - p0 ), n );
            const fp64 b = o * dot( cross( p2 - p1, q - p1 ), n );
            const fp64 c = o * dot( cross( p0 - p2, q - p2 ), n );
            a            = b < a ? b : a;
            a            = c < a ? c : a;
            if( -a > most ) {
              most = -a;
              at   = k;
            }
          }
          if( at != np && at != pick[0] && at != pick[1] && at != pick[2] ) {
            pick[s++] = at;
          }
        }
        return s;
      }

      // The area of the picked points seen along the contact frame's normal.
      inline fp64 pick_area(
        const manifold_point *pts, const uint32 *pick, uint32 s, const cap_frame &f
      ) {
        fp64         u[4], v[4], hu[8], hv[8];
        hull_2d_item work[12];
        for( uint32 k = 0; k < s; ++k ) {
          u[k] = dot( pts[pick[k]].point_b - f.o, f.e1 );
          v[k] = dot( pts[pick[k]].point_b - f.o, f.e2 );
        }
        const uint32 h = hull_2d( u, v, s, hu, hv, nullptr, work );
        return h < 3 ? 0 : std::fabs( area_2d( hu, hv, h ) );
      }

      // Per candidate, whether it is the nearest to one of last frame's points within reach, in
      // either shape's space, as the warm choice matches them. In scratch, left there for the
      // stage to give back.
      inline const bool *old_candidates(
        const manifold_point *pts, uint32 np, const shape &a, const shape &b,
        const manifold_history &history, fp64 reach, mem::arena_ref scratch
      ) {
        bool *old = scratch.push_array<bool>( np );
        for( uint32 k = 0; k < np; ++k ) {
          old[k] = false;
        }
        for( uint32 j = 0; j < history.count; ++j ) {
          const vec3 wa   = a.position + rotate( history.point_a[j], a.rotation );
          const vec3 wb   = b.position + rotate( history.point_b[j], b.rotation );
          fp64       best = reach * reach;
          uint32     at   = np;
          for( uint32 k = 0; k < np; ++k ) {
            const vec3 da = pts[k].point_a - wa;
            const vec3 db = pts[k].point_b - wb;
            const fp64 d  = std::fmin( dot( da, da ), dot( db, db ) );
            if( d <= best ) {
              best = d;
              at   = k;
            }
          }
          if( at < np ) {
            old[at] = true;
          }
        }
        return old;
      }

      // The warm choice: per old point the nearest candidate within warm_tol, filled up to four by
      // the face manifold's rule, kept if its area is at least warm_keep of the cold choice's. It
      // holds a point no more than slack above the deepest.
      inline uint32 warm_pick(
        const manifold_point *pts, uint32 np, const vec3 &n, const cap_frame &f, uint32 pick[4],
        uint32 picked, const shape &a, const shape &b, const manifold_history &history, fp64 reach,
        fp64 keep, fp64 slack, cap_manifold_counts *counts
      ) {
        uint32 seed[4];
        uint32 s = 0;
        {
          // The first 4 only: those after were added for the weight, not chosen to span.
          // Per old point the nearest candidate within the tolerance, in either shape's space: the
          // old point is put where it is now on each shape (a turn keeps distances).
          for( uint32 j = 0; j < history.count && j < 4; ++j ) {
            const vec3 wa   = a.position + rotate( history.point_a[j], a.rotation );
            const vec3 wb   = b.position + rotate( history.point_b[j], b.rotation );
            fp64       best = reach * reach;
            uint32     at   = np;
            for( uint32 k = 0; k < np; ++k ) {
              const vec3 da = pts[k].point_a - wa;
              const vec3 db = pts[k].point_b - wb;
              const fp64 d  = std::fmin( dot( da, da ), dot( db, db ) );
              if( d <= best ) {
                best = d;
                at   = k;
              }
            }
            bool twice = at == np;
            for( uint32 i = 0; i < s && !twice; ++i ) {
              twice = seed[i] == at;
            }
            if( !twice ) {
              seed[s++] = at;
            }
          }
        }
        if( s == 0 ) {
          return picked;
        }
        // The deepest point is always among them: a hull that rolls lifts its old points and comes
        // down on a new one, and sank by centimetres while the old ones were kept for their area.
        // Four old ones without it give way to the choice without them.
        uint32 deepest = 0, low = 0;
        for( uint32 k = 1; k < np; ++k ) {
          deepest = pts[k].distance < pts[deepest].distance ? k : deepest;
        }
        for( uint32 i = 1; i < s; ++i ) {
          low = pts[seed[i]].distance < pts[seed[low]].distance ? i : low;
        }
        if( pts[seed[low]].distance > pts[deepest].distance + slack ) {
          if( s == 4 ) {
            return picked;
          }
          seed[s++] = deepest;
        }
        if( counts != nullptr ) {
          ++counts->warm_tried;
        }
        s = fill_pick( pts, np, n, seed, s );
        if( pick_area( pts, seed, s, f ) < keep * pick_area( pts, pick, picked, f ) ) {
          return picked;
        }
        if( counts != nullptr ) {
          ++counts->warm_used;
        }
        for( uint32 k = 0; k < s; ++k ) {
          pick[k] = seed[k];
        }
        return s;
      }

      // The manifold from the two cores' caps; the face manifold's for pairs without caps.
      // The cap manifold's state between its stages. Each stage is a function of its own, kept out
      // of line, so a sampling profiler gives each its own name.
      struct cap_work {
        manifold_res res;
        fp64         ra = 0, rb = 0, size = 0, tol = 0, w = 0, reach = 0;
        vec3         n;
        cap_frame    f;
        usize        start = 0;
        cap          ca, cb;
        fp64 *u = nullptr, *v = nullptr, *au = nullptr, *av = nullptr, *bu = nullptr, *bv = nullptr;
        uint32                     *ai = nullptr, *bi = nullptr;
        uint32                      na = 0, nb = 0, count = 0, kept = 0;
        cap_region                  r0, r1;
        vec3                       *cand = nullptr;
        fp64                       *cza  = nullptr;
        const shape                *sa = nullptr, *sb = nullptr; // with their margin
        uint32                      wide[4] = {}; // the points that span the most of all, when
        uint32                      wides   = 0;  // touching_first() looked for them
        fp64                        margin  = 0;
        const manifold_history     *history = nullptr;
        const cap_manifold_options *options = nullptr;
        cap_manifold_counts        *counts  = nullptr;
      };

      // The two caps.
      STYX_NOINLINE inline void cap_stage_caps(
        cap_work &wk, fp64 margin, mem::arena_ref scratch
      ) {
        manifold_res &res   = wk.res;
        const shape  &a     = *wk.sa;
        const shape  &b     = *wk.sb;
        fp64         &ra    = wk.ra;
        fp64         &rb    = wk.rb;
        fp64         &size  = wk.size;
        fp64         &tol   = wk.tol;
        fp64         &w     = wk.w;
        vec3         &n     = wk.n;
        cap_frame    &f     = wk.f;
        usize        &start = wk.start;
        cap          &ca    = wk.ca;
        cap          &cb    = wk.cb;

        ra   = a.core.radius;
        rb   = b.core.radius;
        n    = res.contact.normal;
        size = 1 + len( res.contact.point_a );
        tol  = 1e-9 * size;
        // The slab's depth from the cores' own supports along n: the bound needs the distance to be
        // their difference, which convex_contact()'s (MPR's) only approaches.
        const core_end end_a = core_end_of( a, -n ), end_b = core_end_of( b, n );
        const vec3     at_a     = a.position + rotate( end_a.point, a.rotation );
        const vec3     at_b     = b.position + rotate( end_b.point, b.rotation );
        const fp64     core_gap = dot( at_a - at_b, n );
        w                       = margin + ra + rb - core_gap + tol;
        start                   = scratch.pos();
        f                       = make_frame( res.contact.point_b, n );
        const fp64 rough        = wk.options->rough_limit;
        ca                      = face_or_cap( a, end_a, w, f, rough, scratch );
        cb                      = face_or_cap( b, end_b, w, f, rough, scratch );
      }

      // The outlines on the contact plane.
      STYX_NOINLINE inline void cap_stage_outlines( cap_work &wk, mem::arena_ref scratch ) {
        cap     &ca = wk.ca;
        cap     &cb = wk.cb;
        fp64   *&u  = wk.u;
        fp64   *&v  = wk.v;
        fp64   *&au = wk.au;
        fp64   *&av = wk.av;
        fp64   *&bu = wk.bu;
        fp64   *&bv = wk.bv;
        uint32 *&ai = wk.ai;
        uint32 *&bi = wk.bi;
        uint32  &na = wk.na;
        uint32  &nb = wk.nb;
        // The outlines on the contact plane, and their intersection.
        const uint32 room = ca.count + cb.count + 8;
        u                 = scratch.push_array<fp64>( room );
        v                 = scratch.push_array<fp64>( room );
        au                = scratch.push_array<fp64>( 2 * room );
        av                = scratch.push_array<fp64>( 2 * room );
        bu                = scratch.push_array<fp64>( 2 * room );
        bv                = scratch.push_array<fp64>( 2 * room );
        ai                = scratch.push_array<uint32>( 2 * room );
        bi                = scratch.push_array<uint32>( 2 * room );
        for( uint32 k = 0; k < ca.count; ++k ) {
          u[k] = ca.points[k].x;
          v[k] = ca.points[k].y;
        }
        na = wk.options->ring_outlines ? ring_outline( ca, au, av, ai, scratch ) : 0;
        if( wk.counts != nullptr ) {
          wk.counts->ring_outlines += na > 0 ? 1 : 0;
        }
        if( na == 0 ) {
          const usize   mark = scratch.pos();
          hull_2d_item *work = scratch.push_array<hull_2d_item>( 3 * usize( ca.count ) );
          na                 = hull_2d( u, v, ca.count, au, av, ai, work );
          scratch.pop( scratch.pos() - mark );
        }
        for( uint32 k = 0; k < cb.count; ++k ) {
          u[k] = cb.points[k].x;
          v[k] = cb.points[k].y;
        }
        nb = wk.options->ring_outlines ? ring_outline( cb, bu, bv, bi, scratch ) : 0;
        if( nb == 0 ) {
          const usize   mark = scratch.pos();
          hull_2d_item *work = scratch.push_array<hull_2d_item>( 3 * usize( cb.count ) );
          nb                 = hull_2d( u, v, cb.count, bu, bv, bi, work );
          scratch.pop( scratch.pos() - mark );
        }
        if( wk.counts != nullptr ) {
          wk.counts->points_a += ca.count;
        }
        if( wk.counts != nullptr ) {
          wk.counts->points_b += cb.count;
        }
        if( wk.counts != nullptr ) {
          wk.counts->planes_a += ca.planes;
        }
        if( wk.counts != nullptr ) {
          wk.counts->planes_b += cb.planes;
        }
        if( wk.counts != nullptr ) {
          wk.counts->edges_a += ca.edges;
        }
        if( wk.counts != nullptr ) {
          wk.counts->edges_b += cb.edges;
        }
        if( wk.counts != nullptr ) {
          wk.counts->outline_a += na;
        }
        if( wk.counts != nullptr ) {
          wk.counts->outline_b += nb;
        }
      }

      // The outlines intersected: false when nothing is left.
      STYX_NOINLINE inline bool cap_stage_intersect(
        cap_work &wk, fp64 margin, mem::arena_ref scratch
      ) {
        fp64        &ra    = wk.ra;
        fp64        &rb    = wk.rb;
        fp64        &tol   = wk.tol;
        fp64        &reach = wk.reach;
        cap         &ca    = wk.ca;
        cap         &cb    = wk.cb;
        fp64       *&au    = wk.au;
        fp64       *&av    = wk.av;
        fp64       *&bu    = wk.bu;
        fp64       *&bv    = wk.bv;
        uint32      &na    = wk.na;
        uint32      &nb    = wk.nb;
        uint32      &count = wk.count;
        cap_region  &r0    = wk.r0;
        cap_region  &r1    = wk.r1;
        vec3       *&cand  = wk.cand;
        fp64       *&cza   = wk.cza;
        const uint32 clips = ca.planes * cb.planes;
        // The clips swap the two regions. Candidates go to cand, with their gap as z.
        const uint32 space = na + nb + clips + 8 + ca.count + cb.count + ca.edges * cb.edges;
        r0.point           = scratch.push_array<vec3>( space );
        r0.own             = scratch.push_array<bool>( space );
        r1.point           = scratch.push_array<vec3>( space );
        r1.own             = scratch.push_array<bool>( space );
        cand               = scratch.push_array<vec3>( space );
        cza = scratch.push_array<fp64>( space ); // A's height there; B's is cza - gap
        // Clip the outline with more corners by the other's edges (a 2-corner outline is a
        // segment). A segment outline (a line cap) is clipped by a polygon, not the other way
        // round.
        const bool   a_first = ( na < 3 ) != ( nb < 3 ) ? na < 3 : na >= nb;
        const fp64  *su = a_first ? au : bu, *sv = a_first ? av : bv;
        const fp64  *cu = a_first ? bu : au, *cv = a_first ? bv : av;
        const uint32 ns = a_first ? na : nb, nc = a_first ? nb : na;
        r0.count = ns;
        for( uint32 k = 0; k < ns; ++k ) {
          r0.point[k] = vec3( su[k], sv[k], 0 );
          r0.own[k]   = true;
        }
        if( nc >= 3 && ns >= 3 && wk.options->interval_outlines ) {
          interval_region( su, sv, ns, cu, cv, nc, r0, scratch );
        } else if( nc >= 3 ) {
          const uint32 least = wk.options->clip_stop && r0.count >= 3 ? 3 : 1;
          for( uint32 k = 0; k < nc && r0.count >= least; ++k ) {
            const uint32 j  = k + 1 < nc ? k + 1 : 0;
            const fp64   dx = cu[j] - cu[k], dy = cv[j] - cv[k];
            const vec3   m( dy, -dx, 0 );
            if( clip_region( r0, m, dot( m, vec3( cu[k], cv[k], 0 ) ), r1 ) ) {
              const cap_region t = r0;
              r0                 = r1;
              r1                 = t;
            }
          }
        } else if( ns == 2 && nc == 2 ) {
          // Two segments: their overlap when they lie on one line, else (crossing) the contact's
          // point alone.
          const fp64 du = su[1] - su[0], dv = sv[1] - sv[0], ll = du * du + dv * dv;
          const fp64 off0 = du * ( cv[0] - sv[0] ) - dv * ( cu[0] - su[0] );
          const fp64 off1 = du * ( cv[1] - sv[0] ) - dv * ( cu[1] - su[0] );
          const fp64 lim  = 100 * tol * std::sqrt( ll );
          r0.count        = 0;
          if( ll > 0 && std::fabs( off0 ) <= lim && std::fabs( off1 ) <= lim ) {
            const fp64 t0 = ( ( cu[0] - su[0] ) * du + ( cv[0] - sv[0] ) * dv ) / ll;
            const fp64 t1 = ( ( cu[1] - su[0] ) * du + ( cv[1] - sv[0] ) * dv ) / ll;
            const fp64 lo = std::fmax( 0, std::fmin( t0, t1 ) ),
                       hi = std::fmin( 1, std::fmax( t0, t1 ) );
            if( lo <= hi ) {
              r0.count    = 2;
              r0.point[0] = vec3( su[0] + du * lo, sv[0] + dv * lo, 0 );
              r0.point[1] = vec3( su[0] + du * hi, sv[0] + dv * hi, 0 );
              r0.own[0]   = false; // no outline has 3 corners, so no cap point is tested in one
              r0.own[1]   = false;
            }
          }
        } else {
          r0.count = 0; // a point against a segment: the contact's point
        }
        count = r0.count;
        if( count == 0 ) {
          return false;
        }
        // The cut where the gap exceeds the margin (on the cores: the margin plus the radii).
        // The slab's floor lies at the margin, so corners there sit at the cut within rounding:
        // the cut keeps them, with room above the slab's own tol.
        reach = margin + ra + rb + 100 * tol;
        return true;
      }

      // The region clipped where the gap exceeds the margin.
      STYX_NOINLINE inline void cap_stage_clips( cap_work &wk, mem::arena_ref scratch ) {
        fp64       &reach = wk.reach;
        cap        &ca    = wk.ca;
        cap        &cb    = wk.cb;
        uint32     &count = wk.count;
        cap_region &r0    = wk.r0;
        cap_region &r1    = wk.r1;
        // The gap is the largest of ( A's plane - B's plane ) over every pair, so the part of the
        // region within reach is where each pair's difference is: one clip per pair. Each cap rises
        // up to the slab's depth over its outline, so the region's corners can lie up to twice that
        // beyond the margin, and the part within it strictly inside.
        if( wk.counts != nullptr ) {
          wk.counts->region_outlines += count;
        }
        clip_pairs(
          r0, r1, ca, cb, reach, wk.options->prune_planes, wk.options->clip_stop, wk.counts, scratch
        );
        count = r0.count;
        if( wk.counts != nullptr ) {
          wk.counts->region_clips += count;
        }
      }

      // The candidates: the region's corners, the caps' points in it, the edges' crossings.
      STYX_NOINLINE inline void cap_stage_candidates( cap_work &wk, mem::arena_ref scratch ) {
        fp64       &tol   = wk.tol;
        fp64       &reach = wk.reach;
        cap        &ca    = wk.ca;
        cap        &cb    = wk.cb;
        fp64      *&au    = wk.au;
        fp64      *&av    = wk.av;
        fp64      *&bu    = wk.bu;
        fp64      *&bv    = wk.bv;
        uint32     &na    = wk.na;
        uint32     &nb    = wk.nb;
        uint32     &count = wk.count;
        uint32     &kept  = wk.kept;
        cap_region &r0    = wk.r0;
        cap_region &r1    = wk.r1;
        vec3      *&cand  = wk.cand;
        fp64      *&cza   = wk.cza;
        kept              = 0;

        // The caps' own points inside the region and within the margin: a steep side's crossing
        // with the slab floor lies just outside the face it bounds, so the region's corners are
        // there, at the margin, and the deep corners of the face only inside it.
        // Where an edge of one cap crosses an edge of the other, seen along n: the gap bends there,
        // so a deepest point can lie there and nowhere else (two edges crossing).
        // A crossing within reach lies in both outlines and so in the region: only edges that reach
        // the region's box can cross there.
        fp64 bu0 = r0.point[0].x, bu1 = bu0, bv0 = r0.point[0].y, bv1 = bv0;
        for( uint32 k = 1; k < count; ++k ) {
          bu0 = std::fmin( bu0, r0.point[k].x );
          bu1 = std::fmax( bu1, r0.point[k].x );
          bv0 = std::fmin( bv0, r0.point[k].y );
          bv1 = std::fmax( bv1, r0.point[k].y );
        }
        bu0 -= 100 * tol;
        bv0 -= 100 * tol;
        bu1 += 100 * tol;
        bv1 += 100 * tol;
        uint32 *reach_b = scratch.push_array<uint32>( cb.edges + 1 );
        uint32  nrb     = 0;
        for( uint32 k = 0; k < cb.edges; ++k ) {
          const vec3 &e0 = cb.edge[2 * k], &e1 = cb.edge[2 * k + 1];
          if(
            std::fmax( e0.x, e1.x ) >= bu0 && std::fmin( e0.x, e1.x ) <= bu1 &&
            std::fmax( e0.y, e1.y ) >= bv0 && std::fmin( e0.y, e1.y ) <= bv1
          ) {
            reach_b[nrb++] = k;
          }
        }
        for( uint32 i = 0; i < ca.edges && nrb > 0; ++i ) {
          const vec3 &e0 = ca.edge[2 * i], &e1 = ca.edge[2 * i + 1];
          if(
            std::fmax( e0.x, e1.x ) < bu0 || std::fmin( e0.x, e1.x ) > bu1 ||
            std::fmax( e0.y, e1.y ) < bv0 || std::fmin( e0.y, e1.y ) > bv1
          ) {
            continue;
          }
          const fp64 pu = ca.edge[2 * i].x, pv = ca.edge[2 * i].y;
          const fp64 qu = ca.edge[2 * i + 1].x - pu;
          const fp64 qv = ca.edge[2 * i + 1].y - pv;
          for( uint32 kk = 0; kk < nrb; ++kk ) {
            const uint32 k  = reach_b[kk];
            const fp64   ru = cb.edge[2 * k].x, rv = cb.edge[2 * k].y;
            const fp64   du  = cb.edge[2 * k + 1].x - ru;
            const fp64   dv  = cb.edge[2 * k + 1].y - rv;
            const fp64   den = qu * dv - qv * du;
            if( std::fabs( den ) <= 1e-12 * ( std::fabs( qu * dv ) + std::fabs( qv * du ) ) ) {
              continue; // parallel
            }
            // t and o in [0, 1] without dividing: each numerator on den's side and no larger.
            const fp64 tn = ( ru - pu ) * dv - ( rv - pv ) * du;
            const fp64 on = ( ru - pu ) * qv - ( rv - pv ) * qu;
            const fp64 sd = den > 0 ? 1 : -1;
            if( tn * sd < 0 || tn * sd > den * sd || on * sd < 0 || on * sd > den * sd ) {
              continue;
            }
            // Lifted by the planes: an edge's own height is not the surface's where the edge lies
            // behind the outline, on a face turned away.
            const fp64 t  = tn / den;
            const fp64 xu = pu + qu * t, xv = pv + qv * t;
            const fp64 za = cap_lower( ca, xu, xv );
            const fp64 g  = za - cap_upper( cb, xu, xv );
            if( g <= reach ) {
              cza[kept]    = za;
              cand[kept++] = vec3( xu, xv, g );
            }
          }
        }
        // Each cap's points lie in its own outline, so they are tested against the other's only.
        for( uint32 side = 0; side < 2; ++side ) {
          const cap   &c  = side == 0 ? ca : cb;
          const fp64  *ou = side == 0 ? bu : au, *ov = side == 0 ? bv : av;
          const uint32 on = side == 0 ? nb : na;
          if( on < 3 ) {
            continue;
          }
          for( uint32 k = 0; k < c.count; ++k ) {
            if( wk.options->candidates == cap_candidates_vertices && !c.vertex[k] ) {
              continue;
            }
            const fp64 qu = c.points[k].x, qv = c.points[k].y;
            bool       in = true;
            for( uint32 i = 0; i < on && in; ++i ) {
              const uint32 j = i + 1 < on ? i + 1 : 0;
              in = ( ou[j] - ou[i] ) * ( qv - ov[i] ) - ( ov[j] - ov[i] ) * ( qu - ou[i] ) >= 0;
            }
            if( !in ) {
              continue;
            }
            const fp64 za = cap_lower( ca, qu, qv );
            const fp64 g  = za - cap_upper( cb, qu, qv );
            if( g <= reach ) {
              cza[kept]    = za;
              cand[kept++] = vec3( qu, qv, g );
            }
          }
        }
        // The region's corners, by the mode.
        if(
          wk.options->candidates == cap_candidates_region ||
          ( ( wk.options->candidates == cap_candidates_points ||
              wk.options->candidates == cap_candidates_vertices ) &&
            kept == 0 )
        ) {
          for( uint32 k = 0; k < count; ++k ) {
            if( r0.own[k] && wk.options->candidates == cap_candidates_region ) {
              continue; // the cap's own point, among the candidates when in the other's outline
            }
            const vec3 &q  = r0.point[k];
            const fp64  za = cap_lower( ca, q.x, q.y );
            cza[kept]      = za;
            cand[kept++]   = vec3( q.x, q.y, za - cap_upper( cb, q.x, q.y ) );
          }
        } else if( wk.options->candidates == cap_candidates_deep ) {
          fp64 low = reach;
          for( uint32 k = 0; k < kept; ++k ) {
            low = cand[k].z < low ? cand[k].z : low;
          }
          const fp64 level = low + wk.options->deep_share * ( reach - low ) + 100 * tol;
          uint32     stay  = 0;
          for( uint32 k = 0; k < kept; ++k ) {
            if( cand[k].z <= level ) {
              cza[stay]    = cza[k];
              cand[stay++] = cand[k];
            }
          }
          kept = stay;
          clip_pairs(
            r0, r1, ca, cb, level, wk.options->prune_planes, wk.options->clip_stop, wk.counts,
            scratch
          );
          for( uint32 k = 0; k < r0.count; ++k ) {
            const vec3 &q  = r0.point[k];
            const fp64  za = cap_lower( ca, q.x, q.y );
            cza[kept]      = za;
            cand[kept++]   = vec3( q.x, q.y, za - cap_upper( cb, q.x, q.y ) );
          }
        }
      }

      // The points on both surfaces, reduced to four.
      // Which points the choice of four is made from: puts the ones that touch, or would after a
      // tilt of touch_tilt, first and returns how many they are, or np where they span too little
      // beside all of them to rest on (a box tipped onto an edge).
      // Without this a round hull on a small face lost the face's corners to points in the air
      // further out, and its centre of mass had nothing under it. On a nearly flat side the points
      // in the air are a hair's tilt from touching, and count as touching.
      inline uint32 touching_first(
        manifold_point *pts, uint32 np, const vec3 &n, const cap_frame &f, cap_work &wk
      ) {
        if( wk.options->touch_tilt <= 0 || np < 4 ) {
          return np;
        }
        uint32 deepest = 0;
        for( uint32 k = 1; k < np; ++k ) {
          deepest = pts[k].distance < pts[deepest].distance ? k : deepest;
        }
        const vec3 p0    = pts[deepest].point_b;
        fp64       reach = 0; // how far the points reach from the deepest, squared
        for( uint32 k = 0; k < np; ++k ) {
          const vec3 e = pts[k].point_b - p0;
          const vec3 t = e - n * dot( e, n );
          reach        = std::fmax( reach, dot( t, t ) );
        }
        const fp64 level = pts[deepest].distance + wk.options->touch_tilt * std::sqrt( reach );
        uint32     count = 0;
        for( uint32 k = 0; k < np; ++k ) {
          if( pts[k].distance <= level ) {
            const manifold_point p = pts[count];
            pts[count++]           = pts[k];
            pts[k]                 = p;
          }
        }
        if( count < 3 || count == np ) {
          return np;
        }
        uint32 touching[4];
        wk.wides         = fill_pick( pts, np, n, wk.wide, 0 );
        const fp64 whole = pick_area( pts, wk.wide, wk.wides, f );
        const fp64 part  = pick_area( pts, touching, fill_pick( pts, count, n, touching, 0 ), f );
        return part >= wk.options->touch_area * whole ? count : np;
      }

      // Four of the first np points, or all when they are fewer; returns how many.
      inline uint32 choose_points(
        const manifold_point *pts, uint32 np, const vec3 &n, const cap_frame &f, uint32 pick[4],
        const cap_work &wk, mem::arena_ref scratch
      ) {
        if( np <= 4 ) {
          for( uint32 k = 0; k < np; ++k ) {
            pick[k] = k;
          }
          return np;
        }
        const bool *old = nullptr;
        if( wk.options->pick_keep > 0 && wk.history->count > 0 ) {
          old = old_candidates(
            pts, np, *wk.sa, *wk.sb, *wk.history, wk.options->warm_reach * wk.margin, scratch
          );
        }
        uint32 picked = reduce(
          pts, np, n, pick, wk.options->far_pick, old, wk.options->pick_keep, 0.02 * wk.margin
        );
        if( wk.history->count > 0 && old == nullptr ) {
          picked = warm_pick(
            pts, np, n, f, pick, picked, *wk.sa, *wk.sb, *wk.history,
            wk.options->warm_reach * wk.margin, wk.options->warm_keep, 0.05 * wk.margin, wk.counts
          );
        }
        return picked;
      }

      // The facet that carries a shape pressed straight down over a place on the contact plane:
      // three points with the place inside, their distances as heights.
      struct cap_facet {
        fp64 u[3], v[3],
          z[3];        // the corners from the place, in the contact frame, and their heights
        uint32 at[3];  // which points they are, or cap_no_point
        fp64   height; // over the place: how far the shape sinks
        bool   found;  // whether all three are points: else the place is outside them
      };

      constexpr uint32 cap_no_point = 0xFFFFFFFFu;

      // The facet to start from: a triangle far outside points that reach extent, and so high
      // that every facet of theirs is lower.
      inline cap_facet facet_above( fp64 extent ) {
        const fp64 away = 1e4 * extent;
        const fp64 high = 1e3 * away; // steeper than any facet that matters
        cap_facet  t;
        for( uint32 i = 0; i < 3; ++i ) {
          t.u[i]  = i == 0 ? away : i == 1 ? -away : 0;
          t.v[i]  = i == 2 ? away : -away;
          t.z[i]  = high;
          t.at[i] = cap_no_point;
        }
        t.height = high;
        t.found  = false;
        return t;
      }

      // The facet lowered onto pts[which[0 .. count)], or on the first count points when which is
      // null: the point furthest below it takes the place of the corner that keeps the place
      // (cu, cv in f) inside, until none is more than slack below. Those points then can't carry
      // the shape more than slack lower.
      inline cap_facet lowered_facet(
        cap_facet t, const manifold_point *pts, const uint32 *which, uint32 count,
        const cap_frame &f, fp64 cu, fp64 cv, fp64 extent, fp64 slack
      ) {
        const fp64 flat = 1e-12 * extent * extent;  // the area of three points in a line
        for( uint32 step = 0; step < 64; ++step ) { // each step sinks; the count only guards
          const fp64 u1 = t.u[1] - t.u[0], v1 = t.v[1] - t.v[0], z1 = t.z[1] - t.z[0];
          const fp64 u2 = t.u[2] - t.u[0], v2 = t.v[2] - t.v[0], z2 = t.z[2] - t.z[0];
          const fp64 area = u1 * v2 - u2 * v1;
          if( std::fabs( area ) <= flat ) {
            return t;
          }
          const fp64 slope_u = ( z1 * v2 - z2 * v1 ) / area;
          const fp64 slope_v = ( u1 * z2 - u2 * z1 ) / area;
          t.height           = t.z[0] - slope_u * t.u[0] - slope_v * t.v[0];
          // the facet's height over a point p is base + dot( p, slope )
          const vec3 slope  = f.e1 * slope_u + f.e2 * slope_v;
          const fp64 base   = t.height - slope_u * cu - slope_v * cv - dot( f.o, slope );
          fp64       lowest = -slack;
          uint32     next   = cap_no_point;
          for( uint32 i = 0; i < count; ++i ) {
            const uint32 k     = which == nullptr ? i : which[i];
            const fp64   above = pts[k].distance - ( base + dot( pts[k].point_b, slope ) );
            next               = above < lowest ? k : next;
            lowest             = above < lowest ? above : lowest;
          }
          if( next == cap_no_point ) {
            t.found = t.at[0] != cap_no_point && t.at[1] != cap_no_point && t.at[2] != cap_no_point;
            return t;
          }
          const vec3 e  = pts[next].point_b - f.o;
          const fp64 nu = dot( e, f.e1 ) - cu;
          const fp64 nv = dot( e, f.e2 ) - cv;
          // the corner to give up: the one whose swap leaves the place furthest inside
          uint32 out  = 0;
          fp64   best = -1e300;
          for( uint32 i = 0; i < 3; ++i ) {
            fp64 tu[3] = { t.u[0], t.u[1], t.u[2] };
            fp64 tv[3] = { t.v[0], t.v[1], t.v[2] };
            tu[i]      = nu;
            tv[i]      = nv;
            const fp64 whole =
              ( tu[1] - tu[0] ) * ( tv[2] - tv[0] ) - ( tu[2] - tu[0] ) * ( tv[1] - tv[0] );
            if( std::fabs( whole ) <= flat ) {
              continue;
            }
            const fp64 s0     = ( tu[1] * tv[2] - tu[2] * tv[1] ) / whole;
            const fp64 s1     = ( tu[2] * tv[0] - tu[0] * tv[2] ) / whole;
            const fp64 inside = std::fmin( s0, std::fmin( s1, 1 - s0 - s1 ) );
            if( inside > best ) {
              best = inside;
              out  = i;
            }
          }
          t.u[out]  = nu;
          t.v[out]  = nv;
          t.z[out]  = pts[next].distance;
          t.at[out] = next;
        }
        return t;
      }

      // The points to add to the picked ones so the shape can't sink further than all the points
      // let it, but for carry_sink: into extra, the deepest first; returns how many. None when
      // the picked ones hold it already. One that lies within merge of a picked one on the contact
      // plane takes its place instead when it is deeper: at a box's corner the region can have two
      // corners a hair apart, one of them shallower. The place pressed on is the middle of the
      // points that span the most: where the weight is, the manifold doesn't know.
      inline uint32 add_carrying(
        const manifold_point *pts, uint32 np, uint32 *pick, uint32 picked, const vec3 &n,
        const cap_frame &f, const cap_work &wk, fp64 merge, uint32 extra[3]
      ) {
        uint32 wide[4] = { wk.wide[0], wk.wide[1], wk.wide[2], wk.wide[3] };
        uint32 wides   = wk.wides;
        if( wides == 0 ) {
          wides = fill_pick( pts, np, n, wide, 0 );
        }
        if( wides < 3 ) {
          return 0;
        }
        vec3 middle = pts[wide[0]].point_b;
        for( uint32 k = 1; k < wides; ++k ) {
          middle = middle + pts[wide[k]].point_b;
        }
        middle = middle * ( 1.0 / wides ) - f.o;
        // The second pick is the one furthest from the first, the deepest.
        const vec3 e      = pts[wide[1]].point_b - pts[wide[0]].point_b;
        const fp64 extent = len( e - n * dot( e, n ) );
        const fp64 cu     = dot( middle, f.e1 );
        const fp64 cv     = dot( middle, f.e2 );
        // First onto the picked ones, then on from there onto all, so most pairs take one pass.
        const cap_facet held = lowered_facet(
          facet_above( extent ), pts, pick, picked, f, cu, cv, extent, 1e-9 * extent
        );
        const cap_facet all = lowered_facet(
          held, pts, nullptr, np, f, cu, cv, extent, wk.options->carry_sink * extent
        );
        if( !all.found ) {
          return 0;
        }
        uint32 count = 0;
        for( uint32 i = 0; i < 3; ++i ) {
          const manifold_point &p   = pts[all.at[i]];
          bool                  had = false; // a picked one, which may lie near another as well
          for( uint32 k = 0; k < picked; ++k ) {
            had = had || pick[k] == all.at[i];
          }
          for( uint32 k = 0; k < picked && !had; ++k ) {
            const vec3 to = p.point_b - pts[pick[k]].point_b;
            const vec3 t  = to - n * dot( to, n );
            had           = dot( t, t ) <= merge * merge;
            if( had && p.distance < pts[pick[k]].distance ) {
              pick[k] = all.at[i];
            }
          }
          if( !had ) {
            uint32 at = count++;
            for( ; at > 0 && pts[extra[at - 1]].distance > pts[all.at[i]].distance; --at ) {
              extra[at] = extra[at - 1];
            }
            extra[at] = all.at[i];
          }
        }
        return count;
      }

      STYX_NOINLINE inline void cap_stage_points( cap_work &wk, mem::arena_ref scratch ) {
        manifold_res &res  = wk.res;
        fp64         &ra   = wk.ra;
        fp64         &rb   = wk.rb;
        fp64         &size = wk.size;
        fp64         &tol  = wk.tol;
        vec3         &n    = wk.n;
        cap_frame    &f    = wk.f;
        cap          &ca   = wk.ca;
        cap          &cb   = wk.cb;
        uint32       &kept = wk.kept;
        vec3        *&cand = wk.cand;
        fp64        *&cza  = wk.cza;
        // The points on both surfaces, then four of them as the library keeps them.
        // Candidates closer than `merge` on the contact plane whose depths differ by more than
        // it are one point, the deepest: where a face meets a steep side the region has a corner
        // at the margin right beside the face's deep corner (by less than 1e-5 on boxes tilted by
        // 1e-5), and the reduction, which picks by area, would keep either.
        manifold_point *pts     = scratch.push_array<manifold_point>( kept > 0 ? kept : 1 );
        fp64           *pu      = scratch.push_array<fp64>( kept > 0 ? kept : 1 );
        fp64           *pv      = scratch.push_array<fp64>( kept > 0 ? kept : 1 );
        uint32          np      = 0;
        fp64            deepest = 1e300;
        const fp64      merge   = std::fmax( 0.05 * wk.margin, tol );
        for( uint32 k = 0; k < kept; ++k ) {
          const fp64 qu = cand[k].x, qv = cand[k].y;
          if( !exact_at( ca, qu, qv, 100 * tol ) || !exact_at( cb, qu, qv, 100 * tol ) ) {
            continue; // over a curved part, where the planes' height is only a bound
          }
          const fp64 za = cza[k], zb = za - cand[k].z;
          const vec3 q    = f.o + f.e1 * qu + f.e2 * qv;
          const vec3 pa   = q + n * ( za - ra );
          const vec3 pb   = q + n * ( zb + rb );
          const fp64 d    = za - zb - ra - rb;
          uint32     same = np;
          for( uint32 j = 0; j < np && same == np; ++j ) {
            const fp64 du = pu[j] - qu, dv = pv[j] - qv, dd = du * du + dv * dv;
            // one point: the same to rounding, or near and one much deeper (as deep, both stay,
            // so the choice doesn't depend on the order of the shapes)
            const bool one = dd <= tol * tol ||
                             ( dd <= merge * merge && std::fabs( pts[j].distance - d ) > merge );
            same           = one ? j : np;
          }
          if( same < np ) {
            if( d < pts[same].distance ) {
              pts[same].point_a  = pa;
              pts[same].point_b  = pb;
              pts[same].distance = d;
              pu[same]           = qu;
              pv[same]           = qv;
              deepest            = d < deepest ? d : deepest;
            }
            continue;
          }
          pts[np].point_a  = pa;
          pts[np].point_b  = pb;
          pts[np].distance = d;
          pu[np]           = qu;
          pv[np]           = qv;
          deepest          = d < deepest ? d : deepest;
          ++np;
        }
        if( wk.counts != nullptr ) {
          wk.counts->candidates += kept;
        }
        if( wk.counts != nullptr ) {
          wk.counts->points += np;
        }
        if( np > 0 ) {
          const uint32 limit = wk.options->point_limit;
          const uint32 room  = limit < manifold_point_room ? limit : manifold_point_room;
          uint32       pick[4], extra[3];
          uint32       picked = 0, extras = 0;
          if( np <= 4 ) {
            for( uint32 k = 0; k < np; ++k ) {
              pick[k] = k;
            }
            picked = np;
          } else {
            const uint32 touching = touching_first( pts, np, n, f, wk );
            picked                = choose_points( pts, touching, n, f, pick, wk, scratch );
            if( picked == 3 && touching < np ) {
              picked = fill_pick( pts, np, n, pick, picked );
            }
            if( room > 4 && wk.options->carry_sink >= 0 ) {
              extras = add_carrying( pts, np, pick, picked, n, f, wk, merge, extra );
            }
          }
          uint32 out = 0;
          if( deepest > res.contact.distance + 1e-8 * size ) {
            out = 1; // the contact's point stays first
            if( picked == 4 ) {
              uint32 shallow = 0;
              for( uint32 k = 1; k < 4; ++k ) {
                if( pts[pick[k]].distance > pts[pick[shallow]].distance ) {
                  shallow = k;
                }
              }
              pick[shallow] = pick[3];
              picked        = 3;
            }
          }
          for( uint32 k = 0; k < picked; ++k ) {
            res.points[out++] = pts[pick[k]];
          }
          for( uint32 k = 0; k < extras && out < room; ++k ) {
            res.points[out++] = pts[extra[k]];
          }
          res.count = out;
        }
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx

#include "cap_manifold_helpersf.inl"
