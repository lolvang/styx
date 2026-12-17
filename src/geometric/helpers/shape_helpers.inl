#pragma once

namespace styx {
  namespace geometric {
    namespace helpers {

      // a scaled by 1 / |a| in the xz-plane (y dropped); 0 when a has no xz part.
      inline vec3 xz_unit( const vec3 &a ) {
        fp64 l = sqrt( a.x * a.x + a.z * a.z );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return vec3( a.x / l, 0, a.z / l );
      }

      // Support point of the ellipsoid with radii r in direction d: ( r^2 * d ) / |r * d|.
      inline vec3 ellipsoid_support( const vec3 &r, const vec3 &d ) {
        vec3 rd = r * d;
        fp64 l  = len( rd );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return ( r * rd ) / l;
      }

      // Volume and first moment along y of a frustum rounded by a sphere of radius r, both
      // without the factor pi: the integrals of R( y )^2 and y R( y )^2 over y, where R( y ) is the
      // radius of the solid's cross-section at height y. The frustum has its caps at y0 < y1 with
      // radii r0 and r1.
      //
      // The solid is the frustum's profile (a trapezoid in the half-plane of distance from the
      // axis and height) grown by r, turned about the axis. Its outer edge has three pieces: an
      // arc of radius r about the bottom rim, the slanted side moved out by r, and an arc about
      // the top rim. The side piece is a straight line, so its integrands are polynomials of
      // degree 3 at most and Simpson's rule with one interval is exact. The arcs use Simpson's
      // rule after a change of variable that removes the square root's infinite slope at the
      // arc's end (t = -r + u^2 below, t = r - u^2 above).
      struct frustum_moments {
        fp64 volume; // integral of R^2 dy
        fp64 moment; // integral of y R^2 dy
      };

      // One arc piece: R = rim_radius + sqrt( r^2 - t^2 ), y = rim_y + t, for t from -r to t_end
      // (lower arc) or from t_end to r (upper arc).
      inline frustum_moments frustum_arc_moments(
        fp64 rim_radius, fp64 rim_y, fp64 r, fp64 t_end, bool upper
      ) {
        const int       n    = 32; // Simpson intervals, even
        frustum_moments res  = { 0, 0 };
        fp64            span = upper ? r - t_end : t_end + r;
        if( r <= 0 || span <= 0 ) {
          return res;
        }
        fp64 u_end = sqrt( span );
        fp64 h     = u_end / n;
        for( int i = 0; i <= n; ++i ) {
          fp64 u      = h * i;
          fp64 t      = upper ? r - u * u : -r + u * u;
          fp64 s      = r * r - t * t;
          s           = s > 0 ? sqrt( s ) : 0;
          fp64 radius = rim_radius + s;
          fp64 w      = radius * radius * 2 * u; // R^2 dt / du
          fp64 c      = ( i == 0 || i == n ) ? 1 : ( i % 2 == 1 ? 4 : 2 );
          res.volume += c * w;
          res.moment += c * ( rim_y + t ) * w;
        }
        res.volume *= h / 3;
        res.moment *= h / 3;
        return res;
      }

      inline frustum_moments frustum_rounded_moments( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 r ) {
        // The side's outward normal in ( distance, height ): ( y1 - y0, -( r1 - r0 ) ) / length.
        fp64 dy = y1 - y0;
        fp64 dr = r1 - r0;
        fp64 l  = sqrt( dy * dy + dr * dr );
        fp64 nr = l > 0 ? dy / l : 1;
        fp64 ny = l > 0 ? -dr / l : 0;

        // The side moved out by r: from ( r0 + r nr, y0 + r ny ) to ( r1 + r nr, y1 + r ny ).
        fp64 a_r = r0 + r * nr, a_y = y0 + r * ny;
        fp64 b_r = r1 + r * nr, b_y = y1 + r * ny;

        frustum_moments res = { 0, 0 };
        if( b_y > a_y ) {
          fp64 m_r = ( a_r + b_r ) / 2, m_y = ( a_y + b_y ) / 2;
          fp64 c     = ( b_y - a_y ) / 6;
          res.volume = c * ( a_r * a_r + 4 * m_r * m_r + b_r * b_r );
          res.moment = c * ( a_y * a_r * a_r + 4 * m_y * m_r * m_r + b_y * b_r * b_r );
        }
        frustum_moments lower = frustum_arc_moments( r0, y0, r, r * ny, false );
        frustum_moments upper = frustum_arc_moments( r1, y1, r, r * ny, true );
        res.volume += lower.volume + upper.volume;
        res.moment += lower.moment + upper.moment;
        return res;
      }

      // Height of the centre of mass of the rounded frustum above its bottom cap, for a frustum of
      // the given height with caps of radius r0 (bottom) and r1 (top), rounded by r. Exact for
      // r = 0; with rounding, within about 1e-7 of the size (checked against a brute-force
      // integration).
      inline fp64 frustum_centroid_height( fp64 height, fp64 r0, fp64 r1, fp64 r ) {
        frustum_moments m = frustum_rounded_moments( 0, height, r0, r1, r );
        if( m.volume <= 0 ) {
          return height / 2;
        }
        return m.moment / m.volume;
      }

      // A polygon hull or a bundled one, read the same way: the vertices, the face lists and the
      // normals, either as vec3s or as separate x, y and z arrays.
      struct polygon_view {
        const fp64   *x;
        const fp64   *y;
        const fp64   *z;
        const vec3   *normals; // the polygon hull's, else nullptr
        const fp64   *nx;      // the bundled hull's
        const fp64   *ny;
        const fp64   *nz;
        const uint32 *face_first;
        const uint32 *face_vertices;
        uint32        face_count;
        uint32        dimension;
      };

      inline polygon_view polygon_view_of( const polygon_hull &h ) {
        return polygon_view{ h.x,        h.y,     h.z,          h.normals,       nullptr,
                             nullptr,    nullptr, h.face_first, h.face_vertices, h.face_count,
                             h.dimension };
      }

      inline polygon_view polygon_view_of( const bundled_hull &h ) {
        return polygon_view{ h.x,        h.y,  h.z,          nullptr,         h.nx,
                             h.ny,       h.nz, h.face_first, h.face_vertices, h.face_count,
                             h.dimension };
      }

      inline vec3 polygon_normal( const polygon_view &h, uint32 f ) {
        return h.normals != nullptr ? h.normals[f] : vec3( h.nx[f], h.ny[f], h.nz[f] );
      }

      // The scan: the index of the vertex furthest along d; if several tie, the lowest index wins,
      // at every CPU level. Over the padded arrays: the padding repeats vertex 0, so it never wins
      // over it.
      inline uint32 hull_scan( const hull_data &h, const vec3 &d ) {
        return batch::furthest_along( h.x, h.y, h.z, h.padded_count, d );
      }

      // Vertex v along d, the scan's formula, so the climb and the scan agree.
      inline fp64 hull_dot( const hull_data &h, uint32 v, const vec3 &d ) {
        return h.x[v] * d.x + h.y[v] * d.y + h.z[v] * d.z;
      }

      // The start table's entry for d: each component as -1, 0 or 1 by whether it lies beyond
      // sin( 22.5 degrees ) of |d| either way, compared squared. A non-zero d always has a
      // component beyond it, so the middle entry (13) is used only for d = 0.
      inline uint32 hull_start_cell( const vec3 &d ) {
        const fp64 t2 = 0.1464466094067262 * ( d.x * d.x + d.y * d.y + d.z * d.z ); // sin^2 22.5
        const int  x  = d.x * d.x > t2 ? ( d.x > 0 ? 1 : -1 ) : 0;
        const int  y  = d.y * d.y > t2 ? ( d.y > 0 ? 1 : -1 ) : 0;
        const int  z  = d.z * d.z > t2 ? ( d.z > 0 ? 1 : -1 ) : 0;
        return uint32( 9 * ( x + 1 ) + 3 * ( y + 1 ) + z + 1 );
      }

      // Hill climbing from vertex v along the edges: move to the neighbour furthest along d
      // while one is further than the current vertex. On a convex hull a vertex no neighbour
      // beats is a furthest vertex.
      inline uint32 hull_climb( const hull_data &h, uint32 v, const vec3 &d ) {
        fp64 best = hull_dot( h, v, d );
        for( ;; ) {
          uint32 to = v;
          for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
            const uint32 u = h.vertex_neighbours[k];
            const fp64   x = hull_dot( h, u, d );
            if( x > best ) {
              best = x;
              to   = u;
            }
          }
          if( to == v ) {
            return v;
          }
          v = to;
        }
      }

      // Whether the hull's faces can be walked: it has faces, their first edges and the
      // neighbours to walk along.
      inline bool hull_has_faces( const hull_data &h ) {
        return h.face_count > 0 && h.face_edges != nullptr && h.vertex_neighbours != nullptr;
      }

      // Vertex v's neighbour after u (in turn round v).
      inline uint32 hull_after( const hull_data &h, uint32 v, uint32 u ) {
        const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
        for( uint32 k = b; k < e; ++k ) {
          if( h.vertex_neighbours[k] == u ) {
            return h.vertex_neighbours[k + 1 < e ? k + 1 : b];
          }
        }
        return u;
      }

      // Face f's corners in order (counter-clockwise seen from outside) to ids, which has room
      // for vertex_count; returns their count. The walk from the face's first edge u -> v: after
      // each edge comes the next corner, the neighbour after u round v.
      inline uint32 hull_face( const hull_data &h, uint32 f, uint32 *ids ) {
        uint32       u     = h.face_edges[2 * f];
        uint32       v     = h.face_edges[2 * f + 1];
        const uint32 start = u;
        uint32       n     = 0;
        ids[n++]           = u;
        while( v != start && n < h.vertex_count ) {
          ids[n++]          = v;
          const uint32 next = hull_after( h, v, u );
          u                 = v;
          v                 = next;
        }
        return n;
      }

      // The corners of all the faces together: on a solid each directed edge is in one face, on
      // a flat hull each of the two faces has every vertex.
      inline uint32 hull_face_corners( const hull_data &h ) {
        return h.dimension == 3 ? h.vertex_first[h.vertex_count] : h.face_count * h.vertex_count;
      }

      // A support point and the vertex it is, to pass back as the next query's warm start.
      struct hull_support_res {
        vec3   point;
        uint32 vertex;
      };

      // Fills the start table: the scan's answer for each of the 26 directions (the middle
      // entry, d = 0, is vertex 0). Entry 9 ( x + 1 ) + 3 ( y + 1 ) + z + 1 is direction
      // ( x, y, z ). One pass over the vertices for all of them: each pair of opposite
      // directions is one sum's largest and smallest, the same values as the scan's dot
      // products (exact for components -1, 0 and 1) and the same first vertex on a tie.
      inline void hull_fill_starts(
        const fp64 *x, const fp64 *y, const fp64 *z, uint32 count, uint32 starts[27]
      ) {
        const batch::direction_extremes_res r = batch::direction_extremes( x, y, z, count );
        starts[13]                            = 0;
        for( uint32 k = 0; k < batch::direction_pairs; ++k ) {
          const vec3 d      = batch::direction_of_pair( k );
          const int  cell   = 9 * ( int( d.x ) + 1 ) + 3 * ( int( d.y ) + 1 ) + int( d.z ) + 1;
          starts[cell]      = r.along[k];
          starts[26 - cell] = r.against[k];
        }
      }

      inline void hull_fill_starts( hull_data &h ) {
        hull_fill_starts( h.x, h.y, h.z, h.vertex_count, h.starts );
      }

      // Whether the support climbs: a solid hull of hull_climb_vertices or more with adjacency.
      inline bool hull_climbs( const hull_data &h ) {
        return h.dimension == 3 && h.vertex_count >= hull_climb_vertices &&
               h.vertex_neighbours != nullptr;
      }

      // The hull's vertex furthest along d. Below the limit, the scan. From it, a climb from the
      // table's vertex for d, or from `warm` when it is a vertex further along d than that (one
      // dot product: a warm start is used only where it helps). warm is optional: hull_no_warm,
      // or any index past the vertices, is ignored.
      constexpr uint32 hull_no_warm = 0xffffffffu;

      inline hull_support_res hull_support_from( const hull_data &h, const vec3 &d, uint32 warm ) {
        uint32 v;
        if( !hull_climbs( h ) ) {
          v = hull_scan( h, d );
        } else {
          uint32 start = h.starts[hull_start_cell( d )];
          if( warm < h.vertex_count && hull_dot( h, warm, d ) > hull_dot( h, start, d ) ) {
            start = warm;
          }
          v = hull_climb( h, start, d );
        }
        return { vec3( h.x[v], h.y[v], h.z[v] ), v };
      }

      inline vec3 hull_support( const hull_data &h, const vec3 &d ) {
        return hull_support_from( h, d, hull_no_warm ).point;
      }

      // ---- The half-edge hull ------------------------------------------------------------------

      inline fp64 half_edge_dot( const half_edge_hull &h, uint32 v, const vec3 &d ) {
        return h.x[v] * d.x + h.y[v] * d.y + h.z[v] * d.z;
      }

      // The climb over the half-edges: round vertex v the half-edges leaving it are e, then the
      // one after e's twin (which arrives at v) round its face, until e comes back; each one's
      // twin leaves the neighbour.
      inline uint32 half_edge_climb( const half_edge_hull &h, uint32 v, const vec3 &d ) {
        fp64 best = half_edge_dot( h, v, d );
        for( ;; ) {
          uint32       to = v;
          const uint32 e0 = h.vertex_edge[v];
          uint32       e  = e0;
          do {
            const uint32 t = e ^ 1u;
            const uint32 u = h.edge_origin[t];
            const fp64   x = half_edge_dot( h, u, d );
            if( x > best ) {
              best = x;
              to   = u;
            }
            e = h.edge_next[t];
          } while( e != e0 );
          if( to == v ) {
            return v;
          }
          v = to;
        }
      }

      // The vertex furthest along d: the scan below hull_climb_vertices and on hulls that are
      // not solid, else the climb from the start table's vertex for d.
      inline uint32 half_edge_support( const half_edge_hull &h, const vec3 &d ) {
        if( h.dimension != 3 || h.vertex_count < hull_climb_vertices ) {
          return batch::furthest_along( h.x, h.y, h.z, h.padded_count, d );
        }
        return half_edge_climb( h, h.starts[hull_start_cell( d )], d );
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
