#pragma once

namespace styx {
  namespace geometric {
    namespace helpers {
      using styx::helpers::pi;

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
          fp64 c      = 1;
          if( i > 0 && i < n ) {
            c = i % 2 == 1 ? 4 : 2;
          }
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

      // ---- Carlson's symmetric elliptic integrals ----------------------------------------------

      // Both by the duplication method of B. C. Carlson, "Numerical computation of real or complex
      // elliptic integrals", 1995: x, y, z and their mean m go to ( value + l ) / 4 with
      // l = sqrt( x y ) + sqrt( x z ) + sqrt( y z ), which brings the values four times closer to
      // the mean and leaves the integral the same but for a known term. Once they are close, a
      // short series in their distances from the mean gives it. The distances are taken from the
      // values at the start, since the steps only divide them by 4.
      //
      // The stopping test is the paper's too: the series' relative error is below r once
      // 4^-n q < m, for q the largest distance at the start times ( 3 r )^( -1/6 ) in RF and
      // ( r / 4 )^( -1/6 ) in RD. r is 2^-53 here, which makes the factors 380 and 575.

      struct carlson_state {
        fp64 x, y, z, m;
        fp64 l; // the last step's l
      };

      // One duplication.
      inline carlson_state carlson_duplicate( const carlson_state &s ) {
        const fp64    root_x = sqrt( s.x );
        const fp64    root_y = sqrt( s.y );
        const fp64    root_z = sqrt( s.z );
        carlson_state r;
        r.l = root_x * root_y + root_x * root_z + root_y * root_z;
        r.x = 0.25 * ( s.x + r.l );
        r.y = 0.25 * ( s.y + r.l );
        r.z = 0.25 * ( s.z + r.l );
        r.m = 0.25 * ( s.m + r.l );
        return r;
      }

      // The largest distance of x, y and z from m.
      inline fp64 carlson_spread( fp64 x, fp64 y, fp64 z, fp64 m ) {
        const fp64 dx = std::fabs( m - x );
        const fp64 dy = std::fabs( m - y );
        const fp64 dz = std::fabs( m - z );
        const fp64 d  = dx > dy ? dx : dy;
        return d > dz ? d : dz;
      }

      // RF( x, y, z ), for x, y, z >= 0 with at most one of them 0 (the paper's equations 9 to 14).
      inline fp64 carlson_rf( fp64 x, fp64 y, fp64 z ) {
        const fp64    start = ( x + y + z ) / 3;
        const fp64    x0    = start - x;
        const fp64    y0    = start - y;
        const fp64    q     = 380 * carlson_spread( x, y, z, start );
        carlson_state s     = { x, y, z, start, 0 };
        fp64          power = 1; // 4^-n
        while( power * q > s.m ) {
          s = carlson_duplicate( s );
          power *= 0.25;
        }
        const fp64 u      = power * x0 / s.m;
        const fp64 v      = power * y0 / s.m;
        const fp64 w      = -( u + v );
        const fp64 e2     = u * v - w * w;
        const fp64 e3     = u * v * w;
        const fp64 series = 1 - e2 / 10 + e3 / 14 + e2 * e2 / 24 - 3 * e2 * e3 / 44;
        return series / sqrt( s.m );
      }

      // RD( x, y, z ), for x, y >= 0 with at most one of them 0 and z > 0 (equations 34 to 41).
      inline fp64 carlson_rd( fp64 x, fp64 y, fp64 z ) {
        const fp64    start = ( x + y + 3 * z ) / 5;
        const fp64    x0    = start - x;
        const fp64    y0    = start - y;
        const fp64    q     = 575 * carlson_spread( x, y, z, start );
        carlson_state s     = { x, y, z, start, 0 };
        fp64          power = 1; // 4^-n
        fp64          sum   = 0; // what the steps so far split off, over 3
        while( power * q > s.m ) {
          const carlson_state next = carlson_duplicate( s );
          sum += power / ( sqrt( s.z ) * ( s.z + next.l ) );
          s = next;
          power *= 0.25;
        }
        const fp64 u      = power * x0 / s.m;
        const fp64 v      = power * y0 / s.m;
        const fp64 w      = -( u + v ) / 3;
        const fp64 uv     = u * v;
        const fp64 ww     = w * w;
        const fp64 e2     = uv - 6 * ww;
        const fp64 e3     = ( 3 * uv - 8 * ww ) * w;
        const fp64 e4     = 3 * ( uv - ww ) * ww;
        const fp64 e5     = uv * ww * w;
        const fp64 series = 1 - 3 * e2 / 14 + e3 / 6 + 9 * e2 * e2 / 88 - 3 * e4 / 22 -
                            9 * e2 * e3 / 52 + 3 * e5 / 26;
        return power * series / ( s.m * sqrt( s.m ) ) + 3 * sum;
      }

      // RG( x, y, z ), for x, y, z >= 0: the mean of sqrt( x u.x^2 + y u.y^2 + z u.z^2 ) over the
      // unit vectors u. From RF and RD (DLMF 19.21.10) with the middle value as z, so its
      // product term adds rather than cancels; with two of them 0 it is half the root of the
      // third.
      inline fp64 carlson_rg( fp64 x, fp64 y, fp64 z ) {
        // sort so that a <= b <= c
        fp64 a = x, b = y, c = z, t = 0;
        if( a > b ) {
          t = a;
          a = b;
          b = t;
        }
        if( b > c ) {
          t = b;
          b = c;
          c = t;
        }
        if( a > b ) {
          t = a;
          a = b;
          b = t;
        }
        if( b <= 0 ) {
          return sqrt( c ) / 2;
        }
        // z = b, the middle value: ( a - b ) ( c - b ) <= 0
        return ( b * carlson_rf( a, c, b ) - ( a - b ) * ( c - b ) * carlson_rd( a, c, b ) / 3 +
                 sqrt( a * c / b ) ) /
               2;
      }

      // An ellipse's mean width, for radii a and b: 2 RG( 0, a^2, b^2 ), a quarter of its
      // perimeter, which is 8 RG( 0, a^2, b^2 ).
      inline fp64 ellipse_mean_width( fp64 a, fp64 b ) { return 2 * carlson_rg( 0, a * a, b * b ); }

      // An ellipsoid's surface area, for radii a, b and c: 4 pi a b c RG( 1/a^2, 1/b^2, 1/c^2 ),
      // written as 4 pi RG( b^2 c^2, a^2 c^2, a^2 b^2 ) (RG is homogeneous of degree 1/2), which
      // holds for a zero radius too: twice the flat ellipse's area.
      inline fp64 ellipsoid_area( fp64 a, fp64 b, fp64 c ) {
        return 4 * pi *
               carlson_rg( b * b * c * c, a * a * c * c, a * a * b * b );
      }

      // An ellipsoid's mean width: 2 RG( a^2, b^2, c^2 ); 2 r for a sphere.
      inline fp64 ellipsoid_mean_width( fp64 a, fp64 b, fp64 c ) {
        return 2 * carlson_rg( a * a, b * b, c * c );
      }

      // ---- Combined shapes, defined with them (combined_helpers.inl) ----

      vec3            combined_support( const shape_core &core, const vec3 &d );
      fp64            combined_bound( const shape_core &core );
      mass_properties combined_mass( const shape_core &core );

      // A core's volume, surface area and mean width, without its radius: the three measures in
      // Steiner's formula. A flat core's area counts both sides.
      struct core_measures {
        fp64 volume, area, mean_width;
      };

      inline core_measures measures_of( const shape_core &core ) {
        const shape_params &p  = core.params;
        core_measures       m  = { 0, 0, 0 };
        switch( core.type ) {
          case shape_point: {
          } break;
          case shape_segment: {
            m.mean_width = p.segment.half_length;
          } break;
          case shape_rectangle: {
            m.area       = 8 * p.rectangle.half_x * p.rectangle.half_z;
            m.mean_width = p.rectangle.half_x + p.rectangle.half_z;
          } break;
          case shape_disc: {
            m.area       = 2 * pi * p.disc.radius * p.disc.radius;
            m.mean_width = pi * p.disc.radius / 2;
          } break;
          case shape_ellipse: {
            m.area       = 2 * pi * p.ellipse.radius_x * p.ellipse.radius_z;
            m.mean_width = p.ellipse.mean_width;
          } break;
          case shape_box: {
            const fp64 x = p.box.half_x, y = p.box.half_y, z = p.box.half_z;
            m = { 8 * x * y * z, 8 * ( x * y + y * z + z * x ), x + y + z };
          } break;
          case shape_ellipsoid: {
            m =
              { 4 * pi / 3 * p.ellipsoid.radius_x * p.ellipsoid.radius_y * p.ellipsoid.radius_z,
                p.ellipsoid.area, p.ellipsoid.mean_width };
          } break;
          case shape_cylinder: {
            const fp64 h = p.cylinder.half_height, r = p.cylinder.radius;
            m = { 2 * pi * r * r * h, 2 * pi * r * r + 4 * pi * r * h, h + pi * r / 2 };
          } break;
          case shape_frustum: {
            // the curved side adds H / 2 to the mean width whatever its slope, each rim its
            // radius times its exterior angle over 2 (a quarter turn plus or minus the slope t)
            const fp64 h = p.frustum.top_y - p.frustum.bottom_y;
            const fp64 a = p.frustum.bottom_radius, b = p.frustum.top_radius;
            const fp64 s = sqrt( h * h + ( a - b ) * ( a - b ) ), t = styx::atan2( a - b, h );
            m.volume     = pi * h * ( a * a + a * b + b * b ) / 3;
            m.area       = pi * ( a * a + b * b ) + pi * ( a + b ) * s;
            m.mean_width = h / 2 + ( a * ( pi / 2 + t ) + b * ( pi / 2 - t ) ) / 2;
          } break;
          case shape_hull: {
            m = { p.hull.data->volume, p.hull.data->area, p.hull.data->mean_width };
          } break;
          case shape_polygon_hull: {
            const polygon_hull &h = *p.polygon_hull.data;
            m                     = { h.volume, h.area, h.mean_width };
          } break;
          case shape_hullf: {
            m = { p.hullf.data->volume, p.hullf.data->area, p.hullf.data->mean_width };
          } break;
          case shape_polygon_hullf: {
            const polygon_hullf &h = *p.polygon_hullf.data;
            m                      = { h.volume, h.area, h.mean_width };
          } break;
          case shape_combined: {
            m.volume = combined_mass( core ).volume;
          } break;
        }
        return m;
      }

      // A polygon hull's face f's outward normal.
      inline vec3 polygon_normal( const polygon_hull &h, uint32 f ) {
        return vec3( h.nx[f], h.ny[f], h.nz[f] );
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

      // -1, 0 or 1: whether x lies beyond a distance either way, whose square is given.
      inline int side_beyond( fp64 x, fp64 distance_sqr ) {
        if( !( x * x > distance_sqr ) ) {
          return 0;
        }
        return x > 0 ? 1 : -1;
      }

      // The start table's entry for d: each component as -1, 0 or 1 by whether it lies beyond
      // sin( 22.5 degrees ) of |d| either way, compared squared. A non-zero d always has a
      // component beyond it, so the middle entry (13) is used only for d = 0.
      inline uint32 hull_start_cell( const vec3 &d ) {
        const fp64 t2 = 0.1464466094067262 * ( d.x * d.x + d.y * d.y + d.z * d.z ); // sin^2 22.5
        const int  x  = side_beyond( d.x, t2 );
        const int  y  = side_beyond( d.y, t2 );
        const int  z  = side_beyond( d.z, t2 );
        return uint32( 9 * ( x + 1 ) + 3 * ( y + 1 ) + z + 1 );
      }

      // Hill climbing from vertex v along the edges: move to the neighbour furthest along d
      // while one is further than the current vertex. On a convex hull a vertex no neighbour
      // beats is a furthest vertex. Rounding bends a quad face (by up to about 6e-8 in fp32), and
      // then the climb can stop at a corner whose neighbours are all lower while the corner across
      // the quad, to which it has no edge, is higher, and miss the whole rise past it. So where it
      // stops it also reads the corners across its faces (vertex_across), and climbs on from a
      // higher one (explorations/hull_split, "Why the split float hull still falls short").
      inline uint32 hull_climb( const hull_data &h, uint32 v, const vec3 &d ) {
        fp64 best = hull_dot( h, v, d );
        for( ;; ) {
          uint32 to = v;
          // clang and MSVC compile the update as a conditional move and a running maximum. In
          // contact queries, where each support waits on the last, that beats a branch on curved
          // hulls by 5 to 15 percent; a branch only won where the same directions repeat
          // (explorations/hull_climb, 2026-12-19).
          for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
            const uint32 u = h.vertex_neighbours[k];
            const fp64   x = hull_dot( h, u, d );
            if( x > best ) {
              best = x;
              to   = u;
            }
          }
          if( to == v && h.vertex_across != nullptr ) {
            for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
              const uint32 c = h.vertex_across[k];
              const fp64   x = hull_dot( h, c, d );
              if( x > best ) {
                best = x;
                to   = c;
              }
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

      // The corners across the faces (hull_data's vertex_across) of a solid whose faces are not all
      // triangles, in out; null for a hull of triangles (a closed one has 2 V - 4 faces), which
      // has none to read. One entry per neighbour slot.
      inline const uint32 *hull_form_across(
        const uint32 *first, const uint32 *neighbours, uint32 vertex_count, uint32 face_count,
        mem::arena_ref out
      ) {
        if( vertex_count < 4 || face_count == 2 * vertex_count - 4 ) {
          return nullptr;
        }
        uint32 *across = out.push_array<uint32>( first[vertex_count] );
        for( uint32 v = 0; v < vertex_count; ++v ) {
          for( uint32 k = first[v]; k < first[v + 1]; ++k ) {
            const uint32 w = neighbours[k], b = first[w], e = first[w + 1];
            across[k] = v;
            for( uint32 j = b; j < e; ++j ) {
              if( neighbours[j] == v ) {
                across[k] = neighbours[j + 1 < e ? j + 1 : b];
                break;
              }
            }
          }
        }
        return across;
      }

      // Vertex v's neighbour before u (in turn round v): with v -> u a face's edge, that face's
      // corner before v.
      inline uint32 hull_before( const hull_data &h, uint32 v, uint32 u ) {
        const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
        for( uint32 k = b; k < e; ++k ) {
          if( h.vertex_neighbours[k] == u ) {
            return h.vertex_neighbours[k > b ? k - 1 : e - 1];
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


      // No face, vertex or point: the end of a list, nothing found.
      constexpr uint32 qh_none = 0xFFFFFFFFu;

      // The half-edges of a hull given as face lists, for the face merge and the mass properties:
      // twin[k] is the corner whose edge runs the other way from corner k's (corner k's edge runs
      // from corners[k] to the next corner of its face), qh_none if there is none. In scratch.
      inline uint32 *hull_corner_twins(
        const uint32 *face_first, const uint32 *corners, uint32 faces, uint32 vertices,
        mem::arena_ref scratch
      ) {
        const uint32 nv    = vertices;
        const uint32 total = face_first[faces];
        uint32      *after = scratch.push_array<uint32>( total ); // each corner's next in its face
        for( uint32 f = 0; f < faces; ++f ) {
          const uint32 b = face_first[f], e = face_first[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            after[k] = corners[k + 1 < e ? k + 1 : b];
          }
        }
        // Each vertex's corners (its outgoing edges), bucketed by vertex.
        const algo::key_groups by_vertex =
          algo::group_by_key( { corners, total }, nv, scratch );
        const uint32 *first = by_vertex.first.data, *from = by_vertex.index.data;
        // Corner k's edge u -> v: its twin is v's corner whose edge goes to u.
        uint32 *twin = scratch.push_array<uint32>( total );
        for( uint32 k = 0; k < total; ++k ) {
          const uint32 u = corners[k], v = after[k];
          twin[k] = qh_none;
          for( uint32 j = first[v]; j < first[v + 1]; ++j ) {
            if( after[from[j]] == u ) {
              twin[k] = from[j];
              break;
            }
          }
        }
        return twin;
      }

      // ---- Mass properties -----------------------------------------------------------------

      // A body's volume, first moment and second moments about its frame's origin: the integrals
      // of 1, p and p p^T over it. Parts add; mass_of turns the sum into mass_properties.
      struct body_moments {
        fp64 volume;
        vec3 first;
        fp64 xx, yy, zz, xy, yz, zx;
      };

      inline body_moments no_moments() { return body_moments{ 0, vec3( 0, 0, 0 ), 0, 0, 0, 0, 0, 0 }; }

      inline void add_moments( body_moments &to, const body_moments &m ) {
        to.volume += m.volume;
        to.first  = to.first + m.first;
        to.xx += m.xx;
        to.yy += m.yy;
        to.zz += m.zz;
        to.xy += m.xy;
        to.yz += m.yz;
        to.zx += m.zx;
      }

      // Adds w ( a b^T + b a^T ) / 2 to the second moments: w a a^T when a and b are the same.
      inline void add_outer( body_moments &m, const vec3 &a, const vec3 &b, fp64 w ) {
        m.xx += w * a.x * b.x;
        m.yy += w * a.y * b.y;
        m.zz += w * a.z * b.z;
        m.xy += w * ( a.x * b.y + a.y * b.x ) / 2;
        m.yz += w * ( a.y * b.z + a.z * b.y ) / 2;
        m.zx += w * ( a.z * b.x + a.x * b.z ) / 2;
      }

      // Adds w times m's second moments.
      inline void add_second( body_moments &to, const body_moments &m, fp64 w ) {
        to.xx += w * m.xx;
        to.yy += w * m.yy;
        to.zz += w * m.zz;
        to.xy += w * m.xy;
        to.yz += w * m.yz;
        to.zx += w * m.zx;
      }

      // The centre of mass, and the inertia tensor about it per unit density: the second moments
      // moved to the centre (S - V c c^T), then trace( S ) I - S. No volume: everything 0.
      inline mass_properties mass_of( const body_moments &m ) {
        if( m.volume <= 0 ) {
          return mass_properties{ 0, vec3( 0, 0, 0 ), mat3( 0.0 ) };
        }
        const vec3 c  = m.first / m.volume;
        const fp64 xx = m.xx - m.volume * c.x * c.x, yy = m.yy - m.volume * c.y * c.y;
        const fp64 zz = m.zz - m.volume * c.z * c.z, xy = m.xy - m.volume * c.x * c.y;
        const fp64 yz = m.yz - m.volume * c.y * c.z, zx = m.zx - m.volume * c.z * c.x;
        return mass_properties{
          m.volume, c, mat3( yy + zz, -xy, -zx, -xy, xx + zz, -yz, -zx, -yz, xx + yy )
        };
      }

      inline second_moments second_of( const body_moments &m ) {
        return second_moments{ m.xx, m.yy, m.zz, m.xy, m.yz, m.zx };
      }

      // Second moments about the origin taken about s instead; `m` has their volume and first
      // moment about the origin.
      inline second_moments second_about(
        const second_moments &a, const body_moments &m, const vec3 &s
      ) {
        body_moments r = { 0, vec3( 0, 0, 0 ), a.xx, a.yy, a.zz, a.xy, a.yz, a.zx };
        add_outer( r, m.first * 2 - s * m.volume, s, -1 );
        return second_of( r );
      }

      // What a hull keeps for its mass; all 0 for another shape.
      struct hull_solid {
        fp64           volume, area;
        second_moments solid, surface;
      };

      inline hull_solid hull_solid_of( const shape_core &core ) {
        const shape_params &p = core.params;
        switch( core.type ) {
          case shape_hull: {
            const hull_data &h = *p.hull.data;
            return hull_solid{ h.volume, h.area, h.solid, h.surface };
          } break;
          case shape_polygon_hull: {
            const polygon_hull &h = *p.polygon_hull.data;
            return hull_solid{ h.volume, h.area, h.solid, h.surface };
          } break;
          case shape_hullf: {
            const hull_dataf &h = *p.hullf.data;
            return hull_solid{ h.volume, h.area, h.solid, h.surface };
          } break;
          case shape_polygon_hullf: {
            const polygon_hullf &h = *p.polygon_hullf.data;
            return hull_solid{ h.volume, h.area, h.solid, h.surface };
          } break;
          default: {
            return hull_solid{ 0, 0, { 0, 0, 0, 0, 0, 0 }, { 0, 0, 0, 0, 0, 0 } };
          } break;
        }
      }

      // A solid hull's mass when rounded by r to `volume`. The layer that r adds is a prism on each
      // face, and round the edges and corners what is left of the volume.
      //
      // The prisms' second moments are r times the surface's, then r^2 times the sum of
      // integral( p ) n^T over the faces, which by the divergence theorem is the volume times I,
      // and then r^3 / 3 times the sum of area n n^T. Its trace is the area, here spread alike
      // over the axes. All but that last spread is exact.
      //
      // Edges and corners lie further out than the faces, and their part as well, by about r. How
      // far isn't kept: 1.5 times the surface's mean square, and 1 + r over its root, fitted best
      // of what was tried on 2,000 random hulls with radii of 1 to 40% of their reach.
      inline mass_properties hull_mass_estimate( const hull_solid &h, fp64 r, fp64 volume ) {
        const second_moments &a = h.solid, &b = h.surface;
        fp64                  layer = 0, alike = 0; // times the surface's, and times I
        if( r > 0 ) {
          const fp64 rest = volume - h.volume - h.area * r;
          const fp64 out  = std::sqrt( ( b.xx + b.yy + b.zz ) / h.area );
          layer           = r + rest / h.area * 1.5 * ( 1 + r / out );
          alike           = ( h.volume + h.area * r / 9 ) * r * r;
        }
        body_moments m;
        m.volume = volume;
        m.first  = vec3( 0, 0, 0 );
        m.xx     = a.xx + b.xx * layer + alike;
        m.yy     = a.yy + b.yy * layer + alike;
        m.zz     = a.zz + b.zz * layer + alike;
        m.xy     = a.xy + b.xy * layer;
        m.yz     = a.yz + b.yz * layer;
        m.zx     = a.zx + b.zx * layer;
        return mass_of( m );
      }

      // The integral of cos^p over [t0, t1], by the reduction cos^p = cos^(p-1) sin / p +
      // (p-1)/p cos^(p-2).
      inline fp64 cos_power_integral( int p, fp64 t0, fp64 t1 ) {
        if( p == 0 ) {
          return t1 - t0;
        }
        if( p == 1 ) {
          return std::sin( t1 ) - std::sin( t0 );
        }
        const fp64 c0 = std::cos( t0 ), c1 = std::cos( t1 );
        fp64       e0 = 1, e1 = 1; // cos^(p-1) at the ends
        for( int i = 0; i < p - 1; ++i ) {
          e0 *= c0;
          e1 *= c1;
        }
        return ( e1 * std::sin( t1 ) - e0 * std::sin( t0 ) ) / p +
               fp64( p - 1 ) / p * cos_power_integral( p - 2, t0, t1 );
      }

      // The integral of cos^p sin^q over [t0, t1], for q up to 2.
      inline fp64 cos_sin_integral( int p, int q, fp64 t0, fp64 t1 ) {
        switch( q ) {
          case 0: {
            return cos_power_integral( p, t0, t1 );
          } break;
          case 1: {
            fp64 e0 = 1, e1 = 1;
            for( int i = 0; i < p + 1; ++i ) {
              e0 *= std::cos( t0 );
              e1 *= std::cos( t1 );
            }
            return ( e0 - e1 ) / ( p + 1 );
          } break;
          default: {
            return cos_power_integral( p, t0, t1 ) - cos_power_integral( p + 2, t0, t1 );
          } break;
        }
      }

      // A half cross-section's integrals of rho^k y^m dA for (k, m) = (1, 0), (1, 1), (1, 2),
      // (3, 0), which a solid of revolution about y needs. By Green's theorem each is the
      // boundary integral of rho^(k+1) y^m / (k + 1) dy, counter-clockwise; on the axis rho = 0
      // it vanishes, so only the outer boundary counts.
      struct section_integrals {
        fp64 r1, r1y, r1yy, r3;
      };

      // A straight piece from a to b ( rho, y ): the integrand is a polynomial of degree 4 at
      // most along it, so 3-point Gauss-Legendre is exact.
      inline void add_section_segment( section_integrals &s, const vec2 &a, const vec2 &b ) {
        const fp64 t[3] = { -0.7745966692414834, 0, 0.7745966692414834 };
        const fp64 w[3] = { 5.0 / 9, 8.0 / 9, 5.0 / 9 };
        const fp64 dy   = ( b.y - a.y ) / 2;
        for( int i = 0; i < 3; ++i ) {
          const fp64 u  = ( t[i] + 1 ) / 2;
          const fp64 r  = a.x + ( b.x - a.x ) * u, y = a.y + ( b.y - a.y ) * u;
          const fp64 r2 = r * r * w[i] * dy;
          s.r1 += r2 / 2;
          s.r1y += r2 * y / 2;
          s.r1yy += r2 * y * y / 2;
          s.r3 += r2 * r * r / 4;
        }
      }

      // An arc of radius r about c, from angle t0 to t1 counter-clockwise: rho = c.x + r cos,
      // y = c.y + r sin, dy = r cos dt. Each integrand expands into terms cos^p sin^q,
      // integrated exactly.
      inline void add_section_arc( section_integrals &s, const vec2 &c, fp64 r, fp64 t0, fp64 t1 ) {
        if( r <= 0 || t1 <= t0 ) {
          return;
        }
        const fp64 binom[5][5] = {
          { 1, 0, 0, 0, 0 }, { 1, 1, 0, 0, 0 }, { 1, 2, 1, 0, 0 }, { 1, 3, 3, 1, 0 }, { 1, 4, 6, 4, 1 }
        };
        // the integral of rho^n y^m dy over the arc
        fp64 term[5][3] = {};
        const int ns[4] = { 2, 2, 2, 4 }, ms[4] = { 0, 1, 2, 0 };
        for( int e = 0; e < 4; ++e ) {
          const int n = ns[e], m = ms[e];
          fp64      sum = 0;
          for( int i = 0; i <= n; ++i ) {
            for( int j = 0; j <= m; ++j ) {
              const fp64 coef = binom[n][i] * binom[m][j] * std::pow( c.x, n - i ) *
                                std::pow( c.y, m - j ) * std::pow( r, i + j + 1 );
              sum += coef * cos_sin_integral( i + 1, j, t0, t1 );
            }
          }
          term[n][m] = sum;
        }
        s.r1 += term[2][0] / 2;
        s.r1y += term[2][1] / 2;
        s.r1yy += term[2][2] / 2;
        s.r3 += term[4][0] / 4;
      }

      // The solid of revolution about y of a half cross-section: a convex polygon in the
      // ( rho, y ) half plane from its lowest point on the axis, out through points with
      // rho >= 0, to its highest point on the axis, counter-clockwise (`count` points, the first
      // and last on the axis; one point for a point, two on the axis for a segment), rounded by
      // r. The rounded section's outer boundary is each edge moved out by r along its normal,
      // with an arc at each corner between the two edges' normals; at the first and last corner
      // the arc runs to straight down and straight up, as the mirrored section's would.
      inline body_moments revolved_moments( const vec2 *pts, int count, fp64 r ) {
        section_integrals s  = { 0, 0, 0, 0 };
        fp64              in = -pi / 2; // the normal's angle coming into the current corner
        for( int i = 0; i < count; ++i ) {
          fp64 out = pi / 2; // the next edge's outward normal angle, or straight up at the end
          vec2 n( 0, 0 );
          if( i + 1 < count ) {
            const vec2 d = pts[i + 1] - pts[i];
            out          = std::atan2( -d.x, d.y ); // the outward normal ( d.y, -d.x )
            n            = vec2( std::cos( out ), std::sin( out ) );
          }
          fp64 t1 = out;
          while( t1 < in ) {
            t1 += 2 * pi;
          }
          add_section_arc( s, pts[i], r, in, t1 );
          if( i + 1 < count ) {
            add_section_segment( s, pts[i] + n * r, pts[i + 1] + n * r );
          }
          in = out;
        }
        body_moments m = no_moments();
        m.volume       = 2 * pi * s.r1;
        m.first        = vec3( 0, 2 * pi * s.r1y, 0 );
        m.xx           = pi * s.r3;
        m.zz           = pi * s.r3;
        m.yy           = 2 * pi * s.r1yy;
        return m;
      }

      // The moments of an axis-aligned box [lo, hi].
      inline body_moments box_region_moments( const vec3 &lo, const vec3 &hi ) {
        body_moments m = no_moments();
        const fp64   dx = hi.x - lo.x, dy = hi.y - lo.y, dz = hi.z - lo.z;
        if( dx <= 0 || dy <= 0 || dz <= 0 ) {
          return m;
        }
        m.volume = dx * dy * dz;
        m.first  = vec3( ( hi.x + lo.x ) / 2, ( hi.y + lo.y ) / 2, ( hi.z + lo.z ) / 2 ) * m.volume;
        m.xx     = ( hi.x * hi.x * hi.x - lo.x * lo.x * lo.x ) / 3 * dy * dz;
        m.yy     = ( hi.y * hi.y * hi.y - lo.y * lo.y * lo.y ) / 3 * dx * dz;
        m.zz     = ( hi.z * hi.z * hi.z - lo.z * lo.z * lo.z ) / 3 * dx * dy;
        m.xy     = m.first.x * m.first.y / m.volume;
        m.yz     = m.first.y * m.first.z / m.volume;
        m.zx     = m.first.z * m.first.x / m.volume;
        return m;
      }

      // A box of half sizes h rounded by r, centred: the core and a slab on each face as seven
      // boxes, a quarter cylinder on each edge and an eighth of a ball at each corner. By
      // symmetry the centre is 0 and only the diagonal moments remain. A rectangle is the box
      // with h.y = 0.
      inline body_moments rounded_box_moments( const vec3 &h, fp64 r ) {
        body_moments m  = box_region_moments( -h, h );
        for( int a = 0; a < 3; ++a ) {
          vec3 lo = -h, hi = h;
          vec3 lo2 = -h, hi2 = h;
          switch( a ) {
            case 0: {
              lo.x = h.x, hi.x = h.x + r, lo2.x = -h.x - r, hi2.x = -h.x;
            } break;
            case 1: {
              lo.y = h.y, hi.y = h.y + r, lo2.y = -h.y - r, hi2.y = -h.y;
            } break;
            default: {
              lo.z = h.z, hi.z = h.z + r, lo2.z = -h.z - r, hi2.z = -h.z;
            } break;
          }
          add_moments( m, box_region_moments( lo, hi ) );
          add_moments( m, box_region_moments( lo2, hi2 ) );
        }
        if( r <= 0 ) {
          return m;
        }
        // A quarter disc of radius r at a corner (u, v >= 0): area A, the integral of u (and of
        // v) r^3 / 3, of u^2 (and v^2) pi r^4 / 16. Four edges along each axis, at ( +-a, +-b ),
        // each of length 2 c: the integral of x^2 over them is 4 * 2c * ( a^2 A + 2 a r^3/3 +
        // pi r^4 / 16 ), and along the edge 4 * A * 2 c^3 / 3.
        const fp64 qa = pi * r * r / 4, qu = r * r * r / 3, quu = pi * r * r * r * r / 16;
        const fp64 hs[3] = { h.x, h.y, h.z };
        fp64       sq[3] = { 0, 0, 0 };
        for( int e = 0; e < 3; ++e ) { // edges along axis e
          const int  i = ( e + 1 ) % 3, j = ( e + 2 ) % 3;
          const fp64 len = 2 * hs[e];
          m.volume += 4 * len * qa;
          sq[i] += 4 * len * ( hs[i] * hs[i] * qa + 2 * hs[i] * qu + quu );
          sq[j] += 4 * len * ( hs[j] * hs[j] * qa + 2 * hs[j] * qu + quu );
          sq[e] += 4 * qa * 2 * hs[e] * hs[e] * hs[e] / 3;
        }
        // An eighth of a ball at each of the 8 corners: volume pi r^3 / 6, the integral of u
        // pi r^4 / 16, of u^2 pi r^5 / 30.
        const fp64 ev = pi * r * r * r / 6, eu = pi * r * r * r * r / 16, euu = pi * r * r * r * r * r / 30;
        m.volume += 8 * ev;
        for( int a = 0; a < 3; ++a ) {
          sq[a] += 8 * ( hs[a] * hs[a] * ev + 2 * hs[a] * eu + euu );
        }
        m.xx += sq[0];
        m.yy += sq[1];
        m.zz += sq[2];
        return m;
      }

      // An ellipsoid's moments, unrounded: the integral of x^2 is V a^2 / 5.
      inline body_moments ellipsoid_moments( fp64 a, fp64 b, fp64 c ) {
        body_moments m  = no_moments();
        m.volume        = 4 * pi / 3 * a * b * c;
        m.xx            = m.volume * a * a / 5;
        m.yy            = m.volume * b * b / 5;
        m.zz            = m.volume * c * c / 5;
        return m;
      }

      // The n nodes and weights of Gauss-Legendre quadrature on [0, 1], n even: the roots of the
      // Legendre polynomial P_n in (0, 1), found by Newton's method from Tricomi's estimate, and
      // their mirrors. All roots step together, each step running the recurrence for P_n across
      // them at once, so the work pipelines instead of waiting on one root's chain of divisions.
      // Steps stop once none moves more than 1e-15 (the last step's size is rounding noise near
      // 1e-16). x and w hold n values; p0 and p1 n / 2 of scratch.
      inline void gauss_legendre( uint32 n, fp64 *x, fp64 *w, fp64 *p0, fp64 *p1 ) {
        const uint32 m  = n / 2;
        fp64        *z  = x, *dp = w; // the roots and P_n' at them, spread to x and w at the end
        for( uint32 i = 0; i < m; ++i ) {
          z[i] = std::cos( pi * ( fp64( i ) + 0.75 ) / ( fp64( n ) + 0.5 ) );
        }
        for( int it = 0; it < 20; ++it ) {
          for( uint32 i = 0; i < m; ++i ) {
            p0[i] = 1;
            p1[i] = z[i];
          }
          for( uint32 k = 2; k <= n; ++k ) {
            const fp64 ka = fp64( 2 * k - 1 ) / fp64( k ), kb = fp64( k - 1 ) / fp64( k );
            for( uint32 i = 0; i < m; ++i ) {
              const fp64 p2 = ka * z[i] * p1[i] - kb * p0[i];
              p0[i]         = p1[i];
              p1[i]         = p2;
            }
          }
          fp64 moved = 0;
          for( uint32 i = 0; i < m; ++i ) {
            dp[i]        = fp64( n ) * ( z[i] * p1[i] - p0[i] ) / ( z[i] * z[i] - 1 );
            const fp64 d = p1[i] / dp[i];
            z[i] -= d;
            moved = std::fmax( moved, std::fabs( d ) );
          }
          if( moved <= 1e-15 ) {
            break;
          }
        }
        // from the top down, so the mirrors written at the top don't overwrite roots still
        // to be read: root i goes to x[i] and x[n - 1 - i], i < m
        for( uint32 j = m; j-- > 0; ) {
          const fp64 zi = z[j], wt = 1 / ( ( 1 - zi * zi ) * dp[j] * dp[j] ); // halved for [0, 1]
          x[j]          = ( 1 - zi ) / 2;
          x[n - 1 - j]  = ( 1 + zi ) / 2;
          w[j]          = wt;
          w[n - 1 - j]  = wt;
        }
      }

      // Whether each of a's volume and diagonal moments is within 1e-10 of b's, relatively. The
      // quadrature converges geometrically, so when doubling the points changes the result by
      // less than that, the doubled result's own error is far smaller.
      inline bool moments_agree( const body_moments &a, const body_moments &b ) {
        const fp64 av[4] = { a.volume, a.xx, a.yy, a.zz }, bv[4] = { b.volume, b.xx, b.yy, b.zz };
        for( int i = 0; i < 4; ++i ) {
          if( std::fabs( av[i] - bv[i] ) > 1e-10 * std::fabs( bv[i] ) ) {
            return false;
          }
        }
        return true;
      }

      // The shell an ellipsoid of radii a, b, c gains when rounded by r, by n-point Gauss-Legendre
      // in both angles of one octant (x, w for n). The ellipsoid's surface point at angles
      // ( t, f ) is ( a sin t cos f, b cos t, c sin t sin f ); its outward normal is along
      // g = ( sin t cos f / a, cos t / b, sin t sin f / c ), its support value 1 / |g|, and its
      // area element a b c sin t |g| dt df. Moved out by s along the normal, the area grows by
      // 1 + K S s + K s^2, with K = h^4 / ( a b c )^2 the Gaussian curvature and S the sum of the
      // principal radii, ( a^2 + b^2 + c^2 ) / h - |A n|^2 / h^3 for A = diag( a^2, b^2, c^2 );
      // the integral over s from 0 to r is a polynomial, done exactly. By symmetry the centre is
      // 0 and only the diagonal moments remain.
      inline body_moments ellipsoid_shell_moments(
        fp64 a, fp64 b, fp64 c, fp64 r, uint32 n, const fp64 *x, const fp64 *w, fp64 *sn, fp64 *cs
      ) {
        const fp64 q     = pi / 2;
        const fp64 abc   = a * b * c;
        const fp64 a2    = a * a, b2 = b * b, c2 = c * c;
        const fp64 in[5] = { r, r * r / 2, r * r * r / 3, r * r * r * r / 4, r * r * r * r * r / 5 };
        fp64       vol = 0, sq[3] = { 0, 0, 0 };
        for( uint32 i = 0; i < n; ++i ) {
          sn[i] = std::sin( q * x[i] );
          cs[i] = std::cos( q * x[i] );
        }
        for( uint32 i = 0; i < n; ++i ) {
          const fp64 st = sn[i], ct = cs[i];
          for( uint32 j = 0; j < n; ++j ) {
            const fp64 sf = sn[j], cf = cs[j];
            const fp64 p[3] = { a * st * cf, b * ct, c * st * sf };
            const fp64 g[3] = { st * cf / a, ct / b, st * sf / c };
            const fp64 gl   = std::sqrt( g[0] * g[0] + g[1] * g[1] + g[2] * g[2] );
            const fp64 nn[3] = { g[0] / gl, g[1] / gl, g[2] / gl };
            const fp64 h     = 1 / gl;
            const fp64 an    = a2 * a2 * nn[0] * nn[0] + b2 * b2 * nn[1] * nn[1] + c2 * c2 * nn[2] * nn[2];
            const fp64 sum   = ( a2 + b2 + c2 ) / h - an / ( h * h * h );
            const fp64 k     = h * h * h * h / ( abc * abc );
            const fp64 e0 = 1, e1 = k * sum, e2 = k; // the area's growth, in powers of s
            const fp64 da    = abc * st * gl * w[i] * w[j] * q * q;
            vol += da * ( e0 * in[0] + e1 * in[1] + e2 * in[2] );
            for( int d = 0; d < 3; ++d ) { // ( p + s n )^2 in powers of s, times the growth
              const fp64 f0 = p[d] * p[d], f1 = 2 * p[d] * nn[d], f2 = nn[d] * nn[d];
              sq[d] += da * ( e0 * f0 * in[0] + ( e0 * f1 + e1 * f0 ) * in[1] +
                              ( e0 * f2 + e1 * f1 + e2 * f0 ) * in[2] +
                              ( e1 * f2 + e2 * f1 ) * in[3] + e2 * f2 * in[4] );
            }
          }
        }
        body_moments m = no_moments();
        m.volume       = 8 * vol;
        m.xx           = 8 * sq[0];
        m.yy           = 8 * sq[1];
        m.zz           = 8 * sq[2];
        return m;
      }

      // The tube an ellipse of radii a (along x) and c (along z) gains round its rim when rounded
      // by r, by n-point Gauss-Legendre over one quadrant of the rim (x, w for n). At the rim's
      // point p = ( a cos f, c sin f ), with outward normal m in the plane, the tube's cross-section
      // is the half disc of points p + u m + y e_y, u >= 0, u^2 + y^2 <= r^2; its volume element is
      // ( |p'| + u a' ) df du dy, with a' = a c / |p'|^2 the normal's turn rate. Over the half disc
      // the integrals of 1, u, u^2 and u^3 are pi r^2 / 2, 2 r^3 / 3, pi r^4 / 8 and 4 r^5 / 15, of
      // y^2 and u y^2 pi r^4 / 8 and 2 r^5 / 15. The slab of thickness 2 r over the ellipse is
      // not included.
      inline body_moments ellipse_tube_moments(
        fp64 a, fp64 c, fp64 r, uint32 n, const fp64 *x, const fp64 *w
      ) {
        const fp64 q  = pi / 2;
        const fp64 k0 = pi * r * r / 2, k1 = 2 * r * r * r / 3, k2 = pi * r * r * r * r / 8;
        const fp64 k3 = 4 * r * r * r * r * r / 15, y2 = pi * r * r * r * r / 8;
        const fp64 uy2 = 2 * r * r * r * r * r / 15;
        fp64       vol = 0, xx = 0, yy = 0, zz = 0;
        for( uint32 i = 0; i < n; ++i ) {
          const fp64 f = q * x[i], sf = std::sin( f ), cf = std::cos( f );
          const fp64 px = a * cf, pz = c * sf;
          const fp64 ds = std::sqrt( a * a * sf * sf + c * c * cf * cf );
          const fp64 mx = c * cf / ds, mz = a * sf / ds;
          const fp64 dt = a * c / ( ds * ds );
          const fp64 wt = w[i] * q;
          vol += wt * ( ds * k0 + dt * k1 );
          xx += wt * ( px * px * ( ds * k0 + dt * k1 ) + 2 * px * mx * ( ds * k1 + dt * k2 ) +
                       mx * mx * ( ds * k2 + dt * k3 ) );
          zz += wt * ( pz * pz * ( ds * k0 + dt * k1 ) + 2 * pz * mz * ( ds * k1 + dt * k2 ) +
                       mz * mz * ( ds * k2 + dt * k3 ) );
          yy += wt * ( ds * y2 + dt * uy2 );
        }
        body_moments m = no_moments();
        m.volume       = 4 * vol;
        m.xx           = 4 * xx;
        m.yy           = 4 * yy;
        m.zz           = 4 * zz;
        return m;
      }

      // The most Gauss-Legendre points the rounded ellipse and ellipsoid double up to.
      constexpr uint32 rounded_ellipse_nodes_most = 512;

      // The rounded ellipsoid's or ellipse's added layer (shell or tube), its point count doubled
      // from 16 until two counts agree to 1e-10 (moments_agree) or the count reaches
      // rounded_ellipse_nodes_most. A third radius b < 0 means the ellipse. Nodes in scratch,
      // given back after.
      inline body_moments rounded_ellipse_layer(
        fp64 a, fp64 b, fp64 c, fp64 r, mem::arena_ref scratch
      ) {
        const usize  mark = scratch.pos();
        fp64        *x    = scratch.push_array<fp64>( rounded_ellipse_nodes_most );
        fp64        *w    = scratch.push_array<fp64>( rounded_ellipse_nodes_most );
        fp64        *sn   = scratch.push_array<fp64>( rounded_ellipse_nodes_most );
        fp64        *cs   = scratch.push_array<fp64>( rounded_ellipse_nodes_most );
        fp64        *p0   = scratch.push_array<fp64>( rounded_ellipse_nodes_most / 2 );
        fp64        *p1   = scratch.push_array<fp64>( rounded_ellipse_nodes_most / 2 );
        body_moments last = no_moments();
        for( uint32 n = 16; n <= rounded_ellipse_nodes_most; n *= 2 ) {
          gauss_legendre( n, x, w, p0, p1 );
          const body_moments m =
            b < 0 ? ellipse_tube_moments( a, c, r, n, x, w ) : ellipsoid_shell_moments( a, b, c, r, n, x, w, sn, cs );
          const bool done = n > 16 && moments_agree( m, last );
          last            = m;
          if( done ) {
            break;
          }
        }
        scratch.pop( scratch.pos() - mark );
        return last;
      }

      // An ellipsoid rounded by r: the ellipsoid and its shell.
      inline body_moments rounded_ellipsoid_moments(
        fp64 a, fp64 b, fp64 c, fp64 r, mem::arena_ref scratch
      ) {
        body_moments m = ellipsoid_moments( a, b, c );
        if( r > 0 ) {
          add_moments( m, rounded_ellipse_layer( a, b, c, r, scratch ) );
        }
        return m;
      }

      // An ellipse of radii a (along x) and c (along z) rounded by r: the slab of thickness 2 r
      // over it (the integral of x^2 over the ellipse is pi a^3 c / 4) and the tube round its rim.
      inline body_moments rounded_ellipse_moments( fp64 a, fp64 c, fp64 r, mem::arena_ref scratch ) {
        body_moments m  = no_moments();
        if( r <= 0 ) {
          return m;
        }
        const fp64 area = pi * a * c;
        m.volume        = area * 2 * r;
        m.xx            = 2 * r * pi * a * a * a * c / 4;
        m.yy            = area * 2 * r * r * r / 3;
        m.zz            = 2 * r * pi * a * c * c * c / 4;
        add_moments( m, rounded_ellipse_layer( a, -1, c, r, scratch ) );
        return m;
      }

      // A hull's moments, rounded by r, and its exact mean width, from its faces as lists in fp64:
      // face f's corners are corners[face_first[f] .. face_first[f + 1]), counter-clockwise round
      // its outward normal ( nx[f], ny[f], nz[f] ). The rounded hull is split into parts that
      // don't overlap, each in closed form:
      //
      //   the core, a fan of tetrahedra from the origin (a solid's centre of mass, inside it);
      //   a prism of height r on each face;
      //   a wedge of a cylinder of radius r on each edge, its angle the angle between the two
      //   faces' normals (pi on a flat hull's rim, a whole turn round a segment);
      //   a sector of a ball of radius r at each corner, over its normal cone.
      //
      // A corner's cone has the solid angle 2 pi less its faces' angles at it (4 pi for a point),
      // and its integral of u is half the sum over its edges of the edge's angle times the unit
      // vector along the edge towards the corner. The cones cover the sphere once, so their
      // integrals of u u^T add up to 4 pi / 3 I, the r^5 term. Each edge is two corners, one in each
      // face (hull_corner_twins), counted at the lower one; a split face's pieces meet at an angle
      // of 0. The mean width is the edges' lengths times their angles, summed, over 4 pi.
      // One edge's wedge from a to b, of length l, of angle phi from normal n towards c (unit, at
      // right angles to the edge and n), sn and cs its sine and cosine, for hull_moments, and its
      // share of the corners' cones: each end's integral of u gains phi / 2 times the unit vector
      // along the edge towards it. The second moments only with inertia.
      inline void hull_add_wedge(
        body_moments &m, fp64 *cone, uint32 ia, uint32 ib, const vec3 &a, const vec3 &b, fp64 l,
        const vec3 &n, const vec3 &c, fp64 phi, fp64 sn, fp64 cs, fp64 r, bool inertia
      ) {
        if( l <= 0 || phi <= 0 ) {
          return;
        }
        const vec3 e  = ( b - a ) / l;
        const fp64 w0 = r * r * phi / 2;
        const vec3 w1 = ( n * sn + c * ( 1 - cs ) ) * ( r * r * r / 3 );
        const vec3 a1 = a * l + e * ( l * l / 2 );
        m.volume += l * w0;
        m.first = m.first + a1 * w0 + w1 * l;
        if( inertia ) {
          add_outer( m, a, a, w0 * l );
          add_outer( m, a, e, w0 * l * l );
          add_outer( m, e, e, w0 * l * l * l / 3 );
          add_outer( m, a1, w1, 2 );
          const fp64 q = l * r * r * r * r / 4;
          add_outer( m, n, n, q * ( phi / 2 + sn * cs / 2 ) );
          add_outer( m, c, c, q * ( phi / 2 - sn * cs / 2 ) );
          add_outer( m, n, c, q * sn * sn );
        }
        cone[4 * ia + 1] -= phi / 2 * e.x, cone[4 * ia + 2] -= phi / 2 * e.y;
        cone[4 * ia + 3] -= phi / 2 * e.z;
        cone[4 * ib + 1] += phi / 2 * e.x, cone[4 * ib + 2] += phi / 2 * e.y;
        cone[4 * ib + 3] += phi / 2 * e.z;
      }

      struct hull_moments_res {
        body_moments moments;
        fp64         mean_width;
        body_moments solid, surface; // the core's alone; the surface's volume is its area
      };

      // The second moments of a ball round the origin, whose radius to the fifth is r5.
      inline void add_ball( body_moments &m, fp64 r5 ) {
        add_outer( m, vec3( 1, 0, 0 ), vec3( 1, 0, 0 ), 4 * pi / 15 * r5 );
        add_outer( m, vec3( 0, 1, 0 ), vec3( 0, 1, 0 ), 4 * pi / 15 * r5 );
        add_outer( m, vec3( 0, 0, 1 ), vec3( 0, 0, 1 ), 4 * pi / 15 * r5 );
      }

      // A triangle of area `size` (corners 3, pairs 12), or the tetrahedron from the origin to it
      // of volume `size` (4 and 20).
      STYX_FORCE_INLINE void add_simplex(
        body_moments &m, const vec3 &p0, const vec3 &p1, const vec3 &p2, fp64 size, fp64 corners,
        fp64 pairs, bool inertia
      ) {
        const vec3 s = p0 + p1 + p2;
        m.volume += size;
        m.first = m.first + s * ( size / corners );
        if( inertia ) {
          add_outer( m, p0, p0, size / pairs );
          add_outer( m, p1, p1, size / pairs );
          add_outer( m, p2, p2, size / pairs );
          add_outer( m, s, s, size / pairs );
        }
      }

      // What hull_moments goes through: the hull's arrays, each corner's twin and face.
      struct moment_hull {
        const fp64   *x, *y, *z;
        const uint32 *face_first;
        const uint32 *corners;
        const fp64   *nx, *ny, *nz;
        const uint32 *twin;
        const uint32 *face;

        vec3 vertex( uint32 v ) const { return vec3( x[v], y[v], z[v] ); }
        vec3 normal( uint32 f ) const { return vec3( nx[f], ny[f], nz[f] ); }
      };

      // And its sums: the body's moments, per vertex the cone that is left of the sphere round it
      // (its angle and its integral of u), and the edges' lengths times their angles.
      struct moment_sums {
        body_moments m;
        fp64        *cone;
        fp64         edges;
        fp64         r;
        bool         inertia;
      };

      // The prism of height r on a face, whose polygon has the moments `poly`.
      STYX_FORCE_INLINE void hull_add_prism(
        body_moments &m, const body_moments &poly, const vec3 &n, fp64 r, bool inertia
      ) {
        m.volume += r * poly.volume;
        m.first = m.first + poly.first * r + n * ( r * r / 2 * poly.volume );
        if( inertia ) {
          m.xx += r * poly.xx, m.yy += r * poly.yy, m.zz += r * poly.zz;
          m.xy += r * poly.xy, m.yz += r * poly.yz, m.zx += r * poly.zx;
          add_outer( m, poly.first, n, r * r );
          add_outer( m, n, n, r * r * r / 3 * poly.volume );
        }
      }

      // Takes face f's angles from its corners' cones, and adds the wedges on its edges, each in
      // the face that has the lower of its two corners.
      STYX_FORCE_INLINE void hull_add_edges( moment_sums &w, const moment_hull &h, uint32 f ) {
        const uint32 b = h.face_first[f], e = h.face_first[f + 1];
        const vec3   n = h.normal( f );
        for( uint32 k = b; k < e; ++k ) {
          const uint32 u = h.corners[k], v = h.corners[k + 1 < e ? k + 1 : b];
          const vec3   pu = h.vertex( u ), pv = h.vertex( v );
          const vec3   s1 = pv - pu, s0 = h.vertex( h.corners[k > b ? k - 1 : e - 1] ) - pu;
          w.cone[4 * u] -= styx::atan2( len( cross( s0, s1 ) ), dot( s0, s1 ) );
          if( h.twin[k] == qh_none || h.twin[k] < k ) {
            continue;
          }
          const vec3 ng = h.normal( h.face[h.twin[k]] );
          const fp64 l  = len( s1 );
          if( l <= 0 ) {
            continue;
          }
          const vec3 c = cross( s1 / l, n ); // out of face f across the edge
          // the normals have length 1, so their dot products are the angle's sine and cosine
          const fp64 sn = std::fabs( dot( ng, c ) ), cs = dot( ng, n );
          const fp64 phi = styx::atan2( sn, cs ); // 0 to pi
          w.edges += l * phi;
          hull_add_wedge( w.m, w.cone, u, v, pu, pv, l, n, c, phi, sn, cs, w.r, w.inertia );
        }
      }

      // A segment's whole cylinder, written as two half turns.
      inline void hull_add_cylinder( moment_sums &w, const vec3 &a, const vec3 &b ) {
        const vec3 e    = b - a;
        const vec3 side = std::fabs( e.x ) < std::fabs( e.y ) ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
        const vec3 n    = norm( cross( e, side ) );
        const vec3 c    = norm( cross( e, n ) );
        const fp64 l    = len( e );
        hull_add_wedge( w.m, w.cone, 0, 1, a, b, l, n, c, pi, 0, -1, w.r, w.inertia );
        hull_add_wedge( w.m, w.cone, 0, 1, a, b, l, -n, -c, pi, 0, -1, w.r, w.inertia );
      }

      // The corners' ball sectors.
      inline void hull_add_sectors( moment_sums &w, const moment_hull &h, uint32 vertices ) {
        const fp64 r3 = w.r * w.r * w.r, r4 = r3 * w.r, r5 = r4 * w.r;
        for( uint32 v = 0; v < vertices; ++v ) {
          const vec3 p     = h.vertex( v );
          const fp64 omega = w.cone[4 * v];
          const vec3 u( w.cone[4 * v + 1], w.cone[4 * v + 2], w.cone[4 * v + 3] );
          w.m.volume += omega * r3 / 3;
          w.m.first = w.m.first + p * ( omega * r3 / 3 ) + u * ( r4 / 4 );
          if( w.inertia ) {
            add_outer( w.m, p, p, omega * r3 / 3 );
            add_outer( w.m, p, u, r4 / 2 );
          }
        }
        if( w.inertia ) {
          add_ball( w.m, r5 );
        }
      }

      inline hull_moments_res hull_moments(
        const fp64 *x, const fp64 *y, const fp64 *z, uint32 vertices, const uint32 *face_first,
        const uint32 *corners, uint32 faces, const fp64 *nx, const fp64 *ny, const fp64 *nz,
        uint32 dimension, fp64 r, bool inertia, mem::arena_ref scratch
      ) {
        hull_moments_res res = { no_moments(), 0, no_moments(), no_moments() };
        if( vertices == 0 ) {
          return res;
        }
        moment_hull h = { x, y, z, face_first, corners, nx, ny, nz, nullptr, nullptr };
        if( dimension == 0 ) { // a ball round the point
          const vec3    p  = h.vertex( 0 );
          const fp64    r3 = r * r * r;
          body_moments &m  = res.moments;
          m.volume         = 4 * pi / 3 * r3;
          m.first          = p * m.volume;
          add_outer( m, p, p, m.volume );
          add_ball( m, r3 * r * r );
          return res;
        }
        const usize mark = scratch.pos();
        fp64       *cone = scratch.push_array_zeroed<fp64>( 4 * usize( vertices ) );
        for( uint32 v = 0; v < vertices; ++v ) {
          cone[4 * v] = 2 * pi;
        }
        moment_sums w = { no_moments(), cone, 0, r, inertia };
        if( dimension == 1 ) {
          hull_add_cylinder( w, h.vertex( 0 ), h.vertex( 1 ) );
          res.mean_width = len( h.vertex( 1 ) - h.vertex( 0 ) ) / 2;
        } else {
          uint32 *face = scratch.push_array<uint32>( face_first[faces] );
          for( uint32 f = 0; f < faces; ++f ) {
            for( uint32 k = face_first[f]; k < face_first[f + 1]; ++k ) {
              face[k] = f;
            }
          }
          h.twin = hull_corner_twins( face_first, corners, faces, vertices, scratch );
          h.face = face;
          for( uint32 f = 0; f < faces; ++f ) {
            const vec3   n = h.normal( f ), p0 = h.vertex( corners[face_first[f]] );
            body_moments poly = no_moments(); // the face's, by a fan of triangles
            for( uint32 k = face_first[f] + 1; k + 1 < face_first[f + 1]; ++k ) {
              const vec3 p1 = h.vertex( corners[k] ), p2 = h.vertex( corners[k + 1] );
              const fp64 area = dot( cross( p1 - p0, p2 - p0 ), n ) / 2;
              add_simplex( poly, p0, p1, p2, area, 3, 12, inertia );
              if( dimension == 3 ) { // the core's tetrahedron from the origin
                const fp64 volume = dot( p0, cross( p1, p2 ) ) / 6;
                add_simplex( res.solid, p0, p1, p2, volume, 4, 20, inertia );
              }
            }
            add_moments( res.surface, poly );
            hull_add_prism( w.m, poly, n, r, inertia );
            hull_add_edges( w, h, f );
          }
          res.mean_width = w.edges / ( 4 * pi );
        }
        add_moments( w.m, res.solid );
        hull_add_sectors( w, h, vertices );
        res.moments = w.m;
        scratch.pop( scratch.pos() - mark );
        return res;
      }

      uint32 hull_face( const hull_dataf &h, uint32 f, uint32 *ids ); // shape_helpersf.inl
      uint32 hull_face_corners( const hull_dataf &h );                // shape_helpersf.inl

      // A hull shape's moments, rounded by r, and its exact mean width: its faces as lists and
      // its vertices and normals in fp64, in scratch, given back after. Without inertia only the
      // volume and first moment, all a rounded copy needs.
      inline hull_moments_res hull_data_moments(
        const hull_data &h, fp64 r, bool inertia, mem::arena_ref scratch
      ) {
        const usize  mark    = scratch.pos();
        const uint32 nf      = h.face_count;
        uint32      *first   = scratch.push_array<uint32>( usize( nf ) + 1 );
        uint32      *corners = scratch.push_array<uint32>(
          h.dimension >= 2 ? usize( hull_face_corners( h ) ) + usize( h.vertex_count ) : 1
        );
        fp64 *n  = scratch.push_array<fp64>( 3 * usize( nf ) + 1 );
        first[0] = 0;
        for( uint32 f = 0; f < nf; ++f ) {
          first[f + 1]  = first[f] + hull_face( h, f, corners + first[f] );
          n[f]          = h.normals[f].x;
          n[nf + f]     = h.normals[f].y;
          n[2 * nf + f] = h.normals[f].z;
        }
        const hull_moments_res res = hull_moments(
          h.x, h.y, h.z, h.vertex_count, first, corners, nf, n, n + nf, n + 2 * nf, h.dimension, r,
          inertia, scratch
        );
        scratch.pop( scratch.pos() - mark );
        return res;
      }

      inline hull_moments_res hull_data_moments(
        const polygon_hull &h, fp64 r, bool inertia, mem::arena_ref scratch
      ) {
        return hull_moments(
          h.x, h.y, h.z, h.vertex_count, h.face_first, h.face_vertices, h.face_count, h.nx, h.ny,
          h.nz, h.dimension, r, inertia, scratch
        );
      }

      inline hull_moments_res hull_data_moments(
        const hull_dataf &h, fp64 r, bool inertia, mem::arena_ref scratch
      ) {
        const usize  mark    = scratch.pos();
        const uint32 nv      = h.vertex_count;
        const uint32 nf      = h.face_count;
        uint32      *first   = scratch.push_array<uint32>( usize( nf ) + 1 );
        uint32      *corners = scratch.push_array<uint32>(
          h.dimension >= 2 ? usize( hull_face_corners( h ) ) + usize( nv ) : 1
        );
        fp64 *v  = scratch.push_array<fp64>( 3 * usize( nv ) + 1 );
        fp64 *n  = scratch.push_array<fp64>( 3 * usize( nf ) + 1 );
        first[0] = 0;
        for( uint32 i = 0; i < nv; ++i ) {
          v[i]          = h.x[i];
          v[nv + i]     = h.y[i];
          v[2 * nv + i] = h.z[i];
        }
        for( uint32 f = 0; f < nf; ++f ) {
          first[f + 1]  = first[f] + hull_face( h, f, corners + first[f] );
          n[f]          = h.nx[f];
          n[nf + f]     = h.ny[f];
          n[2 * nf + f] = h.nz[f];
        }
        const hull_moments_res res = hull_moments(
          v, v + nv, v + 2 * nv, nv, first, corners, nf, n, n + nf, n + 2 * nf, h.dimension, r,
          inertia, scratch
        );
        scratch.pop( scratch.pos() - mark );
        return res;
      }

      inline hull_moments_res hull_data_moments(
        const polygon_hullf &h, fp64 r, bool inertia, mem::arena_ref scratch
      ) {
        const usize  mark = scratch.pos();
        const uint32 nv   = h.vertex_count;
        const uint32 nf   = h.face_count;
        fp64        *v    = scratch.push_array<fp64>( 3 * usize( nv ) + 1 );
        fp64        *n    = scratch.push_array<fp64>( 3 * usize( nf ) + 1 );
        for( uint32 i = 0; i < nv; ++i ) {
          v[i]          = h.x[i];
          v[nv + i]     = h.y[i];
          v[2 * nv + i] = h.z[i];
        }
        for( uint32 f = 0; f < nf; ++f ) {
          n[f]          = h.nx[f];
          n[nf + f]     = h.ny[f];
          n[2 * nf + f] = h.nz[f];
        }
        const hull_moments_res res = hull_moments(
          v, v + nv, v + 2 * nv, nv, h.face_first, h.face_vertices, nf, n, n + nf, n + 2 * nf,
          h.dimension, r, inertia, scratch
        );
        scratch.pop( scratch.pos() - mark );
        return res;
      }

      // A core's moments with rounding radius r (the core's own, or 0 for the unrounded ones).
      // Closed forms but for the rounded ellipse and ellipsoid, which are integrated
      // (rounded_ellipse_layer). Only hulls and those two use the scratch.
      inline body_moments core_moments( const shape_core &core, fp64 r, mem::arena_ref scratch ) {
        const shape_params &p = core.params;
        switch( core.type ) {
          case shape_point: {
            const vec2 pts[1] = { vec2( 0, 0 ) };
            return revolved_moments( pts, 1, r );
          } break;
          case shape_segment: {
            const fp64 l      = p.segment.half_length;
            const vec2 pts[2] = { vec2( 0, -l ), vec2( 0, l ) };
            return revolved_moments( pts, 2, r );
          } break;
          case shape_rectangle: {
            return rounded_box_moments( vec3( p.rectangle.half_x, 0, p.rectangle.half_z ), r );
          } break;
          case shape_disc: {
            const vec2 pts[3] = { vec2( 0, 0 ), vec2( p.disc.radius, 0 ), vec2( 0, 0 ) };
            return revolved_moments( pts, 3, r );
          } break;
          case shape_box: {
            return rounded_box_moments( vec3( p.box.half_x, p.box.half_y, p.box.half_z ), r );
          } break;
          case shape_ellipsoid: {
            return rounded_ellipsoid_moments(
              p.ellipsoid.radius_x, p.ellipsoid.radius_y, p.ellipsoid.radius_z, r, scratch
            );
          } break;
          case shape_cylinder: {
            const fp64 h = p.cylinder.half_height, R = p.cylinder.radius;
            const vec2 pts[4] = { vec2( 0, -h ), vec2( R, -h ), vec2( R, h ), vec2( 0, h ) };
            return revolved_moments( pts, 4, r );
          } break;
          case shape_frustum: {
            const vec2 pts[4] = {
              vec2( 0, p.frustum.bottom_y ), vec2( p.frustum.bottom_radius, p.frustum.bottom_y ),
              vec2( p.frustum.top_radius, p.frustum.top_y ), vec2( 0, p.frustum.top_y )
            };
            return revolved_moments( pts, 4, r );
          } break;
          case shape_hull: {
            return hull_data_moments( *p.hull.data, r, true, scratch ).moments;
          } break;
          case shape_polygon_hull: {
            return hull_data_moments( *p.polygon_hull.data, r, true, scratch ).moments;
          } break;
          case shape_hullf: {
            return hull_data_moments( *p.hullf.data, r, true, scratch ).moments;
          } break;
          case shape_polygon_hullf: {
            return hull_data_moments( *p.polygon_hullf.data, r, true, scratch ).moments;
          } break;
          default: { // the ellipse: flat, no volume unrounded
            return rounded_ellipse_moments( p.ellipse.radius_x, p.ellipse.radius_z, r, scratch );
          } break;
        }
      }

      // The furthest of a hull's vertices from its origin.
      template <class T>
      inline fp64 furthest_vertex( const T *x, const T *y, const T *z, uint32 count ) {
        fp64 most = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const fp64 px = x[i], py = y[i], pz = z[i];
          most = std::fmax( most, px * px + py * py + pz * pz );
        }
        return std::sqrt( most );
      }

      // The distance from the core's origin to its furthest point, without its rounding.
      inline fp64 core_reach( const shape_core &core ) {
        const shape_params &p = core.params;
        switch( core.type ) {
          case shape_point: {
            return 0;
          } break;
          case shape_segment: {
            return p.segment.half_length;
          } break;
          case shape_rectangle: {
            return len( vec3( p.rectangle.half_x, 0, p.rectangle.half_z ) );
          } break;
          case shape_disc: {
            return p.disc.radius;
          } break;
          case shape_ellipse: {
            return std::fmax( p.ellipse.radius_x, p.ellipse.radius_z );
          } break;
          case shape_box: {
            return len( vec3( p.box.half_x, p.box.half_y, p.box.half_z ) );
          } break;
          case shape_ellipsoid: {
            return std::fmax(
              p.ellipsoid.radius_x, std::fmax( p.ellipsoid.radius_y, p.ellipsoid.radius_z )
            );
          } break;
          case shape_cylinder: {
            return len( vec3( p.cylinder.radius, p.cylinder.half_height, 0 ) );
          } break;
          case shape_frustum: {
            return std::fmax(
              len( vec3( p.frustum.bottom_radius, p.frustum.bottom_y, 0 ) ),
              len( vec3( p.frustum.top_radius, p.frustum.top_y, 0 ) )
            );
          } break;
          case shape_hull: {
            const hull_data &h = *p.hull.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case shape_polygon_hull: {
            const polygon_hull &h = *p.polygon_hull.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case shape_hullf: {
            const hull_dataf &h = *p.hullf.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case shape_polygon_hullf: {
            const polygon_hullf &h = *p.polygon_hullf.data;
            return furthest_vertex( h.x, h.y, h.z, h.vertex_count );
          } break;
          case shape_combined: {
            return combined_bound( core );
          } break;
        }
        return 0;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
