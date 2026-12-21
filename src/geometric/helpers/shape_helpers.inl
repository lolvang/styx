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

      // ---- Carlson's symmetric elliptic integrals ----------------------------------------------

      // RF( x, y, z ), for x, y, z >= 0 with at most one of them 0, by Carlson's duplication
      // (Carlson 1995, as in Numerical Recipes): each step moves the three values a quarter of the
      // way together, until they are within 8e-4 of their mean, and the series' truncation error,
      // about that to the sixth power, is below fp64's rounding. About ten steps.
      inline fp64 carlson_rf( fp64 x, fp64 y, fp64 z ) {
        fp64 mean = ( x + y + z ) / 3, dx = 0, dy = 0, dz = 0;
        for( int step = 0; step < 64; ++step ) {
          mean = ( x + y + z ) / 3;
          dx   = 1 - x / mean;
          dy   = 1 - y / mean;
          dz   = 1 - z / mean;
          if( std::fabs( dx ) < 8e-4 && std::fabs( dy ) < 8e-4 && std::fabs( dz ) < 8e-4 ) {
            break;
          }
          const fp64 sx = sqrt( x ), sy = sqrt( y ), sz = sqrt( z );
          const fp64 l = sx * ( sy + sz ) + sy * sz;
          x            = ( x + l ) / 4;
          y            = ( y + l ) / 4;
          z            = ( z + l ) / 4;
        }
        const fp64 e2 = dx * dy - dz * dz, e3 = dx * dy * dz;
        return ( 1 + ( e2 / 24 - 0.1 - 3 * e3 / 44 ) * e2 + e3 / 14 ) / sqrt( mean );
      }

      // RD( x, y, z ), for x, y >= 0 with at most one of them 0 and z > 0, the same way.
      inline fp64 carlson_rd( fp64 x, fp64 y, fp64 z ) {
        fp64 sum = 0, scale = 1, mean = ( x + y + 3 * z ) / 5, dx = 0, dy = 0, dz = 0;
        for( int step = 0; step < 64; ++step ) {
          mean = ( x + y + 3 * z ) / 5;
          dx   = 1 - x / mean;
          dy   = 1 - y / mean;
          dz   = 1 - z / mean;
          if( std::fabs( dx ) < 8e-4 && std::fabs( dy ) < 8e-4 && std::fabs( dz ) < 8e-4 ) {
            break;
          }
          const fp64 sx = sqrt( x ), sy = sqrt( y ), sz = sqrt( z );
          const fp64 l = sx * ( sy + sz ) + sy * sz;
          sum += scale / ( sz * ( z + l ) );
          scale /= 4;
          x = ( x + l ) / 4;
          y = ( y + l ) / 4;
          z = ( z + l ) / 4;
        }
        const fp64 ea = dx * dy, eb = dz * dz, ec = ea - eb, ed = ea - 6 * eb, ee = ed + 2 * ec;
        const fp64 c1 = 3.0 / 14, c2 = 1.0 / 6, c3 = 9.0 / 22, c4 = 3.0 / 26;
        const fp64 series = 1 + ed * ( -c1 + c3 / 4 * ed - 1.5 * c4 * dz * ee ) +
                            dz * ( c2 * ee + dz * ( -c3 * ec + dz * c4 * ea ) );
        return 3 * sum + scale * series / ( mean * sqrt( mean ) );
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
        return 4 * 3.14159265358979323846 *
               carlson_rg( b * b * c * c, a * a * c * c, a * a * b * b );
      }

      // An ellipsoid's mean width: 2 RG( a^2, b^2, c^2 ); 2 r for a sphere.
      inline fp64 ellipsoid_mean_width( fp64 a, fp64 b, fp64 c ) {
        return 2 * carlson_rg( a * a, b * b, c * c );
      }

      // A core's volume, surface area and mean width, without its radius: the three measures in
      // Steiner's formula. A flat core's area counts both sides.
      struct core_measures {
        fp64 volume, area, mean_width;
      };

      inline core_measures measures_of( const shape_core &core ) {
        const fp64          pi = 3.14159265358979323846;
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
        const fp64        pi = 3.14159265358979323846;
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
        const fp64   pi = 3.14159265358979323846;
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
        const fp64   pi = 3.14159265358979323846;
        body_moments m  = no_moments();
        m.volume        = 4 * pi / 3 * a * b * c;
        m.xx            = m.volume * a * a / 5;
        m.yy            = m.volume * b * b / 5;
        m.zz            = m.volume * c * c / 5;
        return m;
      }

      // A core's moments with rounding radius r (the core's own, or 0 for the unrounded ones).
      // Hulls come in a later step; the rounded ellipse and ellipsoid too, and until then give
      // their unrounded moments.
      inline body_moments core_moments( const shape_core &core, fp64 r ) {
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
            return ellipsoid_moments( p.ellipsoid.radius_x, p.ellipsoid.radius_y, p.ellipsoid.radius_z );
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
          default: { // the ellipse (flat, no volume unrounded) and the hulls: later steps
            return no_moments();
          } break;
        }
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
