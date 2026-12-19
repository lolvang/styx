#pragma once
#include <utility>

namespace styx {
  namespace geometric {
    namespace helpers {

      // No vertex: a vertex with no output vertex yet, the end of a list, nothing found.
      constexpr uint32 dm_none = 0xFFFFFFFFu;

      struct dm_tri {
        uint32 v[3]; // counter-clockwise seen from outside
      };

      inline uint64 dm_edge_key( uint32 a, uint32 b ) {
        return a < b ? ( uint64( a ) << 32 ) | b : ( uint64( b ) << 32 ) | a;
      }

      // Distance from p to the segment from a to b.
      inline fp64 dm_segment_distance( const vec3 &p, const vec3 &a, const vec3 &b ) {
        vec3 ab = b - a;
        fp64 l2 = len_sqr( ab );
        fp64 t  = 0;
        if( l2 > 0 ) {
          t = dot( p - a, ab ) / l2;
          t = t < 0 ? 0 : ( t > 1 ? 1 : t );
        }
        return len( p - ( a + ab * t ) );
      }

      // Distance from p to the triangle a, b, c.
      inline fp64 dm_triangle_distance(
        const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c
      ) {
        vec3 n  = cross( b - a, c - a );
        fp64 n2 = len_sqr( n );
        if(
          n2 > 0 && dot( cross( b - a, p - a ), n ) >= 0 && dot( cross( c - b, p - b ), n ) >= 0 &&
          dot( cross( a - c, p - c ), n ) >= 0
        ) {
          return fabs( dot( p - a, n ) ) / sqrt( n2 );
        }
        fp64 ab = dm_segment_distance( p, a, b );
        fp64 bc = dm_segment_distance( p, b, c );
        fp64 ca = dm_segment_distance( p, c, a );
        fp64 m  = ab < bc ? ab : bc;
        return m < ca ? m : ca;
      }

      // The sphere mesh being refined: its vertices' directions (length 1) and the shape's
      // support points for them, and each split edge's midpoint vertex.
      struct dm_sphere {
        const shape_core             *core;
        col::block_array<vec3>        dirs;
        col::block_array<vec3>        pts;
        col::hash_map<uint64, uint32> mids;

        dm_sphere( const shape_core &c, mem::arena_ref a )
        : core( &c ), dirs( a ), pts( a ), mids( a ) {}

        uint32 add( const vec3 &d ) {
          dirs.push( d );
          pts.push( support( *core, d ) );
          return uint32( dirs.count - 1 );
        }

        // How far the shape's point at the edge's middle direction lies from the triangle of
        // the edge and its third corner c. The edge is as good as the better of its two
        // triangles: on the diagonal of a flat strip (a capsule's tube) the point lands on the
        // other triangle.
        fp64 edge_error( uint32 a, uint32 b, uint32 c ) const {
          vec3 p = support( *core, norm( dirs[a] + dirs[b] ) );
          return dm_triangle_distance( p, pts[a], pts[b], pts[c] );
        }

        // The edge's midpoint vertex, made the first time it is asked for.
        uint32 split( uint32 a, uint32 b ) {
          uint64 key = dm_edge_key( a, b );
          if( uint32 *m = mids.find( key ) ) {
            return *m;
          }
          uint32 m = add( norm( dirs[a] + dirs[b] ) );
          mids.insert( key, m );
          return m;
        }
      };

      // The 8 triangles of an octahedron: its vertices are the six axis directions, so every
      // level of splitting keeps them, and every face whose normal is a local axis (a box's) is
      // sampled straight along its normal.
      inline void dm_octahedron( dm_sphere &s, col::block_array<dm_tri> &tris ) {
        s.add( vec3( 1, 0, 0 ) );
        s.add( vec3( -1, 0, 0 ) );
        s.add( vec3( 0, 1, 0 ) );
        s.add( vec3( 0, -1, 0 ) );
        s.add( vec3( 0, 0, 1 ) );
        s.add( vec3( 0, 0, -1 ) );
        // clang-format off
        const uint32 f[8][3] = {
          { 0, 2, 4 }, { 4, 2, 1 }, { 1, 2, 5 }, { 5, 2, 0 },
          { 4, 3, 0 }, { 1, 3, 4 }, { 5, 3, 1 }, { 0, 3, 5 },
        };
        // clang-format on
        for( int i = 0; i < 8; ++i ) {
          dm_tri t = { { f[i][0], f[i][1], f[i][2] } };
          vec3   a = s.dirs[t.v[0]], b = s.dirs[t.v[1]], c = s.dirs[t.v[2]];
          if( dot( cross( b - a, c - a ), a + b + c ) < 0 ) {
            t.v[1] = f[i][2];
            t.v[2] = f[i][1];
          }
          tris.push( t );
        }
      }

      // Whether some edge of the mesh is further than max_error from the shape.
      inline bool dm_too_coarse_in(
        const dm_sphere &s, const col::block_array<dm_tri> &tris, fp64 max_error,
        mem::arena_ref scratch
      ) {
        col::hash_map<uint64, fp64> best( scratch, 2 * tris.count );
        for( std::size_t i = 0; i < tris.count; ++i ) {
          const dm_tri &t = tris[i];
          for( int e = 0; e < 3; ++e ) {
            uint32 a = t.v[e], b = t.v[( e + 1 ) % 3], c = t.v[( e + 2 ) % 3];
            fp64   x = s.edge_error( a, b, c );
            uint64 k = dm_edge_key( a, b );
            if( fp64 *old = best.find( k ) ) {
              *old = x < *old ? x : *old;
            } else {
              best.insert( k, x );
            }
          }
        }
        for( std::size_t i = 0; i < tris.count; ++i ) {
          const dm_tri &t = tris[i];
          for( int e = 0; e < 3; ++e ) {
            if( *best.find( dm_edge_key( t.v[e], t.v[( e + 1 ) % 3] ) ) > max_error ) {
              return true;
            }
          }
        }
        return false;
      }

      // dm_too_coarse_in, its edge map given back afterwards (the map is gone by then).
      inline bool dm_too_coarse(
        const dm_sphere &s, const col::block_array<dm_tri> &tris, fp64 max_error,
        mem::arena_ref scratch
      ) {
        const std::size_t mark   = scratch.pos();
        const bool        coarse = dm_too_coarse_in( s, tris, max_error, scratch );
        scratch.pop( scratch.pos() - mark );
        return coarse;
      }

      // Splits every triangle of `in` into 4 in `out`, at its edges' midpoints.
      inline void dm_split_all(
        dm_sphere &s, const col::block_array<dm_tri> &in, col::block_array<dm_tri> &out
      ) {
        for( std::size_t i = 0; i < in.count; ++i ) {
          const dm_tri &t  = in[i];
          uint32        v0 = t.v[0], v1 = t.v[1], v2 = t.v[2];
          uint32        m0 = s.split( v0, v1 ), m1 = s.split( v1, v2 ), m2 = s.split( v2, v0 );
          out.push( dm_tri{ { v0, m0, m2 } } );
          out.push( dm_tri{ { m0, v1, m1 } } );
          out.push( dm_tri{ { m2, m1, v2 } } );
          out.push( dm_tri{ { m0, m1, m2 } } );
        }
      }

      // The key of grid cell ( x, y, z ). Different cells may share a key; the merge checks the
      // distance anyway, so that only costs time.
      inline uint64 dm_cell_key( int64 x, int64 y, int64 z ) {
        return uint64( x ) * 0x9E3779B97F4A7C15ull ^ uint64( y ) * 0xC2B2AE3D27D4EB4Full ^
               uint64( z ) * 0x165667B19E3779F9ull;
      }

      inline vec3f dm_float( const vec3 &a ) {
        return vec3f( fp32( a.x ), fp32( a.y ), fp32( a.z ) );
      }

      // How a kind is sampled. Most start from an octahedron. The ones built round the y axis use
      // a latitude and longitude grid round y: discs, ellipses, cylinders and frustums have a flat
      // face bounded by a curve, and on a sphere whose rings don't line up every ring above such
      // a face lands on its rim and the triangles between them cross. On the grid every ring has
      // the same azimuths, so the rings nest; without rounding they land on the same rim points
      // and their triangles collapse in the merge, leaving the pole's fan: the face. A segment
      // (a capsule) gains too: its tube needs rings, not the octahedron's even density.
      enum dm_start : uint32 { dm_start_octahedron = 0, dm_start_grid = 1 };

      inline dm_start dm_start_for( const shape_core &core ) {
        switch( core.type ) {
          case shape_segment:
          case shape_disc:
          case shape_ellipse:
          case shape_cylinder:
          case shape_frustum: {
            return dm_start_grid;
          } break;
          default: {
            return dm_start_octahedron;
          } break;
        }
      }

      // 4 * 2^k unit vectors round the y axis, from +x towards +z, made by halving (no
      // trigonometry: the same bits on every machine).
      inline vec3 *dm_azimuths( int k, mem::arena_ref scratch ) {
        std::size_t n = 4;
        vec3       *c = scratch.push_array<vec3>( n );
        c[0]          = vec3( 1, 0, 0 );
        c[1]          = vec3( 0, 0, 1 );
        c[2]          = vec3( -1, 0, 0 );
        c[3]          = vec3( 0, 0, -1 );
        for( int l = 0; l < k; ++l ) {
          vec3 *d = scratch.push_array<vec3>( 2 * n );
          for( std::size_t i = 0; i < n; ++i ) {
            d[2 * i]     = c[i];
            d[2 * i + 1] = norm( c[i] + c[( i + 1 ) % n] );
          }
          c = d;
          n *= 2;
        }
        return c;
      }

      // 2 * 2^k + 1 elevations from straight down to straight up, as ( cos, sin, 0 ), by halving.
      inline vec3 *dm_elevations( int k, mem::arena_ref scratch ) {
        std::size_t n = 3;
        vec3       *e = scratch.push_array<vec3>( n );
        e[0]          = vec3( 0, -1, 0 );
        e[1]          = vec3( 1, 0, 0 );
        e[2]          = vec3( 0, 1, 0 );
        for( int l = 0; l < k; ++l ) {
          vec3 *d = scratch.push_array<vec3>( 2 * n - 1 );
          for( std::size_t i = 0; i + 1 < n; ++i ) {
            d[2 * i]     = e[i];
            d[2 * i + 1] = norm( e[i] + e[i + 1] );
          }
          d[2 * n - 2] = e[n - 1];
          e            = d;
          n            = 2 * n - 1;
        }
        return e;
      }

      inline vec3 dm_grid_dir( const vec3 &azimuth, const vec3 &elevation ) {
        return norm( vec3( elevation.x * azimuth.x, elevation.y, elevation.x * azimuth.z ) );
      }

      struct dm_grid_errors {
        fp64 around; // the worst edge along a ring
        fp64 up;     // the worst edge between rings
      };

      // How far the shape's points at the middles of the grid's edges lie from the edges.
      inline dm_grid_errors dm_grid_error(
        const shape_core &core, int ka, int ke, mem::arena_ref scratch
      ) {
        const std::size_t mark = scratch.pos(); // the direction arrays, given back at the end
        const vec3       *az   = dm_azimuths( ka, scratch );
        const vec3       *az2  = dm_azimuths( ka + 1, scratch );
        const vec3       *el   = dm_elevations( ke, scratch );
        const vec3       *el2  = dm_elevations( ke + 1, scratch );
        std::size_t       na = std::size_t( 4 ) << ka, ne = ( std::size_t( 2 ) << ke ) + 1;
        dm_grid_errors    r = { 0, 0 };
        for( std::size_t j = 0; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            vec3 a = support( core, dm_grid_dir( az[i], el[j] ) );
            if( j > 0 ) {
              vec3 b   = support( core, dm_grid_dir( az[( i + 1 ) % na], el[j] ) );
              vec3 p   = support( core, dm_grid_dir( az2[2 * i + 1], el[j] ) );
              fp64 x   = dm_segment_distance( p, a, b );
              r.around = x > r.around ? x : r.around;
            }
            vec3 b = support( core, dm_grid_dir( az[i], el[j + 1] ) );
            vec3 p = support( core, dm_grid_dir( az[i], el2[2 * j + 1] ) );
            fp64 x = dm_segment_distance( p, a, b );
            r.up   = x > r.up ? x : r.up;
          }
        }
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      // Adds a triangle of sphere vertices, turned to face outwards; none if two are the same.
      inline void dm_push_outward(
        const dm_sphere &s, col::block_array<dm_tri> &tris, uint32 a, uint32 b, uint32 c
      ) {
        if( a == b || b == c || a == c ) {
          return;
        }
        vec3 p = s.dirs[a], q = s.dirs[b], r = s.dirs[c];
        if( dot( cross( q - p, r - p ), p + q + r ) < 0 ) {
          std::swap( b, c );
        }
        tris.push( dm_tri{ { a, b, c } } );
      }

      // The grid with 4 * 2^ka azimuths and 2 * 2^ke elevation steps; the poles are one vertex
      // each.
      inline void dm_grid(
        dm_sphere &s, col::block_array<dm_tri> &tris, int ka, int ke, mem::arena_ref scratch
      ) {
        const vec3 *az = dm_azimuths( ka, scratch );
        const vec3 *el = dm_elevations( ke, scratch );
        std::size_t na = std::size_t( 4 ) << ka, ne = ( std::size_t( 2 ) << ke ) + 1;
        uint32      south = s.add( vec3( 0, -1, 0 ) );
        uint32      first = uint32( s.dirs.count );
        for( std::size_t j = 1; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            s.add( dm_grid_dir( az[i], el[j] ) );
          }
        }
        uint32 north = s.add( vec3( 0, 1, 0 ) );
        for( std::size_t j = 0; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            std::size_t i1 = ( i + 1 ) % na;
            uint32      a  = j == 0 ? south : uint32( first + ( j - 1 ) * na + i );
            uint32      b  = j == 0 ? south : uint32( first + ( j - 1 ) * na + i1 );
            uint32      c  = j + 2 == ne ? north : uint32( first + j * na + i1 );
            uint32      d  = j + 2 == ne ? north : uint32( first + j * na + i );
            dm_push_outward( s, tris, a, b, c );
            dm_push_outward( s, tris, a, c, d );
          }
        }
      }

      // The mesh being written, in scratch memory: positions, normals and indices.
      struct dm_out {
        col::fixed_array<vec3f>  pos;
        col::fixed_array<vec3f>  nor;
        col::fixed_array<uint32> idx;

        dm_out( mem::arena_ref a, std::size_t max_vertices )
        : pos( a, max_vertices ), nor( a, max_vertices ), idx( a, max_vertices ) {}

        uint32 vertex( const vec3 &p, const vec3 &n ) {
          pos.push( dm_float( p ) );
          nor.push( dm_float( n ) );
          return uint32( pos.count - 1 );
        }
      };

      // Merges the sphere's support points that lie within a tolerance of each other, keeps the
      // triangles that stay triangles and face outwards, and writes the mesh to `out`.
      inline debug_mesh dm_build(
        const dm_sphere &s, const col::block_array<dm_tri> &tris, mem::arena_ref out,
        mem::arena_ref scratch
      ) {
        std::size_t nv     = s.dirs.count;
        fp64        extent = 0;
        for( std::size_t i = 0; i < nv; ++i ) {
          fp64 l = len( s.pts[i] );
          extent = l > extent ? l : extent;
        }
        fp64 tol = extent > 0 ? extent * 1e-9 : 1;

        // Merge on a grid of cells tol wide: a point joins the first earlier point within tol in
        // its cell or a neighbouring one, in index order, so the result is the same every time.
        uint32                       *rep  = scratch.push_array<uint32>( nv );
        uint32                       *next = scratch.push_array<uint32>( nv );
        uint32                       *mult = scratch.push_array_zeroed<uint32>( nv );
        col::hash_map<uint64, uint32> cells( scratch, nv );
        for( std::size_t i = 0; i < nv; ++i ) {
          const vec3 &p     = s.pts[i];
          int64       cx    = int64( std::floor( p.x / tol ) );
          int64       cy    = int64( std::floor( p.y / tol ) );
          int64       cz    = int64( std::floor( p.z / tol ) );
          uint32      found = dm_none;
          for( int64 dx = -1; dx <= 1 && found == dm_none; ++dx ) {
            for( int64 dy = -1; dy <= 1 && found == dm_none; ++dy ) {
              for( int64 dz = -1; dz <= 1 && found == dm_none; ++dz ) {
                uint32 *head = cells.find( dm_cell_key( cx + dx, cy + dy, cz + dz ) );
                for( uint32 j = head ? *head : dm_none; j != dm_none; j = next[j] ) {
                  if( len( s.pts[j] - p ) <= tol ) {
                    found = j;
                    break;
                  }
                }
              }
            }
          }
          if( found != dm_none ) {
            rep[i] = found;
          } else {
            rep[i]       = uint32( i );
            uint64  key  = dm_cell_key( cx, cy, cz );
            uint32 *head = cells.find( key );
            if( head ) {
              next[i] = *head;
              *head   = uint32( i );
            } else {
              next[i] = dm_none;
              cells.insert( key, uint32( i ) );
            }
          }
          ++mult[rep[i]];
        }

        // The triangles kept: those that stay triangles and face outwards, with their merged
        // corners and normals.
        std::size_t nt   = tris.count;
        uint32     *kept = scratch.push_array<uint32>( 3 * nt ); // merged corners, 3 per triangle
        vec3       *fns  = scratch.push_array<vec3>( nt );       // their normals
        std::size_t nk   = 0;
        for( std::size_t i = 0; i < nt; ++i ) {
          const dm_tri &t    = tris[i];
          uint32        r[3] = { rep[t.v[0]], rep[t.v[1]], rep[t.v[2]] };
          if( r[0] == r[1] || r[1] == r[2] || r[0] == r[2] ) {
            continue;
          }
          vec3 a  = s.pts[r[0]];
          vec3 n  = cross( s.pts[r[1]] - a, s.pts[r[2]] - a );
          fp64 nl = len( n );
          if( nl <= 1e-12 * extent * extent ) {
            continue;
          }
          if( dot( n, s.dirs[t.v[0]] + s.dirs[t.v[1]] + s.dirs[t.v[2]] ) <= 0 ) {
            continue; // facing inwards: the support function had a tie here
          }
          for( int c = 0; c < 3; ++c ) {
            kept[3 * nk + c] = r[c];
          }
          fns[nk++] = n / nl;
        }

        // Each merged point's triangles, as lists in one array: first[v] to first[v + 1].
        uint32 *first  = scratch.push_array_zeroed<uint32>( nv + 1 );
        uint32 *around = scratch.push_array<uint32>( 3 * nk );
        for( std::size_t i = 0; i < 3 * nk; ++i ) {
          ++first[kept[i] + 1];
        }
        for( std::size_t v = 0; v < nv; ++v ) {
          first[v + 1] += first[v];
        }
        uint32 *fill = scratch.push_array<uint32>( nv );
        for( std::size_t v = 0; v < nv; ++v ) {
          fill[v] = first[v];
        }
        for( std::size_t i = 0; i < 3 * nk; ++i ) {
          around[fill[kept[i]]++] = uint32( i / 3 );
        }

        dm_out  o( scratch, 3 * nk );
        uint32 *shared = scratch.push_array<uint32>( nv );
        for( std::size_t i = 0; i < nv; ++i ) {
          shared[i] = dm_none;
        }
        // The vertices made for a merged point's sharp corners, by normal: a list per point.
        uint32 *sharp_head = scratch.push_array<uint32>( nv );
        uint32 *sharp_next = scratch.push_array<uint32>( 3 * nk );
        for( std::size_t i = 0; i < nv; ++i ) {
          sharp_head[i] = dm_none;
        }

        // A corner whose point came from one direction only, and whose direction is close to the
        // face's normal, lies on a smooth part: it shares a vertex with its direction as normal.
        // Other corners (merged points: edges and corners of the shape, points on flat faces) are
        // sharp. A sharp corner's normal is the mean of the normals of the triangles round its
        // point that lie within 30 degrees of its own, each weighted by its angle there: a box's
        // faces, 90 degrees apart, keep their own normals, and the side of a cylinder or cone,
        // whose points all lie on the rims, is smooth round the axis. Sharp corners of a point
        // with the same normal share a vertex.
        const fp64 smooth_cos = 0.866; // within 30 degrees
        for( std::size_t i = 0; i < nk; ++i ) {
          const vec3 &fn = fns[i];
          for( int c = 0; c < 3; ++c ) {
            const uint32 v = kept[3 * i + c];
            if( mult[v] == 1 && dot( s.dirs[v], fn ) > smooth_cos ) {
              if( shared[v] == dm_none ) {
                shared[v] = o.vertex( s.pts[v], s.dirs[v] );
              }
              o.idx.push( shared[v] );
              continue;
            }
            vec3 sum( 0, 0, 0 );
            for( uint32 k = first[v]; k < first[v + 1]; ++k ) {
              const uint32 t = around[k];
              if( dot( fns[t], fn ) <= smooth_cos ) {
                continue;
              }
              // The triangle's angle at v (styx's atan2: the same bits on every machine).
              uint32 at = 0;
              while( kept[3 * t + at] != v ) {
                ++at;
              }
              const vec3 p  = s.pts[v];
              const vec3 e1 = s.pts[kept[3 * t + ( at + 1 ) % 3]] - p;
              const vec3 e2 = s.pts[kept[3 * t + ( at + 2 ) % 3]] - p;
              sum = sum + fns[t] * styx::atan2( len( cross( e1, e2 ) ), dot( e1, e2 ) );
            }
            const fp64  sl = len( sum );
            const vec3f n  = dm_float( sl > 0 ? sum / sl : fn );
            uint32      w  = sharp_head[v];
            while( w != dm_none && !( o.nor.data[w].x == n.x && o.nor.data[w].y == n.y &&
                                      o.nor.data[w].z == n.z ) ) {
              w = sharp_next[w];
            }
            if( w == dm_none ) {
              w = uint32( o.pos.count );
              o.pos.push( dm_float( s.pts[v] ) );
              o.nor.push( n );
              sharp_next[w] = sharp_head[v];
              sharp_head[v] = w;
            }
            o.idx.push( w );
          }
        }

        debug_mesh m;
        m.positions = { out.push_array( o.pos.data, o.pos.count ), o.pos.count };
        m.normals   = { out.push_array( o.nor.data, o.nor.count ), o.nor.count };
        m.indices   = { out.push_array( o.idx.data, o.idx.count ), o.idx.count };
        return m;
      }

      // An unrounded hull with faces needs no sampling: each face, walked along the edges, as a
      // fan of triangles, with the face's normal.
      inline debug_mesh dm_hull_faces( const hull_data &h, mem::arena_ref out ) {
        uint32  nv  = hull_face_corners( h );
        uint32  nt  = nv - 2 * h.face_count;
        vec3f  *pos = out.push_array<vec3f>( nv );
        vec3f  *nor = out.push_array<vec3f>( nv );
        uint32 *idx = out.push_array<uint32>( 3 * nt );
        uint32 *ids = out.push_array<uint32>( h.vertex_count );
        uint32  t   = 0;
        uint32  b   = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          uint32 count = hull_face( h, f, ids );
          uint32 e     = b + count;
          for( uint32 k = 0; k < count; ++k ) {
            uint32 v   = ids[k];
            pos[b + k] = dm_float( vec3( h.x[v], h.y[v], h.z[v] ) );
            nor[b + k] = dm_float( h.normals[f] );
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            idx[t++] = b;
            idx[t++] = k;
            idx[t++] = k + 1;
          }
          b = e;
        }
        out.pop( h.vertex_count * sizeof( uint32 ) );
        debug_mesh m;
        m.positions = { pos, nv };
        m.normals   = { nor, nv };
        m.indices   = { idx, std::size_t( t ) };
        return m;
      }


      // An unrounded polygon hull: each face from its list, as a fan, with the face's normal.
      inline debug_mesh dm_polygon_faces( const polygon_hull &h, mem::arena_ref out ) {
        const uint32 nv  = h.face_first[h.face_count];
        const uint32 nt  = nv - 2 * h.face_count;
        vec3f       *pos = out.push_array<vec3f>( nv );
        vec3f       *nor = out.push_array<vec3f>( nv );
        uint32      *idx = out.push_array<uint32>( 3 * nt );
        uint32       t   = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            const uint32 v = h.face_vertices[k];
            pos[k]         = dm_float( vec3( h.x[v], h.y[v], h.z[v] ) );
            nor[k]         = dm_float( polygon_normal( h, f ) );
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            idx[t++] = b;
            idx[t++] = k;
            idx[t++] = k + 1;
          }
        }
        debug_mesh m;
        m.positions = { pos, nv };
        m.normals   = { nor, nv };
        m.indices   = { idx, std::size_t( t ) };
        return m;
      }

      // make_debug_mesh's sphere or grid mesh, its work memory left in scratch.
      inline debug_mesh dm_make(
        const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
        uint32 max_triangles
      ) {
        const int max_levels = 12;

        dm_sphere                s( core, scratch );
        col::block_array<dm_tri> tris( scratch );
        if( dm_start_for( core ) == dm_start_grid ) {
          // From 8 azimuths and 4 elevation steps, double whichever direction is too coarse while
          // the grid fits the budget.
          int ka = 1, ke = 1;
          for( int level = 0; level < max_levels; ++level ) {
            dm_grid_errors e      = dm_grid_error( core, ka, ke, scratch );
            int            ka2    = ka + ( e.around > max_error ? 1 : 0 );
            int            ke2    = ke + ( e.up > max_error ? 1 : 0 );
            uint64         needed = ( uint64( 4 ) << ka2 ) * ( uint64( 4 ) << ke2 );
            if( ( ka2 == ka && ke2 == ke ) || needed > max_triangles ) {
              break;
            }
            ka = ka2;
            ke = ke2;
          }
          dm_grid( s, tris, ka, ke, scratch );
        } else {
          // Two levels always (128 triangles), so every side of the shape is sampled; then a level
          // at a time while some edge is further than max_error from the shape and the next level
          // fits the budget.
          const int forced_levels = 2;
          dm_octahedron( s, tris );
          for( int level = 0; level < max_levels; ++level ) {
            if(
              level >= forced_levels &&
              ( 4 * tris.count > max_triangles || !dm_too_coarse( s, tris, max_error, scratch ) )
            ) {
              break;
            }
            col::block_array<dm_tri> next( scratch );
            dm_split_all( s, tris, next );
            tris = std::move( next );
          }
        }
        return dm_build( s, tris, out, scratch );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
