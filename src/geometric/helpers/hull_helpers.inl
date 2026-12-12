#pragma once
#include <cfloat>
#include <utility>

namespace styx {
  namespace geometric {
    namespace helpers {

      // No face, vertex or point: the end of a list, nothing found.
      constexpr uint32 qh_none = 0xFFFFFFFFu;

      // ---- The face mesh, shared by Quickhull and (later) EPA ----------------------------------

      // A triangle of the mesh: its corners counter-clockwise seen from outside, the face across
      // each edge (edge e runs from v[e] to v[( e + 1 ) % 3]), its plane, and the head of its
      // list of points that lie above it.
      struct fm_face {
        vec3   normal; // outward, length 1 (0 for a degenerate triangle)
        fp64   offset; // dot( normal, p ) == offset on the plane
        uint32 v[3];
        uint32 n[3];
        uint32 conflict; // first point above the face (Quickhull), qh_none if none
        uint32 mark;     // the search that last visited the face
        bool   alive;
      };

      // An edge of the horizon: edge e of a face that the eye sees, whose neighbour it doesn't.
      struct fm_edge {
        uint32 face;
        uint32 e;
      };

      // A frame of the horizon search: a visible face and which of its edges are left.
      struct fm_frame {
        uint32 face;
        uint32 first; // the first edge to look across
        uint32 done;  // edges looked across so far
        uint32 count; // edges to look across: 3 for the first face, 2 after (not the way in)
      };

      struct fm_mesh {
        col::block_array<vec3>     points;
        col::block_array<fm_face>  faces;
        col::fixed_array<uint32>   visible; // the last search's visible faces
        col::fixed_array<fm_edge>  horizon; // the last search's horizon, a closed loop in order
        col::fixed_array<fm_frame> stack;
        uint32                     search; // the current search's mark
        fp64                       eps;    // a point further than this above a face sees it

        // A hull of n points has at most 2n - 4 faces alive at once, so a search sees at most
        // that many, and the horizon has fewer edges than the faces it borders have.
        fm_mesh( mem::arena_ref a, std::size_t max_points )
        : points( a ), faces( a ), visible( a, 2 * max_points ), horizon( a, 6 * max_points ),
          stack( a, 2 * max_points ), search( 0 ), eps( 0 ) {}

        fp64 distance( uint32 f, const vec3 &p ) const {
          return dot( faces[f].normal, p ) - faces[f].offset;
        }

        uint32 add_face( uint32 a, uint32 b, uint32 c ) {
          fm_face f;
          vec3    n = cross( points[b] - points[a], points[c] - points[a] );
          fp64    l = len( n );
          f.normal  = l > 0 ? n / l : vec3( 0, 0, 0 );
          f.offset  = dot( f.normal, points[a] );
          f.v[0]    = a;
          f.v[1]    = b;
          f.v[2]    = c;
          f.n[0] = f.n[1] = f.n[2] = qh_none;
          f.conflict               = qh_none;
          f.mark                   = 0;
          f.alive                  = true;
          faces.push( f );
          return uint32( faces.count - 1 );
        }

        // Which edge of face f borders face g.
        uint32 edge_to( uint32 f, uint32 g ) const {
          const fm_face &x = faces[f];
          return x.n[0] == g ? 0 : ( x.n[1] == g ? 1 : 2 );
        }

        // Finds the faces that the point `eye` sees, starting from `start` (which must see it),
        // and the horizon around them: the edges between a face it sees and one it doesn't, as a
        // closed loop, each edge's end the next one's start. A depth-first search over the
        // faces, crossing each edge the way the faces are wound.
        void find_horizon( uint32 start, const vec3 &eye ) {
          ++search;
          visible.count     = 0;
          horizon.count     = 0;
          stack.count       = 0;
          faces[start].mark = search;
          visible.push( start );
          stack.push( fm_frame{ start, 0, 0, 3 } );
          while( stack.count > 0 ) {
            fm_frame &top = stack[stack.count - 1];
            if( top.done == top.count ) {
              stack.count -= 1;
              continue;
            }
            uint32 f = top.face;
            uint32 e = ( top.first + top.done ) % 3;
            top.done += 1;
            uint32 g = faces[f].n[e];
            if( faces[g].mark == search ) {
              continue;
            }
            if( distance( g, eye ) > eps ) {
              faces[g].mark = search;
              visible.push( g );
              stack.push( fm_frame{ g, ( edge_to( g, f ) + 1 ) % 3, 0, 2 } );
            } else {
              horizon.push( fm_edge{ f, e } );
            }
          }
        }

        // Replaces the visible faces with a fan of new faces from the horizon to vertex `eye`;
        // returns the first new face (the rest follow it, one per horizon edge, in order).
        uint32 add_cone( uint32 eye ) {
          uint32      first = uint32( faces.count );
          std::size_t h     = horizon.count;
          for( std::size_t i = 0; i < h; ++i ) {
            const fm_edge &he                 = horizon[i];
            uint32         a                  = faces[he.face].v[he.e];
            uint32         b                  = faces[he.face].v[( he.e + 1 ) % 3];
            uint32         g                  = faces[he.face].n[he.e];
            uint32         nf                 = add_face( a, b, eye );
            faces[nf].n[0]                    = g;
            faces[g].n[edge_to( g, he.face )] = nf;
          }
          for( std::size_t i = 0; i < h; ++i ) {
            uint32 nf      = first + uint32( i );
            faces[nf].n[1] = first + uint32( ( i + 1 ) % h );
            faces[nf].n[2] = first + uint32( ( i + h - 1 ) % h );
          }
          for( std::size_t i = 0; i < visible.count; ++i ) {
            faces[visible[i]].alive = false;
          }
          return first;
        }
      };

      // ---- Small helpers ----------------------------------------------------------------------

      // Distance from p to the line through a with direction u (length 1).
      inline fp64 qh_line_distance( const vec3 &p, const vec3 &a, const vec3 &u ) {
        vec3 d = p - a;
        return len( d - u * dot( d, u ) );
      }

      inline fp64 qh_segment_distance( const vec3 &p, const vec3 &a, const vec3 &b ) {
        vec3 ab = b - a;
        fp64 l2 = len_sqr( ab );
        fp64 t  = 0;
        if( l2 > 0 ) {
          t = dot( p - a, ab ) / l2;
          t = t < 0 ? 0 : ( t > 1 ? 1 : t );
        }
        return len( p - ( a + ab * t ) );
      }

      // Sorts idx[0..n) by ( u[i], v[i] ) ascending, then index (heapsort: no recursion, no extra
      // memory, the same order every time).
      inline bool qh_less( const fp64 *u, const fp64 *v, uint32 a, uint32 b ) {
        if( u[a] != u[b] ) {
          return u[a] < u[b];
        }
        if( v[a] != v[b] ) {
          return v[a] < v[b];
        }
        return a < b;
      }

      inline void qh_sift(
        uint32 *idx, std::size_t root, std::size_t end, const fp64 *u, const fp64 *v
      ) {
        for( ;; ) {
          std::size_t child = 2 * root + 1;
          if( child >= end ) {
            return;
          }
          if( child + 1 < end && qh_less( u, v, idx[child], idx[child + 1] ) ) {
            ++child;
          }
          if( !qh_less( u, v, idx[root], idx[child] ) ) {
            return;
          }
          std::swap( idx[root], idx[child] );
          root = child;
        }
      }

      inline void qh_sort( uint32 *idx, std::size_t n, const fp64 *u, const fp64 *v ) {
        if( n < 2 ) {
          return;
        }
        for( std::size_t start = n / 2; start-- > 0; ) {
          qh_sift( idx, start, n, u, v );
        }
        for( std::size_t end = n - 1; end > 0; --end ) {
          std::swap( idx[0], idx[end] );
          qh_sift( idx, 0, end, u, v );
        }
      }

      // ---- The result, before it is written out -----------------------------------------------

      // Polygons over input point indices, in scratch memory.
      struct qh_polys {
        col::block_array<uint32> first; // polygon k's vertices: verts[first[k] .. first[k + 1])
        col::block_array<uint32> verts;
        col::block_array<vec3>   normals;

        explicit qh_polys( mem::arena_ref a ) : first( a ), verts( a ), normals( a ) {
          first.push( 0 );
        }

        void close( const vec3 &normal ) {
          first.push( uint32( verts.count ) );
          normals.push( normal );
        }

        std::size_t count() const { return normals.count; }
      };

      // Writes the hull: the vertices the polygons use (in input order, moved onto the centroid),
      // the faces with their planes, and each vertex's neighbours along the edges.
      inline const hull_data *qh_write(
        const vec3 *points, std::size_t n, const qh_polys &polys, const uint32 *extra,
        std::size_t extra_count, uint32 dimension, fp64 volume, const vec3 &centroid,
        mem::arena_ref out, mem::arena_ref scratch
      ) {
        // The vertices: those the faces use, or `extra` when there are no faces.
        uint32 *remap = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          remap[i] = qh_none;
        }
        for( std::size_t i = 0; i < polys.verts.count; ++i ) {
          remap[polys.verts[i]] = 0;
        }
        for( std::size_t i = 0; i < extra_count; ++i ) {
          remap[extra[i]] = 0;
        }
        uint32 nv = 0;
        for( std::size_t i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            remap[i] = nv++;
          }
        }
        uint32 padded = ( nv + 3 ) & ~uint32( 3 );
        fp64  *x      = out.push_array<fp64>( padded );
        fp64  *y      = out.push_array<fp64>( padded );
        fp64  *z      = out.push_array<fp64>( padded );
        for( std::size_t i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            vec3 p      = points[i] - centroid;
            x[remap[i]] = p.x;
            y[remap[i]] = p.y;
            z[remap[i]] = p.z;
          }
        }
        for( uint32 i = nv; i < padded; ++i ) {
          x[i] = x[0];
          y[i] = y[0];
          z[i] = z[0];
        }

        // The faces, their planes through the moved vertices.
        uint32  nf      = uint32( polys.count() );
        vec3   *normals = out.push_array<vec3>( nf );
        fp64   *offsets = out.push_array<fp64>( nf );
        uint32 *ffirst  = out.push_array<uint32>( nf + 1 );
        uint32 *fverts  = out.push_array<uint32>( polys.verts.count );
        for( std::size_t i = 0; i < polys.verts.count; ++i ) {
          fverts[i] = remap[polys.verts[i]];
        }
        for( uint32 f = 0; f <= nf; ++f ) {
          ffirst[f] = polys.first[f];
        }
        for( uint32 f = 0; f < nf; ++f ) {
          normals[f] = polys.normals[f];
          fp64 o     = -DBL_MAX;
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            uint32 v = fverts[k];
            fp64   d = dot( normals[f], vec3( x[v], y[v], z[v] ) );
            o        = d > o ? d : o;
          }
          offsets[f] = o;
        }

        // Neighbours: each directed edge a -> b of a face gives a its neighbour b. A closed hull
        // has every edge in two faces, once each way, so each neighbour comes once. A flat
        // hull's two faces give each edge both ways in each; the first face alone is enough.
        // A segment's two ends are each other's neighbours.
        uint32 *vfirst = out.push_array_zeroed<uint32>( nv + 1 );
        uint32  scan   = dimension == 2 ? 1 : nf;
        for( uint32 f = 0; f < scan; ++f ) {
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            vfirst[fverts[k] + 1] += dimension == 2 ? 2 : 1;
          }
        }
        if( dimension == 1 ) {
          vfirst[1] = 1;
          vfirst[2] = 1;
        }
        for( uint32 v = 0; v < nv; ++v ) {
          vfirst[v + 1] += vfirst[v];
        }
        uint32 *vn   = out.push_array<uint32>( vfirst[nv] );
        uint32 *fill = scratch.push_array<uint32>( nv + 1 );
        for( uint32 v = 0; v <= nv; ++v ) {
          fill[v] = vfirst[v];
        }
        for( uint32 f = 0; f < scan; ++f ) {
          uint32 b = ffirst[f], e = ffirst[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            uint32 a      = fverts[k];
            uint32 c      = fverts[k + 1 < e ? k + 1 : b];
            vn[fill[a]++] = c;
            if( dimension == 2 ) {
              vn[fill[c]++] = a;
            }
          }
        }
        if( dimension == 1 ) {
          vn[0] = 1;
          vn[1] = 0;
        }

        hull_data *h         = out.push<hull_data>();
        h->x                 = x;
        h->y                 = y;
        h->z                 = z;
        h->normals           = normals;
        h->offsets           = offsets;
        h->face_first        = ffirst;
        h->face_vertices     = fverts;
        h->vertex_first      = vfirst;
        h->vertex_neighbours = vn;
        h->vertex_count      = nv;
        h->padded_count      = padded;
        h->face_count        = nf;
        h->dimension         = dimension;
        h->volume            = volume;
        h->centroid          = centroid;
        return h;
      }

      // ---- Flat input -------------------------------------------------------------------------

      // The convex polygon of points that lie in one plane (normal nrm, through points[a]): a
      // monotone chain in the plane's coordinates, dropping points on an edge.
      inline const hull_data *qh_flat(
        const vec3 *points, std::size_t n, uint32 a, uint32 b, const vec3 &nrm, fp64 eps,
        mem::arena_ref out, mem::arena_ref scratch
      ) {
        vec3    u   = norm( points[b] - points[a] );
        vec3    w   = cross( nrm, u );
        fp64   *pu  = scratch.push_array<fp64>( n );
        fp64   *pw  = scratch.push_array<fp64>( n );
        uint32 *idx = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          vec3 d = points[i] - points[a];
          pu[i]  = dot( d, u );
          pw[i]  = dot( d, w );
          idx[i] = uint32( i );
        }
        qh_sort( idx, n, pu, pw );

        // Lower then upper chain, counter-clockwise seen from +nrm. A point that doesn't turn
        // left by more than eps (from the line through the last two) is dropped.
        uint32     *chain = scratch.push_array<uint32>( 2 * n + 1 );
        std::size_t k     = 0;
        for( int pass = 0; pass < 2; ++pass ) {
          std::size_t base = k;
          for( std::size_t j = 0; j < n; ++j ) {
            uint32 i = pass == 0 ? idx[j] : idx[n - 1 - j];
            while( k >= base + 2 ) {
              uint32 p = chain[k - 2], q = chain[k - 1];
              fp64   ex = pu[q] - pu[p], ey = pw[q] - pw[p];
              fp64   fx = pu[i] - pu[p], fy = pw[i] - pw[p];
              fp64   l = sqrt( ex * ex + ey * ey );
              if( l > 0 && ( ex * fy - ey * fx ) / l > eps ) {
                break;
              }
              --k;
            }
            chain[k++] = i;
          }
          --k; // the last point starts the other chain
        }

        qh_polys polys( scratch );
        for( std::size_t i = 0; i < k; ++i ) {
          polys.verts.push( chain[i] );
        }
        polys.close( nrm );
        for( std::size_t i = k; i-- > 0; ) {
          polys.verts.push( chain[i] );
        }
        polys.close( -nrm );

        // The area centroid: a fan of triangles from the first vertex.
        vec3 c( 0, 0, 0 );
        fp64 area = 0;
        for( std::size_t i = 1; i + 1 < k; ++i ) {
          vec3 p0 = points[chain[0]], p1 = points[chain[i]], p2 = points[chain[i + 1]];
          fp64 t = dot( cross( p1 - p0, p2 - p0 ), nrm ) / 2;
          c += ( p0 + p1 + p2 ) * ( t / 3 );
          area += t;
        }
        c = area > 0 ? c / area : points[chain[0]];
        return qh_write( points, n, polys, nullptr, 0, 2, 0, c, out, scratch );
      }

      // ---- Quickhull --------------------------------------------------------------------------

      inline const hull_data *quickhull(
        const vec3 *points, std::size_t n, mem::arena_ref out, mem::arena_ref scratch
      ) {
        // The tolerance scales with the coordinates' size (Gregorius, "Implementing Quickhull").
        fp64 mx = 0, my = 0, mz = 0;
        for( std::size_t i = 0; i < n; ++i ) {
          mx = fabs( points[i].x ) > mx ? fabs( points[i].x ) : mx;
          my = fabs( points[i].y ) > my ? fabs( points[i].y ) : my;
          mz = fabs( points[i].z ) > mz ? fabs( points[i].z ) : mz;
        }
        fp64 eps = 3 * ( mx + my + mz ) * DBL_EPSILON;

        // The first simplex: the two furthest apart of the six axis extremes, the point furthest
        // from their line, the point furthest from their plane. Each smaller than eps means the
        // points are a point, a segment or flat.
        uint32 ext[6] = { 0, 0, 0, 0, 0, 0 };
        for( std::size_t i = 1; i < n; ++i ) {
          const vec3 &p = points[i];
          ext[0]        = p.x < points[ext[0]].x ? uint32( i ) : ext[0];
          ext[1]        = p.x > points[ext[1]].x ? uint32( i ) : ext[1];
          ext[2]        = p.y < points[ext[2]].y ? uint32( i ) : ext[2];
          ext[3]        = p.y > points[ext[3]].y ? uint32( i ) : ext[3];
          ext[4]        = p.z < points[ext[4]].z ? uint32( i ) : ext[4];
          ext[5]        = p.z > points[ext[5]].z ? uint32( i ) : ext[5];
        }
        uint32 i0 = ext[0], i1 = ext[1];
        fp64   best = -1;
        for( int a = 0; a < 6; ++a ) {
          for( int b = a + 1; b < 6; ++b ) {
            fp64 d = len( points[ext[b]] - points[ext[a]] );
            if( d > best ) {
              best = d;
              i0   = ext[a];
              i1   = ext[b];
            }
          }
        }
        if( best <= eps ) {
          uint32 one = 0;
          return qh_write( points, n, qh_polys( scratch ), &one, 1, 0, 0, points[0], out, scratch );
        }
        vec3   u  = norm( points[i1] - points[i0] );
        uint32 i2 = i0;
        best      = -1;
        for( std::size_t i = 0; i < n; ++i ) {
          fp64 d = qh_line_distance( points[i], points[i0], u );
          if( d > best ) {
            best = d;
            i2   = uint32( i );
          }
        }
        if( best <= eps ) {
          // A segment: its ends are the extremes along the line.
          uint32 lo = i0, hi = i0;
          for( std::size_t i = 0; i < n; ++i ) {
            fp64 t = dot( points[i] - points[i0], u );
            lo     = t < dot( points[lo] - points[i0], u ) ? uint32( i ) : lo;
            hi     = t > dot( points[hi] - points[i0], u ) ? uint32( i ) : hi;
          }
          uint32 ends[2] = { lo, hi };
          vec3   mid     = ( points[lo] + points[hi] ) * 0.5;
          return qh_write( points, n, qh_polys( scratch ), ends, 2, 1, 0, mid, out, scratch );
        }
        vec3   nrm = norm( cross( points[i1] - points[i0], points[i2] - points[i0] ) );
        uint32 i3  = i0;
        best       = -1;
        for( std::size_t i = 0; i < n; ++i ) {
          fp64 d = fabs( dot( points[i] - points[i0], nrm ) );
          if( d > best ) {
            best = d;
            i3   = uint32( i );
          }
        }
        if( best <= eps ) {
          return qh_flat( points, n, i0, i1, nrm, eps, out, scratch );
        }

        // The tetrahedron, wound so that each face looks away from the fourth corner.
        fm_mesh m( scratch, n );
        m.eps = eps;
        for( std::size_t i = 0; i < n; ++i ) {
          m.points.push( points[i] );
        }
        if( dot( points[i3] - points[i0], nrm ) > 0 ) {
          std::swap( i1, i2 );
        }
        uint32 f0 = m.add_face( i0, i1, i2 );
        uint32 f1 = m.add_face( i0, i3, i1 );
        uint32 f2 = m.add_face( i1, i3, i2 );
        uint32 f3 = m.add_face( i2, i3, i0 );
        // Each face's edge e borders the face that shares its two corners.
        uint32 tet[4] = { f0, f1, f2, f3 };
        for( int a = 0; a < 4; ++a ) {
          for( int e = 0; e < 3; ++e ) {
            uint32 p = m.faces[tet[a]].v[e], q = m.faces[tet[a]].v[( e + 1 ) % 3];
            for( int b = 0; b < 4; ++b ) {
              for( int k = 0; k < 3 && b != a; ++k ) {
                if( m.faces[tet[b]].v[k] == q && m.faces[tet[b]].v[( k + 1 ) % 3] == p ) {
                  m.faces[tet[a]].n[e] = tet[b];
                }
              }
            }
          }
        }

        // Each point goes on the list of the face it lies furthest above, if any.
        uint32 *next = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          next[i] = qh_none;
          if( i == i0 || i == i1 || i == i2 || i == i3 ) {
            continue;
          }
          uint32 face = qh_none;
          fp64   d    = eps;
          for( int a = 0; a < 4; ++a ) {
            fp64 x = m.distance( tet[a], points[i] );
            if( x > d ) {
              d    = x;
              face = tet[a];
            }
          }
          if( face != qh_none ) {
            next[i]                = m.faces[face].conflict;
            m.faces[face].conflict = uint32( i );
          }
        }

        // Faces in creation order: a face's points only ever move to newer faces, so one pass
        // over the growing list finishes the hull.
        for( uint32 f = 0; f < m.faces.count; ++f ) {
          if( !m.faces[f].alive || m.faces[f].conflict == qh_none ) {
            continue;
          }
          uint32 eye = qh_none;
          fp64   d   = -1;
          for( uint32 p = m.faces[f].conflict; p != qh_none; p = next[p] ) {
            fp64 x = m.distance( f, points[p] );
            if( x > d ) {
              d   = x;
              eye = p;
            }
          }
          m.find_horizon( f, points[eye] );

          // The visible faces' points, apart from the eye, need new faces.
          uint32 orphans = qh_none;
          for( std::size_t k = 0; k < m.visible.count; ++k ) {
            fm_face &vf = m.faces[m.visible[k]];
            for( uint32 p = vf.conflict; p != qh_none; ) {
              uint32 nx = next[p];
              if( p != eye ) {
                next[p] = orphans;
                orphans = p;
              }
              p = nx;
            }
            vf.conflict = qh_none;
          }

          uint32 first = m.add_cone( eye );
          uint32 last  = uint32( m.faces.count );
          for( uint32 p = orphans; p != qh_none; ) {
            uint32 nx   = next[p];
            uint32 face = qh_none;
            fp64   most = eps;
            for( uint32 g = first; g < last; ++g ) {
              fp64 x = m.distance( g, points[p] );
              if( x > most ) {
                most = x;
                face = g;
              }
            }
            if( face != qh_none ) {
              next[p]                = m.faces[face].conflict;
              m.faces[face].conflict = p;
            }
            p = nx;
          }
        }

        // Merge neighbouring triangles that lie in one plane: across an edge where neither
        // triangle's far corner is more than eps below the other's plane. Union-find, each group
        // named by its lowest face.
        std::size_t nf    = m.faces.count;
        uint32     *group = scratch.push_array<uint32>( nf );
        for( std::size_t f = 0; f < nf; ++f ) {
          group[f] = uint32( f );
        }
        for( uint32 f = 0; f < nf; ++f ) {
          if( !m.faces[f].alive ) {
            continue;
          }
          for( uint32 e = 0; e < 3; ++e ) {
            uint32 g = m.faces[f].n[e];
            if( g < f ) {
              continue;
            }
            uint32 ge    = m.edge_to( g, f );
            uint32 far_g = m.faces[g].v[( ge + 2 ) % 3];
            uint32 far_f = m.faces[f].v[( e + 2 ) % 3];
            if( m.distance( f, points[far_g] ) > -eps && m.distance( g, points[far_f] ) > -eps ) {
              uint32 a = f, b = g;
              while( group[a] != a ) {
                a = group[a];
              }
              while( group[b] != b ) {
                b = group[b];
              }
              if( a < b ) {
                group[b] = a;
              } else {
                group[a] = b;
              }
            }
          }
        }
        for( std::size_t f = 0; f < nf; ++f ) {
          uint32 r = uint32( f );
          while( group[r] != r ) {
            r = group[r];
          }
          group[f] = r;
        }

        // Each group's polygon: its boundary edges, chained end to start, from the first one
        // found; collinear corners dropped. The normal sums the triangles' area vectors.
        col::hash_map<uint64, uint32> step( scratch, nf );
        vec3                         *area  = scratch.push_array<vec3>( nf );
        uint32                       *start = scratch.push_array<uint32>( nf );
        for( std::size_t f = 0; f < nf; ++f ) {
          area[f]  = vec3( 0, 0, 0 );
          start[f] = qh_none;
        }
        for( uint32 f = 0; f < nf; ++f ) {
          if( !m.faces[f].alive ) {
            continue;
          }
          const fm_face &x = m.faces[f];
          uint32         r = group[f];
          area[r] += cross( points[x.v[1]] - points[x.v[0]], points[x.v[2]] - points[x.v[0]] );
          for( uint32 e = 0; e < 3; ++e ) {
            if( group[x.n[e]] != r ) {
              uint32 a = x.v[e], b = x.v[( e + 1 ) % 3];
              step.insert( ( uint64( r ) << 32 ) | a, b );
              start[r] = start[r] == qh_none ? a : start[r];
            }
          }
        }
        qh_polys polys( scratch );
        uint32  *loop = scratch.push_array<uint32>( n + 1 );
        for( uint32 r = 0; r < nf; ++r ) {
          if( start[r] == qh_none ) {
            continue;
          }
          std::size_t k = 0;
          uint32      v = start[r];
          do {
            loop[k++]  = v;
            uint32 *nx = step.find( ( uint64( r ) << 32 ) | v );
            v          = nx ? *nx : start[r];
          } while( v != start[r] && k <= n );
          std::size_t kept = 0;
          for( std::size_t i = 0; i < k; ++i ) {
            uint32 prev = loop[( i + k - 1 ) % k], cur = loop[i], nxt = loop[( i + 1 ) % k];
            if( qh_segment_distance( points[cur], points[prev], points[nxt] ) > eps ) {
              polys.verts.push( cur );
              ++kept;
            }
          }
          if( kept < 3 ) {
            polys.verts.count -= kept;
            continue;
          }
          polys.close( norm( area[r] ) );
        }

        // Volume and centroid: tetrahedra from a reference corner to each face's fan.
        vec3 o = points[polys.verts[0]];
        vec3 c( 0, 0, 0 );
        fp64 vol = 0;
        for( std::size_t f = 0; f < polys.count(); ++f ) {
          uint32 b = polys.first[f], e = polys.first[f + 1];
          vec3   p0 = points[polys.verts[b]];
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            vec3 p1 = points[polys.verts[k]], p2 = points[polys.verts[k + 1]];
            fp64 t = dot( p0 - o, cross( p1 - o, p2 - o ) ) / 6;
            c += ( o + p0 + p1 + p2 ) * ( t / 4 );
            vol += t;
          }
        }
        c = vol > 0 ? c / vol : o;
        return qh_write( points, n, polys, nullptr, 0, 3, vol, c, out, scratch );
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
