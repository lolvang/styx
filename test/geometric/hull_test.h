#pragma once

namespace styx {
  namespace hull_test {
    using namespace geometric;

    struct hull_check {
      bool euler;    // a solid's vertices - edges + faces == 2
      bool planar;   // every face's vertices on its plane
      bool convex;   // every face turns the same way round its normal
      bool contains; // every input point inside or on every face's plane
      bool support;  // the support function finds the furthest input point
      bool lean;     // make_hull_data's lean hull: for a solid an exact hull of some of the
                     // input points, within the tolerance of the full hull (pruned_hull below),
                     // for a flat hull the same hull (vertices, normals, neighbours, each face's
                     // walk its corners in order)
      int  edges;
      fp64 area;
    };

    inline vec3 vertex( const convex_hull &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

    // Whether the lean hull is the full one less its face lists and planes, bit for bit (its
    // neighbours may be in another order), and each
    // face's walk gives its corners in order (from the same first corner).
    inline bool same_hull( const convex_hull_placed &full, const hull_data_placed &lean ) {
      const convex_hull &h = *full.hull;
      const hull_data   &l = *lean.hull;
      if(
        l.vertex_count != h.vertex_count || l.padded_count != h.padded_count ||
        l.face_count != h.face_count || l.dimension != h.dimension || l.volume != h.volume ||
        l.area != h.area || l.mean_width != h.mean_width || lean.centroid != full.centroid
      ) {
        return false;
      }
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        if( l.x[v] != h.x[v] || l.y[v] != h.y[v] || l.z[v] != h.z[v] ) {
          return false;
        }
      }
      for( uint32 v = 0; v <= h.vertex_count; ++v ) {
        if( l.vertex_first[v] != h.vertex_first[v] ) {
          return false;
        }
      }
      // The same neighbours, the lean hull's in turn round each vertex (checked by the walks).
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
          bool found = false;
          for( uint32 j = h.vertex_first[v]; j < h.vertex_first[v + 1]; ++j ) {
            found = found || l.vertex_neighbours[j] == h.vertex_neighbours[k];
          }
          if( !found ) {
            return false;
          }
        }
      }
      uint32 ids[2048];
      for( uint32 f = 0; f < h.face_count; ++f ) {
        if( l.normals[f] != h.normals[f] ) {
          return false;
        }
        uint32 b = h.face_first[f], e = h.face_first[f + 1];
        if( geometric::helpers::hull_face( l, f, ids ) != e - b ) {
          return false;
        }
        for( uint32 k = b; k < e; ++k ) {
          if( ids[k - b] != h.face_vertices[k] ) {
            return false;
          }
        }
      }
      return true;
    }

    // The lean build's tolerance for these points: hull_default_tolerance of half their bounding
    // box diagonal (the hull's, as the hull holds the extreme points).
    inline fp64 lean_tolerance( const vec3 *points, usize n ) {
      vec3 lo = points[0], hi = points[0];
      for( usize i = 1; i < n; ++i ) {
        lo =
          vec3( fmin( lo.x, points[i].x ), fmin( lo.y, points[i].y ), fmin( lo.z, points[i].z ) );
        hi =
          vec3( fmax( hi.x, points[i].x ), fmax( hi.y, points[i].y ), fmax( hi.z, points[i].z ) );
      }
      return geometric::hull_default_tolerance * 0.5 * len( hi - lo );
    }

    // Whether a lean solid is sound. Its vertices are input points (to rounding), so inside the
    // full hull; each directed edge is in one face walk and V - E + F == 2; every vertex has
    // at least three neighbours (one with two, in the middle of a flat side, stops a climb); each
    // face is flat to rounding, its walk counter-clockwise round its normal, with no vertex above
    // it; every input point lies at most the tolerance above every face; and a climb from any
    // vertex reaches the top vertex.
    inline bool pruned_hull(
      const convex_hull_placed &full, const hull_data_placed &lean, const vec3 *points, usize n
    ) {
      const convex_hull &h     = *full.hull;
      const hull_data   &l     = *lean.hull;
      const fp64         tol   = lean_tolerance( points, n );
      const fp64         big   = 1 + len( full.centroid ) + tol / geometric::hull_default_tolerance;
      const fp64         round = 1e-12 * big;
      for( uint32 v = 0; v < l.vertex_count; ++v ) {
        const vec3 p     = vec3( l.x[v], l.y[v], l.z[v] ) + lean.centroid;
        bool       input = false;
        for( usize i = 0; i < n && !input; ++i ) {
          input = len( points[i] - p ) <= round;
        }
        if( !input || l.vertex_first[v + 1] - l.vertex_first[v] < 3 ) {
          return false;
        }
      }
      const uint32 directed = l.vertex_first[l.vertex_count];
      if( int( l.vertex_count ) - int( directed / 2 ) + int( l.face_count ) != 2 ) {
        return false;
      }
      uint32 ids[4096];
      uint32 walked = 0;
      for( uint32 f = 0; f < l.face_count; ++f ) {
        const uint32 count = geometric::helpers::hull_face( l, f, ids );
        if( count < 3 ) {
          return false;
        }
        walked += count;
        const vec3 nf    = l.normals[f];
        fp64       outer = -DBL_MAX, inner = DBL_MAX;
        vec3       area( 0, 0, 0 );
        for( uint32 k = 0; k < count; ++k ) {
          const vec3 p = vec3( l.x[ids[k]], l.y[ids[k]], l.z[ids[k]] );
          const vec3 q = vec3(
            l.x[ids[( k + 1 ) % count]], l.y[ids[( k + 1 ) % count]], l.z[ids[( k + 1 ) % count]]
          );
          outer = fmax( outer, dot( nf, p ) );
          inner = fmin( inner, dot( nf, p ) );
          area += cross( p, q );
        }
        if( outer - inner > round || dot( area, nf ) <= 0 ) {
          return false;
        }
        for( uint32 v = 0; v < l.vertex_count; ++v ) {
          if( dot( nf, vec3( l.x[v], l.y[v], l.z[v] ) ) - outer > round ) {
            return false;
          }
        }
        for( usize i = 0; i < n; ++i ) {
          if( dot( nf, points[i] - lean.centroid ) - outer > tol + round ) {
            return false;
          }
        }
      }
      if( walked != directed ) {
        return false;
      }
      xor_shift::Rng32 rng( 7 );
      for( int q = 0; q < 64; ++q ) {
        const vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        const fp64 best =
          geometric::helpers::hull_dot( l, geometric::helpers::hull_scan( l, d ), d );
        for( uint32 s = 0; s < l.vertex_count; s += 1 + l.vertex_count / 16 ) {
          if(
            geometric::helpers::hull_dot( l, geometric::helpers::hull_climb( l, s, d ), d ) != best
          ) {
            return false;
          }
        }
      }
      return true;
    }

    // `hint`: the interior hint h was built with, for the lean hull (hints may change face order).
    inline hull_check check_hull(
      const convex_hull_placed &full, const vec3 *points, usize n,
      hull_interior hint = hull_interior_unknown
    ) {
      const convex_hull &h   = *full.hull;
      hull_check         c   = { true, true, true, true, true, true, 0, 0 };
      fp64               big = 1;
      for( usize i = 0; i < n; ++i ) {
        big = len( points[i] ) > big ? len( points[i] ) : big;
      }
      fp64 tol       = 1e-9 * big;
      int  halfedges = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        uint32 b = h.face_first[f], e = h.face_first[f + 1];
        halfedges += int( e - b );
        // The face's plane offset: its corners' largest distance along the normal.
        fp64 offset = -DBL_MAX;
        for( uint32 k = b; k < e; ++k ) {
          fp64 d = dot( h.normals[f], vertex( h, h.face_vertices[k] ) );
          offset = d > offset ? d : offset;
        }
        for( uint32 k = b; k < e; ++k ) {
          vec3 p = vertex( h, h.face_vertices[k] );
          // The next two corners, wrapping round. Written with %: MSVC 19 at -O2 miscompiled
          // the form k + 2 < e ? k + 2 : b + ( k + 2 - e ) here into a read far out of bounds.
          vec3 q = vertex( h, h.face_vertices[b + ( k - b + 1 ) % ( e - b )] );
          vec3 r = vertex( h, h.face_vertices[b + ( k - b + 2 ) % ( e - b )] );
          if( fabs( dot( h.normals[f], p ) - offset ) > tol ) {
            c.planar = false;
          }
          if( dot( cross( q - p, r - q ), h.normals[f] ) <= 0 ) {
            c.convex = false;
          }
        }
        vec3 p0 = vertex( h, h.face_vertices[b] );
        for( uint32 k = b + 1; k + 1 < e; ++k ) {
          vec3 p1 = vertex( h, h.face_vertices[k] ), p2 = vertex( h, h.face_vertices[k + 1] );
          c.area += len( cross( p1 - p0, p2 - p0 ) ) / 2;
        }
        for( usize i = 0; i < n; ++i ) {
          if( dot( h.normals[f], points[i] - full.centroid ) - offset > tol ) {
            c.contains = false;
          }
        }
      }
      c.edges = halfedges / 2;
      if( h.dimension == 3 ) {
        c.euler = int( h.vertex_count ) - c.edges + int( h.face_count ) == 2;
      }
      mem::growing_arena     la( 1 << 16, 1 << 16, 1 << 28 );
      const hull_data_placed placed_l = make_hull_data( points, n, la, la, hint );
      const hull_data       *l        = placed_l.hull;
      c.lean =
        h.dimension == 3 ? pruned_hull( full, placed_l, points, n ) : same_hull( full, placed_l );
      shape            s = make_hull( placed_l.centroid, quat::identity(), l );
      xor_shift::Rng32 rng( 3 );
      for( int i = 0; i < 300; ++i ) {
        vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        fp64 best = -DBL_MAX;
        for( usize k = 0; k < n; ++k ) {
          best = dot( points[k], d ) > best ? dot( points[k], d ) : best;
        }
        // the lean hull never stands outside the points, and inside by at most its tolerance
        const fp64 lean_tol = h.dimension == 3 ? lean_tolerance( points, n ) : 0;
        const fp64 found    = dot( support( s, d ), d );
        if( found - best > tol * len( d ) || best - found > ( lean_tol + tol ) * len( d ) ) {
          c.support = false;
        }
      }
      return c;
    }

    inline void check_all( const hull_check &c ) {
      CHECK( c.euler );
      CHECK( c.planar );
      CHECK( c.convex );
      CHECK( c.contains );
      CHECK( c.support );
      CHECK( c.lean );
    }

    TEST_CASE( "hull: box corners with points inside and on the faces" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      vec3               points[808];
      usize              n = 0;
      for( int i = 0; i < 8; ++i ) {
        points[n++] = vec3( 5 + ( i & 1 ? 1 : -1 ), i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
      }
      for( int i = 0; i < 800; ++i ) {
        vec3 p( 5 + rng.drand( -1, 1 ), rng.drand( -2, 2 ), rng.drand( -3, 3 ) );
        if( i % 2 == 0 ) {
          // every other point on a face
          int ax = ( i / 2 ) % 3;
          if( ax == 0 ) {
            p.x = 5 + ( i & 4 ? 1 : -1 );
          } else if( ax == 1 ) {
            p.y = i & 4 ? 2 : -2;
          } else {
            p.z = i & 4 ? 3 : -3;
          }
        }
        points[n++] = p;
      }
      const convex_hull_placed placed_h = make_convex_hull( points, n, a, a );
      const convex_hull       *h        = placed_h.hull;
      REQUIRE( h != nullptr );
      CHECK( h->dimension == 3 );
      CHECK( h->vertex_count == 8 );
      CHECK( h->face_count == 6 );
      for( uint32 f = 0; f < h->face_count; ++f ) {
        CHECK( h->face_first[f + 1] - h->face_first[f] == 4 );
      }
      CHECK( fabs( h->volume - 48 ) < 1e-9 );
      CHECK( len( placed_h.centroid - vec3( 5, 0, 0 ) ) < 1e-12 );
      hull_check c = check_hull( placed_h, points, n );
      check_all( c );
      CHECK( c.edges == 12 );
      CHECK( fabs( c.area - 88 ) < 1e-9 );
      // each corner has three neighbours
      for( uint32 v = 0; v < h->vertex_count; ++v ) {
        CHECK( h->vertex_first[v + 1] - h->vertex_first[v] == 3 );
      }
    }

    // A hull's area and mean width from every layout and precision: the build's (the mean width
    // estimated for a solid) and refine_mean_width's exact one. The double layouts must agree
    // exactly on the build's values, the float ones to their rounding.
    struct hull_measures {
      fp64 area, estimate, exact;
      bool same;
    };

    inline bool within( fp64 a, fp64 b, fp64 tolerance ) {
      return std::fabs( a - b ) <= tolerance * ( 1 + std::fabs( b ) );
    }

    inline hull_measures measures_of( const vec3 *points, usize n ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      vec3f             *pf = a.push_array<vec3f>( n );
      for( usize i = 0; i < n; ++i ) {
        pf[i] = vec3f( fp32( points[i].x ), fp32( points[i].y ), fp32( points[i].z ) );
      }
      quickhull_options o;
      o.tolerance        = 0;
      convex_hull  *full = const_cast<convex_hull *>( make_convex_hull( points, n, a, a ).hull );
      hull_data    *lean = const_cast<hull_data *>( make_hull_data( points, n, a, a, o ).hull );
      polygon_hull *polys =
        const_cast<polygon_hull *>( make_polygon_hull( points, n, a, a, o ).hull );
      hull_dataf    *leanf = const_cast<hull_dataf *>( make_hull_dataf( pf, n, a, a, o ).hull );
      polygon_hullf *polysf =
        const_cast<polygon_hullf *>( make_polygon_hullf( pf, n, a, a, o ).hull );
      const hull_dataf   *conv    = convert_hull_dataf( *lean, a );
      const polygon_hull *widened = convert_polygon_hull( *polysf, a );
      hull_measures       m       = { full->area, full->mean_width, 0, true };
      m.same = lean->area == m.area && lean->mean_width == m.estimate && polys->area == m.area &&
               polys->mean_width == m.estimate && conv->area == m.area &&
               conv->mean_width == m.estimate && leanf->area == polysf->area &&
               leanf->mean_width == polysf->mean_width && widened->area == polysf->area &&
               widened->mean_width == polysf->mean_width && within( leanf->area, m.area, 1e-6 ) &&
               within( leanf->mean_width, m.estimate, 1e-6 );
      refine_mean_width( *full, a );
      refine_mean_width( *lean, a );
      refine_mean_width( *polys, a );
      refine_mean_width( *leanf, a );
      refine_mean_width( *polysf, a );
      m.exact = full->mean_width;
      m.same  = m.same && within( lean->mean_width, m.exact, 1e-12 ) &&
                within( polys->mean_width, m.exact, 1e-12 ) &&
                within( leanf->mean_width, m.exact, 1e-6 ) &&
                within( polysf->mean_width, m.exact, 1e-6 );
      // through a shape: the hull it points to, in place
      lean->mean_width = m.estimate;
      refine_mean_width( make_hull( vec3( 1, 2, 3 ), quat(), lean, 0.5 ), a );
      m.same = m.same && lean->mean_width == polys->mean_width;
      return m;
    }

    TEST_CASE( "hull: area and mean width" ) {
      // A box of 2 by 4 by 6, off the origin: A = 2 ( 8 + 24 + 12 ), w = ( 2 + 4 + 6 ) / 2.
      vec3 box[8];
      for( int i = 0; i < 8; ++i ) {
        box[i] = vec3( 5 + ( i & 1 ? 1 : -1 ), i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
      }
      hull_measures m = measures_of( box, 8 );
      CHECK( m.same );
      CHECK( std::fabs( m.area - 88 ) < 1e-12 );
      CHECK( std::fabs( m.exact - 6 ) < 1e-12 );
      CHECK( std::fabs( m.estimate - 6 ) < 6 * 0.025 );
      // A flat square of side 2: A = 2 * 4 (both sides), w = a quarter of the perimeter, exact.
      vec3 square[4] = { vec3( 1, 7, 1 ), vec3( -1, 7, 1 ), vec3( -1, 7, -1 ), vec3( 1, 7, -1 ) };
      m              = measures_of( square, 4 );
      CHECK( m.same );
      CHECK( std::fabs( m.area - 8 ) < 1e-12 );
      CHECK( std::fabs( m.estimate - 2 ) < 1e-12 );
      CHECK( m.exact == m.estimate );
      // A segment of length 3: A = 0, w = 1.5; a point has neither.
      vec3 segment[3] = { vec3( 0, 0, 0 ), vec3( 1, 2, 2 ), vec3( 0.5, 1, 1 ) };
      m               = measures_of( segment, 3 );
      CHECK( m.same );
      CHECK( m.area == 0 );
      CHECK( std::fabs( m.estimate - 1.5 ) < 1e-12 );
      CHECK( m.exact == m.estimate );
      vec3 point[2] = { vec3( 1, 2, 3 ), vec3( 1, 2, 3 ) };
      m             = measures_of( point, 2 );
      CHECK( m.same );
      CHECK( m.area == 0 );
      CHECK( m.estimate == 0 );
      // Points on a unit sphere: an inscribed hull's A and w stay below the sphere's 4 pi and 2,
      // and approach them; the estimate is within 0.2% of the exact value on a round hull.
      xor_shift::Rng32 rng( 3 );
      vec3             sphere[2000];
      for( int i = 0; i < 2000; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 || len( d ) > 1 );
        sphere[i] = norm( d ) + vec3( 0, 0, 2 );
      }
      m = measures_of( sphere, 2000 );
      CHECK( m.same );
      CHECK( m.area < 4 * M_PI );
      CHECK( m.area > 4 * M_PI * 0.995 );
      CHECK( m.exact < 2 );
      CHECK( m.exact > 2 * 0.995 );
      CHECK( std::fabs( m.estimate - m.exact ) < 0.002 * m.exact );
    }

    TEST_CASE( "hull: a grid of points with points on its edges" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      vec3               points[125];
      usize              n = 0;
      for( int x = 0; x < 5; ++x ) {
        for( int y = 0; y < 5; ++y ) {
          for( int z = 0; z < 5; ++z ) {
            points[n++] = vec3( x, y, z );
          }
        }
      }
      const convex_hull_placed placed_h = make_convex_hull( points, n, a, a );
      const convex_hull       *h        = placed_h.hull;
      CHECK( h->vertex_count == 8 );
      CHECK( h->face_count == 6 );
      CHECK( fabs( h->volume - 64 ) < 1e-9 );
      check_all( check_hull( placed_h, points, n ) );
    }

    inline void sphere_and_rings( int points, int prisms ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 5 );
      vec3               sphere[1000];
      for( int i = 0; i < points; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 );
        sphere[i] = norm( d );
      }
      const convex_hull_placed placed_h = make_convex_hull( sphere, usize( points ), a, a );
      const convex_hull       *h        = placed_h.hull;
      CHECK( h->vertex_count == uint32( points ) );
      CHECK( h->volume < 4 * M_PI / 3 );
      CHECK( h->volume > 4 * M_PI / 3 * ( points >= 1000 ? 0.97 : 0.9 ) );
      check_all( check_hull( placed_h, sphere, usize( points ) ) );

      // A 64-sided prism: two 64-gons and 64 rectangles.
      vec3 rings[128];
      for( int i = 0; i < 64; ++i ) {
        fp64 t           = 2 * M_PI * i / 64;
        rings[2 * i]     = vec3( cos( t ), -1, sin( t ) );
        rings[2 * i + 1] = vec3( cos( t ), 1, sin( t ) );
      }
      const convex_hull_placed placed_p = make_convex_hull( rings, 128, a, a );
      const convex_hull       *p        = placed_p.hull;
      CHECK( p->vertex_count == 128 );
      CHECK( p->face_count == 66 );
      CHECK( fabs( p->volume - 2 * 32 * sin( 2 * M_PI / 64 ) ) < 1e-9 );
      check_all( check_hull( placed_p, rings, 128 ) );

      // Rotated, scaled prisms on 16- to 256-gons: Quickhull splits a cap into thin triangles
      // between neighbouring rim points, whose planes are poor; the merge must still join the
      // whole cap. Before the merge judged by the better-shaped triangle's plane, about half of
      // these kept a cap split in two.
      vec3 big[512];
      for( int k = 0; k < prisms; ++k ) {
        const int  sides = 16 << ( k % 5 );
        const fp64 r = rng.drand( 0.3, 1.5 ), y = rng.drand( 0.3, 1.5 );
        const quat q = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        for( int i = 0; i < sides; ++i ) {
          fp64 t         = 2 * M_PI * i / sides;
          big[2 * i]     = rotate( vec3( r * cos( t ), -y, r * sin( t ) ), q );
          big[2 * i + 1] = rotate( vec3( r * cos( t ), y, r * sin( t ) ), q );
        }
        const convex_hull_placed placed_b = make_convex_hull( big, 2 * sides, a, a );
        const convex_hull       *b        = placed_b.hull;
        CHECK( b->vertex_count == uint32( 2 * sides ) );
        CHECK( b->face_count == uint32( sides + 2 ) );
        check_all( check_hull( placed_b, big, 2 * sides ) );
      }
    }

    TEST_CASE( "hull: points on a sphere and two rings" ) { sphere_and_rings( 300, 10 ); }

    inline void interior_hints( int count, usize from ) {
      // From a few hundred points the passes that drop inside points run (on CPUs with
      // AVX-512 the filter too); every hint must give the same hull, even a wrong one. `from`,
      // if not 0, starts the broad phase and the filter at that many points, so a small cloud
      // runs them too.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      static vec3        cloud[2000];
      for( int i = 0; i < count; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) > 1 || len( d ) < 0.1 );
        // The first half inside a ball, the second on its sphere.
        cloud[i] = i < count / 2 ? d : norm( d );
      }
      const hull_interior hints[3] =
        { hull_interior_unknown, hull_interior_none, hull_interior_some };
      for( int set = 0; set < 2; ++set ) {
        // The ball with its sphere, then the sphere alone.
        const vec3        *pts   = set == 0 ? cloud : cloud + count / 2;
        const usize        n     = usize( set == 0 ? count : count / 2 );
        const convex_hull *first = nullptr;
        for( hull_interior hint : hints ) {
          quickhull_options qh;
          qh.interior = hint;
          if( from > 0 ) {
            qh.broad_points  = from;
            qh.filter_points = from;
          }
          const convex_hull_placed placed_h = make_convex_hull( pts, n, a, a, qh );
          const convex_hull       *h        = placed_h.hull;
          check_all( check_hull( placed_h, pts, n, hint ) );
          if( first == nullptr ) {
            first = h;
            continue;
          }
          CHECK( h->vertex_count == first->vertex_count );
          CHECK( h->face_count == first->face_count );
          CHECK( fabs( h->volume - first->volume ) <= 1e-12 * first->volume );
        }
      }
    }

    TEST_CASE( "hull: the interior hint changes nothing but the speed" ) {
      interior_hints( 400, 64 );
    }

    TEST_CASE( "hull: the climbing support and its start table" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      // Points on a sphere (some left out within the lean build's tolerance) and a prism on a
      // 256-gon (its caps link vertices only along the rim, the climb's longest walks), and a
      // sphere below every level's limit, which scans but has its table too. Whether the bigger
      // two climb in hull_support depends on the level's limit, so the climb is also checked
      // directly.
      vec3 sphere[1000], prism[512], few[24];
      for( int i = 0; i < 1000; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 || len( d ) > 1 );
        sphere[i] = norm( d );
        if( i < 24 ) {
          few[i] = sphere[i];
        }
      }
      for( int i = 0; i < 256; ++i ) {
        fp64 t           = 2 * M_PI * i / 256;
        prism[2 * i]     = vec3( cos( t ), -0.5, sin( t ) );
        prism[2 * i + 1] = vec3( cos( t ), 0.5, sin( t ) );
      }
      const hull_data_placed placed_under = make_hull_data( few, 24, a, a );
      const hull_data       *under        = placed_under.hull;
      CHECK( !geometric::helpers::hull_climbs( *under ) );
      // The prism's rim bulges less than the lean build's tolerance between neighbours, so the
      // build would leave rim points out; it is built exact (tolerance 0), to keep all 512.
      const hull_data_placed placed_exact_prism =
        make_hull_data( prism, 512, a, a, hull_interior_unknown, 0 );
      const hull_data *exact_prism = placed_exact_prism.hull;
      const hull_data *hulls[3] = { make_hull_data( sphere, 1000, a, a ).hull, exact_prism, under };
      for( const hull_data *h : hulls ) {
        CHECK(
          geometric::helpers::hull_climbs( *h ) ==
          ( h != under && h->vertex_count >= geometric::hull_climb_vertices )
        );
        for( int i = 0; i < 27; ++i ) {
          vec3 d( fp64( i / 9 - 1 ), fp64( i / 3 % 3 - 1 ), fp64( i % 3 - 1 ) );
          if( i != 13 ) {
            CHECK(
              geometric::helpers::hull_dot( *h, h->starts[i], d ) ==
              geometric::helpers::hull_dot( *h, geometric::helpers::hull_scan( *h, d ), d )
            );
          }
        }
        // Every climb reaches the scan's distance, cold, warm from the last answer, and warm
        // from a random or invalid index; each answer is the vertex it names.
        uint32 warm = geometric::helpers::hull_no_warm;
        int    bad  = 0;
        for( int q = 0; q < 2000; ++q ) {
          vec3       d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          const fp64 best =
            geometric::helpers::hull_dot( *h, geometric::helpers::hull_scan( *h, d ), d );
          const uint32 tries[3] =
            { warm, uint32( rng.drand( 0, h->vertex_count - 1e-9 ) ), h->vertex_count + 5 };
          for( const uint32 w : tries ) {
            geometric::helpers::hull_support_res r =
              geometric::helpers::hull_support_from( *h, d, w );
            bad += geometric::helpers::hull_dot( *h, r.vertex, d ) != best;
            bad += r.point != vec3( h->x[r.vertex], h->y[r.vertex], h->z[r.vertex] );
          }
          bad +=
            geometric::helpers::hull_support( *h, d ) !=
            geometric::helpers::hull_support_from( *h, d, geometric::helpers::hull_no_warm ).point;
          // the climb itself, whatever the limit
          const uint32 start = uint32( rng.drand( 0, h->vertex_count - 1e-9 ) );
          const uint32 v     = geometric::helpers::hull_climb( *h, start, d );
          bad += geometric::helpers::hull_dot( *h, v, d ) != best;
          warm = geometric::helpers::hull_support_from( *h, d, warm ).vertex;
        }
        CHECK( bad == 0 );
        // d = 0 gives a vertex too
        CHECK(
          geometric::helpers::hull_support_from(
            *h, vec3( 0, 0, 0 ), geometric::helpers::hull_no_warm
          )
            .vertex < h->vertex_count
        );
      }
    }

    TEST_CASE( "hull: flat, collinear and repeated points" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      CHECK( make_convex_hull( nullptr, 0, a, a ).hull == nullptr );
      CHECK( make_hull_data( nullptr, 0, a, a ).hull == nullptr );

      // A square in a tilted plane, with points inside and on its edges.
      quat q = norm( quat( 0.2, 0.4, -0.3, 0.8 ) );
      vec3 flat[40];
      for( int i = 0; i < 40; ++i ) {
        fp64 u  = i < 4 ? ( i & 1 ? 1 : -1 ) : ( i % 7 ) / 3.5 - 1;
        fp64 v  = i < 4 ? ( i & 2 ? 1 : -1 ) : ( i % 5 ) / 2.0 - 1;
        flat[i] = vec3( 1, 2, 3 ) + rotate( vec3( u, 0, v ), q );
      }
      const convex_hull_placed placed_f = make_convex_hull( flat, 40, a, a );
      const convex_hull       *f        = placed_f.hull;
      CHECK( f->dimension == 2 );
      CHECK( f->vertex_count == 4 );
      CHECK( f->face_count == 2 );
      CHECK( dot( f->normals[0], f->normals[1] ) < -0.999999 );
      CHECK( len( placed_f.centroid - vec3( 1, 2, 3 ) ) < 1e-12 );
      check_all( check_hull( placed_f, flat, 40 ) );

      vec3 line[10];
      for( int i = 0; i < 10; ++i ) {
        line[i] = vec3( 1, 2, 3 ) * ( i * 0.25 - 1 );
      }
      const convex_hull_placed placed_l = make_convex_hull( line, 10, a, a );
      const convex_hull       *l        = placed_l.hull;
      CHECK( l->dimension == 1 );
      CHECK( l->vertex_count == 2 );
      CHECK( l->face_count == 0 );
      CHECK( len( placed_l.centroid - vec3( 1, 2, 3 ) * 0.125 ) < 1e-12 );
      check_all( check_hull( placed_l, line, 10 ) );

      vec3 same[5] =
        { vec3( 1, 1, 1 ), vec3( 1, 1, 1 ), vec3( 1, 1, 1 ), vec3( 1, 1, 1 ), vec3( 1, 1, 1 ) };
      const convex_hull_placed placed_s = make_convex_hull( same, 5, a, a );
      const convex_hull       *s        = placed_s.hull;
      CHECK( s->dimension == 0 );
      CHECK( s->vertex_count == 1 );
      CHECK( len( placed_s.centroid - vec3( 1, 1, 1 ) ) == 0 );
    }

    TEST_CASE( "hull: a placed, rotated and rounded hull shape" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 9 );
      vec3               points[50];
      for( int i = 0; i < 50; ++i ) {
        points[i] = vec3( rng.drand( -1, 2 ), rng.drand( -2, 1 ), rng.drand( 0, 3 ) );
      }
      const hull_data_placed placed_h = make_hull_data( points, 50, a, a );
      const hull_data       *h        = placed_h.hull;
      vec3                   at( 4, -1, 2 );
      quat                   q  = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      fp64                   r  = 0.25;
      shape                  s  = make_hull( at, q, h, r );
      bool                   ok = true;
      for( int i = 0; i < 200; ++i ) {
        vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        fp64 best = -DBL_MAX;
        for( int k = 0; k < 50; ++k ) {
          vec3 p = at + rotate( points[k] - placed_h.centroid, q );
          best   = dot( p, d ) > best ? dot( p, d ) : best;
        }
        if( fabs( dot( support( s, d ), d ) - ( best + r * len( d ) ) ) > 1e-9 ) {
          ok = false;
        }
      }
      CHECK( ok );
    }

    TEST_CASE( "hull: needles, slivers and a start that misses a corner" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );

      // Two pairs of points 1e-10 apart, rotated: a needle. The plane through three of them is
      // a sliver's, its normal good to about 1e-6, and one of those three measured furthest
      // from it: the first tetrahedron had a vertex twice, the full hull a face with a corner
      // twice and the lean one no vertices at all.
      vec3 needle[4] =
        { vec3( -0.63443506965853369, 0.76593839690530718, 0.10406975801595625 ),
          vec3( -0.63443506961036888, 0.76593839693972854, 0.1040697580830728 ),
          vec3( 0.0060998953758062292, -0.67547845418182439, -0.73735449358672578 ),
          vec3( 0.0060998953379034432, -0.67547845413659824, -0.73735449350463433 ) };
      check_all( check_hull( make_convex_hull( needle, 4, a, a ), needle, 4 ) );
      a.reset();

      // A tetrahedron 1 long and 0.1 thick, each corner a cluster of points within 1e-6 of it,
      // rotated. On some rotations none of the broad phase's 26 extremes is the fourth corner,
      // and the first tetrahedron took a copy of another corner 1e-6 off its plane: a corner of
      // the first tetrahedron stays a vertex, so the lean hull had a needle there. It has the
      // four corners.
      xor_shift::Rng32 rng( 23 );
      static vec3      tet[300];
      int              corners = 0;
      for( int k = 0; k < 24; ++k ) {
        const quat q = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        const vec3 c[4] =
          { vec3( 0, 0, 0 ), vec3( 1, 0, 0 ), vec3( 0.5, 0.1, 0 ), vec3( 0.5, 0, 0.1 ) };
        for( int i = 0; i < 300; ++i ) {
          const vec3 j = vec3( rng.drand( 0, 1 ), rng.drand( 0, 1 ), rng.drand( 0, 1 ) ) * 1e-6;
          tet[i]       = rotate( c[i % 4] + ( i >= 4 ? j : vec3( 0, 0, 0 ) ), q );
        }
        corners += make_hull_data( tet, 300, a, a ).hull->vertex_count == 4 ? 1 : 0;
        check_all( check_hull( make_convex_hull( tet, 300, a, a ), tet, 300 ) );
        a.reset();
      }
      CHECK( corners == 24 );

      // Points on a cube's surface, rotated. Thin triangles' planes are only good to about eps
      // over their shape, and the exact merge left one such coplanar triangle out of the side
      // round it: the side's outline then had a vertex with two neighbours, where a climb
      // stopped (pruned_hull checks both).
      static vec3      cube[3000];
      xor_shift::Rng32 crng( 10 * 7919 + 3000 * 31 + 2 );
      for( int k = 0; k < 15; ++k ) {
        crng.drand( -1, 1 ); // the checker this input comes from drew five centres first
      }
      // Each draw in its own statement: the order a constructor's arguments are evaluated in is
      // the compiler's, and the failing input is clang's (left to right).
      for( int i = 0; i < 3000; ++i ) {
        const fp64 x = crng.drand( -1, 1 ), y = crng.drand( -1, 1 ), z = crng.drand( -1, 1 );
        vec3       d( x, y, z );
        const fp64 side = crng.drand( 0, 1 ) < 0.5 ? -1 : 1;
        if( i % 3 == 0 ) {
          d.x = side;
        } else if( i % 3 == 1 ) {
          d.y = side;
        } else {
          d.z = side;
        }
        cube[i] = d;
      }
      const fp64 qw = crng.drand( -1, 1 ), qx = crng.drand( -1, 1 ), qy = crng.drand( -1, 1 );
      const fp64 qz = crng.drand( -1, 1 );
      const quat cq = norm( quat( qw, qx, qy, qz ) );
      for( vec3 &p : cube ) {
        p = rotate( p, cq );
      }
      check_all( check_hull( make_convex_hull( cube, 3000, a, a ), cube, 3000 ) );
    }

    TEST_CASE( "hull: a scanned box with exact corners" ) {
      // A box with its 8 corners exact and 400 side points with noise of 1e-4 across their
      // sides: the lean hull leaves every side point out, as each lies within its tolerance of a
      // side. A side is two triangles in one plane and a point over one stands as far above the
      // other, which the hand-out took first: the point then counted as outside and became a
      // vertex (14 instead of 8). Below the broad phase the start took the noisiest side point
      // as a corner instead (manifold_test's box).
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      static vec3        pts[408];
      int                boxes = 0;
      for( uint32 seed = 11; seed < 19; ++seed ) {
        xor_shift::Rng32 rng( seed );
        uint32           n = 0;
        for( int k = 0; k < 8; ++k ) {
          pts[n++] = vec3( k & 1 ? 1 : -1, k & 2 ? 0.6 : -0.6, k & 4 ? 0.4 : -0.4 );
        }
        for( int k = 0; k < 400; ++k ) {
          const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -0.6, 0.6 ), z = rng.drand( -0.4, 0.4 );
          vec3       p( x, y, z );
          const fp64 side = ( k / 3 ) % 2 ? 1 : -1;
          const fp64 j    = rng.drand( -1e-4, 1e-4 );
          if( k % 3 == 0 ) {
            p.x = side + j;
          } else if( k % 3 == 1 ) {
            p.y = side * 0.6 + j;
          } else {
            p.z = side * 0.4 + j;
          }
          pts[n++] = p;
        }
        const hull_data_placed placed_h = make_hull_data( pts, n, a, a );
        const hull_data       *h        = placed_h.hull;
        boxes += h->vertex_count == 8 && h->face_count == 6 ? 1 : 0;
        a.reset();
      }
      CHECK( boxes == 8 );
    }

    inline void random_clouds( int seeds ) {
      // Clouds of a few to a few hundred points: filling a cube, gaussian, a stretched and
      // flattened gaussian, five tight clusters, and a long thin one (500 times longer than
      // wide) whose four-point hulls are slivers thinner than the lean build's tolerance.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 29 );
      vec3               pts[300];
      for( int kind = 0; kind < 5; ++kind ) {
        for( usize n : { 4, 5, 6, 8, 12, 20, 40, 100, 300 } ) {
          for( int seed = 0; seed < seeds; ++seed ) {
            vec3 centre[5];
            for( vec3 &c : centre ) {
              c = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            }
            for( usize i = 0; i < n; ++i ) {
              const vec3 u( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
              const vec3 g(
                u.x + rng.drand( -1, 1 ), u.y + rng.drand( -1, 1 ), u.z + rng.drand( -1, 1 )
              );
              switch( kind ) {
                case 0: {
                  pts[i] = u;
                } break;
                case 1: {
                  pts[i] = g;
                } break;
                case 2: {
                  pts[i] = vec3( 4 * g.x, g.y, 0.1 * g.z );
                } break;
                case 3: {
                  pts[i] = centre[i % 5] + g * 0.05;
                } break;
                default: {
                  pts[i] = vec3( u.x, u.y * u.y * u.y, 500 * u.z );
                } break;
              }
            }
            const convex_hull_placed placed_h = make_convex_hull( pts, n, a, a );
            const convex_hull       *h        = placed_h.hull;
            CAPTURE( kind );
            CAPTURE( n );
            check_all( check_hull( placed_h, pts, n ) );
            a.reset();
          }
        }
      }
    }

    TEST_CASE( "hull: random clouds, few points and thin ones" ) { random_clouds( 1 ); }

    TEST_CASE( "hull: the plain build gives a box's hull" ) {
      // Below plain_points the lean build runs on plain arrays (qh_plain). On simple shapes,
      // exact and noisy, it gives the box's corners, one face per side when exact, and a sound
      // lean hull.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 5 );
      vec3               pts[64];
      for( int kind = 0; kind < 6; ++kind ) {
        usize n = 0;
        // a box's corners, then its edge and side middles
        for( int x = -1; x <= 1; ++x ) {
          for( int y = -1; y <= 1; ++y ) {
            for( int z = -1; z <= 1; ++z ) {
              const bool corner = x != 0 && y != 0 && z != 0;
              if( ( corner || kind >= 2 ) && ( x != 0 || y != 0 || z != 0 ) ) {
                pts[n++] = vec3( x, 0.5 * y, 0.25 * z );
              }
            }
          }
        }
        // 0, 2: exact; 1, 3: jittered by 1e-5; 4: every point twice, 1e-9 apart; 5: turned
        const fp64 jitter = kind == 1 || kind == 3 ? 1e-5 : 0;
        for( usize i = 0; i < n; ++i ) {
          pts[i] += vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) * jitter;
        }
        if( kind == 4 ) {
          for( usize i = 0, m = n; i < m; ++i ) {
            pts[n++] = pts[i] + vec3( 1e-9, -1e-9, 1e-9 );
          }
        }
        if( kind == 5 ) {
          const quat q = norm( quat( 1, 2, 3, 4 ) );
          for( usize i = 0; i < n; ++i ) {
            pts[i] = rotate( pts[i], q );
          }
        }
        geometric::quickhull_options lean;
        lean.plain_points = 0;
        geometric::quickhull_options measured;
        measured.measure_error               = true;
        const hull_data_reported plain       = make_hull_data_reported( pts, n, a, a, measured );
        const hull_data_reported own         = make_hull_data_reported( pts, n, a, a, lean );
        const convex_hull_placed placed_full = make_convex_hull( pts, n, a, a );
        const convex_hull       *full        = placed_full.hull;
        CAPTURE( kind );
        // The corners only: the side points lie within the tolerance. But the build starts from
        // 4 of the points furthest out, and jittered side points can be among those (either
        // build keeps some in about 45 % of the seeds).
        const uint32 started = kind == 3 ? 4 : 0;
        CHECK( plain.hull->vertex_count >= 8 );
        CHECK( plain.hull->vertex_count <= 8 + started );
        CHECK( own.hull->vertex_count <= 8 + started );
        if( jitter == 0 ) {
          // exact sides are one face each; with doubled corners the lean build splits two
          CHECK( plain.hull->face_count == 6 );
        }
        // what it left out stands out by no more than the jitter allows
        CHECK( plain.report.error <= 4 * jitter + 1e-8 );
        CHECK( pruned_hull( placed_full, { plain.hull, plain.centroid }, pts, n ) );
        a.reset();
      }
    }

    // Whether each edge of a solid goes from one vertex to another once, and once back, and every
    // vertex has three or more.
    inline bool hull_closed( const hull_data &h ) {
      bool closed = 2 * ( h.vertex_count + h.face_count ) == h.vertex_first[h.vertex_count] + 4;
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        closed = closed && h.vertex_first[v + 1] - h.vertex_first[v] >= 3;
        for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
          const uint32 to    = h.vertex_neighbours[k];
          uint32       there = 0, back = 0;
          for( uint32 i = h.vertex_first[v]; i < h.vertex_first[v + 1]; ++i ) {
            there += h.vertex_neighbours[i] == to ? 1 : 0;
          }
          for( uint32 i = h.vertex_first[to]; i < h.vertex_first[to + 1]; ++i ) {
            back += h.vertex_neighbours[i] == v ? 1 : 0;
          }
          closed = closed && there == 1 && back == 1;
        }
      }
      return closed;
    }

    // Builds the lean hull in both ways, and checks that it closes and holds the points.
    inline void check_closed( const vec3 *p, usize n, mem::arena_ref a ) {
      for( int way = 0; way < 2; ++way ) {
        geometric::quickhull_options o;
        o.tolerance = 1e-9;
        if( way == 1 ) {
          o.plain_points = 0;
        }
        const hull_data_placed h = make_hull_data( p, n, a, a, o );
        CAPTURE( way );
        CAPTURE( n );
        REQUIRE( h.hull->dimension == 3 );
        CHECK( hull_closed( *h.hull ) );
        fp64 above = 0;
        for( uint32 f = 0; f < h.hull->face_count; ++f ) {
          const uint32 k = h.hull->face_edges[2 * f];
          const vec3   on( h.hull->x[k], h.hull->y[k], h.hull->z[k] );
          for( usize i = 0; i < n; ++i ) {
            above = std::fmax( above, dot( h.hull->normals[f], p[i] - h.centroid - on ) );
          }
        }
        CHECK( above < 1e-7 );
      }
    }

    TEST_CASE( "hull: points in one plane but for rounding give a closed hull" ) {
      // Which side of a face's plane such a point is on is rounding, and may differ between two
      // faces of one plane. These broke the plain build (the first) and the lean one: edges without
      // a way back, or two of them between the same vertices.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const vec3         plane[] = {
        vec3( 5.346235752346102, 1.3895665024023245, -1.1910395533027656 ),
        vec3( 5.09590361615967, 1.1021284948499661, -1.1963454899421544 ),
        vec3( 5.155259953878625, 2.010859398127592, -1.2 ),
        vec3( 5.341678592887765, 1.980756848046376, -1.2 ),
        vec3( 5.186103010293854, 1.982643688284547, -0.7999999999999999 ),
        vec3( 5.487402377956411, 1.7026427377409352, -1.2 ),
        vec3( 5.4821169221735655, 1.799951227938391, -0.9280821355733532 ),
        vec3( 5.346235752346103, 1.943115708151916, -0.8 ),
        vec3( 5.425373302797763, 1.8255864988232946, -0.8 ),
        vec3( 5.346235752346103, 1.9582010984460398, -0.8243657670330361 ),
        vec3( 5.346235752346103, 1.978800259046544, -1.1789852373934369 ),
        vec3( 5.397108820529616, 1.9569582132490433, -0.9443905384987533 ),
      };
      const vec3 folded[] = {
        vec3( 0.11130414936004923, 0.26310062644349275, 0.09363427244755296 ),
        vec3( 0.6759431848849236, 0.401518135345287, 0.40276496148443214 ),
        vec3( -0.7284003776089488, -0.9226524126822795, -0.8045856443857491 ),
        vec3( 1.0293401688102626, -0.6037811645197417, 0.43661697013027273 ),
        vec3( -0.2111470418627479, -0.1922351109286532, -0.2512871527213658 ),
        vec3( 1.014811537456237, -0.5900620884687118, 0.4311890031770527 ),
        vec3( 0.024071703536901357, -0.3573939511459161, -0.8714143650703322 ),
        vec3( -0.19521172968867068, -0.2196859815537595, -0.43079589965137066 ),
      };
      const vec3 flap[] = {
        vec3( 5.748792049387263, 15.397109831602076, -8.683162710015562 ),
        vec3( 6.5372878418776486, 15.543896126197838, -9.107533977257589 ),
        vec3( 5.712459209869875, 15.450404427425516, -8.72032996000474 ),
        vec3( 7.426536133622458, 15.773900893070055, -9.647011726969875 ),
        vec3( 5.244806152483012, 15.204327573962948, -9.596100150667436 ),
        vec3( 5.739375942381246, 15.443270199616583, -8.723346328053873 ),
        vec3( 5.702369348868259, 15.781097486181675, -9.21635321820404 ),
      };
      check_closed( plane, 12, a );
      check_closed( folded, sizeof( folded ) / sizeof( vec3 ), a );
      check_closed( flap, sizeof( flap ) / sizeof( vec3 ), a );

      // Random points on a turned box's sides and edges, and the same two or three times, each off
      // by rounding.
      xor_shift::Rng32 rng( 11 );
      vec3             p[80];
      for( int set = 0; set < 4000; ++set ) {
        const quat q = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 0.1, 1 ) )
        );
        const vec3  at( rng.drand( -9, 9 ), rng.drand( -9, 9 ), rng.drand( -9, 9 ) );
        const usize one    = 8 + usize( set % 17 );
        const usize copies = 1 + usize( set % 3 );
        for( usize i = 0; i < one; ++i ) {
          vec3 c( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( i < 8 ) {
            c = vec3( i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1 ); // the corners
          } else if( i % 3 == 0 ) {
            c.x = c.x < 0 ? -1 : 1;
          } else if( i % 3 == 1 ) {
            c.y = 1;
            c.z = c.z < 0 ? -1 : 1;
          } else {
            c.z = 1;
          }
          for( usize k = 0; k < copies; ++k ) {
            const vec3 off( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            p[i * copies + k] = at + rotate( c, q ) + off * ( k == 0 ? 0.0 : 1e-15 );
          }
        }
        check_closed( p, one * copies, a );
        a.reset();
      }
    }

    // Points on a grid in a cube, or in a plate, off by 1e-13 to 1e-8. That is far more than
    // rounding, so it takes a larger margin to see them as in one plane, and with the smaller ones
    // the faces fold over each other.
    TEST_CASE( "hull: points of a grid with noise give a closed hull" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 5 );
      vec3               p[340];
      for( int set = 0; set < 1000; ++set ) {
        const quat q = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 0.1, 1 ) )
        );
        const usize n     = 150 + usize( set % 190 );
        const fp64  noise = std::pow( 10.0, rng.drand( -13, -8 ) );
        const bool  plate = set % 2 == 0;
        for( usize i = 0; i < n; ++i ) {
          vec3 c( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          c = vec3( std::round( c.x * 3 ), std::round( c.y * 3 ), std::round( c.z * 3 ) ) / 3;
          if( plate ) {
            c.z *= noise;
          }
          const vec3 off( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          p[i] = rotate( c, q ) + off * noise;
        }
        geometric::quickhull_options o;
        o.tolerance          = 0;
        const convex_hull &h = *make_convex_hull( p, n, a, a, o ).hull;
        const hull_data   &l = *make_hull_data( p, n, a, a, o ).hull;
        CAPTURE( set );
        CHECK( l.dimension == h.dimension );
        if( l.dimension == 3 ) {
          CHECK( hull_closed( l ) );
          vec3f pf[340];
          for( usize i = 0; i < n; ++i ) {
            pf[i] = vec3f( fp32( p[i].x ), fp32( p[i].y ), fp32( p[i].z ) );
          }
          const hull_data &w = *convert_hull_data( *make_hull_dataf( pf, n, a, a, o ).hull, a );
          CHECK( ( w.dimension < 3 || hull_closed( w ) ) );
        }
        a.reset();
      }
    }

    inline fp64 hull_area( const convex_hull &h ) {
      fp64 area = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        uint32 b = h.face_first[f], e = h.face_first[f + 1];
        vec3   p0 = vertex( h, h.face_vertices[b] );
        for( uint32 k = b + 1; k + 1 < e; ++k ) {
          vec3 p1 = vertex( h, h.face_vertices[k] ), p2 = vertex( h, h.face_vertices[k + 1] );
          area += len( cross( p1 - p0, p2 - p0 ) ) / 2;
        }
      }
      return area;
    }

    TEST_CASE( "hull: debug meshes don't overlap" ) {
      // The hull of a debug mesh's vertices has about the mesh's own area: no triangle
      // overlaps another or folds inwards, and no hole is left. Not exactly: on a stretched
      // ellipsoid the sphere's triangles sometimes take the other diagonal of a quad than the
      // hull does, a slightly concave edge, which adds up to about 2e-5 of the area.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 ); // the debug meshes' scratch
      vec3               o( 0, 0, 0 );
      quat               id       = quat::identity();
      shape              shapes[] = {
        make_box( o, id, vec3( 1, 2, 3 ) ),
        make_sphere( o, 1 ),
        make_segment( o, id, 1, 0.5 ),
        make_cylinder( o, id, 1.5, 1 ),
        make_cylinder( o, id, 1, 1, 0.2 ),
        make_disc( o, id, 1, 0.1 ),
        make_frustum( o, id, 2, 1, 0 ),
        make_frustum( o, id, 2, 1, 0.5, 0.1 ),
        make_ellipsoid( o, id, vec3( 1, 2, 3 ) ),
        make_box( o, id, vec3( 1, 2, 3 ), 0.3 ),
      };
      for( const shape &s : shapes ) {
        debug_mesh m = make_debug_mesh( s.core, 0.01, a, work );
        vec3      *p = a.push_array<vec3>( m.positions.count );
        for( usize i = 0; i < m.positions.count; ++i ) {
          p[i] = vec3( m.positions[i].x, m.positions[i].y, m.positions[i].z );
        }
        fp64 area = 0;
        for( usize i = 0; i + 2 < m.indices.count; i += 3 ) {
          vec3 p0 = p[m.indices[i]], p1 = p[m.indices[i + 1]], p2 = p[m.indices[i + 2]];
          area += len( cross( p1 - p0, p2 - p0 ) ) / 2;
        }
        const convex_hull_placed placed_h = make_convex_hull( p, m.positions.count, a, a );
        const convex_hull       *h        = placed_h.hull;
        fp64                     ha       = hull_area( *h );
        CHECK( area > ha * ( 1 - 1e-9 ) );
        CHECK( area < ha * ( 1 + 1e-4 ) );
      }

      // An unrounded hull's debug mesh is its faces.
      vec3 corners[8];
      for( int i = 0; i < 8; ++i ) {
        corners[i] = vec3( i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
      }
      const hull_data_placed placed_h = make_hull_data( corners, 8, a, a );
      const hull_data       *h        = placed_h.hull;
      debug_mesh             m = make_debug_mesh( make_hull( o, id, h ).core, 0.01, a, work );
      CHECK( m.indices.count == 36 );
      CHECK( m.positions.count == 24 );
    }

    TEST_CASE( "hull: options give the same hulls as the functions without them" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena b( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      // A ball of 3,000 points runs the broad phase and, at v3 and v4, the filter.
      const usize n      = 3000;
      vec3       *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        while( len_sqr( p ) > 1 ) {
          p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        points[i] = p;
      }
      const usize base    = a.pos();
      const fp64  tols[3] = { hull_default_tolerance, 0, 1e-2 };
      for( int t = 0; t < 3; ++t ) {
        const hull_data_placed placed_old =
          make_hull_data( points, n, a, a, hull_interior_unknown, tols[t] );
        const hull_data  *old = placed_old.hull;
        quickhull_options qh;
        qh.tolerance               = tols[t];
        const hull_data_reported r = make_hull_data_reported( points, n, b, b, qh );
        REQUIRE( r.hull != nullptr );
        CHECK( r.hull->vertex_count == old->vertex_count );
        CHECK( r.hull->face_count == old->face_count );
        CHECK( std::memcmp( r.hull->x, old->x, 8 * old->padded_count ) == 0 );
        CHECK(
          std::memcmp(
            r.hull->vertex_neighbours, old->vertex_neighbours,
            4 * usize( old->vertex_first[old->vertex_count] )
          ) == 0
        );
        CHECK( r.report.input_points == n );
        CHECK( r.report.build_points <= n );
        CHECK( r.report.vertex_count == old->vertex_count );
        CHECK( r.report.face_count == old->face_count );
        CHECK( r.report.dimension == 3 );
        a.pop( a.pos() - base );
        b.reset();
      }

      const convex_hull_placed   placed_old = make_convex_hull( points, n, a, a );
      const convex_hull         *old        = placed_old.hull;
      const convex_hull_reported r =
        make_convex_hull_reported( points, n, b, b, quickhull_options() );
      REQUIRE( r.hull != nullptr );
      CHECK( r.hull->vertex_count == old->vertex_count );
      CHECK( std::memcmp( r.hull->x, old->x, 8 * old->padded_count ) == 0 );
      CHECK(
        std::memcmp(
          r.hull->face_vertices, old->face_vertices, 4 * usize( old->face_first[old->face_count] )
        ) == 0
      );
      const fp64 old_volume = old->volume; // the pop below ends old's memory
      a.pop( a.pos() - base );
      b.reset();

      // Without the filter and the broad phase the hull has the same shape, and the build ran on
      // every point.
      quickhull_options qh_off;
      qh_off.filter_points         = ~usize( 0 );
      qh_off.broad_points          = ~usize( 0 );
      const convex_hull_reported u = make_convex_hull_reported( points, n, b, b, qh_off );
      CHECK( u.report.build_points == n );
      CHECK( u.hull->vertex_count == r.report.vertex_count );
      CHECK( std::fabs( u.hull->volume - old_volume ) < 1e-12 );

      // No points: no hull, and a report that says so.
      const hull_data_reported e = make_hull_data_reported( points, 0, b, b, quickhull_options() );
      CHECK( e.hull == nullptr );
      CHECK( e.report.input_points == 0 );
      CHECK( e.report.vertex_count == 0 );
    }

    // The distance from q to a convex hull by brute force: 0 inside, else the nearest of every
    // face (plane where q is over it), edge and vertex.
    inline fp64 brute_outside( const convex_hull_placed &exact, const vec3 &q ) {
      const convex_hull &h     = *exact.hull;
      const vec3         p     = q - exact.centroid;
      bool               above = false;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        if( dot( h.normals[f], p ) - h.offsets[f] > 0 ) {
          above = true;
        }
      }
      if( !above ) {
        return 0;
      }
      fp64 best = DBL_MAX;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        const uint32 b = h.face_first[f], e = h.face_first[f + 1];
        bool         over = true;
        for( uint32 k = b; k < e; ++k ) {
          const uint32 i = h.face_vertices[k], j = h.face_vertices[k + 1 < e ? k + 1 : b];
          const vec3   a( h.x[i], h.y[i], h.z[i] ), c( h.x[j], h.y[j], h.z[j] );
          if( dot( cross( c - a, p - a ), h.normals[f] ) < 0 ) {
            over = false;
          }
          const vec3 d  = c - a;
          fp64       t  = dot( p - a, d ) / dot( d, d );
          t             = t < 0 ? 0 : ( t > 1 ? 1 : t );
          const fp64 de = len( p - ( a + d * t ) );
          best          = de < best ? de : best;
        }
        if( over ) {
          const fp64 dp = fabs( dot( h.normals[f], p ) - h.offsets[f] );
          best          = dp < best ? dp : best;
        }
      }
      return best;
    }

    inline void measured_error( usize n ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 5 );
      vec3              *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        // a sphere of radius 2 with a bumpy surface, so the lean hull leaves points out
        vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        while( len_sqr( p ) > 1 || len_sqr( p ) < 1e-6 ) {
          p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        points[i] = p * ( 2 * ( 1 + 0.002 * rng.drand( -1, 1 ) ) / len( p ) ) + vec3( 5, -3, 1 );
      }
      const usize base = a.pos();

      // Not measured unless asked.
      quickhull_options qh;
      CHECK( make_hull_data_reported( points, n, a, a, qh ).report.error == -1 );
      a.pop( a.pos() - base );

      qh.measure_error = true;
      // The exact hull leaves no point out.
      const convex_hull_reported full = make_convex_hull_reported( points, n, a, a, qh );
      CHECK( full.report.error >= 0 );
      CHECK( full.report.error < 1e-12 );

      // The lean hull's error is the largest brute-force distance outside it, and within its
      // tolerance.
      const fp64 tols[3] = { hull_default_tolerance, 1e-2, 0 };
      for( int t = 0; t < 3; ++t ) {
        qh.tolerance               = tols[t];
        const hull_data_reported l = make_hull_data_reported( points, n, a, a, qh );
        // the lean hull as an exact hull of its own vertices, for the brute force
        vec3 *corners = a.push_array<vec3>( l.hull->vertex_count );
        for( uint32 v = 0; v < l.hull->vertex_count; ++v ) {
          corners[v] = vec3( l.hull->x[v], l.hull->y[v], l.hull->z[v] ) + l.centroid;
        }
        const convex_hull_placed placed_exact =
          make_convex_hull( corners, l.hull->vertex_count, a, a );
        const convex_hull *exact = placed_exact.hull;
        fp64               most  = 0;
        for( usize i = 0; i < n; ++i ) {
          const fp64 d = brute_outside( placed_exact, points[i] );
          most         = d > most ? d : most;
        }
        CHECK( std::fabs( l.report.error - most ) < 1e-12 );
        CHECK(
          l.report.error <= tols[t] * lean_tolerance( points, n ) / hull_default_tolerance + 1e-12
        );
        if( t == 1 ) {
          CHECK( l.report.error > 0 );
        }
        a.pop( a.pos() - base );
      }

      // Flat points, a segment and a point measure to themselves.
      vec3 flat[5] =
        { vec3( 0, 0, 0 ), vec3( 1, 0, 0 ), vec3( 1, 1, 0 ), vec3( 0, 1, 0 ), vec3( 0.5, 0.5, 0 ) };
      CHECK( make_hull_data_reported( flat, 5, a, a, qh ).report.error < 1e-12 );
      vec3 line[3] = { vec3( 0, 0, 0 ), vec3( 1, 2, 3 ), vec3( 0.5, 1, 1.5 ) };
      CHECK( make_hull_data_reported( line, 3, a, a, qh ).report.error < 1e-12 );
      CHECK( make_convex_hull_reported( line, 1, a, a, qh ).report.error == 0 );
    }

    TEST_CASE( "hull: the build's error, measured on request" ) { measured_error( 300 ); }

    TEST_CASE( "hull: points on a split face have no error" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 83 );
      const uint32       sides = 12;
      vec3               points[2 * sides + 100];
      fp64               most = 0;
      for( int turn = 0; turn < 20; ++turn ) {
        // a prism turned any way, with points on its two ends, which the lean hull splits; every
        // other one far from the origin
        const vec3 x    = norm( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 1, 2 ) ) );
        const vec3 y    = norm( cross( x, vec3( 1, 0, 0 ) ) );
        const vec3 z    = cross( x, y );
        const vec3 away = vec3( 300, -200, 100 ) * fp64( turn % 2 );
        uint32     n    = 0;
        for( uint32 k = 0; k < sides; ++k ) {
          const sincos_res64 w   = sin_cos( 2 * 3.141592653589793 * k / sides );
          const vec3         rim = away + x * w.cos + y * w.sin;
          points[n++]            = rim + z * 0.3;
          points[n++]            = rim - z * 0.3;
        }
        for( uint32 k = 0; k < 100; ++k ) {
          const vec3 on = x * rng.drand( -0.6, 0.6 ) + y * rng.drand( -0.6, 0.6 );
          points[n++]   = away + on + z * ( k % 2 != 0 ? 0.3 : -0.3 );
        }
        quickhull_options qh;
        qh.measure_error = true;
        const fp64 e     = make_hull_data_reported( points, n, a, s, qh ).report.error;
        most             = e > most ? e : most;
      }
      CHECK( most < 1e-11 );
    }

    TEST_CASE( "hull: a split face doesn't hide an error beyond it" ) {
      // Points round the two ends of a turned cylinder: with a tolerance some are left out, past
      // the sides but in the planes of the ends. The lean hull splits the ends and the polygon
      // hull doesn't, and both are the same hull.
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 89 );
      const uint32       n = 200;
      vec3               points[n];
      vec3f              narrow[n];
      fp64               most = 0, least = 1, mostf = 0, most_sampled = 0;
      for( int turn = 0; turn < 20; ++turn ) {
        const vec3 x = norm( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 1, 2 ) ) );
        const vec3 y = norm( cross( x, vec3( 1, 0, 0 ) ) );
        const vec3 z = cross( x, y );
        for( uint32 k = 0; k < n; ++k ) {
          const sincos_res64 w = sin_cos( 2 * 3.141592653589793 * ( k / 2 ) / ( n / 2 ) );
          points[k]            = x * w.cos + y * w.sin + z * ( k % 2 != 0 ? 1 : -1 );
          narrow[k]            = vec3f( points[k] );
        }
        quickhull_options qh;
        qh.measure_error  = true;
        qh.tolerance      = 0.01;
        const fp64 lean   = make_hull_data_reported( points, n, a, s, qh ).report.error;
        const fp64 whole  = make_polygon_hull_reported( points, n, a, s, qh ).report.error;
        most              = fmax( most, fabs( lean - whole ) );
        least             = fmin( least, whole );
        const fp64 leanf  = make_hull_dataf_reported( narrow, n, a, s, qh ).report.error;
        const fp64 wholef = make_polygon_hullf_reported( narrow, n, a, s, qh ).report.error;
        mostf             = fmax( mostf, fabs( leanf - wholef ) );
        support_sample_options ss;
        ss.measure_error  = true;
        ss.quickhull      = qh;
        const fp64 leans  = make_hull_data_reported( points, n, a, s, ss ).report.error;
        const fp64 wholes = make_polygon_hull_reported( points, n, a, s, ss ).report.error;
        most_sampled      = fmax( most_sampled, fabs( leans - wholes ) );
      }
      CHECK( least > 1e-4 );
      CHECK( most < 1e-12 );
      CHECK( mostf < 1e-12 );
      CHECK( most_sampled < 1e-12 );
    }

    TEST_CASE( "hull: the angle merge joins polygons and keeps the hull" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 47 );
      const usize        n      = 3000;
      vec3              *points = a.push_array<vec3>( n );
      for( int kind = 0; kind < 3; ++kind ) {
        // a box with noisy sides, a ball and a thin slab
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( kind == 0 ) {
            const int  axis = int( i % 3 );
            const fp64 side = ( i / 3 ) % 2 != 0 ? 1.0 : -1.0;
            if( axis == 0 ) {
              p.x = side;
            } else if( axis == 1 ) {
              p.y = side;
            } else {
              p.z = side;
            }
            p = p + vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) * 2e-4;
          } else if( kind == 1 ) {
            while( len( p ) > 1 ) {
              p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            }
          } else {
            p.y *= 2e-3;
          }
          points[i] = p + vec3( -1, 2, 0.5 );
        }
        const usize       base = a.pos();
        quickhull_options qh;
        qh.measure_error               = true;
        const polygon_hull_reported pl = make_polygon_hull_reported( points, n, a, s, qh );
        qh.merge_angle                 = 3 * 3.141592653589793 / 180;
        const polygon_hull_reported pm = make_polygon_hull_reported( points, n, a, s, qh );
        const hull_data_reported    lm = make_hull_data_reported( points, n, a, s, qh );
        REQUIRE( pl.hull != nullptr );
        REQUIRE( pm.hull != nullptr );
        const polygon_hull &l = *pl.hull;
        const polygon_hull &m = *pm.hull;
        // The vertices, volume and error are the hull's, unchanged; the faces fewer.
        CHECK( m.vertex_count == l.vertex_count );
        CHECK( m.volume == l.volume );
        CHECK( pm.report.error == pl.report.error );
        CHECK( m.face_count <= l.face_count );
        if( kind == 0 ) {
          CHECK( m.face_count * 4 < l.face_count * 3 );
        }
        bool same_vertices = true;
        for( uint32 v = 0; v < m.vertex_count; ++v ) {
          same_vertices = same_vertices && m.x[v] == l.x[v] && m.y[v] == l.y[v] && m.z[v] == l.z[v];
        }
        CHECK( same_vertices );
        // The lean hull ignores the option.
        CHECK( lm.hull->vertex_count == l.vertex_count );
        // Each face is convex along its normal, its corners within the merge distance of its
        // plane, and every vertex at most that above every plane.
        vec3 lo( m.x[0], m.y[0], m.z[0] ), hi = lo;
        for( uint32 v = 1; v < m.vertex_count; ++v ) {
          lo = vec3(
            m.x[v] < lo.x ? m.x[v] : lo.x, m.y[v] < lo.y ? m.y[v] : lo.y,
            m.z[v] < lo.z ? m.z[v] : lo.z
          );
          hi = vec3(
            m.x[v] > hi.x ? m.x[v] : hi.x, m.y[v] > hi.y ? m.y[v] : hi.y,
            m.z[v] > hi.z ? m.z[v] : hi.z
          );
        }
        const fp64 d       = qh.merge_distance * 0.5 * len( hi - lo ) * ( 1 + 1e-9 );
        bool       convex  = true;
        bool       on      = true;
        bool       under   = true;
        uint32     largest = 0;
        for( uint32 f = 0; f < m.face_count; ++f ) {
          const uint32 b = m.face_first[f], e = m.face_first[f + 1];
          largest = e - b > largest ? e - b : largest;
          const vec3 nf( m.nx[f], m.ny[f], m.nz[f] );
          for( uint32 k = b; k < e; ++k ) {
            const uint32 i0 = m.face_vertices[k == b ? e - 1 : k - 1];
            const uint32 i1 = m.face_vertices[k];
            const uint32 i2 = m.face_vertices[k + 1 == e ? b : k + 1];
            const vec3   p0( m.x[i0], m.y[i0], m.z[i0] );
            const vec3   p1( m.x[i1], m.y[i1], m.z[i1] );
            const vec3   p2( m.x[i2], m.y[i2], m.z[i2] );
            convex = convex && dot( cross( p1 - p0, p2 - p1 ), nf ) >= 0;
            on     = on && m.offsets[f] - dot( nf, p1 ) <= d;
          }
          for( uint32 v = 0; v < m.vertex_count; ++v ) {
            under = under && dot( nf, vec3( m.x[v], m.y[v], m.z[v] ) ) - m.offsets[f] <= d;
          }
        }
        CHECK( convex );
        CHECK( on );
        CHECK( under );
        if( kind == 0 ) {
          CHECK( largest > 6 );
        }
        // Off, the faces are the default build's.
        qh.merge_angle                 = 0;
        const polygon_hull_reported p0 = make_polygon_hull_reported( points, n, a, s, qh );
        CHECK( p0.hull->face_count == l.face_count );
        a.pop( a.pos() - base );
      }
    }

    // Thousands of small faces that are nearly flat together: the outlines of their groups often
    // turn inward a little, and the corners left out for that depend on where the outline starts.
    TEST_CASE( "hull: faces merged by angle keep their corners" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 61 );
      const usize        n      = 2000;
      vec3              *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        p         = p / len( p );
        points[i] = vec3( p.x, p.y, p.z * 0.01 );
      }
      quickhull_options qh;
      qh.tolerance             = 0;
      qh.merge_angle           = 3 * 3.141592653589793 / 180;
      qh.merge_distance        = 0.02;
      const polygon_hull &h    = *make_polygon_hull( points, n, a, s, qh ).hull;
      uint32              lost = 0;
      vec3                area( 0, 0, 0 ); // a closed surface's faces add up to nothing
      fp64                whole = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        const uint32 b = h.face_first[f], e = h.face_first[f + 1];
        lost += e - b < 3 ? 1 : 0;
        for( uint32 k = b + 1; k + 1 < e; ++k ) {
          const uint32 i0 = h.face_vertices[b], i1 = h.face_vertices[k],
                       i2 = h.face_vertices[k + 1];
          const vec3   p0( h.x[i0], h.y[i0], h.z[i0] );
          const vec3   c =
            cross( vec3( h.x[i1], h.y[i1], h.z[i1] ) - p0, vec3( h.x[i2], h.y[i2], h.z[i2] ) - p0 );
          area = area + c;
          whole += len( c );
        }
      }
      CHECK( lost == 0 );
      CHECK( len( area ) < 1e-2 * whole );
    }

    TEST_CASE( "hull: the thin-face check counts the narrow faces" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 53 );
      const usize        n      = 3000;
      vec3              *points = a.push_array<vec3>( n );
      for( int kind = 0; kind < 3; ++kind ) {
        // a slab 1e-3 thick, whose sides are thin, a sphere and a flat disc
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( kind == 0 ) {
            p.y *= 1e-3;
          } else if( kind == 1 ) {
            p = p / len( p );
          } else {
            p.y = 0;
          }
          points[i] = p + vec3( 0.5, 1, -2 );
        }
        const usize                 base = a.pos();
        const quickhull_options     o;
        const convex_hull_reported  full  = make_convex_hull_reported( points, n, a, s, o );
        const hull_data_reported    lean  = make_hull_data_reported( points, n, a, s, o );
        const polygon_hull_reported poly  = make_polygon_hull_reported( points, n, a, s, o );
        const fp64                  width = 1e-2;
        const usize                 mark  = s.pos();
        const hull_thin_report      tf    = hull_thin_faces( *full.hull, width );
        const hull_thin_report      tl    = hull_thin_faces( *lean.hull, width, s );
        const hull_thin_report      tp    = hull_thin_faces( *poly.hull, width );
        CHECK( s.pos() == mark ); // the walks' scratch given back
        // The lean layouts have the same faces, so the same report.
        CHECK( tp.thin_faces == tl.thin_faces );
        CHECK( tp.thinnest_face == tl.thinnest_face );
        if( kind == 2 ) {
          // a flat hull has no solid's faces to check
          CHECK( tl.thinnest_face == -1 );
          CHECK( tf.thinnest_face == -1 );
        } else {
          CHECK( tf.thinnest_face > 0 );
          CHECK( tl.thinnest_face > 0 );
          if( kind == 0 ) {
            CHECK( tl.thin_faces > 0 );
            CHECK( tf.thin_faces > 0 );
            CHECK( tl.thinnest_face < 1e-2 );
          } else {
            CHECK( tl.thin_faces * 100 < lean.hull->face_count ); // a few at most
          }
          // The count is the faces whose least height, by a triangle fan of the face, is below
          // the width: counted here on the polygon hull, whose faces are convex.
          const polygon_hull &h = *poly.hull;
          vec3                lo( h.x[0], h.y[0], h.z[0] ), hi = lo;
          for( uint32 v = 1; v < h.vertex_count; ++v ) {
            lo = vec3(
              h.x[v] < lo.x ? h.x[v] : lo.x, h.y[v] < lo.y ? h.y[v] : lo.y,
              h.z[v] < lo.z ? h.z[v] : lo.z
            );
            hi = vec3(
              h.x[v] > hi.x ? h.x[v] : hi.x, h.y[v] > hi.y ? h.y[v] : hi.y,
              h.z[v] > hi.z ? h.z[v] : hi.z
            );
          }
          const fp64 unit    = 0.5 * len( hi - lo );
          uint32     counted = 0;
          for( uint32 f = 0; f < h.face_count; ++f ) {
            const uint32 b = h.face_first[f], e = h.face_first[f + 1];
            fp64         w = 1e300;
            for( uint32 k = b; k < e; ++k ) {
              const uint32 i = h.face_vertices[k], j = h.face_vertices[k + 1 == e ? b : k + 1];
              const vec3   p( h.x[i], h.y[i], h.z[i] );
              const vec3   d = vec3( h.x[j], h.y[j], h.z[j] ) - p;
              fp64         m = 0;
              for( uint32 c = b; c < e; ++c ) {
                const uint32 v = h.face_vertices[c];
                const fp64   t = len( cross( vec3( h.x[v], h.y[v], h.z[v] ) - p, d ) ) / len( d );
                m              = t > m ? t : m;
              }
              w = m < w ? m : w;
            }
            counted += w / unit < width ? 1 : 0;
          }
          CHECK( counted == tp.thin_faces );
        }
        a.pop( a.pos() - base );
      }
    }

    inline void covering_budgets( usize n ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 59 );
      vec3              *points = a.push_array<vec3>( n );
      for( int kind = 0; kind < 3; ++kind ) {
        // a sphere, a ball and a box with noisy sides
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( kind == 0 ) {
            p = p / len( p );
          } else if( kind == 1 ) {
            while( len( p ) > 1 ) {
              p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            }
          } else {
            const int  axis = int( i % 3 );
            const fp64 side = ( i / 3 ) % 2 != 0 ? 1.0 : -1.0;
            if( axis == 0 ) {
              p.x = side;
            } else if( axis == 1 ) {
              p.y = side;
            } else {
              p.z = side;
            }
            p = p + vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) * 2e-4;
          }
          points[i] = p + vec3( 3, -1, 2 );
        }
        const usize base = a.pos();
        for( uint32 limit = 8; limit <= 64; limit *= 2 ) {
          quickhull_options qh;
          qh.vertex_limit                  = limit;
          qh.measure_error                 = true;
          const polygon_hull_reported part = make_polygon_hull_reported( points, n, a, s, qh );
          CHECK( part.report.overshoot == 0 ); // its vertices are input points
          // Crop keeps to the budget (at least a box's 8) and holds the input to rounding.
          qh.cover                         = hull_cover_crop;
          const polygon_hull_reported crop = make_polygon_hull_reported( points, n, a, s, qh );
          REQUIRE( crop.hull != nullptr );
          CHECK( crop.hull->vertex_count <= ( limit < 8 ? 8 : limit ) );
          CHECK( crop.hull->vertex_count >= 4 );
          CHECK( crop.report.error < 1e-12 );
          CHECK( crop.report.overshoot >= 0 );
          CHECK( crop.report.overshoot < 10 );
          if( limit >= 32 ) {
            CHECK( crop.report.overshoot < 1 );
          }
          // Every layout builds the same covering hull.
          const convex_hull_reported full = make_convex_hull_reported( points, n, a, s, qh );
          const hull_data_reported   lean = make_hull_data_reported( points, n, a, s, qh );
          CHECK( full.hull->vertex_count == crop.hull->vertex_count );
          CHECK( lean.hull->vertex_count == crop.hull->vertex_count );
          CHECK( lean.report.error < 1e-12 );
          a.pop( a.pos() - base );
        }
        // Without a budget the cover is ignored: the default build.
        quickhull_options           qh;
        const polygon_hull_reported plain = make_polygon_hull_reported( points, n, a, s, qh );
        qh.cover                          = hull_cover_crop;
        const polygon_hull_reported same  = make_polygon_hull_reported( points, n, a, s, qh );
        CHECK( same.hull->vertex_count == plain.hull->vertex_count );
        CHECK( same.hull->face_count == plain.hull->face_count );
        a.pop( a.pos() - base );
      }
    }

    TEST_CASE( "hull: the covering budgets hold the input" ) { covering_budgets( 200 ); }

    inline void grid_hull_matches( usize most ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 71 );
      // room for the kinds of a fixed size, up to 1,000 points
      const usize room           = most > 1000 ? most : 1000;
      vec3       *points         = a.push_array<vec3>( room );
      vec3       *snapped        = a.push_array<vec3>( room );
      const fp64  resolutions[3] = { 10216, 50, 65536 };
      for( int kind = 0; kind < 9; ++kind ) {
        // a sphere, a ball, a noisy box, a lattice, a cube's surface grid, a cylinder, a cone
        // from few points, a flat disc and a tetrahedron's corners
        usize n = most;
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          switch( kind ) {
            case 0: {
              p = p / len( p );
            } break;
            case 1: {
              while( len( p ) > 1 ) {
                p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
              }
            } break;
            case 2: {
              const int  axis = int( i % 3 );
              const fp64 side = ( i / 3 ) % 2 != 0 ? 1.0 : -1.0;
              if( axis == 0 ) {
                p.x = side;
              } else if( axis == 1 ) {
                p.y = side;
              } else {
                p.z = side;
              }
              p = p + vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) * 2e-4;
            } break;
            case 3: {
              n = most < 1000 ? most : 1000;
              p = vec3( fp64( i % 10 ), fp64( ( i / 10 ) % 10 ), fp64( i / 100 ) );
            } break;
            case 4: {
              n            = 600;
              const fp64 u = fp64( i % 10 ) / 9 * 2 - 1, v = fp64( ( i / 10 ) % 10 ) / 9 * 2 - 1;
              const int  side = int( i / 100 );
              p               = side == 0 ? vec3( -1, u, v ) :
                                side == 1 ? vec3( 1, u, v ) :
                                side == 2 ? vec3( u, -1, v ) :
                                side == 3 ? vec3( u, 1, v ) :
                                side == 4 ? vec3( u, v, -1 ) :
                                            vec3( u, v, 1 );
            } break;
            case 5: {
              const fp64 t = rng.drand( 0, 6.283185307179586 );
              p            = vec3( cos( t ), p.y, sin( t ) );
            } break;
            case 6: {
              n            = 13;
              const fp64 t = 6.283185307179586 * fp64( i ) / 12;
              p            = i == 12 ? vec3( 0, 2, 0 ) : vec3( cos( t ), 0, sin( t ) );
            } break;
            case 7: {
              p = vec3( p.x, 0.25, p.z );
            } break;
            default: {
              n = 4;
              p = i == 0 ? vec3( 0, 0, 0 ) :
                  i == 1 ? vec3( 1, 0, 0 ) :
                  i == 2 ? vec3( 0, 1, 0 ) :
                           vec3( 0, 0, 1 );
            } break;
          }
          points[i] = p + vec3( 2, -3, 1 );
        }
        for( int k = 0; k < 3; ++k ) {
          INFO( "kind " << kind << ", resolution " << resolutions[k] );
          // The snapping, as the build does it: the nearest of a uniform grid of `resolution`
          // cells across the bounding box's longest side.
          vec3 lo = points[0], hi = points[0];
          for( usize i = 1; i < n; ++i ) {
            const vec3 &p = points[i];
            lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
            hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
          }
          const vec3 ext  = hi - lo;
          fp64       wide = ext.x > ext.y ? ext.x : ext.y;
          wide            = ext.z > wide ? ext.z : wide;
          const fp64 step = wide / resolutions[k];
          const fp64 inv  = 1 / step;
          for( usize i = 0; i < n; ++i ) {
            const vec3 c(
              std::floor( ( points[i].x - lo.x ) * inv + 0.5 ),
              std::floor( ( points[i].y - lo.y ) * inv + 0.5 ),
              std::floor( ( points[i].z - lo.z ) * inv + 0.5 )
            );
            snapped[i] = lo + c * step;
          }
          const usize       base = a.pos();
          quickhull_options qh;
          qh.tolerance               = 0;
          const hull_data_reported q = make_hull_data_reported( snapped, n, a, s, qh );
          grid_hull_options        grid;
          grid.resolution            = resolutions[k];
          grid.measure_error         = true;
          grid.filter_points         = kind % 2 == 0 ? 0 : grid.filter_points; // the filter on half
          const hull_data_reported g = make_hull_data_reported( points, n, a, s, grid );
          REQUIRE( q.hull != nullptr );
          REQUIRE( g.hull != nullptr );
          CHECK( g.hull->dimension == ( kind == 7 ? 2u : 3u ) );
          CHECK( g.report.build_points <= n );
          CHECK( g.hull->vertex_count == q.hull->vertex_count );
          CHECK( g.hull->face_count == q.hull->face_count );
          CHECK( fabs( g.hull->volume - q.hull->volume ) <= 1e-9 * q.hull->volume );
          // The same points, as a set.
          bool same = g.hull->vertex_count == q.hull->vertex_count;
          for( uint32 v = 0; same && v < g.hull->vertex_count; ++v ) {
            const vec3 pg    = vec3( g.hull->x[v], g.hull->y[v], g.hull->z[v] ) + g.centroid;
            bool       found = false;
            for( uint32 u = 0; u < q.hull->vertex_count && !found; ++u ) {
              const vec3 pq = vec3( q.hull->x[u], q.hull->y[u], q.hull->z[u] ) + q.centroid;
              found         = len( pg - pq ) < 1e-12 * wide;
            }
            same = found;
          }
          CHECK( same );
          // The input and the hull each within half a cell's diagonal of the other.
          const fp64 half = 0.5 * sqrt( 3.0 ) * step * ( 1 + 1e-9 );
          CHECK( g.report.error >= 0 );
          CHECK( g.report.error <= half );
          CHECK( g.report.overshoot >= 0 );
          CHECK( g.report.overshoot <= half );
          // The polygon hull from it, the same faces (the lean hull's before its split: each
          // split face's first piece keeps the face's place, the rest come from piece_first on).
          const polygon_hull_reported gp = make_polygon_hull_reported( points, n, a, s, grid );
          const uint32 whole = q.hull->piece_first != 0 ? q.hull->piece_first : q.hull->face_count;
          REQUIRE( gp.hull != nullptr );
          CHECK( gp.hull->face_count == whole );
          a.pop( a.pos() - base );
          s.reset();
        }
      }
    }

    TEST_CASE( "hull: the grid hull is Quickhull's exact hull of the snapped points" ) {
      grid_hull_matches( 300 );
    }

    TEST_CASE( "hull: the grid hull turns noise below a cell into flat faces" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 73 );
      const usize        n      = 2000;
      vec3              *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        // a box's faces with noise far below a cell (2 / 100), its corners exact
        vec3       p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        const int  axis = int( i % 3 );
        const fp64 side = ( i / 3 ) % 2 != 0 ? 1.0 : -1.0;
        if( axis == 0 ) {
          p.x = side;
        } else if( axis == 1 ) {
          p.y = side;
        } else {
          p.z = side;
        }
        p = p + vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) * 1e-4;
        if( i < 8 ) {
          p = vec3( i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1 );
        }
        points[i] = p;
      }
      grid_hull_options grid;
      grid.resolution               = 100;
      const polygon_hull_reported g = make_polygon_hull_reported( points, n, a, a, grid );
      REQUIRE( g.hull != nullptr );
      CHECK( g.hull->vertex_count == 8 );
      CHECK( g.hull->face_count == 6 );
      // Quickhull at tolerance 0 keeps the noise.
      quickhull_options qh;
      qh.tolerance                  = 0;
      const polygon_hull_reported q = make_polygon_hull_reported( points, n, a, a, qh );
      CHECK( q.hull->face_count > 6 );
    }

    inline void support_sampling( usize most ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 73 );
      // room for the kinds of a fixed size, up to 1,000 points
      vec3 *points = a.push_array<vec3>( most > 1000 ? most : 1000 );
      for( int kind = 0; kind < 5; ++kind ) {
        // a sphere, a ball, a box's corners among inside points, a flat disc and one point
        // repeated
        usize n = most;
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          switch( kind ) {
            case 0: {
              p = p / len( p );
            } break;
            case 1: {
              while( len( p ) > 1 ) {
                p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
              }
            } break;
            case 2: {
              n = 500;
              if( i < 8 ) {
                p = vec3( i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 0.5 : -0.5 );
              } else {
                p = vec3( p.x * 0.99, p.y * 1.98, p.z * 0.49 );
              }
            } break;
            case 3: {
              p = vec3( p.x, 0.25, p.z );
            } break;
            default: {
              n = 10;
              p = vec3( 0.5, 0.5, 0.5 );
            } break;
          }
          points[i] = p + vec3( 2, -3, 1 );
        }
        fp64 last = -1;
        for( uint32 steps = 1; steps <= 4; steps *= 2 ) {
          INFO( "kind " << kind << ", steps " << steps );
          const usize            base = a.pos();
          support_sample_options sample;
          sample.steps         = steps;
          sample.measure_error = true;
          // exact, so the hull reaches as far as the input in every direction sampled
          sample.quickhull.tolerance = 0;
          const hull_data_reported h = make_hull_data_reported( points, n, a, s, sample );
          REQUIRE( h.hull != nullptr );
          CHECK( h.report.input_points == n );
          CHECK( h.report.build_points <= usize( 24 * steps * steps + 2 ) );
          CHECK( h.hull->vertex_count <= h.report.build_points );
          CHECK( h.hull->dimension == ( kind == 3 ? 2u : kind == 4 ? 0u : 3u ) );
          CHECK( h.report.overshoot == 0 );
          CHECK( h.report.error >= 0 );
          // In every direction sampled, the hull reaches as far as the input.
          const int32 side = int32( steps );
          for( int32 i = -side; i <= side; ++i ) {
            for( int32 j = -side; j <= side; ++j ) {
              for( int32 k = -side; k <= side; ++k ) {
                if( i != -side && i != side && j != -side && j != side && k != -side && k != side ) {
                  continue;
                }
                const vec3 d     = vec3( fp64( i ), fp64( j ), fp64( k ) );
                fp64       input = dot( points[0], d );
                for( usize q = 1; q < n; ++q ) {
                  input = dot( points[q], d ) > input ? dot( points[q], d ) : input;
                }
                fp64 hull = -1e300;
                for( uint32 v = 0; v < h.hull->vertex_count; ++v ) {
                  const vec3 p = vec3( h.hull->x[v], h.hull->y[v], h.hull->z[v] ) + h.centroid;
                  hull         = dot( p, d ) > hull ? dot( p, d ) : hull;
                }
                CHECK( fabs( hull - input ) <= 1e-12 * len( d ) * 8 );
              }
            }
          }
          // Its vertices are input points.
          bool inputs = true;
          for( uint32 v = 0; v < h.hull->vertex_count && inputs; ++v ) {
            const vec3 p     = vec3( h.hull->x[v], h.hull->y[v], h.hull->z[v] ) + h.centroid;
            bool       found = false;
            for( usize q = 0; q < n && !found; ++q ) {
              found = len( p - points[q] ) < 1e-12 * 8;
            }
            inputs = found;
          }
          CHECK( inputs );
          // A box's corners are found at once: the exact hull.
          if( kind == 2 ) {
            CHECK( h.hull->vertex_count == 8u );
            CHECK( h.hull->face_count == 6u );
            CHECK( h.report.error <= 1e-12 );
          }
          // The directions of 1 step are among those of 2 and 4, so the hull only grows.
          if( last >= 0 ) {
            CHECK( h.report.error <= last * ( 1 + 1e-9 ) + 1e-15 );
          }
          last = h.report.error;
          // The other layouts from the same points.
          const convex_hull_reported  hf = make_convex_hull_reported( points, n, a, s, sample );
          const polygon_hull_reported hp = make_polygon_hull_reported( points, n, a, s, sample );
          REQUIRE( hf.hull != nullptr );
          REQUIRE( hp.hull != nullptr );
          CHECK( hp.hull->vertex_count == h.hull->vertex_count );
          CHECK( fabs( hf.report.error - h.report.error ) <= 1e-12 );
          CHECK( fabs( hp.report.error - h.report.error ) <= 1e-12 );
          a.pop( a.pos() - base );
          s.reset();
        }
        // A sphere's samples miss most of its points; the error says by how much.
        if( kind == 0 ) {
          CHECK( last > 0 );
        }
      }
    }

    TEST_CASE( "hull: support sampling keeps the support points of its directions" ) {
      support_sampling( 300 );
    }

    inline void coplanar_list( usize n ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 31 );
      vec3              *points = a.push_array<vec3>( n );
      for( int kind = 0; kind < 3; ++kind ) {
        // a thin slab and a thin disc, where points stand beyond sharp edges, and a sphere
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( kind == 0 ) {
            p.z *= 2e-3;
          } else if( kind == 1 ) {
            const fp64 r = sqrt( rng.drand( 0, 1 ) ), t = rng.drand( 0, 6.283185307179586 );
            p = vec3( r * cos( t ), p.y * 1e-3, r * sin( t ) );
          } else {
            p = p / len( p );
          }
          points[i] = p + vec3( 1, -2, 3 );
        }
        const usize       base = a.pos();
        quickhull_options qh;
        qh.measure_error           = true;
        const hull_data_reported l = make_hull_data_reported( points, n, a, s, qh );
        qh.coplanar_list           = true;
        const hull_data_reported c = make_hull_data_reported( points, n, a, s, qh );
        // Its vertices are input points, its error within the tolerance.
        vec3 lo = points[0], hi = points[0];
        for( usize i = 1; i < n; ++i ) {
          const vec3 &q = points[i];
          lo = vec3( q.x < lo.x ? q.x : lo.x, q.y < lo.y ? q.y : lo.y, q.z < lo.z ? q.z : lo.z );
          hi = vec3( q.x > hi.x ? q.x : hi.x, q.y > hi.y ? q.y : hi.y, q.z > hi.z ? q.z : hi.z );
        }
        const fp64 half = 0.5 * len( hi - lo );
        CHECK( c.report.error >= 0 );
        CHECK( c.report.error <= hull_default_tolerance * half * ( 1 + 1e-9 ) );
        bool named = true;
        for( uint32 v = 0; v < c.hull->vertex_count; ++v ) {
          const vec3 p     = vec3( c.hull->x[v], c.hull->y[v], c.hull->z[v] ) + c.centroid;
          bool       found = false;
          for( usize i = 0; i < n && !found; ++i ) {
            found = len( p - points[i] ) < 1e-12;
          }
          named = named && found;
        }
        CHECK( named );
        if( kind == 2 ) {
          // On a sphere no point waits: the same hull.
          CHECK( c.hull->vertex_count == l.hull->vertex_count );
          CHECK( std::memcmp( c.hull->x, l.hull->x, 8 * l.hull->padded_count ) == 0 );
        }
        // Ignored under a count budget.
        qh.vertex_limit             = 16;
        const hull_data_reported cb = make_hull_data_reported( points, n, a, s, qh );
        qh.coplanar_list            = false;
        const hull_data_reported lb = make_hull_data_reported( points, n, a, s, qh );
        CHECK( cb.hull->vertex_count == lb.hull->vertex_count );
        CHECK( std::memcmp( cb.hull->x, lb.hull->x, 8 * lb.hull->padded_count ) == 0 );
        a.pop( a.pos() - base );
        s.reset();
      }
    }

    TEST_CASE( "hull: the coplanar list keeps the error and the vertices input points" ) {
      coplanar_list( 500 );
    }

    TEST_CASE( "hull: a count budget stops the build" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 17 );
      const usize        n      = 2000;
      vec3              *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        while( len_sqr( p ) > 1 || len_sqr( p ) < 1e-6 ) {
          p = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        points[i] = p / len( p ) + vec3( 3, 1, -2 );
      }
      const usize base = a.pos();

      fp64 last = DBL_MAX;
      for( uint32 limit : { 8u, 32u, 128u } ) {
        for( int full = 0; full < 2; ++full ) {
          quickhull_options qh;
          qh.vertex_limit           = limit;
          qh.measure_error          = true;
          const hull_build_report r = full ?
                                        make_convex_hull_reported( points, n, a, a, qh ).report :
                                        make_hull_data_reported( points, n, a, a, qh ).report;
          CHECK( r.budget_reached );
          CHECK( r.vertex_count <= limit );
          CHECK( r.vertex_count + 2 > limit ); // all but a step's worth used
          CHECK( r.dimension == 3 );
          CHECK( r.error > 0 );
          if( full ) {
            CHECK( r.error < last ); // more vertices, closer to the input
            last = r.error;
          }
          a.pop( a.pos() - base );
        }
      }

      // The vertices are input points, so the hull lies inside the input.
      quickhull_options qh;
      qh.vertex_limit                   = 24;
      const convex_hull_placed placed_h = make_convex_hull( points, n, a, a, qh );
      const convex_hull       *h        = placed_h.hull;
      bool                     all      = true;
      for( uint32 v = 0; v < h->vertex_count; ++v ) {
        const vec3 p     = vec3( h->x[v], h->y[v], h->z[v] ) + placed_h.centroid;
        bool       input = false;
        for( usize i = 0; i < n && !input; ++i ) {
          input = len( points[i] - p ) < 1e-12;
        }
        all = all && input;
      }
      CHECK( all );
      a.pop( a.pos() - base );

      // Faces count the triangles of the build; with both budgets the first reached stops it.
      qh.vertex_limit            = 0;
      qh.face_limit              = 100;
      const hull_build_report rf = make_convex_hull_reported( points, n, a, a, qh ).report;
      CHECK( rf.budget_reached );
      CHECK( rf.face_count <= 100 );
      a.pop( a.pos() - base );
      qh.vertex_limit            = 20;
      const hull_build_report rb = make_convex_hull_reported( points, n, a, a, qh ).report;
      CHECK( rb.vertex_count <= 20 );
      CHECK( rb.face_count < 100 );
      a.pop( a.pos() - base );

      // A budget never reached gives the whole hull, and says so.
      vec3 corners[8];
      for( int i = 0; i < 8; ++i ) {
        corners[i] = vec3( i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
      }
      qh.vertex_limit              = 100;
      qh.face_limit                = 0;
      const hull_data_reported box = make_hull_data_reported( corners, 8, a, a, qh );
      CHECK( !box.report.budget_reached );
      CHECK( box.report.vertex_count == 8 );
      CHECK( box.report.face_count == 6 );
    }

    TEST_CASE( "hull: the shared form converts to the same hulls, and its half-edges pair" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena o( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 23 );
      const usize        n      = 1500;
      vec3              *points = a.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        // a box with noisy faces and points inside: merged faces, pruned points
        vec3 p( rng.drand( -1, 1 ), rng.drand( -2, 2 ), rng.drand( -3, 3 ) );
        if( i % 3 == 0 ) {
          p.x = ( i % 2 ? 1 : -1 ) + 1e-5 * rng.drand( -1, 1 );
        }
        points[i] = p;
      }
      vec3 corners[8];
      for( int i = 0; i < 8; ++i ) {
        corners[i] = vec3( i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
      }
      const vec3 *sets[2]   = { points, corners };
      const usize counts[2] = { n, 8 };
      for( int c = 0; c < 2; ++c ) {
        for( int full = 0; full < 2; ++full ) {
          const quickhull_options             opt;
          const geometric::helpers::hull_form f =
            geometric::helpers::quickhull( sets[c], counts[c], o, full == 1, opt, s, true )
              .hull.form;
          CHECK( o.pos() == 0 ); // the form writes nothing to out
          REQUIRE( f.dimension == 3 );
          // Every half-edge has a twin running the other way, and twins pair.
          const uint32 *twin  = geometric::helpers::hull_form_twins( f, s );
          bool          pairs = true;
          for( uint32 g = 0; g < f.face_count; ++g ) {
            const uint32 b = f.face_first[g], e = f.face_first[g + 1];
            for( uint32 k = b; k < e; ++k ) {
              const uint32 t = twin[k];
              pairs          = pairs && t != geometric::helpers::qh_none && twin[t] == k &&
                               f.corners[t] == f.corners[k + 1 < e ? k + 1 : b];
            }
          }
          CHECK( pairs );
          // The converters give the hulls the public functions give, bit for bit.
          if( full ) {
            const convex_hull       *h        = geometric::helpers::hull_form_full( f, o, s );
            const convex_hull_placed placed_g = make_convex_hull( sets[c], counts[c], a, a );
            const convex_hull       *g        = placed_g.hull;
            CHECK( h->vertex_count == g->vertex_count );
            CHECK( std::memcmp( h->x, g->x, 8 * g->padded_count ) == 0 );
            CHECK( std::memcmp( h->offsets, g->offsets, 8 * g->face_count ) == 0 );
            CHECK(
              std::memcmp(
                h->vertex_neighbours, g->vertex_neighbours,
                4 * usize( g->vertex_first[g->vertex_count] )
              ) == 0
            );
          } else {
            const hull_data       *h        = geometric::helpers::hull_form_lean( f, o, s );
            const hull_data_placed placed_g = make_hull_data( sets[c], counts[c], a, a );
            const hull_data       *g        = placed_g.hull;
            CHECK( h->vertex_count == g->vertex_count );
            CHECK( std::memcmp( h->z, g->z, 8 * g->padded_count ) == 0 );
            CHECK( std::memcmp( h->face_edges, g->face_edges, 8 * usize( g->face_count ) ) == 0 );
            CHECK( std::memcmp( h->starts, g->starts, sizeof( g->starts ) ) == 0 );
          }
          // Each vertex is the input point it names, the filter's or not.
          bool named = true;
          for( uint32 v = 0; v < f.vertex_count; ++v ) {
            const vec3 p = vec3( f.x[v], f.y[v], f.z[v] ) + f.centroid;
            named        = named && len( p - sets[c][f.input[v]] ) < 1e-12 * ( 1 + len( p ) );
          }
          CHECK( named );
          o.reset();
          s.reset();
        }
      }
    }

    TEST_CASE( "hull: the polygon hull answers as the lean hull" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 29 );
      vec3               points[600];
      for( int kind = 0; kind < 4; ++kind ) {
        // a sphere, a noisy box, a flat disc and a segment
        const usize n = kind == 3 ? 20 : 600;
        for( usize i = 0; i < n; ++i ) {
          vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          if( kind == 0 ) {
            p = p / len( p );
          } else if( kind == 1 ) {
            p = vec3( i % 2 ? 1 : -1, p.y, p.z ) + p * 1e-5;
            if( i % 4 >= 2 ) {
              p = vec3( p.z, p.x, p.y );
            }
          } else if( kind == 2 ) {
            p.y = 0;
          } else {
            p = vec3( p.x, 2 * p.x, -p.x );
          }
          points[i] = p + vec3( 2, -1, 0.5 );
        }
        CAPTURE( kind );
        quickhull_options qh;
        qh.measure_error              = true;
        const hull_data_reported    l = make_hull_data_reported( points, n, a, s, qh );
        const polygon_hull_reported g = make_polygon_hull_reported( points, n, a, s, qh );
        REQUIRE( g.hull != nullptr );
        const polygon_hull &h = *g.hull;
        CHECK( h.vertex_count == l.hull->vertex_count );
        CHECK( h.face_count == l.hull->face_count );
        CHECK( h.dimension == l.hull->dimension );
        CHECK( h.volume == l.hull->volume );
        CHECK( len( g.centroid - l.centroid ) == 0 );
        CHECK( std::memcmp( h.x, l.hull->x, 8 * h.padded_count ) == 0 );
        CHECK( g.report.error == l.report.error );
        CHECK( g.report.vertex_count == l.report.vertex_count );
        // Each face's corners are the lean hull's walk, and its plane holds them.
        uint32 ids[600];
        bool   faces = true, planes = true;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 count = geometric::helpers::hull_face( *l.hull, f, ids );
          faces = faces && count == h.face_first[f + 1] - h.face_first[f] &&
                  std::memcmp( ids, h.face_vertices + h.face_first[f], 4 * count ) == 0;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 v = h.face_vertices[k];
            planes =
              planes && fabs(
                          dot( vec3( h.nx[f], h.ny[f], h.nz[f] ), vec3( h.x[v], h.y[v], h.z[v] ) ) -
                          h.offsets[f]
                        ) < 1e-12;
          }
        }
        CHECK( faces );
        CHECK( planes );
        // Support, manifold and debug mesh: the same answers.
        const quat q =
          quat( vec3( 0.2, 0.5, -0.3 ) / len( vec3( 0.2, 0.5, -0.3 ) ) * 0.3, 0.9539392014169457 );
        const shape sl   = make_hull( vec3( 0.5, 1, 0 ), q, l.hull );
        const shape sg   = make_hull( vec3( 0.5, 1, 0 ), q, g.hull );
        bool        same = true;
        for( int i = 0; i < 200; ++i ) {
          const vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          same = same && dot( support( sl, d ), d ) == dot( support( sg, d ), d );
        }
        CHECK( same );
        const shape ground = make_box( vec3( 0.5, -0.6, 0 ), quat( 0, 0, 0, 1 ), vec3( 3, 1, 3 ) );
        const manifold_res ml = convex_manifold( sl, ground, s );
        const manifold_res mg = convex_manifold( sg, ground, s );
        CHECK( ml.count == mg.count );
        bool points_same = true;
        for( uint32 k = 0; k < ml.count && k < mg.count; ++k ) {
          points_same = points_same && len( ml.points[k].point_a - mg.points[k].point_a ) == 0;
        }
        CHECK( points_same );
        if( h.face_count > 0 ) {
          const debug_mesh dl = make_debug_mesh( sl.core, 0.01, a, s );
          const debug_mesh dg = make_debug_mesh( sg.core, 0.01, a, s );
          CHECK( dl.indices.count == dg.indices.count );
          bool same_mesh = dl.positions.count == dg.positions.count;
          for( usize k = 0; same_mesh && k < dl.positions.count; ++k ) {
            // component by component: a vec3f may have padding the mesh never writes
            same_mesh = dl.positions[k].x == dg.positions[k].x &&
                        dl.positions[k].y == dg.positions[k].y &&
                        dl.positions[k].z == dg.positions[k].z;
          }
          CHECK( same_mesh );
        }
        // The normals padded to a multiple of 4 with face 0's.
        CHECK( h.face_padded_count % 4 == 0 );
        bool padded = true;
        for( uint32 f = h.face_count; f < h.face_padded_count; ++f ) {
          padded = padded && h.nx[f] == h.nx[0] && h.ny[f] == h.ny[0] && h.nz[f] == h.nz[0];
        }
        CHECK( padded );
        // The same face chosen by the polygon hull's scan on the normal arrays as by the lean
        // hull's on its vec3 normals, in every direction.
        bool features_same = true;
        for( int i = 0; i < 400; ++i ) {
          vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
          d                                               = d / len( d );
          const usize                                mark = s.pos();
          const geometric::helpers::manifold_feature fg   = geometric::helpers::feature( sl, d, s );
          const geometric::helpers::manifold_feature fb   = geometric::helpers::feature( sg, d, s );
          features_same                                   = features_same && fg.count == fb.count;
          for( uint32 k = 0; features_same && k < fg.count; ++k ) {
            // component by component: a vec3 may have padding nobody writes
            features_same = fg.points[k].x == fb.points[k].x && fg.points[k].y == fb.points[k].y &&
                            fg.points[k].z == fb.points[k].z;
          }
          s.pop( s.pos() - mark );
        }
        CHECK( features_same );
        a.reset();
        s.reset();
      }
    }

    TEST_CASE( "hull: float hulls are the double hulls rounded" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena f( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 5 );
      // A sphere, a noisy box, a flat polygon, a segment and a point, moved off the origin.
      vec3 sphere[500], box[300], flat[40], seg[2], one[1];
      for( int i = 0; i < 500; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 || len( d ) > 1 );
        sphere[i] = vec3( 3, -2, 7 ) + norm( d ) * 1.7;
      }
      for( int i = 0; i < 300; ++i ) {
        // Each point on one of the six sides, with noise of 1e-6 across it.
        vec3 p( rng.drand( -1, 1 ), rng.drand( -2, 2 ), rng.drand( -0.5, 0.5 ) );
        fp64 side = ( i & 8 ? 1 : -1 ) + 1e-6 * rng.drand( -1, 1 );
        if( i % 3 == 0 ) {
          p.x = side;
        } else if( i % 3 == 1 ) {
          p.y = 2 * side;
        } else {
          p.z = 0.5 * side;
        }
        box[i] = p;
      }
      for( int i = 0; i < 40; ++i ) {
        fp64 t  = 2 * M_PI * i / 40;
        flat[i] = vec3( cos( t ), 0.25, 2 * sin( t ) );
      }
      seg[0]                = vec3( 1, 2, 3 );
      seg[1]                = vec3( -1, 0.5, 2 );
      one[0]                = vec3( 0.1, 0.2, 0.3 );
      const vec3 *inputs[5] = { sphere, box, flat, seg, one };
      const usize counts[5] = { 500, 300, 40, 2, 1 };
      for( int k = 0; k < 5; ++k ) {
        const hull_data_placed placed_h = make_hull_data( inputs[k], counts[k], a, a );
        const hull_data       *h        = placed_h.hull;
        const hull_dataf      *hf       = convert_hull_dataf( *h, f );
        REQUIRE( hf != nullptr );
        CHECK( hf->vertex_count == h->vertex_count );
        CHECK( hf->padded_count == h->padded_count );
        CHECK( hf->face_count == h->face_count );
        CHECK( hf->dimension == h->dimension );
        CHECK( hf->volume == h->volume );
        bool same = true;
        for( uint32 v = 0; v < h->padded_count; ++v ) {
          same = same && hf->x[v] == fp32( h->x[v] ) && hf->y[v] == fp32( h->y[v] ) &&
                 hf->z[v] == fp32( h->z[v] );
        }
        for( uint32 q = 0; q < h->face_count; ++q ) {
          same = same && hf->nx[q] == fp32( h->normals[q].x ) &&
                 hf->ny[q] == fp32( h->normals[q].y ) && hf->nz[q] == fp32( h->normals[q].z ) &&
                 hf->face_edges[2 * q] == h->face_edges[2 * q] &&
                 hf->face_edges[2 * q + 1] == h->face_edges[2 * q + 1];
        }
        for( uint32 v = 0; v <= h->vertex_count; ++v ) {
          same = same && hf->vertex_first[v] == h->vertex_first[v];
        }
        for( uint32 e = 0; e < h->vertex_first[h->vertex_count]; ++e ) {
          same = same && hf->vertex_neighbours[e] == h->vertex_neighbours[e];
        }
        for( int i = 0; i < 27; ++i ) {
          same = same && hf->starts[i] == h->starts[i];
        }
        CHECK( same );

        const polygon_hull_placed placed_p = make_polygon_hull( inputs[k], counts[k], a, a );
        const polygon_hull       *p        = placed_p.hull;
        const polygon_hullf      *pf       = convert_polygon_hullf( *p, f );
        REQUIRE( pf != nullptr );
        CHECK( pf->vertex_count == p->vertex_count );
        CHECK( pf->face_count == p->face_count );
        CHECK( pf->face_padded_count == p->face_padded_count );
        CHECK( pf->dimension == p->dimension );
        same = true;
        for( uint32 v = 0; v < p->padded_count; ++v ) {
          same = same && pf->x[v] == fp32( p->x[v] ) && pf->y[v] == fp32( p->y[v] ) &&
                 pf->z[v] == fp32( p->z[v] );
        }
        for( uint32 q = 0; q < p->face_padded_count; ++q ) {
          same = same && pf->nx[q] == fp32( p->nx[q] ) && pf->ny[q] == fp32( p->ny[q] ) &&
                 pf->nz[q] == fp32( p->nz[q] );
        }
        for( uint32 q = 0; q <= p->face_count; ++q ) {
          same = same && pf->face_first[q] == p->face_first[q];
        }
        CHECK( same );
        // Every stored corner of a face lies on its stored plane, to float's rounding of the
        // hull's size (about 4 here, the sphere's centre 8 from the origin).
        fp64 worst = 0;
        for( uint32 q = 0; q < p->face_count; ++q ) {
          for( uint32 c = pf->face_first[q]; c < pf->face_first[q + 1]; ++c ) {
            uint32 v = pf->face_vertices[c];
            CHECK( v == p->face_vertices[c] );
            fp64 d = fp64( pf->nx[q] ) * pf->x[v] + fp64( pf->ny[q] ) * pf->y[v] +
                     fp64( pf->nz[q] ) * pf->z[v] - pf->offsets[q];
            worst  = d < 0 ? ( -d > worst ? -d : worst ) : ( d > worst ? d : worst );
          }
        }
        CHECK( worst < 4e-6 );
      }
    }

    // A double hull holding a float hull's values widened, its normals and offsets as they are:
    // what every query on the float hull must answer exactly as. convert_hull_data normalizes
    // the normals again, so only its supports are the float hull's.
    inline const hull_data *widened( const hull_dataf &h, mem::arena_ref a ) {
      hull_data *r = a.push<hull_data>();
      fp64      *x = a.push_array<fp64>( h.padded_count );
      fp64      *y = a.push_array<fp64>( h.padded_count );
      fp64      *z = a.push_array<fp64>( h.padded_count );
      vec3      *n = a.push_array<vec3>( h.face_count );
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v] = h.x[v];
        y[v] = h.y[v];
        z[v] = h.z[v];
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        n[f] = vec3( h.nx[f], h.ny[f], h.nz[f] );
      }
      r->x                 = x;
      r->y                 = y;
      r->z                 = z;
      r->normals           = n;
      r->face_edges        = h.face_edges;
      r->vertex_first      = h.vertex_first;
      r->vertex_neighbours = h.vertex_neighbours;
      r->vertex_across     = h.vertex_across;
      r->vertex_count      = h.vertex_count;
      r->padded_count      = h.padded_count;
      r->face_count        = h.face_count;
      r->dimension         = h.dimension;
      for( int k = 0; k < 27; ++k ) {
        r->starts[k] = h.starts[k];
      }
      r->volume     = h.volume;
      r->mean_width = h.mean_width;
      r->solid      = h.solid;
      r->surface    = h.surface;
      r->face_gap   = h.face_gap;
      return r;
    }

    inline const polygon_hull *widened( const polygon_hullf &h, mem::arena_ref a ) {
      polygon_hull *r  = a.push<polygon_hull>();
      fp64         *x  = a.push_array<fp64>( h.padded_count );
      fp64         *y  = a.push_array<fp64>( h.padded_count );
      fp64         *z  = a.push_array<fp64>( h.padded_count );
      fp64         *nx = a.push_array<fp64>( h.face_padded_count );
      fp64         *ny = a.push_array<fp64>( h.face_padded_count );
      fp64         *nz = a.push_array<fp64>( h.face_padded_count );
      fp64         *o  = a.push_array<fp64>( h.face_count );
      for( uint32 v = 0; v < h.padded_count; ++v ) {
        x[v] = h.x[v];
        y[v] = h.y[v];
        z[v] = h.z[v];
      }
      for( uint32 f = 0; f < h.face_padded_count; ++f ) {
        nx[f] = h.nx[f];
        ny[f] = h.ny[f];
        nz[f] = h.nz[f];
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        o[f] = h.offsets[f];
      }
      r->x                 = x;
      r->y                 = y;
      r->z                 = z;
      r->nx                = nx;
      r->ny                = ny;
      r->nz                = nz;
      r->offsets           = o;
      r->face_first        = h.face_first;
      r->face_vertices     = h.face_vertices;
      r->vertex_count      = h.vertex_count;
      r->padded_count      = h.padded_count;
      r->face_count        = h.face_count;
      r->face_padded_count = h.face_padded_count;
      r->dimension         = h.dimension;
      r->volume            = h.volume;
      r->mean_width        = h.mean_width;
      r->solid             = h.solid;
      r->surface           = h.surface;
      r->face_gap          = h.face_gap;
      return r;
    }

    TEST_CASE( "hull: support on a float hull is its double hull's" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 17 );
      // A sphere big enough to climb at every level, a small one that scans, and a prism on a
      // 128-gon (long climbs along its rim), each with and without a radius. Where the float hull
      // climbs and its widened double hull scans (between hull_climb_verticesf and
      // hull_climb_vertices, the prism at avx and up), the two may pick different tied vertices:
      // there the supports are checked for the same distance along d, exactly.
      vec3 sphere[2000], few[30], prism[256];
      for( int i = 0; i < 2000; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 || len( d ) > 1 );
        sphere[i] = norm( d ) * 1.3;
        if( i < 30 ) {
          few[i] = sphere[i];
        }
      }
      for( int i = 0; i < 128; ++i ) {
        fp64 t           = 2 * M_PI * i / 128;
        prism[2 * i]     = vec3( cos( t ), -0.5, sin( t ) );
        prism[2 * i + 1] = vec3( cos( t ), 0.5, sin( t ) );
      }
      const vec3 *inputs[3] = { sphere, few, prism };
      const usize counts[3] = { 2000, 30, 256 };
      const fp64  tol[3]    = { hull_default_tolerance, hull_default_tolerance, 0 };
      const quat  q         = norm( quat( 0.3, -0.2, 0.5, 0.8 ) );
      for( int k = 0; k < 3; ++k ) {
        quickhull_options o;
        o.tolerance = tol[k];
        const hull_dataf *hf =
          convert_hull_dataf( *make_hull_data( inputs[k], counts[k], a, a, o ).hull, a );
        const polygon_hullf *pf =
          convert_polygon_hullf( *make_polygon_hull( inputs[k], counts[k], a, a, o ).hull, a );
        const hull_data    *hw = convert_hull_data( *hf, a );
        const polygon_hull *pw = convert_polygon_hull( *pf, a );
        const bool          same_path =
          geometric::helpers::hull_climbs( *hf ) == geometric::helpers::hull_climbs( *hw );
        bool ok = true;
        for( int r = 0; r < 2; ++r ) {
          const fp64  radius = r * 0.05;
          const shape sf     = make_hull( vec3( 1, 2, 3 ), q, hf, radius );
          const shape sw     = make_hull( vec3( 1, 2, 3 ), q, hw, radius );
          const shape tf     = make_hull( vec3( 1, 2, 3 ), q, pf, radius );
          const shape tw     = make_hull( vec3( 1, 2, 3 ), q, pw, radius );
          for( int i = 0; i < 3000; ++i ) {
            // Random directions, and the axes and diagonals, where vertices tie.
            const vec3 d = i < 27 ?
                             vec3( fp64( i / 9 - 1 ), fp64( i / 3 % 3 - 1 ), fp64( i % 3 - 1 ) ) :
                             vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            ok           = ok && support( tf.core, d ) == support( tw.core, d ) &&
                           support( tf, d ) == support( tw, d );
            if( same_path ) {
              ok = ok && support( sf.core, d ) == support( sw.core, d ) &&
                   support( sf, d ) == support( sw, d );
            } else {
              ok = ok && dot( support( sf.core, d ), d ) == dot( support( sw.core, d ), d );
            }
          }
        }
        INFO( "input " << k << ", " << hf->vertex_count << " vertices" );
        CHECK( ok );
      }
    }

    inline bool same( const contact_res &a, const contact_res &b ) {
      return a.status == b.status && a.converged == b.converged &&
             a.chosen_normal == b.chosen_normal && a.mpr_iterations == b.mpr_iterations &&
             a.gjk_iterations == b.gjk_iterations && a.epa_iterations == b.epa_iterations &&
             a.distance == b.distance && a.point_a == b.point_a && a.point_b == b.point_b &&
             a.normal == b.normal;
    }

    inline bool same( const manifold_res &a, const manifold_res &b ) {
      bool ok = same( a.contact, b.contact ) && a.normal == b.normal && a.count == b.count;
      for( uint32 k = 0; ok && k < a.count; ++k ) {
        ok = a.points[k].point_a == b.points[k].point_a &&
             a.points[k].point_b == b.points[k].point_b &&
             a.points[k].distance == b.points[k].distance;
      }
      return ok;
    }

    inline bool same( const debug_mesh &a, const debug_mesh &b ) {
      bool ok = a.positions.count == b.positions.count && a.normals.count == b.normals.count &&
                a.indices.count == b.indices.count;
      for( usize k = 0; ok && k < a.positions.count; ++k ) {
        ok = a.positions[k].x == b.positions[k].x && a.positions[k].y == b.positions[k].y &&
             a.positions[k].z == b.positions[k].z && a.normals[k].x == b.normals[k].x &&
             a.normals[k].y == b.normals[k].y && a.normals[k].z == b.normals[k].z;
      }
      for( usize k = 0; ok && k < a.indices.count; ++k ) {
        ok = a.indices[k] == b.indices[k];
      }
      return ok;
    }

    // Every query on shapes with float hulls answers exactly as on shapes with the double hulls
    // holding the widened values: float against float, against a box and against a double hull
    // (the kinds mix freely), apart, touching and deep, for both layouts.
    TEST_CASE( "hull: queries on float hulls are the widened double hulls'" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena m( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 23 );
      // 400 points on the ellipsoid: enough to climb, while the cap manifold of two deep polygon
      // hulls stays within the arena (its memory grows with the square of their vertices).
      vec3 sphere[400], few[24], prism[128];
      for( int i = 0; i < 400; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) < 0.1 || len( d ) > 1 );
        sphere[i] = norm( d ) * vec3( 0.6, 0.4, 0.5 );
        if( i < 24 ) {
          few[i] = sphere[i];
        }
      }
      for( int i = 0; i < 64; ++i ) {
        fp64 t           = 2 * M_PI * i / 64;
        prism[2 * i]     = vec3( 0.5 * cos( t ), -0.3, 0.5 * sin( t ) );
        prism[2 * i + 1] = vec3( 0.5 * cos( t ), 0.3, 0.5 * sin( t ) );
      }
      const vec3 *inputs[3] = { sphere, few, prism };
      const usize counts[3] = { 400, 24, 128 };
      const fp64  tol[3]    = { hull_default_tolerance, hull_default_tolerance, 0 };
      // Per input: the lean and polygon hulls in float, and the double hulls of their widened
      // values; plain is a double hull to mix with.
      const hull_dataf    *hf[3];
      const hull_data     *hw[3];
      const polygon_hullf *pf[3];
      const polygon_hull  *pw[3];
      for( int k = 0; k < 3; ++k ) {
        quickhull_options o;
        o.tolerance = tol[k];
        hf[k] = convert_hull_dataf( *make_hull_data( inputs[k], counts[k], a, a, o ).hull, a );
        pf[k] =
          convert_polygon_hullf( *make_polygon_hull( inputs[k], counts[k], a, a, o ).hull, a );
        hw[k] = widened( *hf[k], a );
        pw[k] = widened( *pf[k], a );
      }
      const hull_data_placed placed_plain = make_hull_data( prism, 128, a, a );
      const hull_data       *plain        = placed_plain.hull;
      bool                   ok[8]        = { true, true, true, true, true, true, true, true };
      for( int i = 0; i < 216; ++i ) {
        const int  k = i % 3, j = ( i / 3 ) % 3, other = i % 4;
        const fp64 radius = ( i / 9 ) % 2 == 0 ? 0 : 0.02;
        const bool lean   = ( i / 18 ) % 2 == 0;
        const quat qa     = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        const quat qb = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
        );
        const vec3 at( rng.drand( -1.1, 1.1 ), rng.drand( -1.1, 1.1 ), rng.drand( -1.1, 1.1 ) );
        // A: the float hull and its widened twin. B: a float hull (twins again), a box, a double
        // hull, or A's other layout.
        const shape af = lean ? make_hull( vec3( 0, 0, 0 ), qa, hf[k], radius ) :
                                make_hull( vec3( 0, 0, 0 ), qa, pf[k], radius );
        const shape aw = lean ? make_hull( vec3( 0, 0, 0 ), qa, hw[k], radius ) :
                                make_hull( vec3( 0, 0, 0 ), qa, pw[k], radius );
        shape       bf, bw;
        if( other == 0 ) {
          bf = make_hull( at, qb, hf[j], 0 );
          bw = make_hull( at, qb, hw[j], 0 );
        } else if( other == 1 ) {
          bf = make_box( at, qb, vec3( 0.4, 0.2, 0.3 ), 0.01 );
          bw = bf;
        } else if( other == 2 ) {
          bf = make_hull( at, qb, plain, 0 );
          bw = bf;
        } else {
          bf = make_hull( at, qb, pf[j], 0.01 );
          bw = make_hull( at, qb, pw[j], 0.01 );
        }
        ok[0] = ok[0] && same( convex_contact( af, bf, m ), convex_contact( aw, bw, m ) );
        ok[1] = ok[1] && same( gjk_epa_contact( af, bf, m ), gjk_epa_contact( aw, bw, m ) );
        const distance_res df = distance( af, bf ), dw = distance( aw, bw );
        ok[2] = ok[2] && df.status == dw.status && df.iterations == dw.iterations &&
                df.distance == dw.distance && df.point_a == dw.point_a && df.point_b == dw.point_b;
        ok[3] = ok[3] && gjk_intersect( af, bf ) == gjk_intersect( aw, bw );
        const penetration_res mf = mpr_penetration( af, bf ), mw = mpr_penetration( aw, bw );
        ok[4] = ok[4] && mf.intersect == mw.intersect && mf.iterations == mw.iterations &&
                mf.distance == mw.distance && mf.normal == mw.normal;
        ok[5] = ok[5] && same( convex_manifold( af, bf, m ), convex_manifold( aw, bw, m ) );
        ok[6] = ok[6] && same( convex_cap_manifold( af, bf, m ), convex_cap_manifold( aw, bw, m ) );
      }
      for( int k = 0; k < 3; ++k ) {
        mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
        ok[7] = ok[7] &&
                same(
                  make_debug_mesh(
                    make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), hf[k] ).core, 1e-3, m, s
                  ),
                  make_debug_mesh(
                    make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), hw[k] ).core, 1e-3, m, s
                  )
                ) &&
                same(
                  make_debug_mesh(
                    make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), pf[k] ).core, 1e-3, m, s
                  ),
                  make_debug_mesh(
                    make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), pw[k] ).core, 1e-3, m, s
                  )
                );
      }
      const char *names[8] = { "contact",       "gjk_epa_contact", "distance",
                               "gjk_intersect", "mpr_penetration", "manifold",
                               "cap_manifold",  "debug mesh" };
      for( int q = 0; q < 8; ++q ) {
        INFO( names[q] );
        CHECK( ok[q] );
      }
    }

    // Whether two float hulls of the lean layout are the same, bit for bit.
    inline bool same_hullf( const hull_dataf &a, const hull_dataf &b ) {
      if(
        a.vertex_count != b.vertex_count || a.padded_count != b.padded_count ||
        a.face_count != b.face_count || a.dimension != b.dimension || a.bound != b.bound ||
        a.volume != b.volume || a.piece_first != b.piece_first ||
        ( a.vertex_across == nullptr ) != ( b.vertex_across == nullptr )
      ) {
        return false;
      }
      const usize nbs  = a.dimension == 3 ? a.vertex_first[a.vertex_count] : 0;
      bool        same = std::memcmp( a.x, b.x, 4 * a.padded_count ) == 0 &&
                         std::memcmp( a.y, b.y, 4 * a.padded_count ) == 0 &&
                         std::memcmp( a.z, b.z, 4 * a.padded_count ) == 0 &&
                         std::memcmp( a.nx, b.nx, 4 * a.face_count ) == 0 &&
                         std::memcmp( a.ny, b.ny, 4 * a.face_count ) == 0 &&
                         std::memcmp( a.nz, b.nz, 4 * a.face_count ) == 0 &&
                         std::memcmp( a.face_gap, b.face_gap, 4 * a.face_count ) == 0;
      if( a.dimension == 3 ) {
        same = same && std::memcmp( a.vertex_neighbours, b.vertex_neighbours, 4 * nbs ) == 0;
        if( a.vertex_across != nullptr ) {
          same = same && std::memcmp( a.vertex_across, b.vertex_across, 4 * nbs ) == 0;
        }
      }
      return same;
    }

    inline bool same_polygon_hullf( const polygon_hullf &a, const polygon_hullf &b ) {
      if(
        a.vertex_count != b.vertex_count || a.padded_count != b.padded_count ||
        a.face_count != b.face_count || a.face_padded_count != b.face_padded_count ||
        a.dimension != b.dimension || a.volume != b.volume
      ) {
        return false;
      }
      return std::memcmp( a.x, b.x, 4 * a.padded_count ) == 0 &&
             std::memcmp( a.y, b.y, 4 * a.padded_count ) == 0 &&
             std::memcmp( a.z, b.z, 4 * a.padded_count ) == 0 &&
             std::memcmp( a.nx, b.nx, 4 * a.face_padded_count ) == 0 &&
             std::memcmp( a.offsets, b.offsets, 4 * a.face_count ) == 0 &&
             std::memcmp( a.face_first, b.face_first, 4 * ( a.face_count + 1 ) ) == 0 &&
             std::memcmp( a.face_vertices, b.face_vertices, 4 * a.face_first[a.face_count] ) == 0;
    }

    // Directions where the float hull's support falls short of its scan: along each face's
    // normal, turned by 1e-9 to 1e-3, and random ones.
    inline uint32 float_support_shorts( const hull_dataf &h, xor_shift::Rng32 &rng ) {
      uint32 shorts = 0;
      for( uint32 i = 0; i < 3 * h.face_count + 128; ++i ) {
        vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        if( i < 3 * h.face_count ) {
          const uint32 f = i / 3;
          const vec3   n( h.nx[f], h.ny[f], h.nz[f] );
          d = i % 3 == 0 ? n : n + d * std::pow( 10.0, rng.drand( -9, -3 ) );
        }
        const uint32 v =
          geometric::helpers::hull_support_from( h, d, geometric::helpers::hull_no_warm ).vertex;
        const uint32 w = geometric::helpers::hull_scan( h, d );
        if( geometric::helpers::hull_dot( h, v, d ) < geometric::helpers::hull_dot( h, w, d ) ) {
          ++shorts;
        }
      }
      return shorts;
    }

    // The float builds of fp32 points: the double build of the widened points, converted. Each
    // family on a sphere, a noisy box, a prism on a 256-gon built at tolerance 0 (its caps split
    // into quads, and it climbs at every level), a flat polygon, a segment and a point.
    TEST_CASE( "hull: float hulls build from fp32 points in one call" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena f( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 41 );
      vec3f             *sphere = a.push_array<vec3f>( 400 );
      vec3f             *box    = a.push_array<vec3f>( 300 );
      vec3f             *prism  = a.push_array<vec3f>( 512 );
      vec3f             *flat   = a.push_array<vec3f>( 40 );
      vec3f             *seg    = a.push_array<vec3f>( 2 );
      vec3f             *one    = a.push_array<vec3f>( 1 );
      for( int i = 0; i < 400; ++i ) {
        vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        d         = vec3( 3, -2, 7 ) + norm( d ) * 1.7;
        sphere[i] = vec3f( fp32( d.x ), fp32( d.y ), fp32( d.z ) );
      }
      for( int i = 0; i < 300; ++i ) {
        vec3 p( rng.drand( -1, 1 ), rng.drand( -2, 2 ), rng.drand( -0.5, 0.5 ) );
        fp64 side = ( i & 8 ? 1 : -1 ) + 1e-5 * rng.drand( -1, 1 );
        if( i % 3 == 0 ) {
          p.x = side;
        } else if( i % 3 == 1 ) {
          p.y = 2 * side;
        } else {
          p.z = 0.5 * side;
        }
        box[i] = vec3f( fp32( p.x ), fp32( p.y ), fp32( p.z ) );
      }
      for( int i = 0; i < 256; ++i ) {
        const fp64 t     = 2 * M_PI * i / 256;
        prism[2 * i]     = vec3f( fp32( 1 + cos( t ) ), fp32( 0.5 ), fp32( sin( t ) ) );
        prism[2 * i + 1] = vec3f( fp32( 1 + cos( t ) ), fp32( -0.5 ), fp32( sin( t ) ) );
      }
      for( int i = 0; i < 40; ++i ) {
        const fp64 t = 2 * M_PI * i / 40;
        flat[i]      = vec3f( fp32( cos( t ) ), fp32( 0.25 ), fp32( 2 * sin( t ) ) );
      }
      seg[0]                 = vec3f( 1, 2, 3 );
      seg[1]                 = vec3f( -1, 0.5f, 2 );
      one[0]                 = vec3f( 0.1f, 0.2f, 0.3f );
      const vec3f *inputs[6] = { sphere, box, prism, flat, seg, one };
      const usize  counts[6] = { 400, 300, 512, 40, 2, 1 };
      bool         same      = true;
      bool         placed    = true;
      uint32       shorts    = 0;
      uint32       splits    = 0;
      for( int k = 0; k < 6; ++k ) {
        vec3 *w = a.push_array<vec3>( counts[k] );
        for( usize i = 0; i < counts[k]; ++i ) {
          w[i] = vec3( inputs[k][i].x, inputs[k][i].y, inputs[k][i].z );
        }
        for( int family = 0; family < 3; ++family ) {
          CAPTURE( k );
          CAPTURE( family );
          quickhull_options qh;
          qh.measure_error = true;
          qh.tolerance     = k == 2 ? 0 : hull_default_tolerance;
          grid_hull_options grid;
          grid.measure_error = true;
          support_sample_options sample;
          sample.steps         = 4;
          sample.measure_error = true;
          hull_data_reported     d;
          hull_dataf_reported    fr;
          hull_dataf_placed      fp;
          polygon_hull_reported  pd;
          polygon_hullf_reported pr;
          switch( family ) {
            case 0: {
              d  = make_hull_data_reported( w, counts[k], a, s, qh );
              fr = make_hull_dataf_reported( inputs[k], counts[k], f, s, qh );
              fp = make_hull_dataf( inputs[k], counts[k], f, s, qh );
              pd = make_polygon_hull_reported( w, counts[k], a, s, qh );
              pr = make_polygon_hullf_reported( inputs[k], counts[k], f, s, qh );
            } break;
            case 1: {
              d  = make_hull_data_reported( w, counts[k], a, s, grid );
              fr = make_hull_dataf_reported( inputs[k], counts[k], f, s, grid );
              fp = make_hull_dataf( inputs[k], counts[k], f, s, grid );
              pd = make_polygon_hull_reported( w, counts[k], a, s, grid );
              pr = make_polygon_hullf_reported( inputs[k], counts[k], f, s, grid );
            } break;
            default: {
              d  = make_hull_data_reported( w, counts[k], a, s, sample );
              fr = make_hull_dataf_reported( inputs[k], counts[k], f, s, sample );
              fp = make_hull_dataf( inputs[k], counts[k], f, s, sample );
              pd = make_polygon_hull_reported( w, counts[k], a, s, sample );
              pr = make_polygon_hullf_reported( inputs[k], counts[k], f, s, sample );
            } break;
          }
          REQUIRE( fr.hull != nullptr );
          REQUIRE( pr.hull != nullptr );
          // the converter on the double build of the widened points, bit for bit
          same = same && same_hullf( *fr.hull, *convert_hull_dataf( *d.hull, a ) );
          same = same && same_polygon_hullf( *pr.hull, *convert_polygon_hullf( *pd.hull, a ) );
          same = same && fr.centroid.x == d.centroid.x && fr.centroid.y == d.centroid.y &&
                 fr.centroid.z == d.centroid.z && pr.centroid.x == pd.centroid.x &&
                 pr.centroid.y == pd.centroid.y && pr.centroid.z == pd.centroid.z;
          same = same && fr.report.error == d.report.error &&
                 fr.report.vertex_count == d.report.vertex_count &&
                 fr.report.build_points == d.report.build_points &&
                 pr.report.error == pd.report.error;
          // the plain name: the same hull and centroid
          placed = placed && same_hullf( *fp.hull, *fr.hull ) && fp.centroid.x == fr.centroid.x &&
                   fp.centroid.y == fr.centroid.y && fp.centroid.z == fr.centroid.z;
          splits += fr.hull->piece_first != 0 ? 1 : 0;
          if( fr.hull->dimension == 3 ) {
            shorts += float_support_shorts( *fr.hull, rng );
          }
          f.reset();
          s.reset();
        }
      }
      CHECK( same );
      CHECK( placed );
      CHECK( splits > 0 ); // the prism's caps were split, so the lowering ran
      CHECK( shorts == 0 );
      // No points: no hull.
      CHECK( make_hull_dataf( sphere, 0, f, s ).hull == nullptr );
      CHECK( make_polygon_hullf( sphere, 0, f, s ).hull == nullptr );
    }

    // The double hulls of the float builds' hulls: the vertices and every integer array as the
    // float hull's, the normals unit in fp64 and within 1e-7 of the float ones, each polygon
    // plane through its face's furthest corner with every corner within fp32's bend of it.
    TEST_CASE( "hull: float hulls widen to double hulls" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 43 );
      vec3f             *sphere = a.push_array<vec3f>( 400 );
      vec3f             *prism  = a.push_array<vec3f>( 512 );
      vec3f             *flat   = a.push_array<vec3f>( 40 );
      vec3f             *seg    = a.push_array<vec3f>( 2 );
      vec3f             *one    = a.push_array<vec3f>( 1 );
      for( int i = 0; i < 400; ++i ) {
        vec3 d( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        d         = vec3( 3, -2, 7 ) + norm( d ) * 1.7;
        sphere[i] = vec3f( fp32( d.x ), fp32( d.y ), fp32( d.z ) );
      }
      for( int i = 0; i < 256; ++i ) {
        const fp64 t     = 2 * M_PI * i / 256;
        prism[2 * i]     = vec3f( fp32( 1 + cos( t ) ), fp32( 0.5 ), fp32( sin( t ) ) );
        prism[2 * i + 1] = vec3f( fp32( 1 + cos( t ) ), fp32( -0.5 ), fp32( sin( t ) ) );
      }
      for( int i = 0; i < 40; ++i ) {
        const fp64 t = 2 * M_PI * i / 40;
        flat[i]      = vec3f( fp32( cos( t ) ), fp32( 0.25 ), fp32( 2 * sin( t ) ) );
      }
      seg[0]                 = vec3f( 1, 2, 3 );
      seg[1]                 = vec3f( -1, 0.5f, 2 );
      one[0]                 = vec3f( 0.1f, 0.2f, 0.3f );
      const vec3f *inputs[5] = { sphere, prism, flat, seg, one };
      const usize  counts[5] = { 400, 512, 40, 2, 1 };
      bool         same      = true;
      fp64         unit      = 0; // the normals' largest |length - 1|
      fp64         turn      = 0; // their largest distance from the float normals
      fp64         bend      = 0; // the corners' largest distance below their plane
      bool         above     = false;
      for( int k = 0; k < 5; ++k ) {
        quickhull_options qh;
        qh.tolerance             = k == 1 ? 0 : hull_default_tolerance;
        const hull_dataf    *hf  = make_hull_dataf( inputs[k], counts[k], a, a, qh ).hull;
        const polygon_hullf *pf  = make_polygon_hullf( inputs[k], counts[k], a, a, qh ).hull;
        const hull_data     *hd  = convert_hull_data( *hf, a );
        const polygon_hull  *pd  = convert_polygon_hull( *pf, a );
        const uint32         nbs = hf->vertex_first[hf->vertex_count];
        same =
          same && hd->vertex_count == hf->vertex_count && hd->padded_count == hf->padded_count &&
          hd->face_count == hf->face_count && hd->dimension == hf->dimension &&
          hd->volume == hf->volume && hd->area == hf->area && hd->mean_width == hf->mean_width &&
          hd->piece_first == hf->piece_first && pd->area == pf->area &&
          pd->mean_width == pf->mean_width &&
          ( hd->vertex_across == nullptr ) == ( hf->vertex_across == nullptr ) &&
          std::memcmp( hd->starts, hf->starts, sizeof( hd->starts ) ) == 0 &&
          std::memcmp( hd->face_edges, hf->face_edges, 8 * usize( hf->face_count ) ) == 0 &&
          std::memcmp( hd->vertex_first, hf->vertex_first, 4 * ( hf->vertex_count + 1 ) ) == 0 &&
          std::memcmp( hd->vertex_neighbours, hf->vertex_neighbours, 4 * nbs ) == 0 &&
          std::memcmp( hd->face_gap, hf->face_gap, 4 * usize( hf->face_count ) ) == 0 &&
          std::memcmp( pd->face_gap, pf->face_gap, 4 * usize( pf->face_count ) ) == 0;
        if( hf->vertex_across != nullptr ) {
          same = same && std::memcmp( hd->vertex_across, hf->vertex_across, 4 * nbs ) == 0;
        }
        for( uint32 v = 0; v < hf->padded_count; ++v ) {
          same = same && hd->x[v] == fp64( hf->x[v] ) && hd->y[v] == fp64( hf->y[v] ) &&
                 hd->z[v] == fp64( hf->z[v] );
        }
        for( uint32 f = 0; f < hf->face_count; ++f ) {
          const vec3 m = hd->normals[f];
          unit         = std::fmax( unit, std::fabs( len( m ) - 1 ) );
          turn         = std::fmax( turn, len( m - vec3( hf->nx[f], hf->ny[f], hf->nz[f] ) ) );
        }
        same =
          same && pd->vertex_count == pf->vertex_count && pd->padded_count == pf->padded_count &&
          pd->face_count == pf->face_count && pd->face_padded_count == pf->face_padded_count &&
          pd->dimension == pf->dimension && pd->volume == pf->volume &&
          std::memcmp( pd->face_first, pf->face_first, 4 * ( pf->face_count + 1 ) ) == 0 &&
          std::memcmp( pd->face_vertices, pf->face_vertices, 4 * pf->face_first[pf->face_count] ) ==
            0;
        for( uint32 v = 0; v < pf->padded_count; ++v ) {
          same = same && pd->x[v] == fp64( pf->x[v] ) && pd->y[v] == fp64( pf->y[v] ) &&
                 pd->z[v] == fp64( pf->z[v] );
        }
        for( uint32 f = 0; f < pf->face_padded_count; ++f ) {
          const vec3 m( pd->nx[f], pd->ny[f], pd->nz[f] );
          unit = std::fmax( unit, std::fabs( len( m ) - 1 ) );
          turn = std::fmax( turn, len( m - vec3( pf->nx[f], pf->ny[f], pf->nz[f] ) ) );
        }
        for( uint32 f = 0; f < pf->face_count; ++f ) {
          const vec3 m( pd->nx[f], pd->ny[f], pd->nz[f] );
          fp64       top = -DBL_MAX;
          for( uint32 c = pf->face_first[f]; c < pf->face_first[f + 1]; ++c ) {
            const uint32 v = pf->face_vertices[c];
            const fp64   d = dot( m, vec3( pd->x[v], pd->y[v], pd->z[v] ) );
            above          = above || d > pd->offsets[f];
            bend           = std::fmax( bend, pd->offsets[f] - d );
            top            = std::fmax( top, d );
          }
          same = same && top == pd->offsets[f];
        }
      }
      CHECK( same );
      CHECK( unit < 4e-16 );
      CHECK( turn < 1e-7 );
      CHECK( !above );
      CHECK( bend < 4e-6 );
    }

    // The furthest a face's gap is from a search over every corner not on the face, over the mean
    // width, or from 0 for a face with a corner of too many neighbours to search; huge when a hull
    // that is not a solid has a gap other than FLT_MAX. corners has room for the hull's vertices.
    inline fp64 gap_error( const hull_data &h, uint32 *corners ) {
      fp64 worst = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        if( h.dimension != 3 ) {
          worst = h.face_gap[f] == FLT_MAX ? worst : 1e300;
          continue;
        }
        const uint32 n  = geometric::helpers::hull_face( h, f, corners );
        fp64         on = -DBL_MAX, off = -DBL_MAX;
        bool         crowded = false;
        for( uint32 k = 0; k < n; ++k ) {
          const uint32 v = corners[k];
          crowded        = crowded || h.vertex_first[v + 1] - h.vertex_first[v] >
                                        geometric::helpers::hull_gap_neighbours;
        }
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          bool corner = false;
          for( uint32 k = 0; k < n; ++k ) {
            corner = corner || corners[k] == v;
          }
          const fp64 d = dot( h.normals[f], vec3( h.x[v], h.y[v], h.z[v] ) );
          on           = corner ? std::fmax( on, d ) : on;
          off          = corner ? off : std::fmax( off, d );
        }
        const fp64 gap = crowded ? 0 : std::fmax( 0.0, ( on - off ) / h.mean_width );
        worst          = std::fmax( worst, std::fabs( gap - fp64( h.face_gap[f] ) ) );
      }
      return worst;
    }

    inline fp64 gap_error( const polygon_hull &h ) {
      fp64 worst = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        if( h.dimension != 3 ) {
          worst = h.face_gap[f] == FLT_MAX ? worst : 1e300;
          continue;
        }
        const vec3 m( h.nx[f], h.ny[f], h.nz[f] );
        fp64       off     = -DBL_MAX;
        bool       crowded = false;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          bool corner = false;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            corner = corner || h.face_vertices[k] == v;
          }
          off = corner ? off : std::fmax( off, dot( m, vec3( h.x[v], h.y[v], h.z[v] ) ) );
          // A solid's vertex has as many neighbours as faces.
          uint32 faces = 0;
          for( uint32 k = 0; corner && k < h.face_first[h.face_count]; ++k ) {
            faces += h.face_vertices[k] == v ? 1 : 0;
          }
          crowded = crowded || faces > geometric::helpers::hull_gap_neighbours;
        }
        const fp64 gap = crowded ? 0 : std::fmax( 0.0, ( h.offsets[f] - off ) / h.mean_width );
        worst          = std::fmax( worst, std::fabs( gap - fp64( h.face_gap[f] ) ) );
      }
      return worst;
    }

    // Points on a sphere (0), in a cube (1), on a box's noisy sides (2), a prism (3), a flat
    // disc (4), a cone (5), all about 2 across.
    inline void gap_points( int kind, xor_shift::Rng32 &rng, vec3 *out, uint32 n ) {
      for( uint32 i = 0; i < n; ++i ) {
        const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        const fp64 t = 2 * M_PI * ( i / 2 ) / ( n / 2 );
        switch( kind ) {
          case 0: {
            out[i] = norm( p );
          } break;
          case 1: {
            out[i] = p;
          } break;
          case 2: {
            const fp64 side = ( i & 8 ? 1 : -1 ) + 0.01 * p.x * p.y;
            out[i]          = i % 3 == 0 ? vec3( side, p.y, p.z ) :
                              i % 3 == 1 ? vec3( p.x, side, p.z ) :
                                           vec3( p.x, p.y, side );
          } break;
          case 3: {
            out[i] = vec3( cos( t ), i % 2 ? 0.5 : -0.5, sin( t ) );
          } break;
          case 5: {
            const fp64 r = 2 * M_PI * i / ( n - 1 );
            out[i]       = i == 0 ? vec3( 0, 1, 0 ) : vec3( cos( r ), 0, sin( r ) );
          } break;
          default: {
            out[i] = vec3( p.x, 0, p.z );
          } break;
        }
      }
    }

    TEST_CASE( "hull: a face's gap is its nearest other corner's" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      const uint32       counts[4] = { 8, 30, 100, 300 };
      vec3               pts[300], scaled[300];
      uint32             corners[300];
      fp64               worst = 0, scaling = 0;
      bool               pieces = true, rounded = true;
      bool               cone  = true;
      uint32             split = 0, rough = 0, sides = 0;
      for( int kind = 0; kind < 6; ++kind ) {
        for( uint32 c = 0; c < 4; ++c ) {
          const uint32 n = counts[c];
          gap_points( kind, rng, pts, n );
          for( uint32 i = 0; i < n; ++i ) {
            scaled[i] = pts[i] * 64.0;
          }
          const hull_data    *h = make_hull_data( pts, n, a, s, quickhull_options() ).hull;
          const polygon_hull *p = make_polygon_hull( pts, n, a, s, quickhull_options() ).hull;
          grid_hull_options   grid;
          const hull_data    *g = make_hull_data( pts, n, a, s, grid ).hull;
          const polygon_hull *q = make_polygon_hull( pts, n, a, s, grid ).hull;
          worst = std::fmax( worst, std::fmax( gap_error( *h, corners ), gap_error( *p ) ) );
          worst = std::fmax( worst, std::fmax( gap_error( *g, corners ), gap_error( *q ) ) );
          // The same share of the size at any size (a power of 2, so nothing rounds otherwise).
          const hull_data *big = make_hull_data( scaled, n, a, s, quickhull_options() ).hull;
          REQUIRE( big->face_count == h->face_count );
          for( uint32 f = 0; f < h->face_count; ++f ) {
            scaling = std::fmax( scaling, std::fabs( big->face_gap[f] - h->face_gap[f] ) );
            rough += h->dimension == 3 && h->face_gap[f] < 0.003 ? 1 : 0;
          }
          // The sides of a cone of many points take the 0, the search being left out.
          for( uint32 f = 0; kind == 5 && n >= 100 && f < p->face_count; ++f ) {
            const bool side = p->ny[f] > 0;
            cone            = cone && ( !side || p->face_gap[f] == 0 );
            sides += side ? 1 : 0;
          }
          // A split face's pieces lie in one plane.
          for( uint32 f = h->piece_first; h->piece_first != 0 && f < h->face_count; ++f ) {
            pieces = pieces && h->face_gap[f] < 1e-9;
            ++split;
          }
          // The float hulls keep the gaps.
          const hull_dataf    *hf = convert_hull_dataf( *h, a );
          const polygon_hullf *pf = convert_polygon_hullf( *p, a );
          rounded = rounded &&
                    std::memcmp( hf->face_gap, h->face_gap, 4 * usize( h->face_count ) ) == 0 &&
                    std::memcmp( pf->face_gap, p->face_gap, 4 * usize( p->face_count ) ) == 0;
        }
      }
      CHECK( worst < 1e-7 );
      CHECK( scaling == 0 );
      CHECK( pieces );
      CHECK( cone );
      CHECK( sides > 0 );
      CHECK( rounded );
      CHECK( split > 0 );
      CHECK( rough > 0 );
    }

    // A float hull is written as its layout's double kind with its points widened: the same text
    // as the double hull of the widened values gives, and it reads back as that kind.
    TEST_CASE( "hull: a scene file writes float hulls widened" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 29 );
      vec3               points[200];
      for( int i = 0; i < 200; ++i ) {
        points[i] = vec3( rng.drand( -1, 1 ), rng.drand( -0.5, 0.5 ), rng.drand( -0.7, 0.7 ) );
      }
      const hull_dataf    *hf = convert_hull_dataf( *make_hull_data( points, 200, a, a ).hull, a );
      const polygon_hullf *pf =
        convert_polygon_hullf( *make_polygon_hull( points, 200, a, a ).hull, a );
      const quat q = norm( quat( 0.1, 0.2, -0.3, 0.9 ) );
      scene_file ff, fw;
      add_object( ff, make_hull( vec3( 1, 2, 3 ), q, hf ) );
      add_object( ff, make_hull( vec3( -1, 0, 0 ), q, pf, 0.05 ) );
      add_object( fw, make_hull( vec3( 1, 2, 3 ), q, widened( *hf, a ) ) );
      add_object( fw, make_hull( vec3( -1, 0, 0 ), q, widened( *pf, a ), 0.05 ) );
      const col::str tf = write_scene_file( ff, a, s );
      const col::str tw = write_scene_file( fw, a, s );
      CHECK( col::str_slice( tf ) == col::str_slice( tw ) );
      const scene_file_read_res r = read_scene_file( col::str_slice( tf ), s );
      REQUIRE( r.error == nullptr );
      REQUIRE( r.file.objects.count() == 2 );
      CHECK( r.file.objects[0].body.core.type == shape_hull );
      CHECK( r.file.objects[1].body.core.type == shape_polygon_hull );
      CHECK( r.file.objects[1].body.core.radius == 0.05 );
      CHECK( r.file.objects[0].body.core.params.hull.data->vertex_count == hf->vertex_count );
    }


    // The shared form names each vertex's input point, also after the filter of inside points
    // and whatever the scratch arena held before. The build finds the input point by comparing all
    // the bytes of two points, so the filter's copies must have the unused fourth number too.
    TEST_CASE( "hull: the filter keeps the extreme points and renumbers them" ) {
      using namespace geometric::helpers;
      mem::growing_arena s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 29 );
      const uint32       n      = 1500;
      vec3              *points = s.push_array<vec3>( n );
      vec3              *kept   = s.push_array<vec3>( n );
      for( int kind = 0; kind < 3; ++kind ) {
        for( uint32 i = 0; i < n; ++i ) {
          // a cloud, a box with many points on its sides (the first on a side is the extreme
          // there, and lies in the middle of it), and a grid with many ties
          vec3 p( rng.drand( -1, 1 ), rng.drand( -2, 2 ), rng.drand( -3, 3 ) );
          if( kind == 1 ) {
            p.x = i % 3 == 0 ? 1 : ( i % 3 == 1 ? -1 : p.x );
            p.z = i % 5 == 0 ? 3 : ( i % 5 == 1 ? -3 : p.z );
          } else if( kind == 2 ) {
            p = vec3( i * 7 % 11, i * 5 % 13, i * 3 % 17 );
          }
          points[i] = p;
        }
        const qh_spread before = qh_spread_of( points, n, true );
        qh_spread       after  = before;
        const uint32    left =
          qh_filter( points, n, after, kept, 8, qh_filter_limits{ 16, 8, false }, s );
        REQUIRE( left < n );
        const qh_spread again = qh_spread_of( kept, left, true );
        REQUIRE( again.count == before.count );
        bool same = true, as_found = true;
        for( uint32 k = 0; k < before.count; ++k ) {
          same     = same && len_sqr( kept[after.point[k]] - points[before.point[k]] ) == 0;
          as_found = as_found && after.point[k] == again.point[k];
        }
        for( int k = 0; k < 6; ++k ) {
          as_found = as_found && after.box.at[k] == again.box.at[k];
        }
        for( int k = 0; k < 4; ++k ) {
          as_found = as_found && after.corner[k] == again.corner[k];
        }
        CHECK( same );
        CHECK( as_found );
      }
    }

    TEST_CASE( "hull: the form's input points after the filter in a used arena" ) {
      mem::growing_arena o( 1 << 20, 1 << 20, 1 << 28 ), s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 11 );
      constexpr usize    n = 600;
      // bytes that differ from place to place, then given back
      const usize dirt  = usize( 1 ) << 20;
      uint8      *bytes = static_cast<uint8 *>( s.push_bytes( dirt, 32 ) );
      for( usize i = 0; i < dirt; ++i ) {
        bytes[i] = uint8( rng.next() | 1 );
      }
      s.pop( dirt );
      vec3 *cloud = s.push_array<vec3>( n );
      for( usize i = 0; i < n; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( d ) > 1 || len( d ) < 0.1 );
        cloud[i] = i % 2 == 0 ? d * 0.5 : norm( d ); // half well inside, half on the sphere
      }
      quickhull_options opt;
      opt.filter_points = 100;
      const geometric::helpers::qh_build b =
        geometric::helpers::quickhull( cloud, n, o, false, opt, s, true );
      const geometric::helpers::hull_form &f = b.hull.form;
      CHECK( b.build_points < n ); // the filter dropped some
      REQUIRE( f.dimension == 3 );
      uint32 beyond = 0, other = 0;
      for( uint32 v = 0; v < f.vertex_count; ++v ) {
        if( f.input[v] >= n ) {
          ++beyond;
          continue;
        }
        const vec3 p = vec3( f.x[v], f.y[v], f.z[v] ) + f.centroid;
        other += len( p - cloud[f.input[v]] ) < 1e-12 * ( 1 + len( p ) ) ? 0 : 1;
      }
      CHECK( beyond == 0 );
      CHECK( other == 0 );
    }

    // A float polygon hull's planes: each goes through its face's furthest corner, so no corner of
    // the face is above it by more than the rounding of the offset itself, half a step of fp32
    // (the double hulls' rule, in the storage's rounding).
    TEST_CASE( "hull: no corner above a float polygon hull's planes" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      vec3               prism[128];
      for( int i = 0; i < 64; ++i ) {
        const fp64 t     = 2 * M_PI * i / 64;
        prism[2 * i]     = vec3( 1 + cos( t ), 0.5, sin( t ) );
        prism[2 * i + 1] = vec3( 1 + cos( t ), -0.5, sin( t ) );
      }
      // turned, so that the caps' corners round off their plane
      const quat turn = norm( quat( 0.3, -0.2, 0.5, 0.8 ) );
      for( int i = 0; i < 128; ++i ) {
        prism[i] = rotate( prism[i], turn );
      }
      quickhull_options qh;
      qh.tolerance               = 0;
      const polygon_hull  *pd    = make_polygon_hull( prism, 128, a, a, qh ).hull;
      const polygon_hullf *pf    = convert_polygon_hullf( *pd, a );
      uint32               above = 0;
      fp64                 most  = 0; // in steps of the offset's fp32
      for( uint32 f = 0; f < pf->face_count; ++f ) {
        const fp64 offset = pf->offsets[f];
        const fp64 step =
          fp64( std::nextafter( std::fabs( pf->offsets[f] ), FLT_MAX ) ) - std::fabs( offset );
        for( uint32 k = pf->face_first[f]; k < pf->face_first[f + 1]; ++k ) {
          const uint32 v = pf->face_vertices[k];
          const fp64   d = fp64( pf->nx[f] ) * fp64( pf->x[v] ) +
                           fp64( pf->ny[f] ) * fp64( pf->y[v] ) +
                           fp64( pf->nz[f] ) * fp64( pf->z[v] ) - offset;
          above += d > 0.5 * step ? 1 : 0;
          most = std::fmax( most, d / step );
        }
      }
      INFO( "the highest corner is " << most << " steps above its plane" );
      CHECK( above == 0 );
    }

    // A rounded copy of a float hull answers a support query as well as its base does: the climb
    // over its edges ends at the vertex a scan of them all finds. The build sees to that by
    // lowering the corners of the pieces of a split face until none stands over a chord, in the
    // storage's own rounding. The copy moves every vertex, which rounds each anew, so it has to
    // lower them again, or the climb stops short on a face that isn't square to an axis.
    //
    // A prism on an egg of 128 corners, lopsided so that rounding moves its centre of mass, with
    // its caps in planes x - 3 y = c and every corner on a grid, so that the caps are flat to the
    // bit in the base.
    TEST_CASE( "hull: a rounded copy of a float hull climbs as its base" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), s( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 77 );
      constexpr int      sides = 128;
      vec3f              points[2 * sides];
      const fp64         grid = 4096;
      for( int i = 0; i < sides; ++i ) {
        const fp64 t      = 2 * M_PI * i / sides;
        const fp64 wide   = cos( t ) > 0 ? 1.5 : 1;
        const fp64 u      = std::round( wide * cos( t ) * grid ) / grid;
        const fp64 w      = std::round( sin( t ) * grid ) / grid;
        points[2 * i]     = vec3f( fp32( 3 * u - 0.375 ), fp32( u + 1.125 ), fp32( w ) );
        points[2 * i + 1] = vec3f( fp32( 3 * u + 0.375 ), fp32( u - 1.125 ), fp32( w ) );
      }
      quickhull_options qh;
      qh.tolerance                 = 0;
      const hull_dataf_placed base = make_hull_dataf( points, 2 * sides, a, s, qh );
      REQUIRE( base.hull->piece_first != 0 ); // the caps are split
      CHECK( float_support_shorts( *base.hull, rng ) == 0 );
      const fp64 radii[3] = { 0.015625, 0.25, 0.5 };
      uint32     shorts   = 0;
      for( int i = 0; i < 3; ++i ) {
        const hull_dataf_placed copy = hull_rounded_copy( base, radii[i], a, s );
        shorts += float_support_shorts( *copy.hull, rng );
      }
      CHECK( shorts == 0 );
    }
  } // namespace hull_test
} // namespace styx
