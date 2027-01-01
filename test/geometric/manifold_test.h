#pragma once
#include <cmath>
#include <thread>

namespace styx {
  namespace manifold_test {
    using namespace geometric;
    using gjk_test::pair_seed;
    using gjk_test::random_point;
    using gjk_test::random_rotation;
    using gjk_test::random_shape;

    inline quat turn( const vec3 &axis, fp64 angle ) {
      return quat( axis / len( axis ) * std::sin( angle / 2 ), std::cos( angle / 2 ) );
    }

    // How far p lies outside s, by the support planes in 26 directions in the world and 26 in
    // the shape's own frame (0 inside).
    inline fp64 outside( const shape &s, const vec3 &p ) {
      fp64 most = 0;
      for( int x = -1; x <= 1; ++x ) {
        for( int y = -1; y <= 1; ++y ) {
          for( int z = -1; z <= 1; ++z ) {
            if( x == 0 && y == 0 && z == 0 ) {
              continue;
            }
            vec3 u( x, y, z );
            u = u / len( u );
            for( int f = 0; f < 2; ++f ) {
              const vec3 d = f == 0 ? u : rotate( u, s.rotation );
              const fp64 o = dot( p - support( s, d ), d );
              most         = o > most ? o : most;
            }
          }
        }
      }
      return most;
    }

    // The largest error in a manifold's points, relative to scale: point_a - point_b along the
    // normal against distance and across it beyond the margin, a point outside its shape, a
    // distance beyond the margin, and the deepest point against the contact's distance.
    inline fp64 point_error(
      const shape &a, const shape &b, const manifold_res &m, fp64 margin, fp64 scale,
      bool deepest_too = true
    ) {
      fp64 worst   = 0;
      fp64 deepest = 1e300;
      for( uint32 k = 0; k < m.count; ++k ) {
        const manifold_point &p = m.points[k];
        const vec3            g = p.point_a - p.point_b;
        fp64                  e = fabs( dot( g, m.normal ) - p.distance );
        const fp64            l = len( g - m.normal * dot( g, m.normal ) ) - margin; // across
        e                       = l > e ? l : e;
        e                       = outside( a, p.point_a ) > e ? outside( a, p.point_a ) : e;
        e                       = outside( b, p.point_b ) > e ? outside( b, p.point_b ) : e;
        e                       = p.distance - margin > e ? p.distance - margin : e;
        worst                   = e > worst ? e : worst;
        deepest                 = p.distance < deepest ? p.distance : deepest;
      }
      if( m.count > 0 && deepest_too ) {
        const fp64 e = fabs( deepest - m.contact.distance );
        worst        = e > worst ? e : worst;
      }
      return worst / scale;
    }

    inline fp64 most_y_off( const manifold_res &m, fp64 ya, fp64 yb ) {
      fp64 worst = 0;
      for( uint32 k = 0; k < m.count; ++k ) {
        const fp64 e = fabs( m.points[k].point_a.y - ya ) + fabs( m.points[k].point_b.y - yb );
        worst        = e > worst ? e : worst;
      }
      return worst;
    }

    // The face manifold's interval clipping against plane by plane, for a turned box resting on
    // a larger one, wholly on it and hanging over its edge and corner.
    TEST_CASE( "manifold: interval clipping of the faces" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      manifold_options   iv;
      iv.interval_clip = true;
      const vec3 at[3] =
        { vec3( 0.3, 0.498, 0.2 ), vec3( 1.9, 0.498, 0.3 ), vec3( 1.85, 0.498, -1.9 ) };
      for( int k = 0; k < 3; ++k ) {
        for( int t = 0; t < 8; ++t ) {
          const quat         turn = quat::rotation( vec3( 0, 1, 0 ), 0.2 * t );
          const quat         tilt = quat::rotation( vec3( 1, 0, 0 ), 0.003 * t );
          const shape        top  = make_box( at[k], tilt * turn, vec3( 0.5, 0.5, 0.5 ) );
          const manifold_res m    = convex_manifold( top, ground, scratch, 0.01 );
          const manifold_res w =
            convex_manifold( top, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), iv );
          CHECK( w.count == m.count );
          for( uint32 j = 0; j < m.count; ++j ) {
            fp64 nearest = 1e300;
            for( uint32 q = 0; q < w.count; ++q ) {
              nearest = std::fmin( nearest, len( w.points[q].point_a - m.points[j].point_a ) );
            }
            CHECK( nearest < 1e-9 );
          }
        }
      }
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "manifold: a box resting on a box" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const shape        top    = make_box( vec3( 0, 0.498, 0 ), id, vec3( 0.5, 0.5, 0.5 ) );

      for( int k = 0; k < 2; ++k ) {
        const fp64         margin = k == 0 ? 0.0 : 0.01;
        const manifold_res m      = convex_manifold( top, ground, scratch, margin );
        CHECK( m.count == 4 );
        CHECK( len( m.normal - vec3( 0, 1, 0 ) ) < 1e-9 );
        CHECK( most_y_off( m, -0.002, 0 ) < 1e-9 );
        for( uint32 j = 0; j < m.count; ++j ) {
          CHECK( fabs( m.points[j].distance + 0.002 ) < 1e-9 );
          // the corners, moved in by the margin's rounding
          CHECK( fabs( fabs( m.points[j].point_b.x ) - ( 0.5 - margin ) ) < 1e-9 );
          CHECK( fabs( fabs( m.points[j].point_b.z ) - ( 0.5 - margin ) ) < 1e-9 );
        }
        CHECK( point_error( top, ground, m, margin, 1 ) < 1e-9 );
      }
      // Apart: nothing.
      shape high      = top;
      high.position.y = 0.6;
      CHECK( convex_manifold( high, ground, scratch ).count == 0 );
      CHECK( scratch.pos() == 0 );
    }

    // A small box resting on a large split cap (helpers::hull_split_form) off its first piece,
    // the quad the face is found as. Without a history the manifold has the quad, which misses
    // the box off it; frame by frame, with the history fed back, the face grows a level deeper
    // where the box reaches (helpers::refine_feature) until the box's 4 corners are kept, both
    // ways round and on both lean hulls, within refine_depth_most + 1 frames.
    TEST_CASE( "manifold: a small box off a split cap's first piece" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 26 );
      const uint32       rim = 256;
      vec3              *pts = a.push_array<vec3>( 2 * rim );
      for( uint32 j = 0; j < rim; ++j ) {
        const fp64 t   = 6.283185307179586 * j / rim;
        pts[2 * j]     = vec3( 0.8 * std::cos( t ), -0.5, 0.8 * std::sin( t ) );
        pts[2 * j + 1] = vec3( 0.8 * std::cos( t ), 0.5, 0.8 * std::sin( t ) );
      }
      quickhull_options o;
      o.tolerance               = 0;
      const hull_data_placed d  = make_hull_data( pts, 2 * rim, a, a, o );
      const hull_dataf      *df = convert_hull_dataf( *d.hull, a );
      const quat             id( 0, 0, 0, 1 );
      const shape            prisms[2] =
        { make_hull( d.centroid, id, d.hull ), make_hull( d.centroid, id, df ) };
      const fp64         hb = 0.04;
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      uint32             bad = 0, checked = 0, most_frames = 0;
      for( int h = 0; h < 2; ++h ) {
        for( int r = 0; r < 4; ++r ) {
          const fp64 radii[4] = { 0.3, 0.62, 0.7, 0.74 };
          for( int k = 0; k < 16; ++k ) {
            const fp64  t = 3.14159265358979323846 * k / 8;
            const vec3  c( radii[r] * std::cos( t ), 0.5 + hb - 0.01, radii[r] * std::sin( t ) );
            const shape box = make_box( c, id, vec3( hb, hb, hb ) );
            for( int w = 0; w < 2; ++w ) {
              const shape     &sa = w == 0 ? prisms[h] : box;
              const shape     &sb = w == 0 ? box : prisms[h];
              manifold_history hist;
              manifold_res     m      = convex_manifold( sa, sb, scratch, 0 );
              uint32           frames = 1;
              while( m.refine_rising && frames < 16 ) {
                hist = manifold_history_of( m, sa, sb );
                m    = convex_manifold( sa, sb, scratch, 0, vec3( 0, 0, 0 ), hist );
                ++frames;
              }
              most_frames = frames > most_frames ? frames : most_frames;
              ++checked;
              bool fine = m.count == 4;
              for( uint32 j = 0; j < m.count; ++j ) {
                const vec3 q = m.points[j].point_a;
                fine         = fine && fabs( fabs( q.x - c.x ) - hb ) < 1e-5 &&
                               fabs( fabs( q.z - c.z ) - hb ) < 1e-5 &&
                               fabs( m.points[j].distance + 0.01 ) < 1e-5;
              }
              bad += fine ? 0 : 1;
              CHECK( scratch.pos() == 0 );
            }
          }
        }
      }
      CHECK( checked == 256 );
      CHECK( bad == 0 );
      CHECK( most_frames >= 2 ); // off the quad it takes frames
      CHECK( most_frames <= manifold_options().refine_depth_most + 1 );
    }

    // The thesis's trouble: the normal and the points must not jump under tiny movements.
    TEST_CASE( "manifold: small tilts and turns of a resting box" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      manifold_res       last;
      fp64               most_jump = 0, most_normal = 0, most_error = 0;
      uint32             fewest = 4;
      for( int step = 0; step <= 100; ++step ) {
        const fp64   t   = 2e-3 * step / 100; // tilt about x, up to 2e-3
        const quat   q   = turn( vec3( 1, 0, 0 ), t ) * turn( vec3( 0, 1, 0 ), 0.3 * step / 100 );
        const shape  top = make_box( vec3( 0, 0.498, 0 ), q, vec3( 0.5, 0.5, 0.5 ) );
        manifold_res m   = convex_manifold( top, ground, scratch );
        fewest           = m.count < fewest ? m.count : fewest;
        fp64 ne          = len( m.normal - vec3( 0, 1, 0 ) );
        most_normal      = ne > most_normal ? ne : most_normal;
        fp64 pe          = point_error( top, ground, m, 0.01, 1 );
        most_error       = pe > most_error ? pe : most_error;
        if( step > 0 ) {
          // every point closest one of the last step's points
          for( uint32 k = 0; k < m.count; ++k ) {
            fp64 closest = 1e300;
            for( uint32 j = 0; j < last.count; ++j ) {
              const fp64 d = len( m.points[k].point_b - last.points[j].point_b );
              closest      = d < closest ? d : closest;
            }
            most_jump = closest > most_jump ? closest : most_jump;
          }
        }
        last = m;
      }
      CHECK( fewest == 4 );
      CHECK( most_normal < 3e-3 ); // the normal follows the tilt, no more
      CHECK( most_jump < 5e-3 );   // 0.003 of a turn moves a corner 2e-3
      CHECK( most_error < 1e-9 );

      // Snapped, the normal is the reference face's exactly.
      const shape top =
        make_box( vec3( 0, 0.498, 0 ), turn( vec3( 1, 0, 0 ), 1e-3 ), vec3( 0.5, 0.5, 0.5 ) );
      manifold_options snap;
      snap.snap_angle = 0.02;
      const manifold_res s =
        convex_manifold( top, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), snap );
      CHECK( s.count == 4 );
      // the reference is the box's face (A's, on a near tie), so the normal is that face's
      CHECK( len( s.normal - rotate( vec3( 0, 1, 0 ), top.rotation ) ) < 1e-12 );
      CHECK( len( s.normal - s.contact.normal ) > 1e-4 );
      CHECK( len( convex_manifold( top, ground, scratch ).normal - s.contact.normal ) == 0 );
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "manifold: edges, caps, capsules, spheres and hulls" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 26 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const fp64         pi     = 3.14159265358979323846;

      // A box on its edge: two points, at the edge's ends.
      {
        const shape top = make_box(
          vec3( 0, 0.5 * std::sqrt( 2.0 ) - 0.002, 0 ), turn( vec3( 0, 0, 1 ), pi / 4 ),
          vec3( 0.5, 0.5, 0.5 )
        );
        const manifold_res m = convex_manifold( top, ground, scratch, 0.0 );
        CHECK( m.count == 2 );
        for( uint32 k = 0; k < m.count; ++k ) {
          CHECK( fabs( fabs( m.points[k].point_b.z ) - 0.5 ) < 1e-9 );
          CHECK( fabs( m.points[k].distance + 0.002 ) < 1e-9 );
        }
        CHECK( point_error( top, ground, m, 0, 1 ) < 1e-9 );
      }
      // A cylinder on its cap: four points of the rim; on its side: the two ends of a line.
      {
        const shape  stand = make_cylinder( vec3( 0, 0.498, 0 ), id, 0.5, 0.3 );
        manifold_res m     = convex_manifold( stand, ground, scratch, 0.0 );
        CHECK( m.count == 4 );
        for( uint32 k = 0; k < m.count; ++k ) {
          const vec3 p = m.points[k].point_b;
          CHECK( fabs( std::sqrt( p.x * p.x + p.z * p.z ) - 0.3 ) < 1e-9 );
          CHECK( fabs( m.points[k].distance + 0.002 ) < 1e-9 );
        }
        CHECK( point_error( stand, ground, m, 0, 1 ) < 1e-9 );
        const shape lie =
          make_cylinder( vec3( 0, 0.298, 0 ), turn( vec3( 0, 0, 1 ), pi / 2 ), 0.5, 0.3 );
        m = convex_manifold( lie, ground, scratch, 0.0 );
        CHECK( m.count == 2 );
        for( uint32 k = 0; k < m.count; ++k ) {
          CHECK( fabs( fabs( m.points[k].point_b.x ) - 0.5 ) < 1e-9 );
        }
        CHECK( point_error( lie, ground, m, 0, 1 ) < 1e-9 );
      }
      // A capsule lying on the box, the same tilted by 30 degrees, and on another capsule.
      {
        const quat   flat = turn( vec3( 0, 0, 1 ), pi / 2 );
        const shape  cap  = make_segment( vec3( 0, 0.198, 0 ), flat, 0.6, 0.2 );
        manifold_res m    = convex_manifold( cap, ground, scratch );
        CHECK( m.count == 2 );
        CHECK( point_error( cap, ground, m, 0.01, 1 ) < 1e-9 );
        const shape tilt = make_segment(
          vec3( 0, 0.198 + 0.6 * std::sin( pi / 6 ), 0 ), turn( vec3( 0, 0, 1 ), pi / 3 ), 0.6, 0.2
        );
        m = convex_manifold( tilt, ground, scratch );
        CHECK( m.count == 1 );
        const shape below = make_segment( vec3( 0.1, -0.2, 0 ), flat, 0.6, 0.2 );
        m                 = convex_manifold( cap, below, scratch );
        CHECK( m.count == 2 );
        CHECK( point_error( cap, below, m, 0.01, 1 ) < 1e-9 );
      }
      // A sphere: one point, the contact's.
      {
        const shape        ball = make_sphere( vec3( 0, 0.298, 0 ), 0.3 );
        const manifold_res m    = convex_manifold( ball, ground, scratch );
        CHECK( m.count == 1 );
        CHECK( len( m.points[0].point_a - m.contact.point_a ) == 0 );
      }
      // A hull cube: four points.
      {
        vec3 pts[8];
        for( int k = 0; k < 8; ++k ) {
          pts[k] = vec3( k & 1 ? 0.4 : -0.4, k & 2 ? 0.4 : -0.4, k & 4 ? 0.4 : -0.4 );
        }
        const shape cube = make_hull(
          vec3( 0, 0.398, 0 ), turn( vec3( 0, 1, 0 ), 0.4 ), make_hull_data( pts, 8, a, a ).hull
        );
        const manifold_res m = convex_manifold( cube, ground, scratch );
        CHECK( m.count == 4 );
        CHECK( point_error( cube, ground, m, 0.01, 1 ) < 1e-9 );
      }
      // A box tilted by 2 degrees: its low edge's two corners, and the two points where its face
      // leaves the margin (1 cm up, about 29 cm in), not the low edge alone.
      {
        const shape tilted = make_box(
          vec3( 0, 0.4 * std::cos( pi / 90 ) + 0.4 * std::sin( pi / 90 ) - 0.002, 0 ),
          turn( vec3( 0, 0, 1 ), pi / 90 ), vec3( 0.4, 0.4, 0.4 )
        );
        const manifold_res m = convex_manifold( tilted, ground, scratch );
        CHECK( m.count == 4 );
        uint32 cut = 0;
        for( uint32 k = 0; k < m.count; ++k ) {
          cut += fabs( m.points[k].distance - 0.01 ) < 1e-9;
        }
        CHECK( cut == 2 );
        CHECK( point_error( tilted, ground, m, 0.01, 1 ) < 1e-9 );
      }
      // A scanned box, its sides sampled with noise of 1e-4 across them and its corners exact.
      // The lean hull leaves out the side points within its tolerance and starts from the
      // corners, so it is the box: resting on its bottom it gets the bottom's four corners.
      {
        xor_shift::Rng32 rng( 11 );
        vec3             pts[208];
        uint32           n = 0;
        for( int k = 0; k < 8; ++k ) {
          pts[n++] = vec3( k & 1 ? 1 : -1, k & 2 ? 0.6 : -0.6, k & 4 ? 0.4 : -0.4 );
        }
        for( int k = 0; k < 200; ++k ) {
          vec3       p( rng.drand( -1, 1 ), rng.drand( -0.6, 0.6 ), rng.drand( -0.4, 0.4 ) );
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
        const hull_data   *h     = make_hull_data( pts, n, a, a ).hull;
        const shape        lying = make_hull( vec3( 0, 0.6 - 0.002, 0 ), id, h );
        const manifold_res m     = convex_manifold( lying, ground, scratch );
        CHECK( h->vertex_count == 8 );
        CHECK( m.count == 4 );
        for( uint32 k = 0; k < m.count; ++k ) {
          CHECK( fabs( fabs( m.points[k].point_a.x ) - 1 ) < 1e-3 );
          CHECK( fabs( fabs( m.points[k].point_a.z ) - 0.4 ) < 1e-3 );
        }
        CHECK( point_error( lying, ground, m, 0.01, 1 ) < 1e-3 );
      }
      CHECK( scratch.pos() == 0 );
    }

    // Every pair of kinds, overlapping at random: the points are consistent and on the shapes.
    inline void manifold_every_pair( int per ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 47 );
      fp64               worst      = 0;
      fp64               worst_hull = 0; // pairs with a hull
      uint32             counts[5]  = { 0, 0, 0, 0, 0 };
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 47, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            const usize        mark   = a.pos();
            const shape        x      = random_shape( rng, ka, i % 4 == 1, 0.6, a );
            const shape        y      = random_shape( rng, kb, i % 8 == 3, 0.6, a );
            const fp64         margin = i % 2 == 0 ? 0.0 : 0.05;
            const manifold_res m      = convex_manifold( x, y, scratch, margin );
            CHECK( m.count <= 4 );
            CHECK( ( m.count == 0 ) == ( m.contact.status == contact_separated ) );
            ++counts[m.count];
            if( m.contact.converged ) {
              const fp64 scale = 1 + len( x.position ) + len( y.position );
              const fp64 e     = point_error( x, y, m, margin, scale );
              fp64      &w     = ka >= shape_hull || kb >= shape_hull ? worst_hull : worst;
              w                = e > w ? e : w;
            }
            a.pop( a.pos() - mark );
          }
        }
      }
      CHECK( worst < 2e-8 ); // measured 8.0e-9
      CHECK( worst_hull < 2e-8 );
      CHECK( counts[2] > uint32( 200 * per / 24 ) ); // 341 measured at 24
      CHECK( counts[4] > uint32( 150 * per / 24 ) ); // 238 measured at 24
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "manifold: every pair of kinds" ) { manifold_every_pair( 4 ); }

    // ---- The cap manifold ----

    // The area of the points seen from above (y), as a fan round their centre sorted by angle.
    inline fp64 area_from_above( const manifold_res &m ) {
      if( m.count < 3 ) {
        return 0;
      }
      vec3 c( 0, 0, 0 );
      for( uint32 k = 0; k < m.count; ++k ) {
        c += m.points[k].point_b;
      }
      c = c / fp64( m.count );
      fp64   ang[manifold_point_room];
      uint32 order[manifold_point_room];
      for( uint32 k = 0; k < m.count; ++k ) {
        ang[k]   = std::atan2( m.points[k].point_b.z - c.z, m.points[k].point_b.x - c.x );
        order[k] = k;
      }
      for( uint32 i = 1; i < m.count; ++i ) {
        for( uint32 j = i; j > 0 && ang[order[j]] < ang[order[j - 1]]; --j ) {
          const uint32 t = order[j];
          order[j]       = order[j - 1];
          order[j - 1]   = t;
        }
      }
      fp64 area = 0;
      for( uint32 k = 0; k < m.count; ++k ) {
        const vec3 &p = m.points[order[k]].point_b;
        const vec3 &q = m.points[order[( k + 1 ) % m.count]].point_b;
        area += p.x * q.z - q.x * p.z;
      }
      return fabs( area ) / 2;
    }

    TEST_CASE( "cap manifold: a box resting on a box" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const shape        top    = make_box( vec3( 0, 0.498, 0 ), id, vec3( 0.5, 0.5, 0.5 ) );

      for( int k = 0; k < 2; ++k ) {
        const fp64         margin = k == 0 ? 0.0 : 0.01;
        const manifold_res m      = convex_cap_manifold( top, ground, scratch, margin );
        CHECK( m.count == 4 );
        CHECK( len( m.normal - vec3( 0, 1, 0 ) ) < 1e-9 );
        CHECK( most_y_off( m, -0.002, 0 ) < 1e-9 );
        for( uint32 j = 0; j < m.count; ++j ) {
          CHECK( fabs( m.points[j].distance + 0.002 ) < 1e-9 );
        }
        CHECK( fabs( area_from_above( m ) - ( 1 - 2 * margin ) * ( 1 - 2 * margin ) ) < 1e-9 );
        CHECK( point_error( top, ground, m, margin, 1 ) < 1e-9 );

        // Given its own points as last frame's, the same points.
        const manifold_history h = manifold_history_of( m, top, ground );
        CHECK( h.count == 4 );
        cap_manifold_options seeded; // the warm seeding, without the pose shortcut
        seeded.still_move = 0;
        const manifold_res w =
          convex_cap_manifold( top, ground, scratch, margin, vec3( 0, 0, 0 ), h, seeded );
        CHECK( w.count == 4 );
        for( uint32 j = 0; j < w.count; ++j ) {
          bool found = false;
          for( uint32 i = 0; i < m.count; ++i ) {
            found = found || len( w.points[j].point_b - m.points[i].point_b ) < 1e-12;
          }
          CHECK( found );
        }
      }
      // Apart: nothing.
      shape high      = top;
      high.position.y = 0.6;
      CHECK( convex_cap_manifold( high, ground, scratch ).count == 0 );
      CHECK( scratch.pos() == 0 );
    }

    // The pose shortcut, on both manifolds: a box resting on a box, nudged by less than the
    // threshold, gets last frame's points back without a query; nudged further, a new query.
    TEST_CASE( "manifold: the pose shortcut" ) {
      mem::growing_arena   scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat           id( 0, 0, 0, 1 );
      const shape          ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const shape          top    = make_box( vec3( 0, 0.498, 0 ), id, vec3( 0.5, 0.5, 0.5 ) );
      const fp64           margin = 0.01;
      manifold_options     face;
      cap_manifold_options cap;
      face.still_move  = 0.1;
      face.still_angle = 0.01;
      cap.still_move   = 0.1;
      cap.still_angle  = 0.01;
      face.warm_query  = false; // the query from the centres, against which the warm one is checked
      cap.warm_query   = false;
      for( int which = 0; which < 2; ++which ) {
        const vec3   at = vec3( 0, 0, 0 );
        manifold_res m =
          which == 0 ?
            convex_manifold( top, ground, scratch, margin, at, manifold_history(), face ) :
            convex_cap_manifold( top, ground, scratch, margin, at, manifold_history(), cap );
        CHECK( m.count == 4 );
        CHECK( m.contact.mpr_iterations + m.contact.gjk_iterations > 0 );
        const manifold_history h = manifold_history_of( m, top, ground );

        // Nudged by 0.5 mm and 0.1 degrees (the threshold is 1 mm and 0.57 degrees): the same
        // points on B, A's points down by the nudge, no query.
        shape nudged    = top;
        nudged.position = top.position + vec3( 0.0003, -0.0004, 0 );
        nudged.rotation = quat::rotation( vec3( 0, 0, 1 ), 0.0017 ) * top.rotation;
        manifold_res r  = which == 0 ?
                            convex_manifold( nudged, ground, scratch, margin, at, h, face ) :
                            convex_cap_manifold( nudged, ground, scratch, margin, at, h, cap );
        CHECK( r.count == m.count );
        CHECK(
          r.contact.mpr_iterations + r.contact.gjk_iterations + r.contact.epa_iterations == 0
        );
        for( uint32 j = 0; j < r.count; ++j ) {
          CHECK( len( r.points[j].point_b - m.points[j].point_b ) < 1e-12 );
          CHECK(
            len( r.points[j].point_a - r.points[j].point_b - r.normal * r.points[j].distance ) <
            1e-12
          );
          CHECK( r.points[j].distance < m.points[j].distance + 0.0017 * 0.5 + 1e-9 );
        }
        // Still within the threshold of where the points were found, though the frame before
        // was the nudged one: still reused.
        CHECK( r.still_frames == 1 );
        const manifold_history h2 = manifold_history_of( r, nudged, ground );
        CHECK( h2.still_frames == 1 );
        r = which == 0 ? convex_manifold( top, ground, scratch, margin, at, h2, face ) :
                         convex_cap_manifold( top, ground, scratch, margin, at, h2, cap );
        CHECK( r.still_frames == 2 );

        // With a limit of 2 frames in a row, the third is found anew.
        {
          manifold_options     lf   = face;
          cap_manifold_options lc   = cap;
          lf.still_limit            = 2;
          lc.still_limit            = 2;
          const manifold_history h3 = manifold_history_of( r, top, ground );
          const manifold_res n = which == 0 ?
                                   convex_manifold( top, ground, scratch, margin, at, h3, lf ) :
                                   convex_cap_manifold( top, ground, scratch, margin, at, h3, lc );
          CHECK( n.still_frames == 0 );
          CHECK( n.contact.mpr_iterations + n.contact.gjk_iterations > 0 );
        }
        CHECK(
          r.contact.mpr_iterations + r.contact.gjk_iterations + r.contact.epa_iterations == 0
        );

        // Moved by 2 mm: a new query.
        shape moved    = top;
        moved.position = top.position + vec3( 0.002, 0, 0 );
        r = which == 0 ? convex_manifold( moved, ground, scratch, margin, at, h2, face ) :
                         convex_cap_manifold( moved, ground, scratch, margin, at, h2, cap );
        CHECK( r.contact.mpr_iterations + r.contact.gjk_iterations > 0 );
        CHECK( r.count == 4 );

        // The same with the warm query: GJK from last frame's normal, no MPR, the same points.
        manifold_options     wf = face;
        cap_manifold_options wc = cap;
        wf.warm_query           = true;
        wc.warm_query           = true;
        const manifold_res w = which == 0 ?
                                 convex_manifold( moved, ground, scratch, margin, at, h2, wf ) :
                                 convex_cap_manifold( moved, ground, scratch, margin, at, h2, wc );
        CHECK( w.contact.mpr_iterations == 0 );
        CHECK( w.contact.gjk_iterations > 0 );
        CHECK( w.count == r.count );
        CHECK( std::fabs( w.contact.distance - r.contact.distance ) < 1e-12 );
        for( uint32 j = 0; j < w.count; ++j ) {
          bool found = false;
          for( uint32 i = 0; i < r.count; ++i ) {
            found = found || len( w.points[j].point_b - r.points[i].point_b ) < 1e-9;
          }
          CHECK( found );
        }
      }
      CHECK( scratch.pos() == 0 );
    }

    // A round hull lying on the ground: the face manifold keeps one small face, the cap all the
    // hull within the margin of the ground, over many faces.
    TEST_CASE( "cap manifold: a round hull lying flat" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 26 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const uint32       n      = 1024;
      vec3              *pts    = a.push_array<vec3>( n );
      fp64               lowest = 0;
      for( uint32 k = 0; k < n; ++k ) {
        const fp64 y = 1 - 2 * ( k + 0.5 ) / n, r = std::sqrt( 1 - y * y );
        const fp64 t = 2.399963229728653 * k; // the golden angle
        pts[k]       = vec3( r * std::cos( t ), y, r * std::sin( t ) );
        lowest       = y < lowest ? y : lowest;
      }
      const hull_data   *h    = make_hull_data( pts, n, a, a ).hull;
      const shape        ball = make_hull( vec3( 0, -lowest - 0.001, 0 ), id, h );
      const manifold_res face = convex_manifold( ball, ground, scratch );
      const manifold_res cap  = convex_cap_manifold( ball, ground, scratch );
      CHECK( cap.count >= 4 );
      CHECK( point_error( ball, ground, cap, 0.01, 1 ) < 1e-8 );
      manifold_res wide = cap; // the 4 chosen to span
      wide.count        = 4;
      CHECK( area_from_above( wide ) > 2 * area_from_above( face ) ); // 0.0277 against 0.0059
      CHECK( scratch.pos() == 0 );
    }

    // Outlines of more points than any fixed buffer held: a circle's points in a shuffled order,
    // with as many inside it, and a ring with points of the cap outside it.
    TEST_CASE( "cap manifold: outlines of many points" ) {
      mem::growing_arena                scratch( 1 << 20, 1 << 20, 1 << 26 );
      const uint32                      m = 6000, n = 2 * m;
      fp64                             *u  = scratch.push_array<fp64>( n );
      fp64                             *v  = scratch.push_array<fp64>( n );
      fp64                             *hu = scratch.push_array<fp64>( 2 * n );
      fp64                             *hv = scratch.push_array<fp64>( 2 * n );
      uint32                           *hi = scratch.push_array<uint32>( 2 * n );
      geometric::helpers::hull_2d_item *work =
        scratch.push_array<geometric::helpers::hull_2d_item>( 3 * n );
      for( uint32 k = 0; k < n; ++k ) {
        const uint32 at = uint32( uint64( k ) * 7919 % n ); // 7919 is prime, so every k once
        const fp64   q = 6.283185307179586 * ( at % m ) / m, r = at < m ? 100 : 50;
        u[k] = r * std::cos( q );
        v[k] = r * std::sin( q );
      }
      CHECK( geometric::helpers::hull_2d( u, v, n, hu, hv, hi, work ) == m );
      bool outer = true, turns = true;
      for( uint32 k = 0; k < m; ++k ) {
        const uint32 j = k + 1 < m ? k + 1 : 0;
        outer          = outer && hu[k] == u[hi[k]] && hu[k] * hu[k] + hv[k] * hv[k] > 9999;
        turns          = turns && hu[k] * hv[j] - hu[j] * hv[k] > 0;
      }
      CHECK( outer );
      CHECK( turns );
      // the ring with 4 points far outside, before it as a cap has them
      geometric::helpers::cap c;
      c.points     = scratch.push_array<vec3>( m + 4 );
      c.ring_first = 4;
      c.ring_count = m;
      c.count      = m + 4;
      for( uint32 k = 0; k < 4; ++k ) {
        const fp64 q = 1.5707963267948966 * k + 0.7;
        c.points[k]  = vec3( 1000 * std::cos( q ), 1000 * std::sin( q ), 0 );
      }
      for( uint32 k = 0; k < m; ++k ) {
        const fp64 q    = 6.283185307179586 * k / m;
        c.points[4 + k] = vec3( 100 * std::cos( q ), 100 * std::sin( q ), 0 );
      }
      const usize before = scratch.pos();
      CHECK( geometric::helpers::ring_outline( c, hu, hv, hi, scratch ) == 4 );
      CHECK( scratch.pos() == before );
    }

    // A ring so thin that its area is lost in rounding, and a point beyond its end that reads as
    // outside every one of its edges: there is no outline to tell, so the caller works it out from
    // the points instead.
    TEST_CASE( "cap manifold: a sliver's ring seen from all sides" ) {
      mem::growing_arena      scratch( 1 << 16, 1 << 16, 1 << 24 );
      geometric::helpers::cap c;
      vec3                    points[4] =
        { vec3( 0.51452980500228895, -1.3798685875492931, 0 ),
          vec3( 0.099934088606629473, -0.26800373535803684, 0 ),
          vec3( -0.27206616849037885, 0.72962840244618488, 0 ),
          vec3( 0.32289040142733572, -0.8659290828619346, 0 ) };
      c.points     = points;
      c.count      = 4;
      c.ring_first = 1;
      c.ring_count = 3;
      fp64        hu[8], hv[8];
      uint32      hi[8];
      const usize before = scratch.pos();
      CHECK( geometric::helpers::ring_outline( c, hu, hv, hi, scratch ) == 0 );
      CHECK( scratch.pos() == before );
    }

    // The same pairs on several threads at once, each with its own scratch, give what one thread
    // gives.
    TEST_CASE( "cap manifold: the same on several threads" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 26 );
      constexpr uint32   n = 200, pairs = 32, thread_count = 16;
      vec3               pts[n];
      for( uint32 k = 0; k < n; ++k ) {
        const fp64 y = 1 - 2 * ( k + 0.5 ) / n, r = std::sqrt( 1 - y * y );
        const fp64 t = 2.399963229728653 * k; // the golden angle
        pts[k]       = vec3( r * std::cos( t ), 0.3 * y, r * std::sin( t ) );
      }
      const hull_data *h = make_hull_data( pts, n, a, a ).hull;
      struct job {
        const hull_data *hull;
        manifold_res     alone[pairs];
        uint32           different[thread_count];
      };
      struct one {
        static manifold_res pair( const hull_data *hull, uint32 k, mem::arena_ref scratch ) {
          const shape x = make_hull( vec3( 0.01 * k, 0.59, 0 ), quat::rotation_y( 0.1 * k ), hull );
          const shape y = make_hull( vec3( 0, 0, 0 ), quat::identity(), hull );
          return convex_cap_manifold( x, y, scratch );
        }
        static void run( job *j, uint32 thread ) {
          mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
          for( uint32 i = 0; i < 20 * pairs; ++i ) {
            const uint32       k    = ( 7 * i + 11 * thread ) % pairs;
            const manifold_res m    = pair( j->hull, k, scratch );
            bool               same = m.count == j->alone[k].count;
            for( uint32 q = 0; same && q < m.count; ++q ) {
              same = m.points[q].point_a.x == j->alone[k].points[q].point_a.x &&
                     m.points[q].distance == j->alone[k].points[q].distance;
            }
            j->different[thread] += same ? 0 : 1;
          }
        }
      };
      job *j  = a.push_zeroed<job>();
      j->hull = h;
      for( uint32 k = 0; k < pairs; ++k ) {
        j->alone[k] = one::pair( h, k, a );
      }
      std::thread threads[thread_count];
      for( uint32 k = 0; k < thread_count; ++k ) {
        threads[k] = std::thread( one::run, j, k );
      }
      for( uint32 k = 0; k < thread_count; ++k ) {
        threads[k].join();
        CHECK( j->different[k] == 0 );
      }
    }

    // Every pair of kinds, overlapping at random: the cap's points are consistent and on the
    // shapes, with last frame's points or without. Points may lie up to 100 times the cap's
    // tolerance (1e-9 of the size) beyond the margin. With last frame's points the deepest point
    // isn't checked: the seeded choice can leave it out (measured up to 0.32 shallower in deep
    // overlaps at margin 0).
    inline void cap_manifold_every_pair( int per ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 53 );
      fp64               worst                           = 0;
      uint32             counts[manifold_point_room + 1] = {};
      uint32             interval_same = 0, interval_tried = 0;
      uint32             face_same = 0, face_tried = 0;
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 53, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            const usize          mark   = a.pos();
            const shape          x      = random_shape( rng, ka, i % 4 == 1, 0.6, a );
            const shape          y      = random_shape( rng, kb, i % 8 == 3, 0.6, a );
            const fp64           margin = i % 2 == 0 ? 0.0 : 0.05;
            cap_manifold_options seeded; // the warm seeding, without the pose shortcut
            seeded.still_move    = 0;
            const manifold_res m = convex_cap_manifold( x, y, scratch, margin );
            CHECK( m.count <= manifold_point_room );
            CHECK( ( m.count == 0 ) == ( m.contact.status == contact_separated ) );
            ++counts[m.count];
            const manifold_res w = convex_cap_manifold(
              x, y, scratch, margin, vec3( 0, 0, 0 ), manifold_history_of( m, x, y ), seeded
            );
            CHECK( ( w.count == 0 ) == ( m.count == 0 ) );
            // The outlines intersected by interval clipping: the same points but for rounding,
            // which may tip a reduction now and then.
            cap_manifold_options interval;
            interval.point_limit     = 4; // those after follow from the first 4, tipped or not
            const manifold_res plain = convex_cap_manifold(
              x, y, scratch, margin, vec3( 0, 0, 0 ), manifold_history(), interval
            );
            interval.interval_outlines = true;
            const manifold_res iv      = convex_cap_manifold(
              x, y, scratch, margin, vec3( 0, 0, 0 ), manifold_history(), interval
            );
            CHECK( iv.count == plain.count );
            bool same = iv.count == plain.count;
            for( uint32 j = 0; same && j < plain.count; ++j ) {
              bool found = false;
              for( uint32 q = 0; q < iv.count; ++q ) {
                found = found || len( iv.points[q].point_a - plain.points[j].point_a ) < 1e-9;
              }
              same = found;
            }
            interval_same += same;
            ++interval_tried;
            // The survey's reduction and clip options: a result whenever the default has one, and
            // the points on the shapes within the margin (Box3D's early stop may leave a segment
            // unclipped, so its points are only counted).
            {
              const manifold_history h = manifold_history_of( m, x, y );
              cap_manifold_options   variants[5];
              variants[0].clip_stop   = true;
              variants[1].far_pick    = far_pick_jolt;
              variants[2].far_pick    = far_pick_box3d;
              variants[3].pick_keep   = 0.95;
              variants[3].still_move  = 0;
              variants[4].rough_limit = 0; // always the cap
              variants[4].still_move  = 0;
              for( uint32 v = 0; v < 5; ++v ) {
                const manifold_res o = convex_cap_manifold(
                  x, y, scratch, margin, vec3( 0, 0, 0 ), v < 4 ? h : manifold_history(),
                  variants[v]
                );
                CHECK( ( o.count == 0 ) == ( m.count == 0 ) );
                CHECK( o.count <= manifold_point_room );
                if( v > 0 && m.contact.converged ) {
                  const fp64 scale = 1 + len( x.position ) + len( y.position );
                  const fp64 eo    = point_error( x, y, o, margin, scale, v == 4 );
                  worst            = eo > worst ? eo : worst;
                }
              }
              // The same options on the face manifold, interval clipping against plane by plane.
              const manifold_res f0 = convex_manifold( x, y, scratch, margin );
              manifold_options   fv[5];
              fv[0].far_pick            = far_pick_box3d;
              fv[1].far_pick            = far_pick_jolt;
              fv[2].clip_stop           = true;
              fv[3].interval_clip       = true;
              fv[4].pick_keep           = 0; // per pick off (on by default)
              fv[4].still_move          = 0;
              const manifold_history hf = manifold_history_of( f0, x, y );
              for( uint32 v = 0; v < 5; ++v ) {
                const manifold_res f = convex_manifold(
                  x, y, scratch, margin, vec3( 0, 0, 0 ), v == 4 ? hf : manifold_history(), fv[v]
                );
                CHECK( ( f.count == 0 ) == ( f0.count == 0 ) );
                CHECK( f.count <= 4 );
                if( v == 3 ) {
                  bool fsame = f.count == f0.count;
                  for( uint32 q = 0; fsame && q < f0.count; ++q ) {
                    bool found = false;
                    for( uint32 o = 0; o < f.count; ++o ) {
                      found = found || len( f.points[o].point_a - f0.points[q].point_a ) < 1e-9;
                    }
                    fsame = found;
                  }
                  face_same += fsame;
                  ++face_tried;
                }
              }
            }
            if( m.contact.converged ) {
              const fp64 scale = 1 + len( x.position ) + len( y.position );
              const fp64 e     = point_error( x, y, m, margin, scale );
              const fp64 ew    = point_error( x, y, w, margin, scale, false );
              worst            = e > worst ? e : worst;
              worst            = ew > worst ? ew : worst;
            }
            a.pop( a.pos() - mark );
          }
        }
      }
      CHECK( worst < 1e-6 );
      uint32 many = 0;
      for( uint32 k = 4; k <= manifold_point_room; ++k ) {
        many += counts[k];
      }
      CHECK( many > uint32( 150 * per / 24 ) );
      CHECK( interval_same >= interval_tried * 97 / 100 );
      CHECK( face_same >= face_tried * 97 / 100 );
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "cap manifold: every pair of kinds" ) { cap_manifold_every_pair( 4 ); }

    // Bepu's interval clipping of one convex outline by another against clipping by each edge in
    // turn (Sutherland-Hodgman): the same region, over random pairs of convex polygons, with one
    // inside the other, apart, and sharing corners.
    TEST_CASE( "cap manifold: interval clipping of the outlines" ) {
      namespace gh = geometric::helpers;
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 71 );
      fp64               su[64], sv[64], cu[64], cv[64], tu[64], tv[64];
      uint32             ti[64];
      vec3               p0[256], p1[256], p2[256];
      bool               o0[256], o1[256], o2[256];
      int                empty = 0, inside = 0;
      for( int t = 0; t < 2000; ++t ) {
        // Two random convex polygons: the hulls of random points round two centres.
        uint32 ns = 0, nc = 0;
        for( int side = 0; side < 2; ++side ) {
          const uint32 n  = 3 + uint32( rng.drand( 0, 12 ) );
          const fp64   r  = side == 0 ? 1 : rng.drand( 0.1, 2 );
          const fp64   ox = side == 0 ? 0 : rng.drand( -2.5, 2.5 );
          const fp64   oy = side == 0 ? 0 : rng.drand( -2.5, 2.5 );
          for( uint32 k = 0; k < n; ++k ) {
            const fp64 ang = rng.drand( 0, 6.283185307179586 ), d = r * rng.drand( 0.3, 1 );
            tu[k] = ox + d * std::cos( ang );
            tv[k] = oy + d * std::sin( ang );
          }
          if( side == 1 && t % 10 == 3 ) {
            for( uint32 k = 0; k < 3; ++k ) { // corners shared with the first
              tu[k] = su[k];
              tv[k] = sv[k];
            }
          }
          gh::hull_2d_item work[3 * 16];
          const uint32     h =
            gh::hull_2d( tu, tv, n, side == 0 ? su : cu, side == 0 ? sv : cv, ti, work );
          ( side == 0 ? ns : nc ) = h;
        }
        if( ns < 3 || nc < 3 ) {
          continue;
        }
        gh::cap_region a = { ns, p0, o0 }, b = { 0, p1, o1 }, iv = { 0, p2, o2 };
        for( uint32 k = 0; k < ns; ++k ) {
          p0[k] = vec3( su[k], sv[k], 0 );
          o0[k] = true;
        }
        for( uint32 k = 0; k < nc && a.count > 0; ++k ) {
          const uint32 j = k + 1 < nc ? k + 1 : 0;
          const vec3   m( cv[j] - cv[k], cu[k] - cu[j], 0 );
          if( gh::clip_region( a, m, dot( m, vec3( cu[k], cv[k], 0 ) ), b ) ) {
            const gh::cap_region x = a;
            a                      = b;
            b                      = x;
          }
        }
        gh::interval_region( su, sv, ns, cu, cv, nc, iv, scratch );
        fp64 au[256], av[256], bu[256], bv[256];
        for( uint32 k = 0; k < a.count; ++k ) {
          au[k] = a.point[k].x;
          av[k] = a.point[k].y;
        }
        for( uint32 k = 0; k < iv.count; ++k ) {
          bu[k] = iv.point[k].x;
          bv[k] = iv.point[k].y;
        }
        const fp64 area_sh = a.count >= 3 ? gh::area_2d( au, av, a.count ) : 0;
        const fp64 area_iv = iv.count >= 3 ? gh::area_2d( bu, bv, iv.count ) : 0;
        CHECK( std::fabs( area_sh - area_iv ) < 1e-12 );
        empty += area_sh == 0;
        inside += a.count == nc || a.count == ns;
        // Every corner of one lies on the other's boundary (where corners are shared, clipping
        // by edges may keep one on a straight stretch that the intervals leave out).
        for( int way = 0; way < 2; ++way ) {
          const gh::cap_region &x = way == 0 ? a : iv, &y = way == 0 ? iv : a;
          for( uint32 k = 0; k < x.count; ++k ) {
            fp64 nearest = 1e300;
            for( uint32 q = 0; q < y.count; ++q ) {
              const vec3 &e0 = y.point[q], &e1 = y.point[q + 1 < y.count ? q + 1 : 0];
              const vec3  d  = e1 - e0;
              const fp64  dd = dot( d, d );
              fp64        f  = dd > 0 ? dot( x.point[k] - e0, d ) / dd : 0;
              f              = f < 0 ? 0 : ( f > 1 ? 1 : f );
              nearest        = std::fmin( nearest, len( x.point[k] - ( e0 + d * f ) ) );
            }
            CHECK( nearest < 1e-12 );
          }
        }
      }
      CHECK( empty > 100 );
      CHECK( inside > 100 );
      CHECK( scratch.pos() == 0 );
    }

    // Boxes in a stack, each turned by about 1e-5 from the other: where a face meets a side that
    // the turn tips towards the other box, the region has a corner at the margin within 1e-5 of
    // the face's deep corner. The cap manifold must keep the deep corners, all four (a stack
    // given one at the margin instead topples). The poses are a frame of the solver exploration's
    // stack; the random ones around them turn and move the top box as little.
    TEST_CASE( "cap manifold: boxes turned a hair keep their deep corners" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const vec3         half( 0.5, 0.5, 0.5 );
      const shape        a = make_box(
        vec3( 2.018048028041645e-05, 0.49961669230437511, -2.5802739967162232e-05 ),
        quat(
          3.0997253584394607e-05, 3.8937064325362875e-11, 2.3956646175749104e-05,
          0.99999999923262473
        ),
        half
      );
      const shape b = make_box(
        vec3( -1.4712116514392476e-06, 1.4992070001882183, 2.6158271361718848e-06 ),
        quat(
          1.7519606423928457e-05, 2.3739223302332279e-11, 1.2686551518858852e-05,
          0.99999999976605747
        ),
        half
      );
      for( int grown = 0; grown < 2; ++grown ) {
        shape ga = a, gb = b;
        ga.core.radius += 0.01 * grown;
        gb.core.radius += 0.01 * grown;
        const manifold_res m = convex_cap_manifold( ga, gb, scratch );
        INFO( "grown " << grown );
        REQUIRE( m.count == 4 );
        for( uint32 k = 0; k < 4; ++k ) {
          CHECK( m.points[k].distance < -0.0003 - 0.02 * grown );
        }
      }
      xor_shift::Rng32 rng( 77 );
      uint32           shallow = 0;
      for( int i = 0; i < 2000; ++i ) {
        const fp64  t = 3e-5;
        const quat  qa( rng.drand( -t, t ), rng.drand( -t, t ), rng.drand( -t, t ), 1 );
        const quat  qb( rng.drand( -t, t ), rng.drand( -t, t ), rng.drand( -t, t ), 1 );
        const shape lo = make_box( vec3( 0, 0.5, 0 ), norm( qa ), half );
        const shape hi = make_box(
          vec3( rng.drand( -1e-4, 1e-4 ), 1.5 - rng.drand( 1e-4, 1e-3 ), rng.drand( -1e-4, 1e-4 ) ),
          norm( qb ), half
        );
        const manifold_res m = convex_cap_manifold( lo, hi, scratch );
        shallow += m.count == 4 ? 0 : 1;
        for( uint32 k = 0; k < m.count; ++k ) {
          shallow += m.points[k].distance < 0 ? 0 : 1;
        }
      }
      CHECK( shallow == 0 );
      CHECK( scratch.pos() == 0 );
    }

    // Hulls of points on a sphere, for the two tests below.
    inline const hull_data *round_hull( xor_shift::Rng32 &rng, uint32 n, mem::arena_ref a ) {
      vec3 pts[64];
      for( uint32 k = 0; k < n; ++k ) {
        pts[k] = random_point( rng, 1 );
        pts[k] = pts[k] * ( 0.5 / len( pts[k] ) );
      }
      return make_hull_data( pts, n, a, a ).hull;
    }

    // A round hull rolling through the ground, each frame given the one before's points: they
    // lift as it rolls, and keeping them must not cost the point that has become the deepest.
    TEST_CASE( "cap manifold: a rolling hull keeps its deepest point" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 24 );
      const shape      ground = make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) );
      xor_shift::Rng32 rng( 91 );
      uint32           missed = 0;
      for( int i = 0; i < 40; ++i ) { // the second half with faces for caps
        cap_manifold_options options;
        options.rough_limit   = i < 20 ? 0 : i < 30 ? 0.005 : 1e-12;
        const hull_data *h    = round_hull( rng, 64, a );
        const vec3       axis = random_point( rng, 1 );
        const quat       from = random_rotation( rng );
        manifold_history last;
        for( int f = 0; f < 200; ++f ) {
          const shape s =
            make_hull( vec3( 0, i % 2 ? 0.47 : 0.42, 0 ), turn( axis, 0.02 * f ) * from, h );
          const manifold_res m =
            convex_cap_manifold( ground, s, scratch, 0.01, vec3( 0, 0, 0 ), last, options );
          fp64 deep = 1e300;
          for( uint32 k = 0; k < m.count; ++k ) {
            deep = std::fmin( deep, m.points[k].distance );
          }
          // up to 0.05 of the margin above it is as good
          missed += m.count > 0 && deep > m.contact.distance + 0.000501 ? 1 : 0;
          last = manifold_history_of( m, ground, s );
        }
      }
      CHECK( missed == 0 );
      CHECK( scratch.pos() == 0 );
    }

    // A round hull at rest on the face nearest its centre: the points that touch must surround the
    // centre, though points in the air further out span more.
    TEST_CASE( "cap manifold: a round hull rests on the face that touches" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 24 );
      const shape      ground = make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) );
      xor_shift::Rng32 rng( 92 );
      uint32           tipping = 0;
      for( int i = 0; i < 20; ++i ) {
        const hull_data *h = round_hull( rng, 40, a );
        vec3             down( 0, 1, 0 ); // the nearest face's normal, and how far it is
        fp64             height = 1e300;
        for( uint32 x = 0; x < 40; ++x ) {
          for( uint32 y = x + 1; y < 40; ++y ) {
            for( uint32 z = y + 1; z < 40; ++z ) {
              const vec3 p( h->x[x], h->y[x], h->z[x] );
              vec3       n = cross(
                vec3( h->x[y], h->y[y], h->z[y] ) - p, vec3( h->x[z], h->y[z], h->z[z] ) - p
              );
              n         = n / len( n );
              n         = dot( n, p ) < 0 ? n * -1.0 : n;
              bool face = dot( n, p ) < height;
              for( uint32 v = 0; v < 40 && face; ++v ) {
                face = dot( n, vec3( h->x[v], h->y[v], h->z[v] ) - p ) < 1e-9;
              }
              if( face ) {
                height = dot( n, p );
                down   = n;
              }
            }
          }
        }
        const vec3  to( 0, -1, 0 );
        const quat  q = turn( cross( down, to ), std::acos( dot( down, to ) ) );
        const shape s = make_hull( vec3( 0, height - 1e-4, 0 ), q, h );
        for( int r = 0; r < 3; ++r ) { // the cap, and its face when smooth or always
          cap_manifold_options options;
          options.rough_limit  = r == 0 ? 0 : r == 1 ? 0.005 : 1e-12;
          const manifold_res m = convex_cap_manifold(
            ground, s, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
          );
          for( int d = 0; d < 32; ++d ) {
            const vec3 way( std::cos( d * 0.19634954 ), 0, std::sin( d * 0.19634954 ) );
            fp64       most = -1;
            for( uint32 k = 0; k < m.count; ++k ) {
              if( m.points[k].distance < 0 ) {
                most = std::fmax( most, dot( m.points[k].point_b, way ) );
              }
            }
            if( most <= 0 ) {
              ++tipping;
              break;
            }
          }
        }
      }
      CHECK( tipping == 0 );
      CHECK( scratch.pos() == 0 );
    }

    inline bool same_manifold( const manifold_res &x, const manifold_res &y ) {
      bool same = x.count == y.count && len( x.normal - y.normal ) == 0;
      for( uint32 k = 0; same && k < x.count; ++k ) {
        same = x.points[k].distance == y.points[k].distance &&
               len( x.points[k].point_a - y.points[k].point_a ) == 0 &&
               len( x.points[k].point_b - y.points[k].point_b ) == 0;
      }
      return same;
    }

    // A hull on a box and one on another hull, in each of the four storages, with faces for caps:
    // the points lie on both shapes and hold the deepest one.
    TEST_CASE( "cap manifold: a smooth face stands for its hull's cap" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 93 );
      fp64               worst = 0;
      uint32             faces = 0, touching = 0;
      for( int i = 0; i < 400; ++i ) {
        const usize mark = a.pos();
        shape       s[2];
        for( int k = 0; k < 2; ++k ) {
          vec3 pts[24];
          for( int j = 0; j < 24; ++j ) {
            pts[j] = random_point( rng, 0.5 );
          }
          const vec3 at   = random_point( rng, 0.45 );
          const quat turn = random_rotation( rng );
          switch( ( i >> k ) & 3 ) {
            case 0: {
              s[k] = make_hull( at, turn, make_hull_data( pts, 24, a, a ).hull );
            } break;
            case 1: {
              s[k] = make_hull( at, turn, make_polygon_hull( pts, 24, a, a ).hull );
            } break;
            case 2: {
              s[k] = make_hull(
                at, turn, convert_hull_dataf( *make_hull_data( pts, 24, a, a ).hull, a )
              );
            } break;
            default: {
              s[k] = make_hull(
                at, turn, convert_polygon_hullf( *make_polygon_hull( pts, 24, a, a ).hull, a )
              );
            } break;
          }
        }
        if( i % 5 == 0 ) {
          s[1] = make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 2, 0.3, 2 ) );
        }
        cap_manifold_counts  counts;
        cap_manifold_options options;
        options.rough_limit  = i % 2 == 0 ? 0.005 : 1e-12;
        options.counts       = &counts;
        const manifold_res m = convex_cap_manifold(
          s[0], s[1], scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
        );
        if( m.count > 0 && m.contact.converged ) {
          worst = std::fmax( worst, point_error( s[0], s[1], m, 0.01, 2 ) );
          faces += counts.planes_a == 1 ? 1 : 0;
          ++touching;
        }
        a.pop( a.pos() - mark );
      }
      CHECK( worst < 1e-6 );
      CHECK( touching > 200 );
      CHECK( faces > touching / 2 );
      CHECK( scratch.pos() == 0 );
    }

    // Where a face alone would hold the hull badly it gives its cap as before, bit for bit: a side
    // of several faces nearly in a plane, a split face's pieces, a hull without gaps.
    TEST_CASE( "cap manifold: a rough face gives the cap" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 24 );
      const shape      ground = make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) );
      xor_shift::Rng32 rng( 94 );
      vec3             pts[64];
      for( int i = 0; i < 60; ++i ) {
        const int kind = i % 3;
        for( int j = 0; j < 64; ++j ) {
          vec3 p = random_point( rng, 0.5 );
          if( kind == 1 ) { // a prism of 32 sides, standing
            const fp64 t = 2 * M_PI * ( j / 2 ) / 32;
            p            = vec3( 0.5 * std::cos( t ), j % 2 ? 0.5 : -0.5, 0.5 * std::sin( t ) );
          } else {
            p.y = ( j % 2 ? 0.5 : -0.5 ) + rng.drand( -0.001, 0.001 );
          }
          pts[j] = p;
        }
        const hull_data_placed made = make_hull_data( pts, 64, a, a );
        hull_data              h    = *made.hull;
        if( kind == 2 ) {
          h.face_gap = nullptr;
        }
        fp64 low = 0;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          low = std::fmin( low, h.y[v] );
        }
        const shape          s = make_hull( vec3( 0, -low - 0.001, 0 ), quat::identity(), &h );
        cap_manifold_counts  counts;
        cap_manifold_options options;
        options.rough_limit  = kind == 2 ? 1e-12 : 0.005;
        const manifold_res m = convex_cap_manifold(
          s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
        );
        CHECK( m.count > 0 );
        cap_manifold_options cap_only;
        cap_only.rough_limit   = 0;
        const manifold_res cap = convex_cap_manifold(
          s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), cap_only
        );
        CHECK( same_manifold( m, cap ) );
        if( kind == 0 ) { // and the limit is what decides
          options.rough_limit = 1e-12;
          options.counts      = &counts;
          convex_cap_manifold(
            s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
          );
          CHECK( counts.planes_a == 1 );
        }
      }
      CHECK( scratch.pos() == 0 );
    }

    // A 12-sided prism stands a little tilted with its whole base in reach, so its cap has the base
    // and the 6 sides that lean over the ground: each once, though their corners' triangles give
    // them many times.
    TEST_CASE( "cap manifold: a hull's cap has each face's plane once" ) {
      mem::growing_arena arena( 1 << 20, 1 << 16, 1 << 26 );
      mem::growing_arena scratch( 1 << 20, 1 << 16, 1 << 26 );
      const shape        ground = make_box( vec3( 0, -5, 0 ), quat::identity(), vec3( 5, 5, 5 ) );
      vec3               points[24];
      vec3f              floats[24];
      for( uint32 i = 0; i < 24; ++i ) {
        const fp64 angle = ( i / 2 ) * 6.283185307179586 / 12;
        points[i]        = vec3( std::cos( angle ), i % 2 == 0 ? -0.5 : 0.5, std::sin( angle ) );
        floats[i]        = vec3f( fp32( points[i].x ), fp32( points[i].y ), fp32( points[i].z ) );
      }
      const quat  q = turn( vec3( 0.1, 0, 1 ), 0.02 );
      const shape shapes[2] =
        { make_hull( vec3( 0, 0.5, 0 ), q, make_hull_data( points, 24, arena, scratch ).hull ),
          make_hull( vec3( 0, 0.5, 0 ), q, make_hull_dataf( floats, 24, arena, scratch ).hull ) };
      for( const shape &s : shapes ) {
        cap_manifold_counts  counts;
        cap_manifold_options options;
        options.rough_limit  = 0;
        options.counts       = &counts;
        const manifold_res m = convex_cap_manifold(
          s, ground, scratch, 0.1, vec3( 0, 0, 0 ), manifold_history(), options
        );
        CHECK( m.count >= 4 );
        CHECK( counts.planes_a == 7 );
      }
    }

    // A box gives its face where that lies flat, whatever the limit above 0, and holds the other
    // shape as deep as its cap does; on an edge, or thinner than the slab, it gives its cap. Sunk
    // 6 mm, as contact() rounds the edges by the margin.
    TEST_CASE( "cap manifold: a flat box gives its face" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const shape        ground = make_box( vec3( 0, -5, 0 ), quat::identity(), vec3( 5, 5, 5 ) );
      xor_shift::Rng32   rng( 96 );
      uint32             flat = 0, tilted = 0;
      fp64               worst = 0;
      for( int i = 0; i < 400; ++i ) {
        const bool  thin = i % 8 == 7;
        const vec3  half( rng.drand( 0.2, 1 ), thin ? 0.002 : rng.drand( 0.2, 1 ), 0.5 );
        const fp64  tilt = i % 2 == 1 ? 0 :
                           i % 4 == 0 ? rng.drand( 0.001, 0.15 ) :
                                        rng.drand( 0.25, 0.7 );
        const quat  q  = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6 ) ) * turn( vec3( 0, 0, 1 ), tilt );
        const fp64  up = half.x * std::fabs( std::sin( tilt ) ) + half.y * std::cos( tilt );
        const shape s =
          make_box( vec3( rng.drand( -1, 1 ), up - 0.006, rng.drand( -1, 1 ) ), q, half );
        cap_manifold_counts  counts;
        cap_manifold_options options, cap_only;
        options.counts       = &counts;
        cap_only.rough_limit = 0;
        const manifold_res m = convex_cap_manifold(
          s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
        );
        const manifold_res cap = convex_cap_manifold(
          s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), cap_only
        );
        CHECK( m.count >= ( tilt == 0 ? 4u : 2u ) );
        if( tilt < 0.2 && !thin ) {
          CHECK( counts.planes_a == 1 );
          worst     = std::fmax( worst, point_error( s, ground, m, 0.01, 2 ) );
          fp64 deep = 1, deep_cap = 1;
          for( uint32 k = 0; k < m.count; ++k ) {
            deep = std::fmin( deep, m.points[k].distance );
          }
          for( uint32 k = 0; k < cap.count; ++k ) {
            deep_cap = std::fmin( deep_cap, cap.points[k].distance );
          }
          CHECK( std::fabs( deep - deep_cap ) < 1e-9 );
          ++flat;
        } else {
          CHECK( ( counts.planes_a > 1 || counts.points_a > 4 ) );
          ++tilted;
        }
      }
      CHECK( worst < 1e-6 );
      CHECK( flat > 200 );
      CHECK( tilted > 100 );
      CHECK( scratch.pos() == 0 );
    }

    // The facet over the place that lowered_facet finds, against every triple of the points:
    // of the triples round the place, the one lowest there.
    TEST_CASE( "cap manifold: the carrying points against every triple" ) {
      const int                     sets = 3000;
      xor_shift::Rng32              rng( 95 );
      manifold_point                pts[24];
      geometric::helpers::cap_frame f =
        geometric::helpers::make_frame( vec3( 1, 2, 3 ), norm( vec3( 1, 5, 2 ) ) );
      uint32 seen = 0;
      for( int i = 0; i < sets; ++i ) {
        const uint32 np     = 3 + uint32( rng.drand( 0, 21 ) );
        const fp64   extent = i % 3 == 0 ? 0.01 : i % 3 == 1 ? 1 : 100;
        fp64         u[24], v[24];
        for( uint32 k = 0; k < np; ++k ) {
          u[k]            = extent * rng.drand( -0.5, 0.5 );
          v[k]            = extent * rng.drand( -0.5, 0.5 );
          pts[k].distance = extent * ( i % 2 == 0 ? rng.drand( -0.01, 0.01 ) : 0 );
          pts[k].point_b  = f.o + f.e1 * u[k] + f.e2 * v[k];
          pts[k].point_a  = pts[k].point_b;
        }
        const fp64 cu = extent * rng.drand( -0.3, 0.3 ), cv = extent * rng.drand( -0.3, 0.3 );
        fp64       lowest = 1e300;
        for( uint32 a = 0; a < np; ++a ) {
          for( uint32 b = a + 1; b < np; ++b ) {
            for( uint32 c = b + 1; c < np; ++c ) {
              const fp64 whole =
                ( u[b] - u[a] ) * ( v[c] - v[a] ) - ( u[c] - u[a] ) * ( v[b] - v[a] );
              const fp64 sa =
                ( ( u[b] - cu ) * ( v[c] - cv ) - ( u[c] - cu ) * ( v[b] - cv ) ) / whole;
              const fp64 sb =
                ( ( u[c] - cu ) * ( v[a] - cv ) - ( u[a] - cu ) * ( v[c] - cv ) ) / whole;
              const fp64 sc = 1 - sa - sb;
              if( sa >= 0 && sb >= 0 && sc >= 0 ) {
                const fp64 h = sa * pts[a].distance + sb * pts[b].distance + sc * pts[c].distance;
                lowest       = std::fmin( lowest, h );
              }
            }
          }
        }
        const geometric::helpers::cap_facet r = geometric::helpers::lowered_facet(
          geometric::helpers::facet_above( extent ), pts, nullptr, np, f, cu, cv, extent,
          1e-9 * extent
        );
        CHECK( r.found == ( lowest < 1e300 ) );
        if( r.found && lowest < 1e300 ) {
          ++seen;
          CHECK( std::fabs( r.height - lowest ) <= 1e-7 * extent );
          // from the facet of the first few, and stopped early: at most the slack too high
          const uint32                        few[4] = { 0, 1, 2, np > 3 ? 3u : 0u };
          const geometric::helpers::cap_facet from   = geometric::helpers::lowered_facet(
            geometric::helpers::facet_above( extent ), pts, few, 4, f, cu, cv, extent, 1e-9 * extent
          );
          const geometric::helpers::cap_facet early = geometric::helpers::lowered_facet(
            from, pts, nullptr, np, f, cu, cv, extent, 1e-3 * extent
          );
          if( early.found ) {
            CHECK( early.height >= lowest - 1e-7 * extent );
            CHECK( early.height <= lowest + 1.001e-3 * extent );
          }
        }
      }
      CHECK( int( seen ) > sets / 3 );
    }

    // Boxes with uneven sides on the ground: the points past the first 4 are added, never more
    // than point_limit, and the first 4 don't depend on it, but for one that gives way to a deeper
    // one in the same place. carry_sink below 0 adds none.
    TEST_CASE( "cap manifold: points past the first 4 up to the limit" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), scratch( 1 << 16, 1 << 16, 1 << 24 );
      const shape      ground = make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) );
      xor_shift::Rng32 rng( 96 );
      vec3             pts[64];
      uint32           more = 0;
      for( int i = 0; i < 100; ++i ) {
        for( int j = 0; j < 64; ++j ) {
          vec3 p = random_point( rng, 0.5 );
          p.y    = ( j % 2 ? 0.5 : -0.5 ) + rng.drand( -0.002, 0.002 );
          pts[j] = p;
        }
        const hull_data_placed made = make_hull_data( pts, 64, a, a );
        fp64                   low  = 0;
        for( uint32 v = 0; v < made.hull->vertex_count; ++v ) {
          low = std::fmin( low, made.hull->y[v] );
        }
        const shape s = make_hull( vec3( 0, -low - 0.0005, 0 ), quat::identity(), made.hull );
        cap_manifold_options options;
        options.point_limit     = 4;
        const manifold_res four = convex_cap_manifold(
          s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
        );
        CHECK( four.count > 0 );
        CHECK( four.count <= 4 );
        options.point_limit = manifold_point_room;
        options.carry_sink  = -1;
        CHECK( same_manifold(
          four, convex_cap_manifold(
                  s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
                )
        ) );
        options.carry_sink = cap_manifold_options().carry_sink;
        for( uint32 limit = 5; limit <= manifold_point_room; ++limit ) {
          options.point_limit  = limit;
          const manifold_res m = convex_cap_manifold(
            s, ground, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), options
          );
          CHECK( m.count >= four.count );
          CHECK( m.count <= limit );
          more += m.count > four.count ? 1 : 0;
          for( uint32 k = 0; k < four.count; ++k ) {
            const vec3 d = m.points[k].point_b - four.points[k].point_b;
            CHECK( std::fabs( d.x ) + std::fabs( d.z ) < 1e-3 );
            CHECK( m.points[k].distance <= four.points[k].distance );
          }
          for( uint32 k = 0; k < m.count; ++k ) {
            for( uint32 q = 0; q < k; ++q ) {
              const vec3 d = m.points[k].point_b - m.points[q].point_b;
              CHECK( ( k < four.count || std::fabs( d.x ) + std::fabs( d.z ) > 4e-4 ) );
            }
          }
        }
      }
      CHECK( ( manifold_point_room == 4 || more > 20 ) );
      CHECK( scratch.pos() == 0 );
    }

    // Fills the stack below the caller with a value that is no part number, so that what a
    // function called next leaves unset doesn't happen to be zero.
    STYX_NOINLINE inline uint32 dirty_stack() {
      volatile uint8 bytes[1 << 15];
      for( uint32 i = 0; i < sizeof( bytes ); ++i ) {
        bytes[i] = 0xAB;
      }
      return bytes[1234];
    }

    STYX_NOINLINE inline uint32 still_parts(
      int which, const shape &a, const shape &b, mem::arena_ref scratch, const manifold_history &h,
      uint32 &still_frames
    ) {
      manifold_options     face;
      cap_manifold_options cap;
      face.still_move  = 0.1;
      face.still_angle = 0.01;
      cap.still_move   = 0.1;
      cap.still_angle  = 0.01;
      const vec3         at( 0, 0, 0 );
      const manifold_res r = which == 0 ? convex_manifold( a, b, scratch, 0.01, at, h, face ) :
                                          convex_cap_manifold( a, b, scratch, 0.01, at, h, cap );
      still_frames         = r.still_frames;
      return uint32( r.contact.part_a ) | uint32( r.contact.part_b ) << 16;
    }

    // The contact of two convex shapes has part numbers 0, also when the pose shortcut gives last
    // frame's points back.
    TEST_CASE( "manifold: the pose shortcut sets the contact's parts" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id( 0, 0, 0, 1 );
      const shape        ground = make_box( vec3( 0, -1, 0 ), id, vec3( 2, 1, 2 ) );
      const shape        top    = make_box( vec3( 0, 0.498, 0 ), id, vec3( 0.5, 0.5, 0.5 ) );
      for( int which = 0; which < 2; ++which ) {
        INFO( "which " << which );
        uint32 still = 0;
        CHECK( dirty_stack() == 0xAB );
        CHECK( still_parts( which, top, ground, scratch, manifold_history(), still ) == 0 );
        CHECK( still == 0 );
        const manifold_res     m = which == 0 ? convex_manifold( top, ground, scratch ) :
                                                convex_cap_manifold( top, ground, scratch );
        const manifold_history h = manifold_history_of( m, top, ground );
        CHECK( dirty_stack() == 0xAB );
        const uint32 parts = still_parts( which, top, ground, scratch, h, still );
        CHECK( still == 1 ); // the shortcut was taken
        CHECK( parts == 0 );
      }
    }

    // Rounding can put a picked point outside the triangle of the picked ones, and two of them can
    // lie so near each other that one could take the other's place.
    TEST_CASE( "manifold: no point twice" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 31 );
      shape              shapes[24];
      for( uint32 k = 0; k < 24; ++k ) {
        vec3         p[40];
        const uint32 n = 5 + k;
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        shapes[k] =
          make_hull( vec3( 0, 0, 0 ), quat::identity(), make_hull_data( p, n, arena, arena ).hull );
      }
      const usize mark    = arena.pos();
      uint32      touched = 0, twice = 0;
      for( uint32 i = 0; i < 60000; ++i ) {
        shape       a    = shapes[i % 24];
        const shape b    = shapes[( i / 24 ) % 24];
        const fp64  tilt = std::pow( 10.0, rng.drand( -5, -1 ) );
        const fp64  turn = rng.drand( -1, 1 );
        a.rotation = norm( quat( rng.drand( -tilt, tilt ), turn, rng.drand( -tilt, tilt ), 1 ) );
        a.position = vec3( rng.drand( -1, 1 ), 5, rng.drand( -1, 1 ) );
        const distance_res d = distance( a, b );
        a.position           = a.position - d.normal * ( d.distance + rng.drand( -0.02, 0.02 ) );
        const manifold_res m = i % 4 == 0 ? convex_manifold( a, b, arena, 0.05 ) :
                                            convex_cap_manifold( a, b, arena, 0.05 );
        touched += m.count > 0 ? 1 : 0;
        for( uint32 j = 1; j < m.count; ++j ) {
          for( uint32 k = 0; k < j; ++k ) {
            twice += m.points[j].point_b == m.points[k].point_b ? 1 : 0;
          }
        }
        arena.pop( arena.pos() - mark );
      }
      CHECK( touched > 25000 );
      CHECK( twice == 0 );
    }
  } // namespace manifold_test
} // namespace styx
