#pragma once

namespace styx {
  namespace contact_test {
    using namespace geometric;
    using gjk_test::random_point;
    using gjk_test::random_rotation;
    using gjk_test::random_shape;
    using gjk_test::world_vertex;

    // The support value of A - B in direction u (length 1): how far A - B reaches along u.
    inline fp64 reach( const shape &a, const shape &b, const vec3 &u ) {
      return dot( support( a, u ) - support( b, -u ), u );
    }

    // The depth of two overlapping polyhedra (boxes or hulls, radius 0) by the separating axis
    // test: the smallest reach of A - B over the face normals of both and the cross products of
    // their edges, which is exact for polyhedra.
    inline void face_normals( const shape &s, vec3 *out, int &n ) {
      if( s.core.type == shape_box ) {
        out[n++] = rotate( vec3( 1, 0, 0 ), s.rotation );
        out[n++] = rotate( vec3( 0, 1, 0 ), s.rotation );
        out[n++] = rotate( vec3( 0, 0, 1 ), s.rotation );
        return;
      }
      const hull_data &h = *s.core.params.hull.data;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        out[n++] = rotate( h.normals[f], s.rotation );
      }
    }

    inline void edges( const shape &s, vec3 *out, int &n ) {
      if( s.core.type == shape_box ) {
        face_normals( s, out, n ); // a box's edges run along its face normals
        return;
      }
      const hull_data &h = *s.core.params.hull.data;
      for( uint32 u = 0; u < h.vertex_count; ++u ) {
        for( uint32 k = h.vertex_first[u]; k < h.vertex_first[u + 1]; ++k ) {
          if( h.vertex_neighbours[k] > u ) {
            out[n++] = world_vertex( s, h.vertex_neighbours[k] ) - world_vertex( s, u );
          }
        }
      }
    }

    inline fp64 sat_depth( const shape &a, const shape &b ) {
      static vec3 axes[8192], ea[256], eb[256];
      int         n = 0, na = 0, nb = 0;
      face_normals( a, axes, n );
      face_normals( b, axes, n );
      edges( a, ea, na );
      edges( b, eb, nb );
      for( int i = 0; i < na; ++i ) {
        for( int j = 0; j < nb; ++j ) {
          vec3 c = cross( ea[i], eb[j] );
          fp64 l = len( c );
          if( l > 1e-9 * len( ea[i] ) * len( eb[j] ) ) {
            axes[n++] = c / l;
          }
        }
      }
      fp64 best = 1e300;
      for( int i = 0; i < n; ++i ) {
        fp64 x = reach( a, b, axes[i] ), y = reach( a, b, -axes[i] );
        best = x < best ? x : best;
        best = y < best ? y : best;
      }
      return best;
    }

    // What makes a deep result right whatever the shapes (a and b as the query saw them, margin
    // included): point_a is A's furthest point along -normal and point_b B's along normal, and
    // point_a - point_b is normal * distance. Returns the largest gap, relative to `scale`.
    inline fp64 point_gap( const shape &a, const shape &b, const contact_res &r, fp64 scale ) {
      fp64 ga = fabs( dot( support( a, -r.normal ) - r.point_a, -r.normal ) );
      fp64 gb = fabs( dot( support( b, r.normal ) - r.point_b, r.normal ) );
      fp64 gp = len( r.point_a - r.point_b - r.normal * r.distance );
      fp64 g  = ga > gb ? ga : gb;
      return ( gp > g ? gp : g ) / scale;
    }

    TEST_CASE( "gjk_epa_contact: spheres and capsules" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      shape              a = make_sphere( vec3( 1, 2, 3 ), 0.5 );
      shape              c = make_sphere( vec3( 2.5, 4, 3 ), 2.5 ); // centres 2.5 apart, radii 3

      contact_res r = gjk_epa_contact( a, c, scratch );
      CHECK( r.status == contact_shallow );
      CHECK( fabs( r.distance + 0.5 ) < 1e-14 );
      CHECK( len( r.normal - vec3( -0.6, -0.8, 0 ) ) < 1e-14 );
      CHECK( len( r.point_a - r.point_b - r.normal * r.distance ) < 1e-14 );
      CHECK( r.epa_iterations == 0 );

      // The same centre: no direction is better than another, and the depth is the radii.
      contact_res s = gjk_epa_contact( a, make_sphere( vec3( 1, 2, 3 ), 1 ), scratch );
      CHECK( s.status == contact_deep );
      CHECK( s.chosen_normal );
      CHECK( fabs( s.distance + 1.5 ) < 1e-14 );
      CHECK( fabs( len( s.normal ) - 1 ) < 1e-14 );
      contact_res t =
        gjk_epa_contact( a, make_sphere( vec3( 1, 2, 3 ), 1 ), scratch, 0.01, vec3( 0, 0, 2 ) );
      CHECK( len( t.normal - vec3( 0, 0, 1 ) ) < 1e-14 ); // the direction given is used

      // Crossing capsules: the segments meet, and the way out is across both, by the radii.
      shape       c1 = make_segment( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), 1, 0.25 ); // along y
      shape       c2 = make_segment( vec3( 0, 0, 0 ), norm( quat( 1, 0, 0, 1 ) ), 1, 0.5 ); // z
      contact_res u  = gjk_epa_contact( c1, c2, scratch );
      CHECK( u.status == contact_deep );
      CHECK( u.chosen_normal );
      CHECK( fabs( u.distance + 0.75 ) < 1e-14 );
      CHECK( fabs( fabs( u.normal.x ) - 1 ) < 1e-14 ); // across the y-z plane both lie in
      CHECK( scratch.pos() == 0 );                     // EPA gives its memory back
    }

    // Boxes and hulls: EPA ends on a face of A - B, so it matches the separating axis test.
    TEST_CASE( "gjk_epa_contact: boxes and hulls against the separating axis test" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 31 );
      fp64               worst = 0, worst_points = 0;
      int                deep      = 0;
      bool               converged = true;
      for( int i = 0; i < 600; ++i ) {
        std::size_t mark = a.pos();
        uint32      ka   = i % 3 == 0 ? shape_hull : shape_box;
        uint32      kb   = i % 2 == 0 ? shape_hull : shape_box;
        shape       x    = random_shape( rng, ka, false, 0.5, a );
        shape       y    = random_shape( rng, kb, false, 0.5, a );
        contact_res r    = gjk_epa_contact( x, y, scratch, 0.0 );
        if( r.status == contact_deep ) {
          ++deep;
          converged    = converged && r.converged && !r.chosen_normal;
          fp64 scale   = 1 + len( x.position ) + len( y.position );
          fp64 e       = fabs( sat_depth( x, y ) + r.distance ) / scale;
          worst        = e > worst ? e : worst;
          fp64 g       = point_gap( x, y, r, scale );
          worst_points = g > worst_points ? g : worst_points;
        }
        a.pop( a.pos() - mark );
      }
      CHECK( deep > 400 );
      CHECK( converged );
      CHECK( worst < 1e-13 ); // measured 4.6e-16
      CHECK( worst_points < 1e-12 );
    }

    // Every pair of kinds, deep: the normal is a supporting direction of A - B at the depth,
    // no other direction gives less, and the points fit.
    TEST_CASE( "gjk_epa_contact: every pair of kinds" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 37 );
      vec3               dirs[500];
      for( int i = 0; i < 500; ++i ) {
        vec3 v;
        do {
          v = random_point( rng, 1 );
        } while( len( v ) < 0.1 || len( v ) > 1 );
        dirs[i] = v / len( v );
      }
      fp64   worst_support = 0, worst_below = 0, worst_points = 0;
      int    deep = 0, converged = 0, counts[3] = { 0, 0, 0 };
      uint32 most  = 0;
      bool   agree = true, normals = true;
      for( uint32 ka = 0; ka <= shape_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_hull; ++kb ) {
          for( int i = 0; i < 16; ++i ) {
            std::size_t mark   = a.pos();
            fp64        margin = i % 2 == 0 ? 0.0 : 0.05;
            shape       x      = random_shape( rng, ka, i % 4 == 1, 0.6, a );
            shape       y      = random_shape( rng, kb, false, 0.6, a );
            contact_res r      = gjk_epa_contact( x, y, scratch, margin );
            counts[r.status] += 1;
            normals = normals && fabs( len( r.normal ) - 1 ) < 1e-14;
            most    = r.epa_iterations > most ? r.epa_iterations : most;
            if( margin == 0 && r.status != contact_deep ) {
              // Without margin and without EPA, contact is GJK's distance, to the bit.
              distance_res d = distance( x, y );
              agree          = agree && d.distance == r.distance && d.normal == r.normal &&
                               d.point_a == r.point_a && d.point_b == r.point_b;
            }
            if( r.status != contact_deep || r.chosen_normal ) {
              a.pop( a.pos() - mark );
              continue;
            }
            ++deep;
            // Check against the shapes the query saw, cores and radii.
            shape xs       = geometric::helpers::contact_shape( x, margin );
            shape ys       = geometric::helpers::contact_shape( y, margin );
            fp64  rr       = xs.core.radius + ys.core.radius;
            xs.core.radius = 0;
            ys.core.radius = 0;
            fp64 depth     = -r.distance - rr; // the cores' depth
            fp64 scale     = 1 + depth;
            fp64 below     = 1e300;
            for( int k = 0; k < 500; ++k ) {
              fp64 v = reach( xs, ys, dirs[k] );
              below  = v < below ? v : below;
            }
            below       = ( depth - below ) / scale;
            worst_below = below > worst_below ? below : worst_below;
            if( r.converged ) {
              ++converged;
              fp64 s        = fabs( reach( xs, ys, -r.normal ) - depth ) / scale;
              worst_support = s > worst_support ? s : worst_support;
              shape xr      = geometric::helpers::contact_shape( x, margin ),
                    yr      = geometric::helpers::contact_shape( y, margin );
              fp64  g       = point_gap( xr, yr, r, scale );
              worst_points  = g > worst_points ? g : worst_points;
            }
            a.pop( a.pos() - mark );
          }
        }
      }
      CHECK( agree );
      CHECK( normals );
      CHECK( deep > 900 );
      CHECK( converged > deep - deep / 100 ); // EPA converges slowly on some curved pairs
      CHECK( worst_below <= 0 );              // no direction is shallower than EPA's
      CHECK( worst_support < 1e-8 );          // measured 6.3e-10 (tolerance 1e-9)
      CHECK( worst_points < 1e-7 );           // measured 1.9e-8
      CHECK( most <= 128 );
      CHECK( counts[contact_separated] > 300 );
      CHECK( scratch.pos() == 0 );
    }

    // The margin: the shape the query sees is the stored one with edges and corners rounded by
    // the margin, never larger, and the same on its faces.
    TEST_CASE( "gjk_epa_contact: the margin's shapes" ) {
      xor_shift::Rng32   rng( 41 );
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      fp64               worst_out = 0, worst_face = 0;
      for( int i = 0; i < 300; ++i ) {
        const uint32 kinds[3] = { shape_box, shape_cylinder, shape_frustum };
        shape        s        = random_shape( rng, kinds[i % 3], i % 6 >= 3, 0, a );
        fp64         m        = rng.drand( 0.01, 0.6 ); // up to past the thinnest size
        shape        t        = geometric::helpers::contact_shape( s, m );
        CHECK( t.core.radius >= s.core.radius );
        CHECK( t.core.radius <= ( s.core.radius > m ? s.core.radius : m ) + 1e-15 );
        for( int k = 0; k < 200; ++k ) {
          vec3 d = random_point( rng, 1 );
          if( len( d ) < 1e-3 ) {
            continue;
          }
          d         = d / len( d );
          fp64 o    = dot( support( t, d ) - support( s, d ), d ); // never outside the stored shape
          worst_out = o > worst_out ? o : worst_out;
        }
        // The flat faces stay where they are: a box's six, a cylinder's and frustum's caps.
        for( int k = 0; k < 6; ++k ) {
          const fp64 sign = k < 3 ? 1.0 : -1.0;
          vec3 axis( k % 3 == 0 ? sign : 0.0, k % 3 == 1 ? sign : 0.0, k % 3 == 2 ? sign : 0.0 );
          if( s.core.type != shape_box && k % 3 != 1 ) {
            continue;
          }
          // A frustum's cap narrower than the margin is rounded off to an apex.
          if(
            s.core.type == shape_frustum &&
            ( k < 3 ? t.core.params.frustum.top_radius : t.core.params.frustum.bottom_radius ) == 0
          ) {
            continue;
          }
          vec3 d     = rotate( axis, s.rotation );
          fp64 f     = fabs( dot( support( t, d ) - support( s, d ), d ) );
          worst_face = f > worst_face ? f : worst_face;
        }
      }
      CHECK( worst_out < 1e-14 );
      CHECK( worst_face < 1e-14 );

      // A box thinner than the margin keeps no thickness in its core and all of it as radius.
      quat  id = quat( 0, 0, 0, 1 );
      shape p  = geometric::helpers::contact_shape(
        make_box( vec3( 0, 0, 0 ), id, vec3( 1, 0.004, 1 ) ), 0.01
      );
      CHECK( p.core.params.box.half_y == 0 );
      CHECK( fabs( p.core.radius - 0.004 ) < 1e-18 );
      CHECK( fabs( p.core.params.box.half_x - 0.996 ) < 1e-15 );
      // A rounded shape at least as round as the margin is left alone.
      shape r = make_cylinder( vec3( 0, 0, 0 ), id, 1, 1, 0.02 );
      CHECK( geometric::helpers::contact_shape( r, 0.01 ).core.params.cylinder.radius == 1 );
    }

    // Exact contacts through the margin: a box resting a little into another stays shallow (no
    // EPA) and gets the same depth as without the margin.
    TEST_CASE( "gjk_epa_contact: the margin keeps shallow contacts out of EPA" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      quat               id = quat( 0, 0, 0, 1 );
      shape              a  = make_box( vec3( 0, 0, 0 ), id, vec3( 2, 0.5, 2 ) );
      shape              b  = make_box( vec3( 0.3, 0.995, -0.2 ), id, vec3( 0.5, 0.5, 0.5 ) );

      contact_res plain = gjk_epa_contact( a, b, scratch, 0.0 );
      CHECK( plain.status == contact_deep );
      CHECK( fabs( plain.distance + 0.005 ) < 1e-15 );
      CHECK( len( plain.normal - vec3( 0, -1, 0 ) ) < 1e-15 );

      contact_res m = gjk_epa_contact( a, b, scratch ); // margin 0.01
      CHECK( m.status == contact_shallow );
      CHECK( m.epa_iterations == 0 );
      CHECK( fabs( m.distance + 0.005 ) < 1e-15 );
      // The cores are 0.015 apart at coordinates near 1: rounding in GJK's closest point
      // (about 4e-16) tilts the normal by about 3e-14.
      CHECK( len( m.normal - vec3( 0, -1, 0 ) ) < 1e-12 );
      CHECK( len( m.point_a - m.point_b - m.normal * m.distance ) < 1e-15 );

      // Deeper than both margins: EPA again, same depth.
      shape       c = make_box( vec3( 0.3, 0.9, -0.2 ), id, vec3( 0.5, 0.5, 0.5 ) );
      contact_res n = gjk_epa_contact( a, c, scratch );
      CHECK( n.status == contact_deep );
      CHECK( fabs( n.distance + 0.1 ) < 1e-14 );
      CHECK( len( n.normal - vec3( 0, -1, 0 ) ) < 1e-14 );
    }

    // Cores with no volume between them: the depth is the radii, along a chosen direction.
    TEST_CASE( "gjk_epa_contact: cores without volume" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      quat               id = quat( 0, 0, 0, 1 );
      // Coplanar discs overlapping: out of their plane by the radii.
      shape       d1 = make_disc( vec3( 0, 0, 0 ), id, 1, 0.1 );
      shape       d2 = make_disc( vec3( 1.5, 0, 0 ), id, 1, 0.2 );
      contact_res r  = gjk_epa_contact( d1, d2, scratch );
      CHECK( r.status == contact_deep );
      CHECK( r.chosen_normal );
      CHECK( fabs( r.distance + 0.3 ) < 1e-14 );
      CHECK( fabs( fabs( r.normal.y ) - 1 ) < 1e-14 );
      // Points: two at one place, any direction.
      contact_res p = gjk_epa_contact(
        make_point( vec3( 1, 1, 1 ), 0.5 ), make_point( vec3( 1, 1, 1 ) ), scratch
      );
      CHECK( p.status == contact_deep );
      CHECK( fabs( p.distance + 0.5 ) < 1e-15 );
      CHECK( fabs( len( p.normal ) - 1 ) < 1e-15 );
      // A point inside a solid core is not this case: EPA finds the nearest face.
      contact_res q = gjk_epa_contact(
        make_point( vec3( 0.9, 0.2, 0 ) ), make_box( vec3( 0, 0, 0 ), id, vec3( 1, 1, 1 ) ),
        scratch, 0.0
      );
      CHECK( !q.chosen_normal );
      CHECK( fabs( q.distance + 0.1 ) < 1e-15 );
      CHECK( len( q.normal - vec3( 1, 0, 0 ) ) < 1e-15 ); // the point leaves through x = 1
    }
  } // namespace contact_test
} // namespace styx
