#pragma once

namespace styx {
  namespace contact_test {
    using namespace geometric;
    using gjk_test::pair_seed;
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
    inline void sat_pairs( int count ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 31 );
      fp64               worst = 0, worst_points = 0;
      int                deep      = 0;
      bool               converged = true;
      for( int i = 0; i < count; ++i ) {
        usize       mark = a.pos();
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
      CHECK( deep > count * 2 / 3 );
      CHECK( converged );
      CHECK( worst < 1e-13 ); // measured 4.6e-16
      CHECK( worst_points < 1e-12 );
    }

    TEST_CASE( "gjk_epa_contact: boxes and hulls against the separating axis test" ) {
      sat_pairs( 100 );
    }

    // Every pair of kinds, deep: the normal is a supporting direction of A - B at the depth,
    // no other direction gives less, and the points fit.
    inline void epa_every_pair( int per ) {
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
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 37, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            usize       mark   = a.pos();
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
      CHECK( deep > 900 * per / 16 );
      CHECK( converged > deep - deep / 100 ); // EPA converges slowly on some curved pairs
      CHECK( worst_below <= 0 );              // no direction is shallower than EPA's
      CHECK( worst_support < 1e-8 );          // measured 6.3e-10 (tolerance 1e-9)
      CHECK( worst_points < 1e-7 );           // measured 1.9e-8
      CHECK( most <= 128 );
      CHECK( counts[contact_separated] > 300 * per / 16 );
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "gjk_epa_contact: every pair of kinds" ) { epa_every_pair( 2 ); }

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

    // How contact() compared with gjk_epa_contact() and the intersection tests over many pairs.
    struct hybrid_stats {
      int    pairs, separated, shallow, deep;
      int    status_disagree;    // apart against overlapping, away from touching
      int    intersect_disagree; // intersect() against gjk_intersect() or mpr_intersect()
      int    not_zero;           // separated results with a distance, point or normal set
      fp64   worst_depth;        // |contact distance - gjk_epa_contact distance|, both converged
      fp64   worst_unconverged;  // the same where either stopped at a limit
      fp64   worst_points;       // point_gap of converged overlapping results
      bool   normals;
      uint32 most_mpr;
    };

    inline hybrid_stats hybrid_none() {
      hybrid_stats h;
      h.pairs = h.separated = h.shallow = h.deep = 0;
      h.status_disagree = h.intersect_disagree = h.not_zero = 0;
      h.worst_depth = h.worst_unconverged = h.worst_points = 0;
      h.normals                                            = true;
      h.most_mpr                                           = 0;
      return h;
    }

    inline void hybrid_pair(
      hybrid_stats &h, const shape &x, const shape &y, fp64 margin, mem::arena_ref scratch
    ) {
      const contact_res c = convex_contact( x, y, scratch, margin );
      const contact_res g = gjk_epa_contact( x, y, scratch, margin );
      ++h.pairs;
      h.most_mpr       = c.mpr_iterations > h.most_mpr ? c.mpr_iterations : h.most_mpr;
      const fp64 scale = 1 + len( x.position ) + len( y.position );
      if( fabs( g.distance ) > 1e-9 * scale ) {
        h.status_disagree += ( c.status == contact_separated ) != ( g.status == contact_separated );
      }
      const fp64 d = distance( x, y ).distance; // without the margin, as the intersection tests
      if( fabs( d ) > 1e-9 * scale ) {
        const bool want = d <= 0;
        h.intersect_disagree += ( intersect( x, y ) != want ) + ( gjk_intersect( x, y ) != want ) +
                                ( mpr_intersect( x, y ) != want );
      }
      if( c.status == contact_separated ) {
        ++h.separated;
        h.not_zero += c.distance != 0 || c.point_a != vec3( 0, 0, 0 ) ||
                      c.point_b != vec3( 0, 0, 0 ) || c.normal != vec3( 0, 0, 0 );
        return;
      }
      c.status == contact_deep ? ++h.deep : ++h.shallow;
      h.normals = h.normals && fabs( len( c.normal ) - 1 ) < 1e-14;
      if( g.status == contact_separated ) {
        return; // touching: counted above if it matters
      }
      const fp64 e = fabs( c.distance - g.distance ) / ( 1 - g.distance );
      if( c.converged && g.converged ) {
        h.worst_depth = e > h.worst_depth ? e : h.worst_depth;
        if( !c.chosen_normal ) {
          const shape xs = geometric::helpers::contact_shape( x, margin );
          const shape ys = geometric::helpers::contact_shape( y, margin );
          const fp64  pg = point_gap( xs, ys, c, 1 - c.distance );
          h.worst_points = pg > h.worst_points ? pg : h.worst_points;
        }
      } else {
        h.worst_unconverged = e > h.worst_unconverged ? e : h.worst_unconverged;
      }
    }

    // contact() against gjk_epa_contact() on every pair of kinds, rounded and not, with and
    // without margin, at overlapping and at separated spreads; and intersect() against
    // gjk_intersect() and mpr_intersect().
    inline void contact_every_pair( int per ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 41 );
      hybrid_stats       h = hybrid_none();
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 41, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            usize mark   = a.pos();
            fp64  margin = i % 2 == 0 ? 0.0 : 0.05;
            fp64  spread = i % 3 == 0 ? 2.5 : 0.6;
            shape x      = random_shape( rng, ka, i % 4 == 1, spread, a );
            shape y      = random_shape( rng, kb, i % 8 == 3, spread, a );
            hybrid_pair( h, x, y, margin, scratch );
            a.pop( a.pos() - mark );
          }
        }
      }
      CHECK( h.status_disagree == 0 );
      CHECK( h.intersect_disagree == 0 );
      CHECK( h.not_zero == 0 );
      CHECK( h.normals );
      CHECK( h.worst_depth < 1e-8 );       // measured 3.5e-10: both within EPA's 1e-9
      CHECK( h.worst_unconverged < 1e-4 ); // EPA at its limit on curved pairs (4.3e-5 seen)
      CHECK( h.worst_points < 1e-7 );      // measured 8.3e-10
      CHECK( h.most_mpr < 32 );            // measured 9
      CHECK( h.separated > 300 * per / 24 );
      CHECK( h.shallow > 50 * per / 24 );
      CHECK( h.deep > 900 * per / 24 );
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "contact: every pair of kinds against gjk_epa_contact" ) { contact_every_pair( 4 ); }

    // contact() with a motion: overlapping shapes get what they get without one. Those apart get
    // gjk_epa_contact()'s distance, or no normal, and then they stay apart when both move, and
    // when either moves alone.
    TEST_CASE( "contact: with a motion, apart shapes give their distance or don't meet" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 43 );
      uint32             same = 0, given = 0, left = 0, wrong = 0;
      fp64               worst = 0;
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 43, ka, kb ) );
          for( uint32 i = 0; i < 12; ++i ) {
            const usize    mark   = arena.pos();
            const fp64     margin = i % 2 == 0 ? 0.0 : 0.05;
            const shape    x      = random_shape( rng, ka, i % 4 == 1, 2.5, arena );
            const shape    y      = random_shape( rng, kb, i % 4 == 3, 2.5, arena );
            contact_motion m;
            m.move_a     = random_point( rng, 1.5 );
            m.move_b     = random_point( rng, 1.5 );
            m.room       = 0.02;
            m.stop_room  = 0.05;
            m.stop_reach = i % 3 == 0 ? 0 : 0.8;

            const vec3        none( 0, 0, 0 );
            const contact_res c = convex_contact( x, y, scratch, margin, none, &m );
            const contact_res g = gjk_epa_contact( x, y, scratch, margin );
            if( g.status != contact_separated ) {
              const contact_res p = convex_contact( x, y, scratch, margin );
              ++same;
              wrong += c.status != p.status || c.distance != p.distance || c.normal != p.normal;
            } else if( c.normal != none ) {
              ++given;
              wrong += c.status != contact_separated;
              worst = std::fmax( worst, std::fabs( c.distance - g.distance ) );
              worst = std::fmax( worst, len( c.point_a - c.point_b - c.normal * c.distance ) );
            } else {
              ++left;
              for( uint32 way = 0; way < 3; ++way ) { // both move, A alone, B alone
                if( way > 0 && g.distance > m.stop_reach ) {
                  continue;
                }
                for( uint32 k = 1; k <= 4; ++k ) {
                  shape xm = x, ym = y;
                  if( way != 2 ) {
                    xm.position += m.move_a * ( k / 4.0 );
                  }
                  if( way != 1 ) {
                    ym.position += m.move_b * ( k / 4.0 );
                  }
                  const contact_res then = gjk_epa_contact( xm, ym, scratch, margin );
                  wrong += !( then.distance > ( way == 0 ? m.room : m.stop_room ) - 1e-7 );
                }
              }
            }
            arena.pop( arena.pos() - mark );
          }
        }
      }
      CHECK( wrong == 0 );
      CHECK( worst < 1e-6 );
      CHECK( same > 100 );
      CHECK( given > 100 );
      CHECK( left > 100 );
      CHECK( scratch.pos() == 0 );
    }

    // Resting pairs: placed along a random direction so that gjk_epa_contact() without margin
    // gives the distance, then queried with the default margin, where most go to GJK.
    inline void resting_pairs( int poses ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 43 );
      hybrid_stats       h       = hybrid_none();
      const fp64         gaps[3] = { 0.005, -0.002, -0.02 };
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 43, ka, kb ) );
          for( int j = 0; j < poses; ++j ) {
            // fewer poses than 6: each pair takes the next ones round, so the gaps all come up
            const int i    = poses >= 6 ? j : int( ( uint32( j ) + ka + kb ) % 6 );
            usize     mark = a.pos();
            shape     x    = random_shape( rng, ka, i % 3 == 1, 0.01, a );
            shape     y    = random_shape( rng, kb, false, 0.01, a );
            vec3      u;
            do {
              u = random_point( rng, 1 );
            } while( len( u ) < 0.1 || len( u ) > 1 );
            u /= len( u );
            fp64 lo = 0, hi = 8;
            for( int k = 0; k < 60; ++k ) {
              const fp64 t = 0.5 * ( lo + hi );
              y.position   = x.position + u * t;
              if( gjk_epa_contact( x, y, scratch, 0.0 ).distance < gaps[i % 3] ) {
                lo = t;
              } else {
                hi = t;
              }
            }
            y.position = x.position + u * ( 0.5 * ( lo + hi ) );
            hybrid_pair( h, x, y, 0.01, scratch );
            a.pop( a.pos() - mark );
          }
        }
      }
      CHECK( h.status_disagree == 0 );
      CHECK( h.intersect_disagree == 0 );
      CHECK( h.not_zero == 0 );
      CHECK( h.normals );
      CHECK( h.worst_depth < 1e-8 ); // measured 8.8e-11
      CHECK( h.worst_unconverged < 1e-4 );
      CHECK( h.worst_points < 1e-7 ); // measured 1.1e-9
      CHECK( h.most_mpr < 32 );       // measured 17; flat differences once spun to 128
      CHECK( h.shallow > 100 * poses / 6 );
      CHECK( scratch.pos() == 0 );
    }

    TEST_CASE( "contact: resting pairs with the margin" ) { resting_pairs( 1 ); }

    // The configurations where MPR can't cast its ray or decide: flat cores, coinciding centres,
    // touching, parallel faces. contact() and intersect() must answer as the GJK queries do.
    TEST_CASE( "contact: degenerate configurations" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id = quat( 0, 0, 0, 1 );
      const shape        a  = make_box( vec3( 0, 0, 0 ), id, vec3( 1, 1, 1 ) );

      // Boxes face to face, 0.5 apart; touching; overlapping by 0.002 (shallow with the margin).
      const shape b = make_box( vec3( 2.5, 0.3, -0.2 ), id, vec3( 1, 1, 1 ) );
      CHECK( convex_contact( a, b, scratch ).status == contact_separated );
      CHECK( !intersect( a, b ) );
      const shape t = make_box( vec3( 2, 0.3, -0.2 ), id, vec3( 1, 1, 1 ) );
      CHECK( intersect( a, t ) );
      contact_res ct = convex_contact( a, t, scratch, 0.0 );
      CHECK( ct.status != contact_separated );
      CHECK( fabs( ct.distance ) < 1e-12 );
      const shape o  = make_box( vec3( 1.998, 0.3, -0.2 ), id, vec3( 1, 1, 1 ) );
      contact_res co = convex_contact( a, o, scratch );
      CHECK( co.status == contact_shallow );
      CHECK( fabs( co.distance + 0.002 ) < 1e-12 );
      CHECK( len( co.normal - vec3( -1, 0, 0 ) ) < 1e-12 );

      // Coplanar discs, apart and overlapping, and with one centre: no volume anywhere.
      const shape d1 = make_disc( vec3( 0, 0, 0 ), id, 1 );
      const shape d2 = make_disc( vec3( 3, 0, 0 ), id, 1.5 );
      CHECK( !intersect( d1, d2 ) );
      CHECK( convex_contact( d1, d2, scratch ).status == contact_separated );
      const shape d3 = make_disc( vec3( 2, 0, 0 ), id, 1.5 );
      CHECK( intersect( d1, d3 ) );
      contact_res cd = convex_contact( d1, d3, scratch );
      CHECK( cd.status == contact_deep );
      CHECK( cd.chosen_normal );
      CHECK( cd.distance == gjk_epa_contact( d1, d3, scratch ).distance );
      const shape d4 = make_disc( vec3( 0, 0, 0 ), id, 0.5 );
      CHECK( intersect( d1, d4 ) );
      CHECK( convex_contact( d1, d4, scratch ).status == contact_deep );

      // Flat rectangles with one centre, and crossing segments.
      const shape r1 = make_rectangle( vec3( 1, 2, 3 ), id, 1, 0.5 );
      const shape r2 = make_rectangle( vec3( 1, 2, 3 ), id, 0.3, 2 );
      CHECK( intersect( r1, r2 ) );
      CHECK( convex_contact( r1, r2, scratch ).status == contact_deep );
      const shape s1 = make_segment( vec3( 0, 0, 0 ), id, 1 );
      const shape s2 =
        make_segment( vec3( 0, 0, 0 ), quat( 0, 0, 0.7071067811865476, 0.7071067811865476 ), 1 );
      CHECK( intersect( s1, s2 ) );
      contact_res cs = convex_contact( s1, s2, scratch );
      CHECK( cs.status == contact_deep );
      CHECK( cs.chosen_normal );
      const shape s3 = make_segment( vec3( 0, 3, 0 ), id, 1 );
      CHECK( !intersect( s1, s3 ) );
      CHECK( convex_contact( s1, s3, scratch ).status == contact_separated );

      // Spheres with one centre, and touching spheres.
      const shape p1 = make_sphere( vec3( 1, 1, 1 ), 0.5 );
      const shape p2 = make_point( vec3( 1, 1, 1 ) );
      contact_res cp = convex_contact( p1, p2, scratch );
      CHECK( cp.status == contact_deep );
      CHECK( fabs( cp.distance + 0.5 ) < 1e-15 );
      const shape p3 = make_sphere( vec3( 2, 1, 1 ), 0.5 );
      CHECK( intersect( p1, p3 ) );
      CHECK( fabs( convex_contact( p1, p3, scratch ).distance ) < 1e-15 );

      // A point on a box's face and just off it.
      CHECK( intersect( make_point( vec3( 1, 0.2, 0.3 ) ), a ) );
      CHECK( !intersect( make_point( vec3( 1 + 1e-6, 0.2, 0.3 ) ), a ) );
      CHECK(
        convex_contact( make_point( vec3( 1 + 1e-6, 0.2, 0.3 ) ), a, scratch, 0.0 ).status ==
        contact_separated
      );
      CHECK( scratch.pos() == 0 );
    }

    // Shapes exactly touching are in contact, at any height (where rounding puts the computed gap
    // a few ulps either side of 0), and apart by a little more than rounding they are not.
    TEST_CASE( "contact: exactly touching shapes are in contact" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 ), arena( 1 << 16, 1 << 16, 1 << 24 );
      const quat         id = quat::identity();
      vec3               cube[8];
      for( int i = 0; i < 8; ++i ) {
        cube[i] = vec3( i & 1 ? 0.5 : -0.5, i & 2 ? 0.5 : -0.5, i & 4 ? 0.5 : -0.5 );
      }
      const hull_data *h       = make_hull_data( cube, 8, arena, scratch ).hull;
      const fp64       bases[] = { -3.5, 0, 0.5, 1.5, 2.5, 7.5, 1000.5 };
      const fp64       gaps[]  = { 0, 1e-6 };
      for( const fp64 y : bases ) {
        const vec3  at( 0.25, y, -0.125 );
        const shape below = make_box( at, id, vec3( 0.5, 0.5, 0.5 ) );
        // each above `below`, its lowest point at the top face's height
        const shape above[] = {
          make_box( at + vec3( 0, 1, 0 ), id, vec3( 0.5, 0.5, 0.5 ) ),
          make_box( at + vec3( 0.3, 1, 0.2 ), id, vec3( 0.5, 0.5, 0.5 ) ),
          make_sphere( at + vec3( 0.1, 1, 0 ), 0.5 ),
          make_segment( at + vec3( 0, 1, 0 ), id, 0.4, 0.1 ),
          make_cylinder( at + vec3( 0, 1, 0 ), id, 0.5, 0.4 ),
          make_hull( at + vec3( 0, 1, 0 ), id, h ),
        };
        for( const fp64 gap : gaps ) {
          for( shape b : above ) {
            b.position.y += gap;
            INFO( "base " << y << " gap " << gap << " type " << b.core.type );
            const contact_res c = convex_contact( b, below, scratch );
            const contact_res g = gjk_epa_contact( b, below, scratch );
            if( gap == 0 ) {
              CHECK( c.status != contact_separated );
              CHECK( g.status != contact_separated );
              CHECK( std::fabs( c.distance ) < 1e-12 );
              CHECK( dot( c.normal, vec3( 0, 1, 0 ) ) > 0.999 );
              CHECK( intersect( b, below ) );
              CHECK( gjk_intersect( b, below ) );
              CHECK( convex_manifold( b, below, scratch ).count > 0 );
              CHECK( convex_cap_manifold( b, below, scratch ).count > 0 );
            } else {
              CHECK( c.status == contact_separated );
              CHECK( g.status == contact_separated );
              CHECK( !intersect( b, below ) );
              CHECK( !gjk_intersect( b, below ) );
              CHECK( convex_manifold( b, below, scratch ).count == 0 );
              CHECK( convex_cap_manifold( b, below, scratch ).count == 0 );
            }
          }
        }
      }
      CHECK( scratch.pos() == 0 );
    }

    // GJK may end with a flat tetrahedron or a triangle without width round the origin, as pieces
    // cut by the same planes and lying against each other often make it do. Rounding then decides
    // which side of it a face is on. Two boxes of half 1 in the same place: A - B is one of half 2,
    // and its corners are the simplex.
    TEST_CASE( "contact: EPA from a flat simplex" ) {
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 23 );
      const vec3         o( 0, 0, 0 );
      // corners of half 1, whose fours lie in a plane through the middle, and the middle
      const vec3 flat[4] =
        { vec3( 1, 1, 1 ), vec3( -1, -1, -1 ), vec3( 1, 1, -1 ), vec3( -1, -1, 1 ) };
      const vec3 thin[3] = { vec3( 1, 1, 1 ), vec3( -1, -1, -1 ), o };
      bool       ends = true, deep = true, straight = true, points = true;
      for( uint32 i = 0; i < 2000; ++i ) {
        const quat q =
          i == 0 ? quat::identity() :
                   norm( quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.5 ) );
        const vec3  at  = i == 0 ? o : vec3( rng.drand( -5, 5 ), rng.drand( -5, 5 ), 3 );
        const shape box = make_box( at, q, vec3( 1, 1, 1 ) );
        const geometric::helpers::gjk_shape g   = geometric::helpers::gjk_prepare( box );
        geometric::helpers::gjk_run         run = {};
        run.count                               = i % 2 == 0 ? 4 : 3;
        for( uint32 k = 0; k < run.count; ++k ) {
          const uint32 from = ( k + i / 2 ) % run.count;
          const vec3   c    = rotate( run.count == 4 ? flat[from] : thin[from], q );
          run.simplex[k].a  = at + c;
          run.simplex[k].b  = at - c;
          run.simplex[k].w  = run.simplex[k].a - run.simplex[k].b;
        }
        const geometric::helpers::epa_res r = geometric::helpers::epa( g, g, run, o, scratch );
        const vec3                        n = rotate( r.normal, conj( q ) );
        const fp64 most                     = fmax( fabs( n.x ), fmax( fabs( n.y ), fabs( n.z ) ) );
        ends                                = ends && r.volume && r.converged;
        deep                                = deep && fabs( r.depth - 2 ) < 1e-12;
        straight                            = straight && most > 1 - 1e-12;
        points = points && len( r.point_a - r.point_b + r.normal * r.depth ) < 1e-12;
      }
      CHECK( ends );
      CHECK( deep );
      CHECK( straight );
      CHECK( points );
      CHECK( scratch.pos() == 0 );
    }
  } // namespace contact_test
} // namespace styx
