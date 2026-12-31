#pragma once

namespace styx {
  namespace mpr_test {
    using namespace geometric;
    using contact_test::reach;
    using gjk_test::pair_seed;
    using gjk_test::random_shape;

    TEST_CASE( "mpr: spheres" ) {
      // Along the line between the centres MPR's ray is the best direction: exact.
      shape           a = make_sphere( vec3( 1, 2, 3 ), 0.5 );
      shape           c = make_sphere( vec3( 2.5, 4, 3 ), 2.5 ); // centres 2.5 apart, radii 3
      penetration_res p = mpr_penetration( a, c );
      CHECK( p.intersect );
      CHECK( p.converged );
      CHECK( fabs( p.distance + 0.5 ) < 1e-9 );
      CHECK( len( p.normal - vec3( -0.6, -0.8, 0 ) ) < 1e-6 );
      CHECK( mpr_intersect( a, c ) );

      shape apart = make_sphere( vec3( 4, 6, 3 ), 1.5 );
      CHECK( !mpr_intersect( a, apart ) );
      CHECK( !mpr_penetration( a, apart ).intersect );

      // The same centre.
      penetration_res s = mpr_penetration( a, make_sphere( vec3( 1, 2, 3 ), 1 ) );
      CHECK( s.intersect );
      CHECK( fabs( s.distance + 1.5 ) < 1e-9 );
      CHECK( fabs( len( s.normal ) - 1 ) < 1e-14 );
    }

    // Every pair of kinds: MPR agrees with GJK on intersection, and its depth is a supporting
    // direction of A - B, never less than the least depth gjk_epa_contact() finds.
    inline void mpr_every_pair( int per ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
      xor_shift::Rng32   rng( 47 );
      int                disagree = 0, inside = 0, converged = 0;
      fp64               worst_below = 0, worst_support = 0, worst_points = 0;
      uint32             most = 0;
      for( int rep = 0; rep < 2; ++rep ) {
        for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
          for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
            rng.reseed( pair_seed( 47, ka, kb, uint32( rep ) ) );
            for( int i = 0; i < per; ++i ) {
              usize           mark   = a.pos();
              fp64            spread = rep == 0 ? 2.5 : 1.0;
              shape           x      = random_shape( rng, ka, i % 2 == 1, spread, a );
              shape           y      = random_shape( rng, kb, i % 4 == 1, spread, a );
              bool            g      = gjk_intersect( x, y );
              penetration_res p      = mpr_penetration( x, y );
              disagree += g != mpr_intersect( x, y ) || g != p.intersect;
              most = p.iterations > most ? p.iterations : most;
              if( p.intersect ) {
                ++inside;
                contact_res c     = gjk_epa_contact( x, y, scratch, 0.0 );
                fp64        depth = -p.distance;
                fp64        scale = 1 + depth;
                fp64        below = ( p.distance - c.distance ) / scale; // > 0: MPR shallower
                worst_below       = below > worst_below ? below : worst_below;
                if( p.converged ) {
                  ++converged;
                  fp64 s        = fabs( reach( x, y, -p.normal ) - depth ) / scale;
                  worst_support = s > worst_support ? s : worst_support;
                  fp64 ga       = fabs( dot( support( x, -p.normal ) - p.point_a, p.normal ) );
                  fp64 gb       = fabs( dot( support( y, p.normal ) - p.point_b, p.normal ) );
                  fp64 g2       = ( ga > gb ? ga : gb ) / scale;
                  worst_points  = g2 > worst_points ? g2 : worst_points;
                }
              }
              a.pop( a.pos() - mark );
            }
          }
        }
      }
      CHECK( disagree == 0 );
      CHECK( inside > 1000 * per / 20 );
      CHECK( converged == inside );
      CHECK( worst_below < 1e-8 );   // EPA's own tolerance is 1e-9 relative
      CHECK( worst_support < 1e-8 ); // measured below 1e-9
      CHECK( worst_points < 1e-8 );
      CHECK( most < 128 );
    }

    TEST_CASE( "mpr: every pair of kinds" ) { mpr_every_pair( 4 ); }

    // A - B without volume: GJK answers instead.
    TEST_CASE( "mpr: flat pairs" ) {
      quat  id = quat( 0, 0, 0, 1 );
      shape d1 = make_disc( vec3( 0, 0, 0 ), id, 1 );
      CHECK( mpr_intersect( d1, make_disc( vec3( 1.5, 0, 0 ), id, 1 ) ) );
      CHECK( !mpr_intersect( d1, make_disc( vec3( 2.5, 0, 0 ), id, 1 ) ) );
      CHECK( mpr_intersect( make_point( vec3( 1, 1, 1 ) ), make_point( vec3( 1, 1, 1 ) ) ) );
      CHECK( !mpr_intersect( make_point( vec3( 1, 1, 1 ) ), make_point( vec3( 1, 1, 2 ) ) ) );
      shape s1 = make_segment( vec3( 0, 0, 0 ), id, 1 );
      shape s2 = make_segment( vec3( 0, 0.5, 0 ), norm( quat( 1, 0, 0, 1 ) ), 1 );
      CHECK( mpr_intersect( s1, s2 ) );
      penetration_res p = mpr_penetration( s1, s2 );
      CHECK( p.intersect );
      CHECK( p.distance == 0 );
    }

    // Two rectangles in one plane, a long one and one standing off its side, so that A - B is
    // flat and the line between the centres doesn't settle it. Apart, the normal is zero as for
    // every other pair that is apart; overlapping, each point is on its own shape.
    TEST_CASE( "mpr: the normal and points of flat pairs" ) {
      const quat  id = quat( 0, 0, 0, 1 );
      const shape a  = make_rectangle( vec3( 0, 0, 0 ), id, 1, 0.1 );

      // 0.2 from A's side
      const shape           off   = make_rectangle( vec3( 0.5, 0, 1.3 ), id, 0.1, 1 );
      const penetration_res apart = mpr_penetration( a, off );
      CHECK( !mpr_intersect( a, off ) );
      CHECK( !apart.intersect );
      CHECK( apart.distance == 0 );
      CHECK( len( apart.normal ) == 0 );

      // 0.1 over it
      const shape           b = make_rectangle( vec3( 0.5, 0, 1 ), id, 0.1, 1 );
      const penetration_res p = mpr_penetration( a, b );
      CHECK( p.intersect );
      CHECK( p.distance == 0 );
      CHECK( fabs( len( p.normal ) - 1 ) < 1e-14 );
      const vec3 in_a = p.point_a - a.position, in_b = p.point_b - b.position;
      CHECK(
        ( fabs( in_a.x ) <= 1 + 1e-12 && fabs( in_a.y ) <= 1e-12 && fabs( in_a.z ) <= 0.1 + 1e-12 )
      );
      CHECK(
        ( fabs( in_b.x ) <= 0.1 + 1e-12 && fabs( in_b.y ) <= 1e-12 && fabs( in_b.z ) <= 1 + 1e-12 )
      );
    }
  } // namespace mpr_test
} // namespace styx
