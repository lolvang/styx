#pragma once

namespace styx {
  namespace axis_box_test {
    using namespace geometric;

    inline fp64 corner( const axis_box &b, uint32 which, uint32 k ) {
      return ( which >> k & 1 ) != 0 ? b.upper.a[k] : b.lower.a[k];
    }

    TEST_CASE( "axis_box_of_shapes" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
      xor_shift::Rng32   rng( 91 );
      uint32             outside = 0, loose = 0;
      for( uint32 pass = 0; pass < 40; ++pass ) {
        for( uint32 kind = 0; kind < 10; ++kind ) {
          const shape    s = gjk_test::random_shape( rng, kind, pass % 2 == 1, 5, arena );
          const axis_box b = box_of( s );
          // no support is outside, and those along the axes reach every side
          for( uint32 i = 0; i < 20; ++i ) {
            const vec3 p = support( s, gjk_test::random_point( rng, 1 ) );
            outside += in_box( p, b, 1e-12 ) ? 0 : 1;
          }
          const vec3 axis[3] = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
          for( uint32 k = 0; k < 3; ++k ) {
            const fp64 top    = dot( support( s, axis[k] ), axis[k] );
            const fp64 bottom = dot( support( s, -axis[k] ), axis[k] );
            loose += std::fabs( top - b.upper.a[k] ) > 1e-12 ? 1 : 0;
            loose += std::fabs( bottom - b.lower.a[k] ) > 1e-12 ? 1 : 0;
          }
          // and bound_of holds it from the core's origin
          const fp64 reach = len( support( s, gjk_test::random_point( rng, 1 ) ) - s.position );
          outside += reach > bound_of( s.core ) ? 1 : 0;
        }
        arena.reset();
        scratch.reset();
      }
      CHECK( outside == 0 );
      CHECK( loose == 0 );
    }

    TEST_CASE( "axis_box_operations" ) {
      const axis_box a = { { 0, 0, 0 }, { 1, 2, 3 } };
      const axis_box b = { { 1, -1, 2 }, { 4, 1, 2.5 } };

      const axis_box g = grown( a, 0.5 );
      CHECK( g.lower.a[1] == -0.5 );
      CHECK( g.upper.a[2] == 3.5 );

      const axis_box s = swept( a, vec3( 2, -3, 0 ) );
      const axis_box e = { { 0, -3, 0 }, { 3, 2, 3 } };
      CHECK( std::memcmp( &s, &e, sizeof( e ) ) == 0 );

      const axis_box j = joined( a, b );
      const axis_box f = { { 0, -1, 0 }, { 4, 2, 3 } };
      CHECK( std::memcmp( &j, &f, sizeof( f ) ) == 0 );

      CHECK( boxes_meet( a, b ) ); // they share a side
      axis_box away = b;
      shift_box( away, vec3( 1e-9, 0, 0 ) );
      CHECK( !boxes_meet( a, away ) );

      CHECK( in_box( vec3( 1, 2, 3 ), a, 0 ) );
      CHECK( !in_box( vec3( 1.25, 2, 3 ), a, 0.125 ) );
      CHECK( in_box( vec3( 1.25, 2, 3 ), a, 0.25 ) );
    }

    TEST_CASE( "axis_box_rounded_out" ) {
      xor_shift::Rng32 rng( 5 );
      uint32           wrong = 0;
      for( uint32 i = 0; i < 1000; ++i ) {
        const vec3      p = gjk_test::random_point( rng, 1000 );
        const axis_box  b = { { p.x, p.y, p.z }, { p.x + 0.1, p.y + 1, p.z } };
        const axis_boxf r = rounded_out( b );
        wrong += holds( r, b ) ? 0 : 1;
        for( uint32 k = 0; k < 3; ++k ) { // and by little
          wrong += b.lower.a[k] - fp64( r.lower.a[k] ) > 3e-4 ? 1 : 0;
          wrong += fp64( r.upper.a[k] ) - b.upper.a[k] > 3e-4 ? 1 : 0;
        }
        // an empty box adds nothing
        const axis_boxf j = joined( empty_box(), r );
        wrong += std::memcmp( &j, &r, sizeof( r ) ) != 0 ? 1 : 0;
      }
      CHECK( wrong == 0 );
      CHECK( area_of( empty_box() ) == 0 );
      CHECK( area_of( axis_boxf{ { 0, 0, 0 }, { 1, 2, 3 } } ) == 11 );

      const fp64      nan = std::nan( "" );
      const axis_box  bad = { { 0, nan, 0 }, { 1, 1, 1 } };
      const axis_boxf all = { { -1e18f, -1e18f, -1e18f }, { 1e18f, 1e18f, 1e18f } };
      CHECK( !holds( all, bad ) );
      CHECK( !boxes_meet( bad, axis_box{ { 0, 0, 0 }, { 1, 1, 1 } } ) );
    }

    TEST_CASE( "nearest_surface_of_shapes" ) {
      const quat          half_turn = quat( 0, 1, 0, 0 );
      const shape         box       = make_box( vec3( 1, 0, 0 ), half_turn, vec3( 1, 2, 3 ), 0.5 );
      const surface_point side      = nearest_surface( vec3( 5, 1, 0 ), box );
      CHECK( side.distance == Approx( 2.5 ) );
      CHECK( len( side.at - vec3( 2.5, 1, 0 ) ) < 1e-12 );

      const surface_point in = nearest_surface( vec3( 1, 0, 0 ), box );
      CHECK( in.distance == 0 );
      CHECK( len( in.at - vec3( 1, 0, 0 ) ) == 0 );

      const surface_point ball =
        nearest_surface( vec3( 0, 4, 0 ), make_sphere( vec3( 0, 1, 0 ), 1 ) );
      CHECK( ball.distance == Approx( 2 ) );
      CHECK( len( ball.at - vec3( 0, 2, 0 ) ) < 1e-12 );
    }
  } // namespace axis_box_test
} // namespace styx
