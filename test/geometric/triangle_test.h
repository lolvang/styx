#pragma once

namespace styx {
  namespace triangle_test {
    TEST_CASE( "barycentric" ) {
      using geometric::barycentric;
      const vec3 a( 0, 0, 1 ), b( 2, 0, 1 ), c( 0, 2, 1 );
      CHECK( close( barycentric( vec3( 0.5, 1, 1 ), a, b, c ), vec3( 0.25, 0.25, 0.5 ) ) );
      CHECK( close( barycentric( b, a, b, c ), vec3( 0, 1, 0 ) ) );
      // outside, and off the plane, where the weights don't add up to 1
      CHECK( close( barycentric( vec3( -1, 0, 1 ), a, b, c ), vec3( 1.5, -0.5, 0 ) ) );
      CHECK( close( barycentric( vec3( 0, 0, 3 ), a, b, c ), vec3( 3, 0, 0 ) ) );
    }

    TEST_CASE( "line_triangle_test" ) {
      using geometric::line_triangle_res;
      using geometric::line_triangle_test;
      vec3 a( 0, 0, 0 ), b( 1, 0, 0 ), c( 0, 1, 0 ); // triangle in the z = 0 plane

      // straight down through ( 0.25, 0.25 ): hits, at weights 0.5 a + 0.25 b + 0.25 c
      line_triangle_res hit =
        line_triangle_test( vec3( 0.25, 0.25, 1 ), vec3( 0, 0, -1 ), a, b, c );
      CHECK( hit.hit );
      CHECK( close( hit.point, vec3( 0.25, 0.25, 0 ) ) );
      CHECK( close( hit.barycentric, vec3( 0.5, 0.25, 0.25 ) ) );

      // outside the triangle
      line_triangle_res miss = line_triangle_test( vec3( 2, 2, 1 ), vec3( 0, 0, -1 ), a, b, c );
      CHECK( !miss.hit );
      CHECK( miss.point == vec3( 0, 0, 0 ) );

      // parallel to the triangle's plane
      line_triangle_res parallel =
        line_triangle_test( vec3( 0.25, 0.25, 1 ), vec3( 1, 0, 0 ), a, b, c );
      CHECK( !parallel.hit );
    }

    // A line straight through the middle of a triangle hits it whatever the triangle's size.
    // What counts as parallel goes by its size, and a line along its plane still misses.
    TEST_CASE( "line_triangle_test: a tiny triangle" ) {
      using geometric::line_triangle_res;
      using geometric::line_triangle_test;
      const fp64 sizes[4] = { 1, 1e-3, 1e-6, 1e-8 };
      for( int i = 0; i < 4; ++i ) {
        INFO( "size " << sizes[i] );
        const fp64              s = sizes[i];
        const vec3              a( 0, 0, 0 ), b( s, 0, 0 ), c( 0, s, 0 );
        const line_triangle_res hit =
          line_triangle_test( vec3( 0.25 * s, 0.25 * s, 1 ), vec3( 0, 0, -1 ), a, b, c );
        CHECK( hit.hit );
        CHECK( len( hit.point - vec3( 0.25 * s, 0.25 * s, 0 ) ) < 1e-15 ); // it is 1 from the line's point
        CHECK( len( hit.barycentric - vec3( 0.5, 0.25, 0.25 ) ) < 1e-9 );
        const line_triangle_res along =
          line_triangle_test( vec3( 0.25 * s, 0.25 * s, 1 ), vec3( 0.6, 0.8, 0 ), a, b, c );
        CHECK( !along.hit );
      }
    }
  } // namespace triangle_test
} // namespace styx
