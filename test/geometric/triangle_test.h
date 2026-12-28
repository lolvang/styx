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
  } // namespace triangle_test
} // namespace styx
