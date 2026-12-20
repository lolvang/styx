#pragma once

// The shape tests' checks at their full sizes (test/geometric/shape_test.h).
namespace styx {
  namespace shape_validation {
    TEST_CASE( "validation: shape, sampled volumes", "[validation][shape][shape-volume]" ) {
      // 14 shapes at 3 radii and 3 sizes, less the 5 flat cores without a radius per size
      CHECK( shape_test::sampled_volumes( 100000, 3 ) == 3 * ( 3 * 14 - 5 ) );
    }
  } // namespace shape_validation
} // namespace styx
