#pragma once

// The hull tests' checks at their full sizes (test/geometric/hull_test.h).
namespace styx {
  namespace hull_validation {
    TEST_CASE( "validation: hull, sphere and rings", "[validation][hull][hull-sphere-rings]" ) {
      hull_test::sphere_and_rings( 1000, 40 );
    }
    TEST_CASE( "validation: hull, interior hints", "[validation][hull][hull-interior-hint]" ) {
      hull_test::interior_hints( 2000, 0 );
    }
    TEST_CASE( "validation: hull, random clouds", "[validation][hull][hull-random-clouds]" ) {
      hull_test::random_clouds( 6 );
    }
    TEST_CASE( "validation: hull, measured error", "[validation][hull][hull-error]" ) {
      hull_test::measured_error( 2000 );
    }
    TEST_CASE( "validation: hull, covering budgets", "[validation][hull][hull-cover]" ) {
      hull_test::covering_budgets( 2000 );
    }
    TEST_CASE( "validation: hull, gift wrapping", "[validation][hull][hull-gift-wrap]" ) {
      hull_test::gift_wrap_matches( 3000 );
    }
    TEST_CASE( "validation: hull, grid hull", "[validation][hull][hull-grid]" ) {
      hull_test::grid_hull_matches( 3000 );
    }
    TEST_CASE( "validation: hull, support sampling", "[validation][hull][hull-sample]" ) {
      hull_test::support_sampling( 3000 );
    }
    TEST_CASE( "validation: hull, coplanar list", "[validation][hull][hull-coplanar]" ) {
      hull_test::coplanar_list( 4000 );
    }
  } // namespace hull_validation
} // namespace styx
