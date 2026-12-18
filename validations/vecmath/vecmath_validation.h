#pragma once

// The vecmath reference tests' checks on 20,000 inputs (test/vecmath: mat_reference_test.h,
// vec_reference_test.h).
namespace styx {
  namespace vecmath_validation {
    TEST_CASE( "validation: vecmath, matrices", "[validation][vecmath][vecmath-mat]" ) {
      mat_reference_test::mat_match( 20000 );
      mat_reference_test::matf_match( 20000 );
    }
    TEST_CASE(
      "validation: vecmath, vectors and quaternions", "[validation][vecmath][vecmath-vec]"
    ) {
      vec_reference_test::vec_match( 20000 );
      vec_reference_test::vecf_match( 20000 );
    }
  } // namespace vecmath_validation
} // namespace styx
