#pragma once

// The collision tests' checks at their full sizes (test/geometric: contact_test.h, gjk_test.h,
// mpr_test.h, manifold_test.h).
namespace styx {
  namespace collision_validation {
    TEST_CASE(
      "validation: collision, against the SAT", "[validation][collision][collision-sat]"
    ) {
      contact_test::sat_pairs( 600 );
    }
    TEST_CASE(
      "validation: collision, gjk_epa_contact pairs", "[validation][collision][collision-epa-pairs]"
    ) {
      contact_test::epa_every_pair( 16 );
    }
    TEST_CASE(
      "validation: collision, contact pairs", "[validation][collision][collision-contact-pairs]"
    ) {
      contact_test::contact_every_pair( 24 );
    }
    TEST_CASE(
      "validation: collision, resting pairs", "[validation][collision][collision-resting]"
    ) {
      contact_test::resting_pairs( 6 );
    }
    TEST_CASE(
      "validation: collision, GJK against brute force",
      "[validation][collision][collision-gjk-brute]"
    ) {
      gjk_test::hulls_brute( 400 );
    }
    TEST_CASE(
      "validation: collision, GJK pairs", "[validation][collision][collision-gjk-pairs]"
    ) {
      gjk_test::gjk_every_pair( 40 );
    }
    TEST_CASE(
      "validation: collision, seeded GJK", "[validation][collision][collision-gjk-seeded]"
    ) {
      gjk_test::gjk_seeded_pairs( 20 );
    }
    TEST_CASE(
      "validation: collision, MPR pairs", "[validation][collision][collision-mpr-pairs]"
    ) {
      mpr_test::mpr_every_pair( 20 );
    }
    TEST_CASE(
      "validation: collision, manifold pairs", "[validation][collision][collision-manifold-pairs]"
    ) {
      manifold_test::manifold_every_pair( 24 );
    }
    TEST_CASE(
      "validation: collision, cap manifold pairs",
      "[validation][collision][collision-cap-manifold-pairs]"
    ) {
      manifold_test::cap_manifold_every_pair( 24 );
    }
  } // namespace collision_validation
} // namespace styx
