#pragma once

// The solvers taking turns at full size (test/physics/turns_test.h).
namespace styx {
  namespace physics_validation {
    TEST_CASE(
      "validation: physics, solvers taking turns", "[validation][physics][physics-turns]"
    ) {
      for( uint32 lanes = 4; lanes <= 8; lanes += 4 ) {
        const physics_test::turns_result r =
          physics_test::take_turns( 12, 10, 10, 3600, 60, lanes );
        CAPTURE( lanes, r.drift, r.lowest, r.gap );
        CHECK( r.drift < 0.06 );
        CHECK( r.lowest > 0.999 );
        CHECK( r.gap < 0.005 );
      }
    }
  } // namespace physics_validation
} // namespace styx
