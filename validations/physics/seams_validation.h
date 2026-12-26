#pragma once

// Bodies sliding over ground in pieces, at full size (test/physics/seams_test.h).
namespace styx {
  namespace physics_validation {
    TEST_CASE(
      "validation: physics, seams in the ground", "[validation][physics][physics-seams]"
    ) {
      using namespace physics_test;
      const fp64 speeds[] = { 0.5, 1, 2, 4, 8 };
      // tops 1 mm off are real bumps: a ball hops there at 8 m/s
      const fp64 lost[5] = { 0.01, 0.01, 0.05, 0.02, 0.01 },
                 lift[5] = { 0.006, 0.006, 0.09, 0.01, 0.006 };
      for( uint32 g = seam_ground_row; g <= seam_ground_hulls; ++g ) {
        for( uint32 k = seam_slider_box; k <= seam_slider_hull; ++k ) {
          for( uint32 avbd = 0; avbd < 2; ++avbd ) {
            for( uint32 v = 0; v < 5; ++v ) {
              const seam_slide r =
                slide_over( seam_ground( g ), seam_slider( k ), speeds[v], 30, avbd == 1, true );
              CAPTURE( g, k, avbd, speeds[v], r.lost, r.lift );
              CHECK( r.lost < lost[g] );
              CHECK( r.lift < lift[g] );
            }
          }
        }
      }
    }
  } // namespace physics_validation
} // namespace styx
