#pragma once

// The tests of worlds that change under way, at full size (test/physics/avbd_test.h,
// borders_test.h, broad_phase_test.h, grid_test.h, step_test.h, storing_test.h and threads_test.h).
namespace styx {
  namespace physics_validation {
    TEST_CASE( "validation: physics, borders", "[validation][physics][physics-borders]" ) {
      physics_test::heap_on_a_border( 4, 600 );
    }

    TEST_CASE( "validation: physics, the grid", "[validation][physics][physics-grid]" ) {
      for( uint32 k = 0; k < 4; ++k ) {
        physics_test::focus_wanders( k, 5, 700 );
      }
      for( uint32 k = 0; k < 2; ++k ) {
        physics_test::balls_roll_about( k, 5, 60, 400 );
      }
    }

    TEST_CASE( "validation: physics, the origin", "[validation][physics][physics-origin]" ) {
      for( uint32 k = 0; k < 4; ++k ) {
        physics_test::origin_moves( k, 48, k < 2 ? 40 : 300 );
      }
    }

    TEST_CASE( "validation: physics, removing bodies", "[validation][physics][physics-remove]" ) {
      physics_test::removed_as_one_by_one( 12, 30 );
    }

    TEST_CASE( "validation: physics, resting contacts", "[validation][physics][physics-resting]" ) {
      physics_test::resting_contacts_hold( 400 );
    }

    TEST_CASE( "validation: physics, storing", "[validation][physics][physics-storing]" ) {
      uint32 asleep = 0, moving = 0;
      for( uint32 k = 0; k < 6; ++k ) {
        const physics_test::round_trip_seen seen = physics_test::round_trip( k, 48, 60 );
        asleep += seen.asleep;
        moving += seen.moving;
      }
      CHECK( asleep > 40 );
      CHECK( moving > 60 );
      physics_test::pile_in_parts( 48, 550 );
    }

    TEST_CASE( "validation: physics, the trees", "[validation][physics][physics-trees]" ) {
      physics_test::random_changes_leave_trees_right( 100 );
      physics_test::trees_change_no_step( 60 );
    }

    TEST_CASE( "validation: physics, a wall that is hit", "[validation][physics][physics-wall]" ) {
      physics_test::wall_keeps_momentum( 4 );
    }

    TEST_CASE( "validation: physics, threads", "[validation][physics][physics-threads]" ) {
      for( physics::solver_kind solver : { physics::solver_soft, physics::solver_avbd } ) {
        for( uint32 lanes : { 4, 8 } ) {
          CAPTURE( solver, lanes );
          CHECK( physics_test::differs_when_shared( solver, lanes, 200 ) == 0 );
        }
      }
    }
  } // namespace physics_validation
} // namespace styx
