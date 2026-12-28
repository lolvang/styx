#pragma once

// The thread pool's random work (test/threads/pool_test.h) for many rounds, with as many threads as
// there may be and with more than there are CPUs.
namespace styx {
  namespace pool_validation {
    TEST_CASE( "validation: threads, pool", "[validation][threads][threads-pool]" ) {
      const uint32 cpus = os::cpu_count();
      for( uint32 threads : { 1u, 2u, 3u, 4u, 8u, cpus, cpus + 5 } ) {
        for( fp64 spin : { 0.0, 2e-6, 5e-5 } ) {
          CHECK( pool_test::count_faults( threads < 64 ? threads : 64, spin, 2000, 1 ) == 0 );
        }
      }
    }
    TEST_CASE( "validation: threads, falling asleep", "[validation][threads][threads-asleep]" ) {
      CHECK( pool_test::count_forgotten( 1000000 ) == 0 );
    }
  } // namespace pool_validation
} // namespace styx
