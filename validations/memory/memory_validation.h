#pragma once

// The memory tests' checks with every size up to 300 bytes (test/memory: copy_test.h,
// equal_test.h, compare_test.h).
namespace styx {
  namespace memory_validation {
    TEST_CASE( "validation: memory, copy", "[validation][memory][mem-copy]" ) {
      copy_test::copy_run_time_sizes( 300 );
    }
    TEST_CASE( "validation: memory, copy_stream", "[validation][memory][mem-copy-stream]" ) {
      copy_test::copy_stream( 300 );
    }
    TEST_CASE( "validation: memory, equal", "[validation][memory][mem-equal]" ) {
      equal_test::equal_run_time_sizes( 300 );
    }
    TEST_CASE( "validation: memory, compare", "[validation][memory][mem-compare]" ) {
      compare_test::compare_run_time_sizes( 300 );
    }
  } // namespace memory_validation
} // namespace styx
