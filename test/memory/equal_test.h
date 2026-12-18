#pragma once
#include <cstddef>

namespace styx {
  namespace equal_test {
    // mem::equal<Width> at every size up to 300, then every 97th to 5000, at offsets of a and b
    // from a 64-byte boundary: true for the same bytes, false with one bit changed at each
    // position (every position up to 300 bytes, above that the first and last 64). The count of
    // wrong answers.
    template <std::size_t Width> int failures_n( std::size_t dense ) {
      alignas( 64 ) static unsigned char a[5000 + 128];
      alignas( 64 ) static unsigned char b[5000 + 128];
      const std::size_t                  offsets[][2] = { { 0, 0 }, { 1, 0 }, { 0, 5 }, { 13, 7 } };
      int                                failures     = 0;
      for( std::size_t size = 0; size <= 5000; size +=
                                               ( size < dense ? 1 :
                                                 size < 300   ? 7 :
                                                                97 ) ) {
        for( auto &o : offsets ) {
          unsigned char *pa = a + o[0];
          unsigned char *pb = b + o[1];
          for( std::size_t i = 0; i < size; ++i ) {
            pa[i] = pb[i] = static_cast<unsigned char>( i * 37 + size );
          }
          failures += mem::equal<Width>( pa, pb, size ) ? 0 : 1;
          for( std::size_t p = 0; p < size; ++p ) {
            if( size > 300 && p == 64 ) {
              p = size - 64;
            }
            pb[p] ^= static_cast<unsigned char>( 1u << ( p % 8 ) );
            failures += mem::equal<Width>( pa, pb, size ) ? 1 : 0;
            pb[p] ^= static_cast<unsigned char>( 1u << ( p % 8 ) );
          }
        }
      }
      return failures;
    }

    inline void equal_run_time_sizes( std::size_t dense ) {
      CHECK( failures_n<4>( dense ) == 0 );
      CHECK( failures_n<8>( dense ) == 0 );
      CHECK( failures_n<16>( dense ) == 0 );
      CHECK( failures_n<32>( dense ) == 0 );
      CHECK( failures_n<64>( dense ) == 0 );
    }

    TEST_CASE( "mem_equal_run_time_size" ) { equal_run_time_sizes( 80 ); }

    TEST_CASE( "mem_equal_max_width_per_level" ) {
#if defined( VECMATH_HAS_AVX512 )
      CHECK( mem::equal_max_width == 64 );
#elif defined( VECMATH_HAS_AVX2 )
      CHECK( mem::equal_max_width == 32 );
#elif defined( VECMATH_HAS_SSE2 )
      CHECK( mem::equal_max_width == 16 );
#else
      CHECK( mem::equal_max_width == 8 );
#endif
    }
  } // namespace equal_test
} // namespace styx
