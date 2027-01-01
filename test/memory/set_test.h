#pragma once
#include <cstddef>
#include <utility>

namespace styx {
  namespace set_test {
    constexpr usize guard = 64, most = 5000;

    // Whether the n bytes at d, and none else of all, have the value; then puts 0xA5 back.
    inline bool only_those(
      unsigned char *all, usize size, unsigned char *d, usize n, uint8 value
    ) {
      bool right = true;
      for( usize i = 0; i < size; ++i ) {
        const bool inside = &all[i] >= d && &all[i] < d + n;
        right             = right && all[i] == ( inside ? value : 0xA5 );
        all[i]            = 0xA5;
      }
      return right;
    }

    template <usize Size> int wrong_at_compile_time() {
      alignas( 64 ) unsigned char all[Size + 64 + 2 * guard];
      only_those( all, sizeof( all ), all, 0, 0 );
      int wrong = 0;
      for( usize offset : { 0, 1, 13, 63 } ) {
        unsigned char *d = all + guard + offset;
        mem::set<Size>( d, 0x80 );
        wrong += only_those( all, sizeof( all ), d, Size, 0x80 ) ? 0 : 1;
        mem::set( d, 0, Size ); // a length that clang and gcc know
        wrong += only_those( all, sizeof( all ), d, Size, 0 ) ? 0 : 1;
      }
      return wrong;
    }
    template <usize... Sizes> int wrong_sizes( std::index_sequence<Sizes...> ) {
      return ( wrong_at_compile_time<Sizes + 1>() + ... + 0 );
    }

    // Sets exactly the bytes asked for, wherever they start.
    TEST_CASE( "mem_set_size_known" ) {
      CHECK( wrong_sizes( std::make_index_sequence<72>() ) == 0 );
      CHECK(
        wrong_sizes( std::index_sequence<94, 95, 126, 127, 128, 191, 254, 255, 256, 999>() ) == 0
      );
    }

    TEST_CASE( "mem_set_run_time_size_and_stream" ) {
      alignas( 64 ) static unsigned char all[most + 64 + 2 * guard];
      only_those( all, sizeof( all ), all, 0, 0 );
      int wrong = 0;
      for( usize n = 0; n <= most; n += n < 80 ? 1 : n < 600 ? 7 : 733 ) {
        for( usize offset : { 0, 1, 5, 16, 31, 32, 63 } ) {
          for( uint8 value : { uint8( 0 ), uint8( 0xFE ) } ) {
            unsigned char *d = all + guard + offset;
            mem::set( d, value, n );
            wrong += only_those( all, sizeof( all ), d, n, value ) ? 0 : 1;
            mem::set_stream( d, value, n );
            wrong += only_those( all, sizeof( all ), d, n, value ) ? 0 : 1;
          }
        }
      }
      CHECK( wrong == 0 );
    }
  } // namespace set_test
} // namespace styx
