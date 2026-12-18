#pragma once
#include <cstddef>
#include <utility>

namespace styx {
  namespace copy_test {
    // Bytes around the destination that the copy must leave alone.
    constexpr std::size_t guard = 64;

    // mem::copy<Size, Width, Align> copies exactly Size bytes from src to dst at the given offset
    // from a 64-byte boundary, and writes nothing before or after them.
    template <std::size_t Size, std::size_t Width, std::size_t Align>
    bool copies_exactly( std::size_t offset ) {
      alignas( 64 ) unsigned char src[Size + 128];
      alignas( 64 ) unsigned char dst[Size + 128 + 2 * guard];
      for( std::size_t i = 0; i < sizeof( src ); ++i ) {
        src[i] = static_cast<unsigned char>( i * 37 + Size + 1 );
      }
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        dst[i] = 0xA5;
      }
      unsigned char *d = dst + guard + offset;
      mem::copy<Size, Width, Align>( d, src + offset );
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        bool          inside = &dst[i] >= d && &dst[i] < d + Size;
        unsigned char want   = inside ? src[offset + ( &dst[i] - d )] : 0xA5;
        if( dst[i] != want ) {
          return false;
        }
      }
      return true;
    }

    // Sizes 0 to 72 and the edges of 96, 128 and 192 (every piece count and tail up to 64-byte
    // pieces, and several whole pieces): all sizes up to 200 would be too many sections for MSVC.
    // clang-format off
    using sizes = std::index_sequence<
      0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26,
      27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48, 49, 50,
      51, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69, 70, 71, 72, 95, 96,
      97, 127, 128, 129, 191, 192, 200>;
    // clang-format on

    // Every size in Sizes at width Width, unaligned (offsets 0 to 63) and aligned to 64.
    template <std::size_t Width, std::size_t... Sizes>
    int failures( std::index_sequence<Sizes...> ) {
      int n = 0;
      for( std::size_t offset = 0; offset < 64; ++offset ) {
        n += ( ( copies_exactly<Sizes, Width, 1>( offset ) ? 0 : 1 ) + ... + 0 );
      }
      n += ( ( copies_exactly<Sizes, Width, 64>( 0 ) ? 0 : 1 ) + ... + 0 );
      return n;
    }

    TEST_CASE( "mem_copy_every_size_and_width" ) {
      CHECK( failures<1>( sizes() ) == 0 );
      CHECK( failures<2>( sizes() ) == 0 );
      CHECK( failures<4>( sizes() ) == 0 );
      CHECK( failures<8>( sizes() ) == 0 );
      CHECK( failures<16>( sizes() ) == 0 );
      CHECK( failures<32>( sizes() ) == 0 );
      CHECK( failures<64>( sizes() ) == 0 );
      CHECK( failures<128>( sizes() ) == 0 ); // wider than any level: clamped
      CHECK( failures<mem::copy_max_width>( sizes() ) == 0 );
    }

    // The run-time copy: n bytes at the offsets of dst and src from a 64-byte boundary, nothing
    // written before or after them. A dst_offset of ahead_of_src + k puts dst k bytes ahead of src
    // modulo 4 KiB instead (the large path's 4K-aliasing case, which aligns to src).
    constexpr std::size_t ahead_of_src = 1u << 20;

    template <std::size_t Width, std::size_t Align, bool Stream = false>
    bool copies_n_exactly( std::size_t n, std::size_t dst_offset, std::size_t src_offset ) {
      alignas( 64 ) static unsigned char src[8192 + 128];
      alignas( 64 ) static unsigned char dst[8192 + 4096 + 128 + 2 * guard];
      for( std::size_t i = 0; i < sizeof( src ); ++i ) {
        src[i] = static_cast<unsigned char>( i * 37 + n + 1 );
      }
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        dst[i] = 0xA5;
      }
      const unsigned char *s = src + src_offset;
      if( dst_offset >= ahead_of_src ) {
        std::size_t base = reinterpret_cast<std::size_t>( dst + guard );
        std::size_t want = reinterpret_cast<std::size_t>( s ) + ( dst_offset - ahead_of_src );
        dst_offset       = ( want - base ) & 4095;
      }
      unsigned char *d = dst + guard + dst_offset;
      if constexpr( Stream ) {
        mem::copy_stream( d, s, n );
      } else {
        mem::copy<Width, Align>( d, s, n );
      }
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        bool          inside = &dst[i] >= d && &dst[i] < d + n;
        unsigned char want   = inside ? s[&dst[i] - d] : 0xA5;
        if( dst[i] != want ) {
          return false;
        }
      }
      return true;
    }

    template <std::size_t Width> int failures_n( std::size_t dense ) {
      int n = 0;
      // Every size up to `dense` bytes at a few offsets, every 7th up to 300, then larger ones.
      const std::size_t offsets[][2] = { { 0, 0 }, { 1, 0 }, { 0, 5 }, { 16, 48 }, { 63, 33 } };
      for( std::size_t size = 0; size <= 300; size += size < dense ? 1 : 7 ) {
        for( auto &o : offsets ) {
          n += copies_n_exactly<Width, 1>( size, o[0], o[1] ) ? 0 : 1;
        }
        n += copies_n_exactly<Width, 64>( size, 0, 0 ) ? 0 : 1;
      }
      // Sizes of the large path (from copy_large_min, up to 300 above) with every head and tail.
      const std::size_t big[] = { 511, 512, 513, 1000, 1023, 4095, 4096, 8191 };
      for( std::size_t size : big ) {
        for( auto &o : offsets ) {
          n += copies_n_exactly<Width, 1>( size, o[0], o[1] ) ? 0 : 1;
        }
        // dst 1 to 64 bytes ahead of src modulo 4 KiB (64 is outside the aliasing case).
        for( std::size_t ahead : { 1, 7, 32, 33, 63, 64 } ) {
          for( std::size_t src_offset : { 0, 5, 32 } ) {
            n += copies_n_exactly<Width, 1>( size, ahead_of_src + ahead, src_offset ) ? 0 : 1;
          }
        }
      }
      return n;
    }

    inline void copy_run_time_sizes( std::size_t dense ) {
      CHECK( failures_n<1>( dense ) == 0 );
      CHECK( failures_n<2>( dense ) == 0 );
      CHECK( failures_n<4>( dense ) == 0 );
      CHECK( failures_n<8>( dense ) == 0 );
      CHECK( failures_n<16>( dense ) == 0 );
      CHECK( failures_n<32>( dense ) == 0 );
      CHECK( failures_n<64>( dense ) == 0 );
      CHECK( failures_n<mem::copy_max_width>( dense ) == 0 );
    }

    TEST_CASE( "mem_copy_run_time_size" ) { copy_run_time_sizes( 80 ); }

    // The run-time copy with a length the compiler knows (copy's inline path on clang and gcc).
    template <std::size_t N, std::size_t Width> bool copies_constant_n( std::size_t offset ) {
      alignas( 64 ) unsigned char src[N + 128];
      alignas( 64 ) unsigned char dst[N + 128 + 2 * guard];
      for( std::size_t i = 0; i < sizeof( src ); ++i ) {
        src[i] = static_cast<unsigned char>( i * 37 + N + 1 );
      }
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        dst[i] = 0xA5;
      }
      unsigned char *d = dst + guard + offset;
      mem::copy<Width, 1>( d, src + offset, N );
      for( std::size_t i = 0; i < sizeof( dst ); ++i ) {
        bool          inside = &dst[i] >= d && &dst[i] < d + N;
        unsigned char want   = inside ? src[offset + ( &dst[i] - d )] : 0xA5;
        if( dst[i] != want ) {
          return false;
        }
      }
      return true;
    }

    template <std::size_t Width, std::size_t... Sizes>
    int constant_failures( std::index_sequence<Sizes...> ) {
      int n = 0;
      for( std::size_t offset : { 0, 1, 13, 63 } ) {
        n += ( ( copies_constant_n<Sizes, Width>( offset ) ? 0 : 1 ) + ... + 0 );
      }
      return n;
    }

    TEST_CASE( "mem_copy_constant_size" ) {
      using more = std::index_sequence<255, 256, 300, 511, 512, 513>;
      CHECK( constant_failures<1>( sizes() ) == 0 );
      CHECK( constant_failures<16>( sizes() ) == 0 );
      CHECK( constant_failures<mem::copy_max_width>( sizes() ) == 0 );
      CHECK( constant_failures<mem::copy_max_width>( more() ) == 0 );
    }

    inline void copy_stream( std::size_t dense ) {
      const std::size_t offsets[][2] = { { 0, 0 }, { 1, 0 }, { 0, 5 }, { 16, 48 }, { 63, 33 } };
      int               n            = 0;
      for( std::size_t size = 0; size <= 8191; size +=
                                               ( size < dense ? 1 :
                                                 size < 300   ? 7 :
                                                                97 ) ) {
        for( auto &o : offsets ) {
          n += copies_n_exactly<mem::copy_max_width, 1, true>( size, o[0], o[1] ) ? 0 : 1;
        }
      }
      CHECK( n == 0 );
    }

    TEST_CASE( "mem_copy_stream" ) { copy_stream( 80 ); }

    TEST_CASE( "mem_copy_max_width_per_level" ) {
#if defined( VECMATH_HAS_AVX512 )
      CHECK( mem::copy_max_width == 64 );
#elif defined( VECMATH_HAS_AVX )
      CHECK( mem::copy_max_width == 32 );
#elif defined( VECMATH_HAS_SSE2 )
      CHECK( mem::copy_max_width == 16 );
#else
      CHECK( mem::copy_max_width == 8 );
#endif
    }
  } // namespace copy_test
} // namespace styx
