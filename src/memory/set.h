#pragma once
#include <cstddef>

#include "../helpers/compiler.inl"
#include "../types/types.h"
#include "../vecmath/level.h"
#include "copy.h"

// styx::mem::set: every byte of a stretch of memory set to one value, without the standard library.
//
//   mem::set<Size>( dst, value )       Size bytes, known at compile time
//   mem::set( dst, value, n )          n bytes, known at run time
//   mem::set_stream( dst, value, n )   n bytes with non-temporal stores
//
// The first two write registers as wide as the level has (copy_max_width, copy.h). The first lays
// them out from the start as mem::copy<Size> does, without a branch, or calls the second from 256
// bytes.
//
// The second is built as the run-time mem::copy is. Below 256 bytes one branch per factor of 4 in n
// picks blocks of 4, 16 or 64 bytes, and four blocks, overlapping where they meet, cover any n of
// that class; at v4 everything below 64 bytes is one masked store. From 256 bytes it is one
// unaligned register at the start, then registers from the next boundary, four per loop, and one
// ending at the end. Both paths are calls, as memset is, except for a length below 256 that clang
// and gcc know when compiling.
//
// Against the C runtimes' memset (explorations/mem_set), for lengths below 256 that vary from call
// to call it is as fast to 4 times faster than clang's and 1.5 to 7 times faster than MSVC's, and
// for one that repeats about the same. memset is up to twice as fast at v2 with clang, where its
// registers are wider, and with MSVC beyond the last-level cache, which it then bypasses.
//
// set_stream is the large path with non-temporal stores, which bypass the cache: a plain store
// first reads the line it writes to from memory. It is for more bytes than the last-level cache
// holds (100 MiB with 32 MiB of it: twice as fast as plain stores) that aren't read soon; anything
// that fits is slower with it. Which sizes those are depends on the machine, so set never picks it
// itself.
namespace styx {
  namespace mem {
    namespace set_detail {
      // W bytes at d set to the value. The compilers spread the value over a register once.
      template <usize W> STYX_FORCE_INLINE void piece( unsigned char *d, unsigned char value ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          _mm512_storeu_si512( d, _mm512_set1_epi8( char( value ) ) );
          return;
        }
#endif
#if defined( VECMATH_HAS_AVX )
        if constexpr( W == 32 ) {
          _mm256_storeu_si256(
            reinterpret_cast<__m256i *>( d ), _mm256_set1_epi8( char( value ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_SSE2 )
        if constexpr( W == 16 ) {
          _mm_storeu_si128( reinterpret_cast<__m128i *>( d ), _mm_set1_epi8( char( value ) ) );
          return;
        }
#endif
#if defined( VECMATH_HAS_NEON )
        if constexpr( W == 16 ) {
          vst1q_u8( d, vdupq_n_u8( value ) );
          return;
        }
#endif
        if constexpr( W <= 8 ) {
          const uint64 word = value * uint64( 0x0101010101010101 );
          copy<W>( d, &word ); // the same whichever end the lowest byte is at
        }
      }

      // piece with a non-temporal store; d aligned to W.
      template <usize W>
      STYX_FORCE_INLINE void stream_piece( unsigned char *d, unsigned char value ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          _mm512_stream_si512(
            reinterpret_cast<__m512i *>( d ), _mm512_set1_epi8( char( value ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_AVX )
        if constexpr( W == 32 ) {
          _mm256_stream_si256(
            reinterpret_cast<__m256i *>( d ), _mm256_set1_epi8( char( value ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_SSE2 )
        if constexpr( W == 16 ) {
          _mm_stream_si128( reinterpret_cast<__m128i *>( d ), _mm_set1_epi8( char( value ) ) );
          return;
        }
#endif
#if defined( VECMATH_HAS_NEON ) && defined( __clang__ )
        if constexpr( W == 16 ) {
          __builtin_nontemporal_store( vdupq_n_u8( value ), reinterpret_cast<uint8x16_t *>( d ) );
          return;
        }
#endif
        piece<W>( d, value );
      }
      template <usize W, bool Stream>
      STYX_FORCE_INLINE void body_piece( unsigned char *d, unsigned char value ) {
        if constexpr( Stream ) {
          stream_piece<W>( d, value );
        } else {
          piece<W>( d, value );
        }
      }

      // Size bytes in pieces of W, then the rest with W / 2, W / 4, ...
      template <usize Size, usize W>
      STYX_FORCE_INLINE void pieces( unsigned char *d, unsigned char value ) {
        if constexpr( Size >= W ) {
          piece<W>( d, value );
          pieces<Size - W, W>( d + W, value );
        } else if constexpr( Size > 0 ) {
          pieces<Size, W / 2>( d, value );
        }
      }

      // n bytes, V <= n < 4 V, in four blocks of V and no branch, as copy_detail::quad.
      template <usize V>
      STYX_FORCE_INLINE void quad( unsigned char *d, unsigned char value, usize n ) {
        constexpr usize w    = V < copy_max_width ? V : copy_max_width;
        const usize     b    = ( n & ( 2 * V ) ) / 2;
        const usize     last = n - V;
        pieces<V, w>( d, value );
        pieces<V, w>( d + b, value );
        pieces<V, w>( d + last - b, value );
        pieces<V, w>( d + last, value );
      }

      // n below 64 bytes; 0 to 3 are the first, middle and last byte.
      STYX_FORCE_INLINE void tiny_n( unsigned char *d, unsigned char value, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        const __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) ); // writes nothing past n
        _mm512_mask_storeu_epi8( d, k, _mm512_set1_epi8( char( value ) ) );
#else
        if( n < 4 ) {
          if( n != 0 ) {
            d[0] = d[n / 2] = d[n - 1] = value;
          }
          return;
        }
        if( n < 16 ) {
          quad<4>( d, value, n );
          return;
        }
        quad<16>( d, value, n );
#endif
      }

      // n below 256 bytes.
      STYX_NOINLINE inline void short_n( unsigned char *d, unsigned char value, usize n ) {
        if( n < 64 ) {
          tiny_n( d, value, n );
          return;
        }
        quad<64>( d, value, n );
      }

      // n below 256 bytes that the compiler knows: the branches fold, and from 64 bytes the fewest
      // registers from the start and one ending at the end.
      STYX_FORCE_INLINE void short_constant( unsigned char *d, unsigned char value, usize n ) {
        constexpr usize W = copy_max_width;
        if( n < 64 ) {
          tiny_n( d, value, n );
          return;
        }
        usize i = 0;
        for( ; i + W <= n; i += W ) {
          piece<W>( d + i, value );
        }
        if( i != n ) {
          piece<W>( d + n - W, value );
        }
      }

      // n of at least 4 registers.
      template <bool Stream>
      STYX_NOINLINE void large( unsigned char *d, unsigned char value, usize n ) {
        constexpr usize W   = copy_max_width;
        unsigned char  *end = d + n;
        piece<W>( d, value );
        d += W - ( reinterpret_cast<usize>( d ) & ( W - 1 ) );
        for( ; usize( end - d ) >= 4 * W; d += 4 * W ) {
          body_piece<W, Stream>( d, value );
          body_piece<W, Stream>( d + W, value );
          body_piece<W, Stream>( d + 2 * W, value );
          body_piece<W, Stream>( d + 3 * W, value );
        }
        for( ; usize( end - d ) >= W; d += W ) {
          body_piece<W, Stream>( d, value );
        }
        if constexpr( Stream ) { // later stores must not be seen before the non-temporal ones
#if defined( VECMATH_HAS_SSE2 )
          _mm_sfence();
#elif defined( VECMATH_HAS_NEON ) && ( defined( __clang__ ) || defined( __GNUC__ ) )
          __asm__ volatile( "dmb ishst" ::: "memory" );
#endif
        }
        piece<W>( end - W, value );
      }
    } // namespace set_detail

    inline void set( void *dst, uint8 value, usize n ) {
      unsigned char *d = static_cast<unsigned char *>( dst );
#if defined( __clang__ ) || defined( __GNUC__ )
      if( __builtin_constant_p( n ) && n < copy_large_min ) {
        set_detail::short_constant( d, value, n );
        return;
      }
#endif
      if( n >= copy_large_min ) {
        set_detail::large<false>( d, value, n );
        return;
      }
      set_detail::short_n( d, value, n );
    }

    inline void set_stream( void *dst, uint8 value, usize n ) {
      unsigned char *d = static_cast<unsigned char *>( dst );
      if( n >= copy_large_min ) {
        set_detail::large<true>( d, value, n );
        return;
      }
      set_detail::short_n( d, value, n );
    }

    template <usize Size> inline void set( void *dst, uint8 value ) {
      if constexpr( Size < copy_large_min ) {
        set_detail::pieces<Size, copy_max_width>( static_cast<unsigned char *>( dst ), value );
      } else {
        set( dst, value, Size );
      }
    }
  } // namespace mem
} // namespace styx
