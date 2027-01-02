#pragma once
// styx_threads.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, base, os, memory, collections, threads.

// STYX_INCLUDE_WINDOWS_H: include the real <windows.h> before any of styx, as code that includes
// it first would (see os/helpers/win32.h). styx's tests define it.
#if defined( _WIN32 ) && defined( STYX_INCLUDE_WINDOWS_H )
#include <windows.h>
#endif

#ifndef STYX_LAYER_TYPES
#define STYX_LAYER_TYPES
#include <cstddef>
#include <cstdint>

// The number types every part of styx uses, in a layer of their own below all the others, so
// each part can include them without vecmath. styx code uses these names rather than the
// standard library's, so a search for std:: finds real standard library use. The integers have
// exactly their width, so structs that are dumped or read by SIMD code keep their layout.
namespace styx {
  typedef std::int8_t  int8;
  typedef std::int16_t int16;
  typedef std::int32_t int32;
  typedef std::int64_t int64;

  typedef std::uint8_t  uint8;
  typedef std::uint16_t uint16;
  typedef std::uint32_t uint32;
  typedef std::uint64_t uint64;

  typedef std::size_t    usize;   // sizes, counts and indexes: what sizeof gives
  typedef std::ptrdiff_t isize;   // the difference of two pointers
  typedef std::uintptr_t uintptr; // a pointer as an integer

  typedef float  fp32;
  typedef double fp64;
} // namespace styx

#endif // STYX_LAYER_TYPES

#ifndef STYX_LAYER_BASE
#define STYX_LAYER_BASE

// Compiler hints every styx module may use, so no module includes another for them. Each one
// names its compilers; any other compiler stops here, so the build says what to add.

// STYX_FORCE_INLINE: inlined even where the compiler's own heuristics would call it, for the few
// functions on a hot path that MSVC leaves as calls. vecmath: the scalar sincos_poly, whose two
// results otherwise go back through memory (back-to-back sin_cos with FMA 16.6 against 15.2 ns
// inlined). Collections: the map iterator's step (1.3 against 0.7 ns per entry) and the string
// hash and ==.
#if defined( __clang__ ) || defined( __GNUC__ )
#define STYX_FORCE_INLINE inline __attribute__( ( always_inline ) )
#elif defined( _MSC_VER )
#define STYX_FORCE_INLINE __forceinline
#else
#error "styx: no forced inlining for this compiler; add it to STYX_FORCE_INLINE"
#endif

// STYX_NOINLINE: kept out of line, for rare paths that would otherwise crowd the fast path they
// branch from (the arenas' slow push, and their alignment by address; mem::copy's run-time
// copy, as a C runtime's memcpy is a call).
#if defined( __clang__ ) || defined( __GNUC__ )
#define STYX_NOINLINE __attribute__( ( noinline ) )
#elif defined( _MSC_VER )
#define STYX_NOINLINE __declspec( noinline )
#else
#error "styx: no noinline for this compiler; add it to STYX_NOINLINE"
#endif

// STYX_LIKELY( c ): c, marked as the usual case so the compiler lays the code out as straight
// lines (clang otherwise jumps around the arenas' slow path on every push). MSVC has no such hint
// before C++20 and lays it out well anyway.
#if defined( __clang__ ) || defined( __GNUC__ )
#define STYX_LIKELY( c ) __builtin_expect( !!( c ), 1 )
#elif defined( _MSC_VER )
#define STYX_LIKELY( c ) ( c )
#else
#error "styx: no branch hint for this compiler; add it to STYX_LIKELY"
#endif

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _BitScanForward64
#endif


// Operations on the bits of integers that several layers need (namespace styx::helpers, not part of
// the API).

namespace styx {
  namespace helpers {
    // The index of the lowest set bit of x, which isn't 0.
    STYX_FORCE_INLINE uint32 lowest_bit( uint64 x ) {
#if defined( __clang__ ) || defined( __GNUC__ )
      return uint32( __builtin_ctzll( x ) );
#elif defined( _MSC_VER )
      unsigned long i;
      _BitScanForward64( &i, x );
      return uint32( i );
#else
#error "styx: lowest_bit needs a count of trailing zero bits for this compiler"
#endif
    }

    // splitmix64's scrambling: one-to-one, and every bit of x reaches all bits of the result.
    inline uint64 mix( uint64 x ) {
      x = ( x ^ ( x >> 30 ) ) * 0xbf58476d1ce4e5b9ull;
      x = ( x ^ ( x >> 27 ) ) * 0x94d049bb133111ebull;
      return x ^ ( x >> 31 );
    }

    // Two numbers as one, the same whichever comes first.
    inline uint64 pair_key( uint32 a, uint32 b ) {
      return a < b ? uint64( a ) << 32 | b : uint64( b ) << 32 | a;
    }
  } // namespace helpers
} // namespace styx

#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#include <immintrin.h>
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#include <arm_neon.h>
#endif

// The CPU level and the instruction sets it allows, for every part of styx that has level code
// (vecmath, mem::copy). Included by vecmath.h; include it alone where only the level is needed.

// CPU level. The build may define one of
//   VECMATH_SCALAR  no SIMD: the scalar code (reference build)
//   VECMATH_V1      x86-64 baseline: SSE2
//   VECMATH_V2      x86-64-v2: + SSE3, SSSE3, SSE4.1, SSE4.2
//   VECMATH_AVX     Sandy Bridge / Ivy Bridge: + AVX
//   VECMATH_V3      x86-64-v3: + AVX2, FMA
//   VECMATH_V4      x86-64-v4: + AVX-512 F, BW, CD, DQ, VL
//   VECMATH_NEON    ARM64 (Apple Silicon / AArch64): 128-bit NEON + FMA
// otherwise the level the compiler targets is used. Each x86 level includes the ones above it.
#if defined( VECMATH_SSE4 ) || defined( VECMATH_SSE2 ) || defined( VECMATH_FLOAT ) || \
  defined( VECMATH_AVX2 ) || defined( VECMATH_DOUBLE )
#error \
  "the per-type SIMD paths are replaced by CPU levels: define one of VECMATH_SCALAR, VECMATH_V1, VECMATH_V2, VECMATH_AVX, VECMATH_V3, VECMATH_V4, VECMATH_NEON"
#endif
#if defined( VECMATH_SCALAR ) + defined( VECMATH_V1 ) + defined( VECMATH_V2 ) + \
    defined( VECMATH_AVX ) + defined( VECMATH_V3 ) + defined( VECMATH_V4 ) +    \
    defined( VECMATH_NEON ) >                                                   \
  1
#error "define at most one CPU level"
#endif
#if !defined( VECMATH_SCALAR ) && !defined( VECMATH_V1 ) && !defined( VECMATH_V2 ) && \
  !defined( VECMATH_AVX ) && !defined( VECMATH_V3 ) && !defined( VECMATH_V4 ) &&      \
  !defined( VECMATH_NEON )
#if defined( __AVX512F__ ) && defined( __AVX512VL__ ) && defined( __AVX512BW__ ) && \
  defined( __AVX512DQ__ ) && defined( __AVX512CD__ )
#define VECMATH_V4
#elif defined( __AVX2__ )
#define VECMATH_V3
#elif defined( __AVX__ )
#define VECMATH_AVX
#elif defined( __SSE4_1__ )
#define VECMATH_V2
#elif defined( __SSE2__ ) || defined( _M_X64 ) || ( defined( _M_IX86_FP ) && _M_IX86_FP >= 2 )
#define VECMATH_V1
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#define VECMATH_NEON
#else
#define VECMATH_SCALAR
#endif
#endif

// Instruction sets the code may use, derived from the level. The code tests these, never the
// level, so a branch for one instruction set serves every level that includes it.
#if defined( VECMATH_NEON )
#define VECMATH_HAS_NEON
#endif
#if defined( VECMATH_V4 )
#define VECMATH_HAS_AVX512 // AVX-512 F, BW, CD, DQ, VL
#endif
#if defined( VECMATH_HAS_AVX512 ) || defined( VECMATH_V3 )
#define VECMATH_HAS_AVX2 // and FMA
#endif
#if defined( VECMATH_HAS_AVX2 ) || defined( VECMATH_AVX )
// The double types use the AVX code, so they may use bare __m256d values and _mm256_*
// intrinsics. Without it no code may hold a bare __m256d value: MSVC moves those with AVX
// instructions even when not building for AVX. Cross-type conversions use vec_union instead (see
// below).
#define VECMATH_HAS_AVX
#endif
#if defined( VECMATH_HAS_AVX ) || defined( VECMATH_V2 )
#define VECMATH_HAS_SSE4 // and SSE3, SSSE3
#endif
#if defined( VECMATH_HAS_SSE4 ) || defined( VECMATH_V1 )
#define VECMATH_HAS_SSE2
#endif
// VECMATH_HAS_FMA: the code fuses multiply-adds (v3, v4, neon, and the scalar level when its
// target has FMA: __FMA__ on x86 clang/gcc, __ARM_FEATURE_FMA on ARM64, /arch:AVX2 on MSVC).
// Levels with it give one set of results, levels without it another; within each set every level
// gives the same bits. The library fuses only where it says so (fmadd and the FMA intrinsics);
// clang's own contraction is off for the library's code (pragma at the top of this file).
#if defined( VECMATH_HAS_AVX2 ) || defined( VECMATH_HAS_NEON ) || \
  ( defined( VECMATH_SCALAR ) &&                                  \
    ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) ||       \
      ( defined( _MSC_VER ) && !defined( __clang__ ) && defined( __AVX2__ ) ) ) )
#define VECMATH_HAS_FMA
#endif

// clang and gcc compile an intrinsic only when the target CPU has its instructions. MSVC compiles
// any intrinsic for any target, so a level above the /arch switch builds there.
#if defined( __clang__ ) || defined( __GNUC__ )
#if defined( VECMATH_HAS_AVX512 ) &&                                                 \
  !( defined( __AVX512F__ ) && defined( __AVX512VL__ ) && defined( __AVX512BW__ ) && \
     defined( __AVX512DQ__ ) && defined( __AVX512CD__ ) )
#error "VECMATH_V4 needs a target with AVX-512 F, BW, CD, DQ and VL (e.g. -march=x86-64-v4)"
#elif defined( VECMATH_HAS_AVX2 ) && !( defined( __AVX2__ ) && defined( __FMA__ ) )
#error "VECMATH_V3 needs a target with AVX2 and FMA (e.g. -march=x86-64-v3)"
#elif defined( VECMATH_HAS_AVX ) && !defined( __AVX__ )
#error "VECMATH_AVX needs a target with AVX (e.g. -march=sandybridge)"
#elif defined( VECMATH_HAS_SSE4 ) && !( defined( __SSE4_2__ ) && defined( __SSSE3__ ) )
#error "VECMATH_V2 needs a target with SSE4.2 (e.g. -march=x86-64-v2)"
#elif defined( VECMATH_HAS_SSE2 ) && !defined( __SSE2__ )
#error "VECMATH_V1 needs an x86-64 target with SSE2"
#elif defined( VECMATH_HAS_NEON ) && !defined( __aarch64__ ) && !defined( _M_ARM64 )
#error "VECMATH_NEON needs an ARM64 target"
#endif
#endif

#include <cstddef>


// styx::mem::copy: a copy in pieces whose width the caller controls, of a size known at compile
// time or at run time, without the standard library. It needs only the CPU level
// (vecmath/level.h), so vecmath.h includes it for the vecmath types' own copies.
//
// The width matters for store forwarding: a load waits when the bytes it reads were written by
// more than one store still in flight (explorations/mat4f_avx: a 64-byte load after four 16-byte
// stores, about 7 ns). So data that will be read back with W-byte loads should be written with
// W-byte stores at the same offsets. memcpy gives no such promise: MSVC copies in 32-byte pieces
// even at v4, which splits a matrix the code had whole in a zmm (an extract per piece).
//
//   mem::copy<Size>( dst, src )                    pieces as wide as the level allows
//   mem::copy<Size, MaxWidth>( dst, src )          pieces no wider than MaxWidth bytes
//   mem::copy<Size, MaxWidth, Align>( dst, src )   dst and src aligned to Align bytes
//   mem::copy( dst, src, n )                       n bytes, n known at run time
//   mem::copy<MaxWidth, Align>( dst, src, n )      the same with the width and alignment
//   mem::copy_stream( dst, src, n )                n bytes with non-temporal stores
//
// The pieces are laid out from the start: as many MaxWidth-byte pieces as fit, then the rest in
// halving widths (Size 48 at width 32: 32 + 16); they are written last first (see pieces). MaxWidth
// and Align are powers of two; MaxWidth is clamped to the level's widest register: 64 bytes at v4,
// 32 at avx and v3, 16 at v1 and v2, 8 at the scalar level, where pieces are plain integer moves.
// Align only tells clang and gcc what they may assume (__builtin_assume_aligned); the loads and
// stores are the unaligned intrinsics on every compiler, since the aligned ones stopped MSVC
// unrolling loops (explorations/avx_float). dst and src must not overlap.
//
// The run-time version is built for speed instead, like a C runtime memcpy, and its pieces
// overlap. Below copy_large_min bytes it picks a width V by a factor of 4 in n (4 bytes below 16,
// 16 below 64, 64 below 256) and copies four blocks of V with no further branch, as zig's memcpy
// does; a block wider than W (the clamped MaxWidth) is V / W pieces of W (copy_detail::short_n).
// At v4 with W 64, everything below 64 bytes is instead one masked load and one masked store,
// which touch nothing past n.
// Like memcpy, both paths are calls, so a run-time copy keeps its callers small. A load that reads
// such a copy back while its stores are in flight may span two of them and miss store forwarding;
// data read back at once is better copied with the compile-time size. From copy_large_min it
// copies one unaligned piece at the start, then pieces from dst's next W-byte boundary, four per
// loop, and a last piece ending at the end of the copy; when dst and src would 4K-alias it aligns
// to src or copies backwards (copy_detail::large). By the time anything reads such a copy back,
// its stores have long left the store buffer, so their layout no longer matters.
// rep movsb was measured and dropped (explorations/mem_copy): slow below 32 KiB, and on Zen 5 it
// switches to non-temporal stores at a few MiB, which made aligned 4-16 MiB copies twice as slow as
// plain stores while the data still fit the cache.
//
// copy_stream is the large path with non-temporal stores (they bypass the cache, then an
// sfence): only for copies larger than the last-level cache whose destination isn't read soon
// (64 MiB: about 15% faster than plain stores; anything that fits the cache: up to 4x slower).
// Which sizes those are depends on the machine, so copy never picks it itself.
namespace styx {
  namespace mem {
#if defined( VECMATH_HAS_AVX512 )
    constexpr usize copy_max_width = 64;
#elif defined( VECMATH_HAS_AVX )
    constexpr usize copy_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
    constexpr usize copy_max_width = 16;
#else
    constexpr usize copy_max_width = 8;
#endif

    namespace copy_detail {
      constexpr bool pow2( usize n ) { return n != 0 && ( n & ( n - 1 ) ) == 0; }

      template <usize N, typename T> inline T *aligned( T *p ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        return static_cast<T *>( __builtin_assume_aligned( p, N ) );
#else
        return p;
#endif
      }

#if !defined( __clang__ ) && !defined( __GNUC__ )
      template <usize W> struct int_of;
      template <> struct int_of<1> {
        using type = unsigned char;
      };
      template <> struct int_of<2> {
        using type = unsigned short;
      };
      template <> struct int_of<4> {
        using type = unsigned int;
      };
      template <> struct int_of<8> {
        using type = unsigned long long;
      };
#endif

      // One piece of W bytes at d from s.
      template <usize W> inline void piece( unsigned char *d, const unsigned char *s ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          _mm512_storeu_si512( d, _mm512_loadu_si512( s ) );
          return;
        }
#endif
#if defined( VECMATH_HAS_AVX )
        if constexpr( W == 32 ) {
          _mm256_storeu_si256(
            reinterpret_cast<__m256i *>( d ),
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( s ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_SSE2 )
        if constexpr( W == 16 ) {
          _mm_storeu_si128(
            reinterpret_cast<__m128i *>( d ),
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( s ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_NEON )
        if constexpr( W == 16 ) {
          vst1q_u8( d, vld1q_u8( s ) );
          return;
        }
#endif
        if constexpr( W <= 8 ) {
          // One integer move. clang and gcc: the builtin (no library call for a fixed size, and
          // no aliasing assumptions); MSVC doesn't assume strict aliasing, so a plain integer
          // access through the pointer is safe there.
#if defined( __clang__ ) || defined( __GNUC__ )
          __builtin_memcpy( d, s, W );
#else
          using word                     = typename int_of<W>::type;
          *reinterpret_cast<word *>( d ) = *reinterpret_cast<const word *>( s );
#endif
        }
      }

      // Size bytes in pieces of W, then the rest with W / 2, W / 4, ..., written from the last
      // piece to the first. In ascending order MSVC merges two adjacent 64-byte stores of double
      // data into one 128-byte store and writes that as four 32-byte pieces (a mat4 built in two
      // zmm: a vextractf64x4 per half, and no whole store); in descending order, or with a compiler
      // barrier between them, it keeps them whole. clang and gcc write them in order.
      template <usize Size, usize W>
      inline void pieces( unsigned char *d, const unsigned char *s ) {
        if constexpr( Size >= W ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
          pieces<Size - W, W>( d + W, s + W );
          piece<W>( d, s );
#else
          piece<W>( d, s );
          pieces<Size - W, W>( d + W, s + W );
#endif
        } else if constexpr( Size > 0 ) {
          pieces<Size, W / 2>( d, s );
        }
      }

      // n bytes, V <= n < 4 V, in four blocks of V and no branch: one at the start, one at b, one
      // ending b before the end and one ending at the end, where b is V when n >= 2 V and 0 below;
      // they overlap where they meet. A block is one piece, or V / W pieces of W where V is wider
      // than W. Written from the last to the first.
      template <usize V, usize W>
      inline void quad( unsigned char *d, const unsigned char *s, usize n ) {
        constexpr usize w    = V < W ? V : W;
        usize           b    = ( n & ( 2 * V ) ) / 2;
        usize           last = n - V;
        pieces<V, w>( d + last, s + last );
        pieces<V, w>( d + last - b, s + last - b );
        pieces<V, w>( d + b, s + b );
        pieces<V, w>( d, s );
      }

      // A copy of n < 256 bytes, below the large path, as in zig's memcpy (compiler_rt): a branch
      // per factor of 4 in n (below 4, 16, 64 and 256 bytes) and none inside a class, so random
      // lengths mispredict about one branch, not one per width. 0 to 3 bytes are three byte moves
      // (the last, middle and first byte). Copying the tail by the bits of n instead, a branch per
      // width taken or not at random, was 2-3x slower (explorations/mem_copy). For a length the
      // compiler knows (see copy) every branch folds away and only that length's blocks remain.
      template <usize W>
      STYX_FORCE_INLINE void short_classes( unsigned char *d, const unsigned char *s, usize n ) {
        if( n < 4 ) {
          if( n != 0 ) {
            piece<1>( d + n - 1, s + n - 1 );
            piece<1>( d + n / 2, s + n / 2 );
            piece<1>( d, s );
          }
          return;
        }
        if( n < 16 ) {
          quad<4, W>( d, s, n );
        } else if( n < 64 ) {
          quad<16, W>( d, s, n );
        } else {
          quad<64, W>( d, s, n );
        }
      }

      // A length the compiler knows (copy's __builtin_constant_p path): whole pieces of W from
      // the start and one overlapping piece ending at n, ceil( n / W ) stores once the loop of a
      // constant count is unrolled; below W the classes, whose branches fold. The classes' four
      // blocks of 64 at 64 to 255 bytes were 1.3-2x as slow as memcpy of the same constant, as
      // the compilers kept every overlapping store (explorations/mem_copy).
      template <usize W>
      STYX_FORCE_INLINE void short_constant( unsigned char *d, const unsigned char *s, usize n ) {
        if( n < W ) {
          short_classes<W>( d, s, n );
          return;
        }
        usize i = 0;
        for( ; i + W <= n; i += W ) {
          piece<W>( d + i, s + i );
        }
        if( i != n ) {
          piece<W>( d + n - W, s + n - W );
        }
      }

      // short_classes kept out of line, as a C runtime's memcpy is a call: inlined, clang stopped
      // inlining a string builder's append around it, which cost more than the call
      // (explorations/arena_string).
      template <usize W>
      STYX_NOINLINE void short_n( unsigned char *d, const unsigned char *s, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        // At v4 everything below 64 bytes is one masked load and one masked store, which touch
        // nothing past n: no branch on the length below 64 (0 to 63 random bytes 0.9-1.1 ns
        // against 1.9-2.1 for the classes; explorations/mem_copy).
        if constexpr( W == 64 ) {
          if( n < 64 ) {
            const __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
            _mm512_mask_storeu_epi8( d, k, _mm512_maskz_loadu_epi8( k, s ) );
            return;
          }
          quad<64, W>( d, s, n );
          return;
        } else
#endif
        {
          short_classes<W>( d, s, n );
        }
      }

      // One piece of W bytes with a non-temporal store; d is W-byte aligned. Without SSE2 (the
      // scalar level) a plain piece.
      template <usize W> inline void stream_piece( unsigned char *d, const unsigned char *s ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          _mm512_stream_si512( reinterpret_cast<__m512i *>( d ), _mm512_loadu_si512( s ) );
          return;
        }
#endif
#if defined( VECMATH_HAS_AVX )
        if constexpr( W == 32 ) {
          _mm256_stream_si256(
            reinterpret_cast<__m256i *>( d ),
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( s ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_SSE2 )
        if constexpr( W == 16 ) {
          _mm_stream_si128(
            reinterpret_cast<__m128i *>( d ),
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( s ) )
          );
          return;
        }
#endif
#if defined( VECMATH_HAS_NEON )
        if constexpr( W == 16 ) {
#if defined( __clang__ )
          __builtin_nontemporal_store( vld1q_u8( s ), reinterpret_cast<uint8x16_t *>( d ) );
#else
          vst1q_u8( d, vld1q_u8( s ) );
#endif
          return;
        }
#endif
        if constexpr( W <= 8 ) {
          piece<W>( d, s );
        }
      }

      template <usize W, bool Stream>
      inline void body_piece( unsigned char *d, const unsigned char *s ) {
        if constexpr( Stream ) {
          stream_piece<W>( d, s );
        } else {
          piece<W>( d, s );
        }
      }

      // The large path backwards, for n >= 4 W: an unaligned piece at the end, then pieces down
      // from dst's last W-byte boundary, four per loop, and a first piece at the start
      // (overlapping). See large for when it is used.
      template <usize W>
      inline void large_back( unsigned char *d, const unsigned char *s, usize n ) {
        unsigned char       *d_start = d;
        const unsigned char *s_start = s;
        d += n;
        s += n;
        piece<W>( d - W, s - W );
        usize skip = ( ( reinterpret_cast<usize>( d ) - 1 ) & ( W - 1 ) ) + 1;
        d -= skip;
        s -= skip;
        n -= skip;
        for( ; n >= 4 * W; n -= 4 * W ) {
          d -= 4 * W;
          s -= 4 * W;
          piece<W>( d + 3 * W, s + 3 * W );
          piece<W>( d + 2 * W, s + 2 * W );
          piece<W>( d + W, s + W );
          piece<W>( d, s );
        }
        for( ; n >= W; n -= W ) {
          d -= W;
          s -= W;
          piece<W>( d, s );
        }
        if( n != 0 ) {
          piece<W>( d_start, s_start );
        }
      }

      // The large path, for n >= 4 W: an unaligned piece at the start, then pieces from dst's next
      // W-byte boundary, four per loop, and a last piece ending at the end (overlapping).
      //
      // The exception is dst less than a cache line ahead of src modulo 4 KiB. A load whose
      // address matches a store still in flight in its low 12 bits waits for it (4K aliasing),
      // and copying forwards every load then matches a store made just before. From 4 to 16 KiB
      // the copy runs backwards instead, where each load's match is a store not made yet (Zen 5,
      // 8 KiB: 20-40% faster). Beyond that backwards loses to the prefetchers (32 KiB: 40-50%
      // slower, when source and destination no longer fit the L1); outside the range the pieces
      // start at src's next boundary, as aligned loads lose less to the aliasing (up to 25% at
      // 1 KiB when src is line-aligned). explorations/mem_copy measures both. Non-temporal stores
      // need dst aligned, so copy_stream always copies forwards from dst's boundary.
      //
      // Kept out of line: inlined, clang saved the registers it needs on every copy, short ones
      // too (0.3-0.5 ns of a 1-4 ns short copy).
      template <usize W, bool Stream>
      STYX_NOINLINE void large( unsigned char *d, const unsigned char *s, usize n ) {
        usize at = reinterpret_cast<usize>( d );
        if constexpr( !Stream ) {
          usize ahead = ( at - reinterpret_cast<usize>( s ) ) & 4095;
          if( ahead != 0 && ahead < 64 ) {
            if( n >= 4096 && n <= 16384 ) {
              large_back<W>( d, s, n );
              return;
            }
            at = reinterpret_cast<usize>( s );
          }
        }
        unsigned char       *d_end = d + n;
        const unsigned char *s_end = s + n;
        piece<W>( d, s );
        usize skip = W - ( at & ( W - 1 ) );
        d += skip;
        s += skip;
        n -= skip;
        for( ; n >= 4 * W; n -= 4 * W, d += 4 * W, s += 4 * W ) {
          body_piece<W, Stream>( d, s );
          body_piece<W, Stream>( d + W, s + W );
          body_piece<W, Stream>( d + 2 * W, s + 2 * W );
          body_piece<W, Stream>( d + 3 * W, s + 3 * W );
        }
        for( ; n >= W; n -= W, d += W, s += W ) {
          body_piece<W, Stream>( d, s );
        }
        if constexpr( Stream ) {
#if defined( VECMATH_HAS_SSE2 )
          _mm_sfence();
#elif defined( VECMATH_HAS_NEON ) && ( defined( __clang__ ) || defined( __GNUC__ ) )
          __asm__ volatile( "dmb ishst" ::: "memory" );
#endif
        }
        if( n != 0 ) {
          piece<W>( d_end - W, s_end - W );
        }
      }
    } // namespace copy_detail

    // From this many bytes the run-time copy takes the large path (explorations/mem_copy).
    constexpr usize copy_large_min = 256;
    static_assert(
      copy_large_min >= 4 * copy_max_width && copy_large_min <= 256,
      "mem::copy: the large path needs 4 pieces, and short_n copies below 256 bytes"
    );

    template <usize Size, usize MaxWidth = copy_max_width, usize Align = 1>
    inline void copy( void *dst, const void *src ) {
      static_assert( copy_detail::pow2( MaxWidth ), "mem::copy: MaxWidth must be a power of two" );
      static_assert( copy_detail::pow2( Align ), "mem::copy: Align must be a power of two" );
      constexpr usize      w = MaxWidth < copy_max_width ? MaxWidth : copy_max_width;
      unsigned char       *d = copy_detail::aligned<Align>( static_cast<unsigned char *>( dst ) );
      const unsigned char *s =
        copy_detail::aligned<Align>( static_cast<const unsigned char *>( src ) );
      copy_detail::pieces<Size, w>( d, s );
    }

    template <usize MaxWidth = copy_max_width, usize Align = 1>
    inline void copy( void *dst, const void *src, usize n ) {
      static_assert( copy_detail::pow2( MaxWidth ), "mem::copy: MaxWidth must be a power of two" );
      static_assert( copy_detail::pow2( Align ), "mem::copy: Align must be a power of two" );
      constexpr usize      w = MaxWidth < copy_max_width ? MaxWidth : copy_max_width;
      unsigned char       *d = copy_detail::aligned<Align>( static_cast<unsigned char *>( dst ) );
      const unsigned char *s =
        copy_detail::aligned<Align>( static_cast<const unsigned char *>( src ) );
#if defined( __clang__ ) || defined( __GNUC__ )
      // A length the compiler knows after inlining (a literal's, a constant separator's) is copied
      // inline as the blocks of that length, as memcpy of a constant is, instead of a call: a
      // string builder joining 10 or 300 names with ", " was 17-23% slower than with memcpy, and is
      // now 6-11% faster (clang; explorations/arena_string). MSVC has no __builtin_constant_p.
      if( __builtin_constant_p( n ) && n < copy_large_min ) {
        copy_detail::short_constant<w>( d, s, n );
        return;
      }
#endif
      if( n >= copy_large_min ) {
        copy_detail::large<w, false>( d, s, n );
        return;
      }
      copy_detail::short_n<w>( d, s, n );
    }

    inline void copy_stream( void *dst, const void *src, usize n ) {
      constexpr usize      w = copy_max_width;
      unsigned char       *d = static_cast<unsigned char *>( dst );
      const unsigned char *s = static_cast<const unsigned char *>( src );
      if( n >= 4 * w ) {
        copy_detail::large<w, true>( d, s, n );
        return;
      }
      copy_detail::short_n<w>( d, s, n );
    }
  } // namespace mem
} // namespace styx

#endif // STYX_LAYER_BASE

#ifndef STYX_LAYER_OS
#define STYX_LAYER_OS

// styx::os: the OS calls styx is built on, one plain function per call, with a branch per
// platform (Windows, POSIX). All of styx's OS-specific code lives here; the rest of styx
// (the arenas in styx::mem, the Timer in styx::timer, the thread pool in styx::thr) is written against these functions.
// They are public: code outside styx may call them too.

#include <cstdint>


namespace styx {
  namespace os {
    // The OS's high-resolution monotonic clock, raw: a tick count and the length of one tick.
    // The count only goes forward and is meant for measuring intervals (its zero point is
    // arbitrary). styx::timer::Timer wraps it for elapsed seconds.

    // The current tick count: QueryPerformanceCounter on Windows, std::chrono::steady_clock
    // elsewhere.
    int64 ticks();

    // Seconds per tick, read from the OS once.
    double tick_seconds();
  } // namespace os
} // namespace styx

#if defined( _WIN32 )

// The few Win32 calls styx makes, declared here instead of including <windows.h>, so that styx
// doesn't bring windows.h's macros (min, max, near, far, small and thousands more) into the
// code that includes it.
//
// Each declaration has exactly the type windows.h gives the function, and the structs they take
// are only named (union _LARGE_INTEGER, struct _SYSTEM_INFO), never defined. So windows.h may
// be included before or after styx: the declarations agree and nothing is defined twice. styx
// passes its own layouts of those structs through a cast.
//
// Define STYX_INCLUDE_WINDOWS_H to have styx include the real <windows.h> first, before any of
// its own code (styx.h). styx's tests do, so a name that one of windows.h's macros would break,
// in code that includes windows.h before styx, breaks the tests too.

#if defined( _WIN32 )

#if defined( _WIN64 )
typedef unsigned long long styx_win32_size; // SIZE_T
#else
typedef unsigned long styx_win32_size;
#endif

extern "C" {
union _LARGE_INTEGER;
struct _SYSTEM_INFO;
struct _SECURITY_ATTRIBUTES;
struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION;
__declspec( dllimport ) int __stdcall  QueryPerformanceCounter( union _LARGE_INTEGER *count );
__declspec( dllimport ) int __stdcall  QueryPerformanceFrequency( union _LARGE_INTEGER *frequency );
__declspec( dllimport ) void __stdcall GetSystemInfo( struct _SYSTEM_INFO *info );
__declspec( dllimport ) void *__stdcall VirtualAlloc(
  void *address, styx_win32_size size, unsigned long type, unsigned long protect
);
__declspec( dllimport ) int __stdcall VirtualFree(
  void *address, styx_win32_size size, unsigned long type
);
__declspec( dllimport ) void *__stdcall CreateThread(
  struct _SECURITY_ATTRIBUTES *security, styx_win32_size stack,
  unsigned long( __stdcall *start )( void * ), void *data, unsigned long flags, unsigned long *id
);
__declspec( dllimport ) unsigned long __stdcall WaitForSingleObject(
  void *handle, unsigned long milliseconds
);
__declspec( dllimport ) int __stdcall   CloseHandle( void *handle );
__declspec( dllimport ) void *__stdcall GetCurrentThread( void );
__declspec( dllimport ) void *__stdcall GetCurrentProcess( void );
__declspec( dllimport ) int __stdcall   GetProcessAffinityMask(
  void *process, styx_win32_size *own, styx_win32_size *all
);
__declspec( dllimport ) styx_win32_size __stdcall SetThreadAffinityMask(
  void *thread, styx_win32_size cpus
);
__declspec( dllimport ) int __stdcall GetLogicalProcessorInformation(
  struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION *all, unsigned long *bytes
);
__declspec( dllimport ) int __stdcall   SetThreadPriority( void *thread, int priority );
__declspec( dllimport ) void *__stdcall CreateSemaphoreA(
  struct _SECURITY_ATTRIBUTES *security, long count, long most, const char *name
);
__declspec( dllimport ) int __stdcall ReleaseSemaphore( void *handle, long count, long *before );
}

namespace styx {
  namespace os {
    namespace helpers {
      // windows.h's values, under styx's own names.
      constexpr unsigned long win32_mem_commit       = 0x1000;
      constexpr unsigned long win32_mem_reserve      = 0x2000;
      constexpr unsigned long win32_mem_decommit     = 0x4000;
      constexpr unsigned long win32_mem_release      = 0x8000;
      constexpr unsigned long win32_page_noaccess    = 0x01;
      constexpr unsigned long win32_page_readwrite   = 0x04;
      constexpr unsigned long win32_infinite         = 0xffffffff;
      constexpr int           win32_priority_lowest  = -2;
      constexpr int           win32_priority_highest = 2;

      // SYSTEM_INFO's layout, for GetSystemInfo.
      struct win32_system_info {
        unsigned long   oem_id;
        unsigned long   page_size;
        void           *minimum_address;
        void           *maximum_address;
        styx_win32_size active_processor_mask;
        unsigned long   processor_count;
        unsigned long   processor_type;
        unsigned long   allocation_granularity;
        unsigned short  processor_level;
        unsigned short  processor_revision;
      };

      // SYSTEM_LOGICAL_PROCESSOR_INFORMATION's layout, for GetLogicalProcessorInformation.
      struct win32_processor_info {
        styx_win32_size    cpus;
        int                relation; // what the CPUs share: 0 for a core
        unsigned long long about[2];
      };
    } // namespace helpers
  } // namespace os
} // namespace styx

#endif

namespace styx {
  namespace os {
    inline int64 ticks() {
      long long now = 0; // a LARGE_INTEGER
      QueryPerformanceCounter( reinterpret_cast<union _LARGE_INTEGER *>( &now ) );
      return int64( now );
    }

    inline double tick_seconds() {
      static const double cached = []() {
        long long freq = 0; // a LARGE_INTEGER
        QueryPerformanceFrequency( reinterpret_cast<union _LARGE_INTEGER *>( &freq ) );
        return 1.0 / double( freq );
      }();
      return cached;
    }
  } // namespace os
} // namespace styx

#else
#include <chrono>

namespace styx {
  namespace os {
    inline int64 ticks() {
      return int64( std::chrono::steady_clock::now().time_since_epoch().count() );
    }

    inline double tick_seconds() {
      using period = std::chrono::steady_clock::period;
      return double( period::num ) / double( period::den );
    }
  } // namespace os
} // namespace styx
#endif
#include <cstddef>
#include <cstdint>


namespace styx {
  // The OS page calls styx::mem's arenas are built on: reserve address space, then commit
  // pages of it as they are needed. A new platform gets its own branch of these five functions
  // in memory.inl.
  //
  // Reserved memory costs address space but no RAM; committed memory can be read and written
  // and reads as zero until it is first written. Addresses passed to commit, decommit and
  // release must lie inside one reservation, start on a page boundary and cover whole pages
  // (multiples of info().page_size).
  namespace os {
    struct page_info {
      usize page_size;           // commit granularity: 4 KiB on x86-64
      usize reserve_granularity; // reservations start on multiples of this (64 KiB on
                                 // Windows, the page size elsewhere)
    };

    // The page size and reserve granularity, read from the OS once.
    page_info info();

    // Reserves `bytes` of address space, not yet usable. Returns nullptr on failure.
    void *reserve( usize bytes );

    // Reserves `bytes` of address space at exactly `address`, for memory that must sit at the
    // same address in every run (a region restored from a dump). Returns `address`, or nullptr,
    // changing nothing, when any of the range is in use, `address` is null or not a multiple of
    // info().reserve_granularity, or `bytes` is 0. It never moves the reservation elsewhere and
    // never maps over memory in use. Released by release() like any reservation.
    //
    // Where to put it: 0x0800'0000'0000 to 0x4000'0000'0000 (8 TiB to 64 TiB) held nothing at
    // start-up in any run on Windows 11 and Linux 6.6 with address randomisation on; Windows
    // keeps its heaps below 3 TiB and its images in the top TiB, Linux its executables near
    // 85-100 TiB and its libraries and stacks above 112 TiB (explorations/address_space).
    void *reserve_at( void *address, usize bytes );

    // Makes [p, p + bytes) readable and writable. Committing pages that are already committed is
    // allowed and keeps their contents. Returns false on failure (on Windows when the commit
    // limit, RAM plus page file, is reached).
    bool commit( void *p, usize bytes );

    // Gives the RAM of [p, p + bytes) back to the OS and makes the range inaccessible again; it
    // stays reserved, and a later commit gives zeroed pages.
    void decommit( void *p, usize bytes );

    // Releases a whole reservation: `p` and `bytes` as returned by and passed to reserve().
    void release( void *p, usize bytes );
  } // namespace os
} // namespace styx

#if defined( _WIN32 )

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        helpers::win32_system_info si = {};
        GetSystemInfo( reinterpret_cast<struct _SYSTEM_INFO *>( &si ) );
        return page_info{ usize( si.page_size ), usize( si.allocation_granularity ) };
      }();
      return cached;
    }

    inline void *reserve( usize bytes ) {
      return VirtualAlloc(
        nullptr, bytes, helpers::win32_mem_reserve, helpers::win32_page_noaccess
      );
    }

    inline void *reserve_at( void *address, usize bytes ) {
      const uintptr a = reinterpret_cast<uintptr>( address );
      if( a == 0 || a % info().reserve_granularity != 0 || bytes == 0 ) {
        return nullptr; // VirtualAlloc would round a misaligned address down
      }
      // A range that is in use, even in part, fails with nothing changed.
      void *p =
        VirtualAlloc( address, bytes, helpers::win32_mem_reserve, helpers::win32_page_noaccess );
      if( p != nullptr && p != address ) {
        VirtualFree( p, 0, helpers::win32_mem_release );
        return nullptr;
      }
      return p;
    }

    inline bool commit( void *p, usize bytes ) {
      return VirtualAlloc( p, bytes, helpers::win32_mem_commit, helpers::win32_page_readwrite ) !=
             nullptr;
    }

    inline void decommit( void *p, usize bytes ) {
      // MEM_DECOMMIT is what this call is for; MSVC's analyzer warns about it (C6250) as if
      // MEM_RELEASE had been meant.
      VirtualFree( p, bytes, helpers::win32_mem_decommit );
    }

    inline void release( void *p, usize bytes ) {
      (void)bytes; // MEM_RELEASE takes size 0 and frees the whole reservation
      VirtualFree( p, 0, helpers::win32_mem_release );
    }
  } // namespace os
} // namespace styx

#else
#include <sys/mman.h>
#include <unistd.h>

// MAP_NORESERVE: don't reserve swap for the range (matters where overcommit is off). macOS has
// no such flag and needs none.
#if defined( MAP_NORESERVE )
#define STYX_MEM_MAP_NORESERVE MAP_NORESERVE
#else
#define STYX_MEM_MAP_NORESERVE 0
#endif

// MAP_FIXED_NOREPLACE (Linux 4.17): map at the address or fail with EEXIST, never over a mapping
// in use. C libraries older than the kernel lack the name, so Linux gets its value; kernels
// before 4.17 ignore the flag and treat the address as a hint, as macOS and the BSDs do without
// it, which reserve_at catches by checking the address it got.
#if defined( MAP_FIXED_NOREPLACE )
#define STYX_MEM_MAP_FIXED_NOREPLACE MAP_FIXED_NOREPLACE
#elif defined( __linux__ )
#define STYX_MEM_MAP_FIXED_NOREPLACE 0x100000
#else
#define STYX_MEM_MAP_FIXED_NOREPLACE 0
#endif

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        const usize page = usize( sysconf( _SC_PAGESIZE ) );
        return page_info{ page, page };
      }();
      return cached;
    }

    inline void *reserve( usize bytes ) {
      void *p = mmap(
        nullptr, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      return p;
    }

    inline void *reserve_at( void *address, usize bytes ) {
      const uintptr a = reinterpret_cast<uintptr>( address );
      if( a == 0 || a % info().reserve_granularity != 0 || bytes == 0 ) {
        return nullptr;
      }
      void *p = mmap(
        address, bytes, PROT_NONE,
        MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE | STYX_MEM_MAP_FIXED_NOREPLACE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      if( p != address ) { // the address was taken as a hint and is in use
        munmap( p, bytes );
        return nullptr;
      }
      return p;
    }

    inline bool commit( void *p, usize bytes ) {
      return mprotect( p, bytes, PROT_READ | PROT_WRITE ) == 0;
    }

    inline void decommit( void *p, usize bytes ) {
      // Map fresh inaccessible pages over the range: drops the old pages and their RAM at once,
      // on Linux and macOS alike (mprotect alone would keep the contents, and macOS's
      // MADV_DONTNEED doesn't free right away).
      mmap(
        p, bytes, PROT_NONE, MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
    }

    inline void release( void *p, usize bytes ) { munmap( p, bytes ); }
  } // namespace os
} // namespace styx

#undef STYX_MEM_MAP_NORESERVE
#undef STYX_MEM_MAP_FIXED_NOREPLACE
#endif
#include <atomic>


namespace styx {
  // The thread calls styx::thr's pool is built on: starting threads, putting them to sleep until
  // there is something to do, and their priority.
  namespace os {
    // ---- Threads ----

    // A thread that runs fn( data ). It must stay at its address from start_thread until
    // join_thread, as the new thread reads fn and data from it.
    struct thread {
      void ( *fn )( void *data );
      void   *data;
      uintptr handle; // the OS's
    };

    // Starts t.fn( t.data ) on a thread of its own. False when the OS gives no more threads. Every
    // thread started must be joined.
    bool start_thread( thread &t );

    // Waits until t's function has returned.
    void join_thread( thread &t );

    // How many threads can run at once: the logical CPUs this process may use, at least 1.
    uint32 cpu_count();

    // Logical CPUs, a bit each by the OS's number. Empty: none, or not known.
    struct cpu_set {
      uint64 bits[16];
    };

    // How many cores the CPUs that this process may use belong to, at least 1. Where the OS doesn't
    // tell which CPUs share a core, each counts as one.
    uint32 core_count();

    // Those of one such core that this process may use, for an index below core_count(). The cores
    // are in the order of their lowest CPUs. Empty on macOS.
    cpu_set core_cpus( uint32 core );

    // Lets the thread that calls it run on these CPUs only, and returns those it could run on
    // before. Changes nothing and returns none when the OS refuses, for an empty set, and on macOS.
    // On Linux a thread that is started later inherits it, and cpu_count, core_count and core_cpus
    // see only these CPUs when the thread calls them.
    cpu_set stay_on( const cpu_set &cpus );

    enum priority : uint32 {
      priority_normal,
      priority_low,  // for work that nobody waits for: gives way to normal threads
      priority_high, // on Linux only with the right to it, otherwise it stays normal
    };

    // The priority of the thread that calls it. Does nothing on macOS.
    void set_priority( priority p );

    // Tells the CPU that this thread is in a loop that waits for another one: some tens of
    // cycles in which it leaves the core to the thread it shares it with.
    void pause();

    // ---- Sleeping ----

    // Counts posts. Each lets one thread through: one that sleeps in wait, or the next to call
    // it. To wake many threads it is the cheapest call there is on Windows, 13 us until 15 of them
    // run where waking an address takes 23 (explorations/thread_pool). Starts at 0.
    struct semaphore {
      semaphore();
      ~semaphore(); // nobody may be waiting, or still inside post
      semaphore( const semaphore & )            = delete;
      semaphore &operator=( const semaphore & ) = delete;

      // Sleeps until there is a post to take.
      void wait();
      void post( uint32 count );

      uintptr             handle; // the OS's; not used on Linux
      std::atomic<uint32> posts;  // only used on Linux
    };
  } // namespace os
} // namespace styx

#if defined( _WIN32 )
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _mm_pause, __yield
#endif

namespace styx {
  namespace os {
    namespace helpers {
      inline unsigned long __stdcall thread_main( void *p ) {
        const thread *t = static_cast<const thread *>( p );
        t->fn( t->data );
        return 0;
      }
    } // namespace helpers

    inline bool start_thread( thread &t ) {
      t.handle = reinterpret_cast<uintptr>(
        CreateThread( nullptr, 0, helpers::thread_main, &t, 0, nullptr )
      );
      return t.handle != 0;
    }

    inline void join_thread( thread &t ) {
      WaitForSingleObject( reinterpret_cast<void *>( t.handle ), helpers::win32_infinite );
      CloseHandle( reinterpret_cast<void *>( t.handle ) );
    }

    namespace helpers {
      inline cpu_set own_cpus() {
        styx_win32_size own = 0, all = 0;
        GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
        cpu_set s = {};
        s.bits[0] = own;
        return s;
      }

      // Which CPUs share what, as Windows tells it: asked once for a whole search.
      struct topology {
        win32_processor_info info[512]; // 64 CPUs at most, and what they share
        uint32               count;
      };
      inline topology read_topology() {
        topology      t;
        unsigned long bytes = sizeof( t.info );
        if( !GetLogicalProcessorInformation(
              reinterpret_cast<struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION *>( t.info ), &bytes
            ) ) {
          bytes = 0;
        }
        t.count = uint32( bytes / sizeof( t.info[0] ) );
        return t;
      }

      // The CPUs that share this one's core, with itself.
      inline cpu_set siblings_of( uint32 cpu, const topology &t ) {
        const styx_win32_size bit = styx_win32_size( 1 ) << cpu;
        cpu_set               s   = {};
        s.bits[0]                 = bit;
        for( uint32 i = 0; i < t.count; ++i ) {
          if( t.info[i].relation == 0 && ( t.info[i].cpus & bit ) != 0 ) {
            s.bits[0] = t.info[i].cpus;
          }
        }
        return s;
      }
    } // namespace helpers

    inline uint32 cpu_count() {
      uint32 n = 0;
      for( uint64 own = helpers::own_cpus().bits[0]; own != 0; own &= own - 1 ) {
        ++n;
      }
      return n != 0 ? n : 1;
    }

    inline cpu_set stay_on( const cpu_set &cpus ) {
      cpu_set before = {};
      if( cpus.bits[0] != 0 ) {
        before.bits[0] =
          SetThreadAffinityMask( GetCurrentThread(), styx_win32_size( cpus.bits[0] ) );
      }
      return before;
    }

    inline void set_priority( priority p ) {
      const int levels[] = { 0, helpers::win32_priority_lowest, helpers::win32_priority_highest };
      SetThreadPriority( GetCurrentThread(), levels[p] );
    }

    inline semaphore::semaphore()
    : handle( reinterpret_cast<uintptr>( CreateSemaphoreA( nullptr, 0, 0x7fffffff, nullptr ) ) ),
      posts( 0 ) {}
    inline semaphore::~semaphore() { CloseHandle( reinterpret_cast<void *>( handle ) ); }
    inline void semaphore::wait() {
      WaitForSingleObject( reinterpret_cast<void *>( handle ), helpers::win32_infinite );
    }
    inline void semaphore::post( uint32 count ) {
      ReleaseSemaphore( reinterpret_cast<void *>( handle ), long( count ), nullptr );
    }
  } // namespace os
} // namespace styx

#else
#include <pthread.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>

#if defined( __APPLE__ )
#include <mach/mach.h>
#include <mach/semaphore.h>
#include <sys/sysctl.h>
#elif defined( __linux__ )
#include <fcntl.h>
#include <linux/futex.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#else
#error "styx: no semaphore for this system; add it to os/thread.inl"
#endif

namespace styx {
  namespace os {
    static_assert( sizeof( pthread_t ) <= sizeof( uintptr ), "thread::handle holds it" );

    namespace helpers {
      inline void *thread_main( void *p ) {
        const thread *t = static_cast<const thread *>( p );
        t->fn( t->data );
        return nullptr;
      }
    } // namespace helpers

    inline bool start_thread( thread &t ) {
      pthread_t h;
      if( pthread_create( &h, nullptr, helpers::thread_main, &t ) != 0 ) {
        t.handle = 0;
        return false;
      }
      std::memcpy( &t.handle, &h, sizeof( h ) );
      return true;
    }

    inline void join_thread( thread &t ) {
      pthread_t h;
      std::memcpy( &h, &t.handle, sizeof( h ) );
      pthread_join( h, nullptr );
    }

#if defined( __APPLE__ )
    inline uint32 cpu_count() {
      const long n = sysconf( _SC_NPROCESSORS_ONLN );
      return n > 0 ? uint32( n ) : 1;
    }

    inline uint32 core_count() {
      int    n     = 0;
      size_t bytes = sizeof( n );
      return sysctlbyname( "hw.physicalcpu", &n, &bytes, nullptr, 0 ) == 0 && n > 0 ? uint32( n ) :
                                                                                      cpu_count();
    }
    inline cpu_set core_cpus( uint32 ) { return cpu_set{}; }
    inline cpu_set stay_on( const cpu_set & ) { return cpu_set{}; }

    inline void set_priority( priority ) {}

    static_assert( sizeof( semaphore_t ) <= sizeof( uintptr ), "semaphore::handle holds it" );

    inline semaphore::semaphore() : handle( 0 ), posts( 0 ) {
      semaphore_t s = 0;
      semaphore_create( mach_task_self(), &s, SYNC_POLICY_FIFO, 0 );
      handle = uintptr( s );
    }
    inline semaphore::~semaphore() { semaphore_destroy( mach_task_self(), semaphore_t( handle ) ); }
    inline void semaphore::wait() {
      while( semaphore_wait( semaphore_t( handle ) ) == KERN_ABORTED ) { // by a signal
      }
    }
    inline void semaphore::post( uint32 count ) {
      for( uint32 i = 0; i < count; ++i ) {
        semaphore_signal( semaphore_t( handle ) );
      }
    }
#else
    inline uint32 cpu_count() {
      cpu_set_t own;
      CPU_ZERO( &own );
      if( sched_getaffinity( 0, sizeof( own ), &own ) == 0 && CPU_COUNT( &own ) > 0 ) {
        return uint32( CPU_COUNT( &own ) );
      }
      const long n = sysconf( _SC_NPROCESSORS_ONLN ); // more CPUs than a cpu_set_t holds
      return n > 0 ? uint32( n ) : 1;
    }

    static_assert( sizeof( cpu_set ) == sizeof( cpu_set_t ), "one is copied to the other" );

    namespace helpers {
      inline cpu_set own_cpus() {
        cpu_set_t own;
        cpu_set   s = {};
        if( sched_getaffinity( 0, sizeof( own ), &own ) == 0 ) {
          std::memcpy( &s, &own, sizeof( s ) );
        }
        return s;
      }

      struct topology {}; // each CPU has a file of its own, read when it is asked for
      inline topology read_topology() { return {}; }

      // The CPUs that share this one's core, with itself; from a list such as "0,16" or "0-1".
      inline cpu_set siblings_of( uint32 cpu, const topology & ) {
        cpu_set s = {};
        char    text[256];
        std::snprintf(
          text, sizeof( text ), "/sys/devices/system/cpu/cpu%u/topology/thread_siblings_list", cpu
        );
        const int     file = ::open( text, O_RDONLY | O_CLOEXEC );
        const ssize_t n    = file >= 0 ? ::read( file, text, sizeof( text ) ) : 0;
        if( file >= 0 ) {
          ::close( file );
        }
        uint32 from = 0, now = 0;
        bool   digits = false, range = false;
        for( ssize_t i = 0; i <= n; ++i ) {
          const char c = i < n ? text[i] : ',';
          if( c >= '0' && c <= '9' ) {
            now    = digits ? now * 10 + uint32( c - '0' ) : uint32( c - '0' );
            digits = true;
            continue;
          }
          if( digits && c == '-' ) {
            from  = now;
            range = true;
          } else if( digits ) {
            for( uint32 k = range ? from : now; k <= now && k < 1024; ++k ) {
              s.bits[k / 64] |= uint64( 1 ) << ( k % 64 );
            }
            range = false;
          }
          digits = false;
        }
        s.bits[cpu / 64] |= uint64( 1 ) << ( cpu % 64 );
        return s;
      }
    } // namespace helpers

    inline cpu_set stay_on( const cpu_set &cpus ) {
      const cpu_set before = helpers::own_cpus();
      cpu_set_t     s;
      std::memcpy( &s, &cpus, sizeof( s ) );
      if( CPU_COUNT( &s ) == 0 || sched_setaffinity( 0, sizeof( s ), &s ) != 0 ) {
        return cpu_set{};
      }
      return before;
    }

    inline void set_priority( priority p ) {
      const int levels[] = { 0, 10, -5 }; // nice values, which Linux has per thread
      setpriority( PRIO_PROCESS, id_t( syscall( SYS_gettid ) ), levels[p] );
    }

    inline semaphore::semaphore() : handle( 0 ), posts( 0 ) {}
    inline semaphore::~semaphore() {}
    inline void semaphore::wait() {
      uint32 seen = posts.load( std::memory_order_relaxed );
      for( ;; ) {
        while( seen != 0 ) {
          if(
            posts.compare_exchange_weak(
              seen, seen - 1, std::memory_order_acquire, std::memory_order_relaxed
            )
          ) {
            return;
          }
        }
        // Returns at once if there was a post since.
        syscall( SYS_futex, &posts, FUTEX_WAIT_PRIVATE, 0, nullptr, nullptr, 0 );
        seen = posts.load( std::memory_order_relaxed );
      }
    }
    inline void semaphore::post( uint32 count ) {
      posts.fetch_add( count, std::memory_order_release );
      syscall( SYS_futex, &posts, FUTEX_WAKE_PRIVATE, count, nullptr, nullptr, 0 );
    }
#endif
  } // namespace os
} // namespace styx
#endif

namespace styx {
  namespace os {
#if !defined( __APPLE__ )
    namespace helpers {
      inline bool has_cpu( const cpu_set &s, uint32 cpu ) {
        return ( s.bits[cpu / 64] >> ( cpu % 64 ) & 1 ) != 0;
      }

      struct core {
        cpu_set cpus;
        uint32  below; // how many cores come before it; all of them when there is no such core
      };

      inline core find_core( uint32 index ) {
        core           c      = { {}, 0 };
        cpu_set        left   = own_cpus();
        const topology shares = read_topology();
        for( uint32 cpu = 0; cpu < 1024; ++cpu ) {
          if( !has_cpu( left, cpu ) ) {
            continue;
          }
          cpu_set shared = siblings_of( cpu, shares );
          for( uint32 i = 0; i < 16; ++i ) {
            shared.bits[i] &= left.bits[i];
            left.bits[i] &= ~shared.bits[i];
          }
          if( c.below == index ) {
            c.cpus = shared;
            return c;
          }
          ++c.below;
        }
        return c;
      }
    } // namespace helpers

    inline uint32 core_count() {
      const uint32 n = helpers::find_core( ~0u ).below;
      return n != 0 ? n : cpu_count();
    }
    inline cpu_set core_cpus( uint32 core ) { return helpers::find_core( core ).cpus; }
#endif

    inline void pause() {
#if defined( __aarch64__ )
      __asm__ __volatile__( "isb" ); // yield does nothing on most ARM cores
#elif defined( _M_ARM64 )
      __isb( _ARM64_BARRIER_SY );
#elif defined( __clang__ ) || defined( __GNUC__ )
      __builtin_ia32_pause();
#elif defined( _MSC_VER )
      _mm_pause();
#else
#error "styx: no pause for this compiler; add it to os/thread.inl"
#endif
    }
  } // namespace os
} // namespace styx

#endif // STYX_LAYER_OS

#ifndef STYX_LAYER_MEMORY
#define STYX_LAYER_MEMORY

// styx::mem: memory for styx's higher-level code. styx never allocates behind the caller's back;
// code that needs memory takes it from an arena the caller owns.


#include <cstddef>
#include <cstdint>


#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace styx {
  namespace mem {
    class memory_tracker;
    struct arena_state;

    // An arena's place in its memory_tracker's list of arenas: the list runs through the
    // arenas' own states (an intrusive doubly linked list), so a tracker allocates nothing.
    // All null when the arena isn't tracked.
    struct arena_link {
      memory_tracker *tracker;
      arena_state    *prev;
      arena_state    *next;
    };

    // The state every arena kind has, and all that a push and a reset need: a plain struct held
    // as a member by each arena class. The shared code is the free functions in
    // helpers/arena_helpers.inl (namespace helpers, not part of the API), so the arena classes
    // are thin and share no base class. The struct is visible only because the refs point at
    // it; use the arena classes' members, not its fields.
    //
    // Everything in an arena has one lifetime: it is pushed during one phase and dies together
    // at the next reset, unless pop() ends the last pushes early.
    //
    // pop( bytes ) rewinds the position by `bytes`: a partial reset of the last pushes, whose
    // memory the next pushes reuse. It returns false, changing nothing, when fewer bytes are in
    // use. It keeps the memory (committed pages stay committed) and
    // isn't counted as a reset. It is not thread safe: it pops whatever was pushed last, so on
    // an arena shared between users it suits one owner rewinding its own pushes, with nothing
    // pushed after them. A push's alignment padding stays below the popped bytes, so popping
    // exactly what a push asked for undoes it but for that padding.
    //
    // It starts on a cache line of its own and fills whole ones, so arenas side by side, such as
    // one per thread, never share a line that one thread writes and another reads. What a push and
    // a pop use comes first, all in that line.
    struct alignas( 64 ) arena_state {
      char *data;       // first usable byte
      usize pos;        // bytes in use
      usize end;        // bytes usable now (committed); a push past it takes the slow path
      usize data_align; // the largest power of two data is a multiple of (0: no data);
                        // a push aligned to at most this aligns pos alone
      usize high;       // the most pos was before any rewind; the peak is max( high, pos )
      usize cap;        // bytes it can ever hold; end < cap means it can grow
      usize step;       // bytes committed per grow (unused while end == cap)
      usize initial;    // bytes kept committed by reset_and_decommit (growing only)
      usize reserved;   // bytes reserved from the OS, for release (0: not the arena's own)
      usize lead;       // bytes from the reservation's start to data (an alignment above
                        // the reserve granularity); release frees from data - lead
      usize resets;     // resets and releases so far (not pops), so a collection can check under
                        // STYX_MEM_CHECK that its memory hasn't been reset under it
      arena_link link;  // its tracker's list, if tracked
      // pos, end and high are written with relaxed atomic stores, so a memory_tracker may read
      // them from another thread while the arena is pushed to.
    };
  } // namespace mem
} // namespace styx

#include <cstddef>


// Included by arena.h after arena_state: memory_tracker needs only a pointer to it.

namespace styx {
  namespace mem {
    struct arena_state;
    namespace helpers {
      struct tracker_list;
    }

    // One arena's numbers, in bytes, read when asked.
    struct arena_stats {
      usize in_use;    // bytes pushed since the last reset (pos)
      usize peak;      // the most in use at any time since creation (exact)
      usize committed; // bytes committed from the OS and usable (0 for a buffer arena)
      usize reserved;  // bytes of address space reserved from the OS (0 for a buffer arena)
    };

    // The sums over a tracker's arenas, from its last update(). The sums are exact at the moment
    // of the update; their _peak fields are the largest sums seen by any update so far, so a
    // peak that rises and falls between two updates is missed. `peaks` is the sum of the arenas'
    // own exact peaks: at least the true peak of `in_use`, more if the arenas peaked at
    // different times.
    struct memory_report {
      usize arenas;
      usize in_use, in_use_peak;
      usize peaks;
      usize committed, committed_peak;
      usize reserved, reserved_peak;
    };

    // Memory statistics for a set of arenas, by polling: the arenas count nothing, and update()
    // reads each tracked arena's position, committed and reserved bytes and its peak. Give a
    // tracker to an arena's constructor (the optional last parameter) to track it; several
    // trackers give usage per subsystem. An arena is in at most one tracker, keeps its place
    // through moves (a moved-to arena takes the moved-from one's place; move assignment drops
    // the target's old arena from its tracker), and leaves on destruction or release().
    //
    // The tracked arenas form a list through their own states (an intrusive doubly linked list,
    // arena_link), so a tracker allocates nothing and can live anywhere, the stack included. It
    // can't be copied. A move hands its arenas and last report to the new tracker (it walks the
    // list to point each arena at it) and leaves the old one empty; move assignment first lets go
    // of the target's own arenas. So a struct holding a tracker and its arenas can be moved
    // (declare the tracker before the arenas: their constructors use it). Destroying a tracker
    // first leaves its arenas untracked and usable.
    //
    // Threads: update(), and every construction, move, release and destruction of the tracked
    // arenas, happen on one thread. Pushes, resets and grows may happen on any thread (one at a
    // time per arena, as always) while update() runs: the arenas write what it reads with
    // relaxed atomic stores, and it reads with relaxed atomic loads, so a push costs the same
    // as without tracking.
    class memory_tracker {
      public:
      memory_tracker() = default;
      ~memory_tracker();
      memory_tracker( const memory_tracker & )            = delete;
      memory_tracker &operator=( const memory_tracker & ) = delete;
      memory_tracker( memory_tracker &&other ) noexcept;
      memory_tracker &operator=( memory_tracker &&other ) noexcept;

      // Reads every tracked arena, updates the report and returns it.
      memory_report update();
      // The report of the last update() (all zeros before the first).
      memory_report report() const { return last_; }
      // Calls f( const arena_stats & ) for each tracked arena, read now.
      template <class F> void for_each( F f ) const;

      private:
      friend struct helpers::tracker_list;
      arena_state  *head_ = nullptr;
      memory_report last_ = {};
    };
  } // namespace mem
} // namespace styx

namespace styx {
  namespace mem {

    // A non-owning handle to any arena, for functions that push into memory the caller owns.
    // It can push but not reset: the lifetime belongs to the arena's owner. It points at the
    // state inside its arena object, so it is valid while that object lives, and must not be
    // kept across a move of the arena (the moved-from arena is empty, so a push through such a
    // ref fails as on a full arena while the source exists).
    class arena_ref {
      public:
      explicit arena_ref( arena_state &s ) : s_( &s ) {}

      // `size` bytes aligned to `align` (a power of two). push_bytes never returns null: on a
      // full arena it reports through STYX_MEM_FAIL and aborts. try_push_bytes returns nullptr
      // instead. The _zeroed forms zero the bytes; the others leave them as they were.
      void *push_bytes( usize size, usize align );
      void *try_push_bytes( usize size, usize align );
      void *push_bytes_zeroed( usize size, usize align );
      void *try_push_bytes_zeroed( usize size, usize align );

      // Objects of a trivially destructible T, aligned to alignof( T ) and constructed in place
      // (the same as the typed arenas' pushes): push<T>() default-initialises one, push( value )
      // copies value, push_array<T>( n ) makes n in a row, push_array( values, n ) copies n from
      // values. The _zeroed forms zero the bytes first; the try_ forms return nullptr when the
      // arena is full.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( usize n );
      template <class T> T *push_array( const T *values, usize n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( usize n );
      template <class T> T *try_push_array( const T *values, usize n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( usize n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( usize n );

      // Resizes the block at p, `old_size` bytes, to `new_size` bytes in place, when it is the
      // arena's last push (it ends at the position) and the new size fits (a growing arena
      // commits more if it must). True when it did; false changes nothing, and the caller
      // pushes a new block and copies. Shrinking the last block always succeeds. This is how
      // a collection grows without copying while nothing has been pushed after it.
      bool resize_last( void *p, usize old_size, usize new_size );

      usize pos() const;
      usize capacity() const;
      usize high_water() const; // the most bytes in use at any time since creation
      bool  pop( usize bytes ); // ends the last `bytes` pushed; see arena_state

      // How many times the arena has been reset or released: a collection that keeps the count
      // from when it was made can check, under STYX_MEM_CHECK, that its memory is still valid.
      usize reset_count() const;

      // Whether both refs push into the same arena: for functions that need their work memory
      // apart from their output.
      bool same_arena( const arena_ref &other ) const;

      private:
      arena_state *s_;
    };

    // An arena over memory the caller owns (a static buffer, the stack, memory from another
    // allocator). It never frees that memory and never grows; the whole buffer is usable.
    class buffer_arena {
      public:
      buffer_arena( void *memory, usize bytes, memory_tracker *tracker = nullptr );
      ~buffer_arena(); // lets go of the buffer (and unpoisons it under STYX_MEM_POISON)
      buffer_arena( const buffer_arena & )            = delete;
      buffer_arena &operator=( const buffer_arena & ) = delete;
      buffer_arena( buffer_arena &&other ) noexcept;
      buffer_arena &operator=( buffer_arena &&other ) noexcept;

      void *push_bytes( usize size, usize align );
      void *try_push_bytes( usize size, usize align );
      void *push_bytes_zeroed( usize size, usize align );
      void *try_push_bytes_zeroed( usize size, usize align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( usize n );
      template <class T> T *push_array( const T *values, usize n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( usize n );
      template <class T> T *try_push_array( const T *values, usize n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( usize n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( usize n );

      usize pos() const;
      usize capacity() const;
      usize high_water() const; // the most bytes in use at any time since creation
      void  reset();            // ends the lifetime of everything in it; O(1)
      bool  pop( usize bytes ); // ends the last `bytes` pushed; see arena_state
      void  release();          // lets go of the buffer (the caller still owns it); then empty
            operator arena_ref();

      private:
      arena_state s_;
    };

    // Where an arena's memory goes when it must sit at a known address: exactly `address`, which
    // must be a multiple of os::info().reserve_granularity (64 KiB on Windows, a page elsewhere)
    // and of the arena's alignment. The arena's first byte is then `address`. For memory that a
    // later run restores at the same address; os::reserve_at says which range is likely free.
    struct place_at {
      void *address;
    };

    struct placed_fixed_arena;
    struct placed_growing_arena;

    // An arena of `bytes` taken from the OS at creation (reserved and committed at once) and
    // given back by the destructor or release(). It never grows. The OS hands out whole pages,
    // so it takes `bytes` rounded up to the page size; capacity() is `bytes`. If the OS refuses
    // the memory, construction reports through STYX_MEM_FAIL and aborts.
    class fixed_arena {
      public:
      explicit fixed_arena( usize bytes, memory_tracker *tracker = nullptr );
      // At `at.address`; an address in use or misaligned is reported through STYX_MEM_FAIL, then
      // abort, as any refusal. try_place reports it instead.
      fixed_arena( place_at at, usize bytes, memory_tracker *tracker = nullptr );
      // As the constructor at an address, but a refusal returns an empty arena and placed false.
      static placed_fixed_arena try_place(
        place_at at, usize bytes, memory_tracker *tracker = nullptr
      );
      ~fixed_arena();
      fixed_arena( const fixed_arena & )            = delete;
      fixed_arena &operator=( const fixed_arena & ) = delete;
      fixed_arena( fixed_arena &&other ) noexcept;
      fixed_arena &operator=( fixed_arena &&other ) noexcept;

      void *push_bytes( usize size, usize align );
      void *try_push_bytes( usize size, usize align );
      void *push_bytes_zeroed( usize size, usize align );
      void *try_push_bytes_zeroed( usize size, usize align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( usize n );
      template <class T> T *push_array( const T *values, usize n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( usize n );
      template <class T> T *try_push_array( const T *values, usize n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( usize n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( usize n );

      usize pos() const;
      usize capacity() const;
      usize high_water() const; // the most bytes in use at any time since creation
      void  reset();            // ends the lifetime of everything in it; O(1), keeps the memory
      bool  pop( usize bytes ); // ends the last `bytes` pushed; see arena_state
      void  release();          // gives the memory back to the OS now; then empty
            operator arena_ref();

      private:
      explicit fixed_arena( const arena_state &s, memory_tracker *tracker );
      arena_state s_;
    };

    // fixed_arena::try_place's result: the arena, and whether it got its address (when not,
    // the arena is empty and holds no memory).
    struct placed_fixed_arena {
      fixed_arena arena;
      bool        placed;
    };

    // An arena over `cap` bytes of address space reserved from the OS at creation, committed as
    // it fills: `initial` bytes at creation, then at least `step` bytes at a time as pushes pass
    // the committed end. All three are the caller's choice, with no defaults: `initial` is what
    // the arena is expected to hold (so a known fill doesn't grow step by step), `cap` the most
    // it may ever hold. initial <= cap, and step > 0 when initial < cap.
    //
    // All sizes are in bytes, so they mean the same on every platform (pages are 4 KiB on x64,
    // 16 KiB on Apple Silicon, 64 KiB on some ARM Linux). The OS commits whole pages, so
    // `initial` and `step` are rounded up to the page size; that wastes nothing, since every
    // committed byte below `cap` can be pushed. A small step only costs more OS calls (one per
    // grow); committed pages take RAM only when first written. Bad sizes, or an OS that refuses the
    // reserve or the initial commit, are reported through STYX_MEM_FAIL, then abort. The memory
    // never moves, so pointers into it stay valid as it grows. Given back by the destructor or
    // release().
    class growing_arena {
      public:
      growing_arena( usize initial, usize step, usize cap, memory_tracker *tracker = nullptr );
      // At `at.address` (see fixed_arena's); `cap` bytes from there are reserved.
      growing_arena(
        place_at at, usize initial, usize step, usize cap, memory_tracker *tracker = nullptr
      );
      // As the constructor at an address, but a refusal by the OS returns an empty arena and
      // placed false (bad sizes still abort).
      static placed_growing_arena try_place(
        place_at at, usize initial, usize step, usize cap, memory_tracker *tracker = nullptr
      );
      ~growing_arena();
      growing_arena( const growing_arena & )            = delete;
      growing_arena &operator=( const growing_arena & ) = delete;
      growing_arena( growing_arena &&other ) noexcept;
      growing_arena &operator=( growing_arena &&other ) noexcept;

      void *push_bytes( usize size, usize align );
      void *try_push_bytes( usize size, usize align );
      void *push_bytes_zeroed( usize size, usize align );
      void *try_push_bytes_zeroed( usize size, usize align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( usize n );
      template <class T> T *push_array( const T *values, usize n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( usize n );
      template <class T> T *try_push_array( const T *values, usize n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( usize n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( usize n );

      usize pos() const;
      usize capacity() const;
      usize committed() const;    // bytes usable without another commit
      usize high_water() const;   // the most bytes in use at any time since creation
      void  reset();              // ends the lifetime of everything in it; O(1), keeps commits
      bool  pop( usize bytes );   // ends the last `bytes` pushed; see arena_state
      void  reset_and_decommit(); // reset, and give the pages above `initial` back to the OS
      void  release();            // gives the memory back to the OS now; then empty
            operator arena_ref();

      private:
      explicit growing_arena( const arena_state &s, memory_tracker *tracker );
      arena_state s_;
    };

    // growing_arena::try_place's result, as placed_fixed_arena.
    struct placed_growing_arena {
      growing_arena arena;
      bool          placed;
    };
  } // namespace mem
} // namespace styx

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif

// STYX_MEM_FAIL( msg ) reports an arena that can't give what was asked (a push on a full arena,
// an OS that refuses memory). By default it prints the message to stderr. Define it before
// including styx to report another way (a log, a breakpoint); it may return: the arena code
// aborts right after it, since it has no memory to hand out. A hook that throws or longjmps
// never comes back, so that works too.
#ifndef STYX_MEM_FAIL
#define STYX_MEM_FAIL( msg ) ::styx::mem::helpers::report( msg )
#endif

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <cstddef>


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

// The arenas' shared code (namespace styx::mem::helpers, not part of the API): the push, grow,
// reset and release logic over an arena_state, and the OS setup of each kind. The arena classes
// in arena.h are thin one-line calls into these. Code outside styx::mem calls them at its own
// risk: they may change without notice.

// STYX_MEM_POISON (opt-in, any build): keep the memory at and above an arena's position from
// being used by mistake. Built with AddressSanitizer, the arenas poison [pos, end): pushes
// unpoison what they hand out, a reset or rewind poisons what it frees, a grow poisons the new
// pages, and any access above the position is reported with its stack. Without ASan, a reset or
// rewind fills what it frees with 0xDD, so a stale read shows obvious garbage. Without
// STYX_MEM_POISON the hooks below are empty and a reset is one store.
// STYX_MEM_ASAN is set here (not by the user) when both are on.
#if defined( STYX_MEM_POISON ) && !defined( STYX_MEM_ASAN )
#if defined( __SANITIZE_ADDRESS__ )
#define STYX_MEM_ASAN 1
#elif defined( __has_feature )
#if __has_feature( address_sanitizer )
#define STYX_MEM_ASAN 1
#endif
#endif
#endif
#if defined( STYX_MEM_ASAN )
#include <sanitizer/asan_interface.h>
#endif
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // __iso_volatile_load64 / store64
#endif

namespace styx {
  namespace mem {
    namespace helpers {
      inline void report( const char *msg ) {
        std::fputs( msg, stderr );
        std::fputc( '\n', stderr );
        std::fflush( stderr );
      }

      // abort() without MSVC's debug-runtime dialog and crash report, as the alignment check's
      // align_fail does; the program ends with exit code 3 as on a plain abort().
      [[noreturn]] inline void abort_quietly() {
#if defined( _MSC_VER )
        _set_abort_behavior( 0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT );
#endif
        std::abort();
      }

      // The fields a memory_tracker polls (pos, end, high) are written with a relaxed atomic
      // store and read by the tracker with a relaxed atomic load, through compiler intrinsics
      // (no <atomic>: the state stays a plain copyable struct). On x86-64 and ARM64 both are
      // plain moves; they only make a read from another thread well-defined.
      static_assert( sizeof( usize ) == 8, "the relaxed stores are 64-bit" );
      inline void store_relaxed( usize &field, usize value ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        __iso_volatile_store64(
          reinterpret_cast<volatile long long *>( &field ), static_cast<long long>( value )
        );
#else
        __atomic_store_n( &field, value, __ATOMIC_RELAXED );
#endif
      }
      inline usize load_relaxed( const usize &field ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        return static_cast<usize>(
          __iso_volatile_load64( reinterpret_cast<const volatile long long *>( &field ) )
        );
#else
        return __atomic_load_n( &field, __ATOMIC_RELAXED );
#endif
      }

      // The most bytes the arena has held: high keeps the peaks of earlier fills (rewind_to
      // records them), pos is the current one.
      inline usize high_water( const arena_state &s ) { return s.pos > s.high ? s.pos : s.high; }

      // The byte a reset fills freed memory with under STYX_MEM_POISON without ASan.
      constexpr unsigned char poison_fill = 0xDD;

      // The poison hooks (see STYX_MEM_POISON above); empty without it.

      // [p, p + n) is no longer in use: poisoned under ASan, filled with poison_fill without.
      inline void poison_freed( char *p, usize n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#elif defined( STYX_MEM_POISON )
        set( p, uint8( poison_fill ), n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is new, not yet pushed memory: poisoned under ASan (it is fresh, so nothing
      // to fill without).
      inline void poison_new( char *p, usize n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is handed out by a push, or given back to its owner (a released buffer, OS
      // memory about to be released): unpoisoned under ASan.
      inline void unpoison( char *p, usize n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_UNPOISON_MEMORY_REGION( p, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // The state of an arena that owns nothing: a moved-from or released one. end == cap == 0,
      // so every push takes the slow path and finds it full. The make_ functions start from it
      // and set the fields they need.
      inline arena_state empty_state() {
        return arena_state{}; // every field zero or null
      }

      // A memory_tracker's list of arenas (memory_tracker.h), run through the arenas' own states:
      // the arena classes call these from their constructors, moves, release and destructor,
      // the tracker from its destructor. All on the tracker's thread.
      struct tracker_list {
        // Puts s at the head of t's list; nothing when t is null.
        static void link( arena_state &s, memory_tracker *t ) {
          if( t == nullptr ) {
            return;
          }
          s.link = arena_link{ t, nullptr, t->head_ };
          if( t->head_ != nullptr ) {
            t->head_->link.prev = &s;
          }
          t->head_ = &s;
        }
        // Takes s out of its tracker's list, if it is in one.
        static void unlink( arena_state &s ) {
          memory_tracker *t = s.link.tracker;
          if( t == nullptr ) {
            return;
          }
          if( s.link.prev != nullptr ) {
            s.link.prev->link.next = s.link.next;
          } else {
            t->head_ = s.link.next;
          }
          if( s.link.next != nullptr ) {
            s.link.next->link.prev = s.link.prev;
          }
          s.link = arena_link{ nullptr, nullptr, nullptr };
        }
        // s is a copy of a tracked state at a new address (a move): its neighbours, or the
        // tracker's head, now point at s instead of the old address.
        static void moved_to( arena_state &s ) {
          memory_tracker *t = s.link.tracker;
          if( t == nullptr ) {
            return;
          }
          if( s.link.prev != nullptr ) {
            s.link.prev->link.next = &s;
          } else {
            t->head_ = &s;
          }
          if( s.link.next != nullptr ) {
            s.link.next->link.prev = &s;
          }
        }
        // t has taken over another tracker's list (a move): every arena in it now points at t.
        static void adopt( memory_tracker &t ) {
          for( arena_state *s = t.head_; s != nullptr; s = s->link.next ) {
            s->link.tracker = &t;
          }
        }
        // Every arena in t's list leaves it (t is being destroyed, or move-assigned to).
        static void clear( memory_tracker &t ) {
          arena_state *s = t.head_;
          while( s != nullptr ) {
            arena_state *next = s->link.next;
            s->link           = arena_link{ nullptr, nullptr, nullptr };
            s                 = next;
          }
          t.head_ = nullptr;
        }
      };

      // A move constructor's body: `to` was copied from `from`; it takes from's place in its
      // tracker's list, and from is left empty.
      inline void moved( arena_state &to, arena_state &from ) {
        tracker_list::moved_to( to );
        from = empty_state();
      }

      inline void release( arena_state &s );

      // A move assignment: the old state of `to` ends (released, and out of its tracker), then
      // `to` takes `from`'s state and its place in its tracker's list.
      inline void move_assign( arena_state &to, arena_state &from ) {
        if( &to == &from ) {
          return;
        }
        release( to );
        to = from;
        moved( to, from );
      }

      // The position the next push aligned to `align` starts at. Aligns the real address, so
      // memory that doesn't start aligned (a buffer_arena's) still gives aligned pushes.
      // The largest power of two p is a multiple of (0 for nullptr): an arena's data_align.
      inline usize address_align( const void *p ) {
        const uintptr a = reinterpret_cast<uintptr>( p );
        return usize( a & ( ~a + 1 ) );
      }

      // The first position at or after pos whose address is a multiple of `align`. When the
      // data is aligned at least as much (the usual case: OS arenas start on a page), aligning
      // pos is enough; only a larger alignment needs the data's address. Keeping the address
      // out of the usual case takes two operations off the chain from one push's pos to the
      // next (explorations/arena_push).
      STYX_NOINLINE inline usize aligned_pos_by_address( const arena_state &s, usize align ) {
        const uintptr base    = reinterpret_cast<uintptr>( s.data );
        const uintptr mask    = uintptr( align - 1 );
        const uintptr aligned = ( base + s.pos + mask ) & ~mask;
        return usize( aligned - base );
      }
      inline usize aligned_pos( const arena_state &s, usize align ) {
        if( !STYX_LIKELY( align <= s.data_align ) ) {
          return aligned_pos_by_address( s, align ); // rare: kept out of the push's code
        }
        const usize mask = align - 1;
        return ( s.pos + mask ) & ~mask;
      }

      // Whether `size` bytes from `start` on end at or below `end`: an arena's `end` for what is
      // usable now, its `cap` for what would be if it grew all the way.
      inline bool fits( usize start, usize size, usize end ) {
        return start <= end && size <= end - start;
      }

      inline usize round_up( usize n, usize to ) { return ( n + to - 1 ) / to * to; }

      // Commits more of the reserve so that `end` reaches at least `needed`: a whole `step` at
      // least, or what the push needs if that is more, never past `cap`. `end` is a whole number
      // of pages until it reaches `cap`, so the commit starts on a page. False if the OS refuses.
      inline bool grow( arena_state &s, usize needed ) {
        const usize page = os::info().page_size;
        usize       to   = s.end + s.step;
        if( to < needed ) {
          to = round_up( needed, page );
        }
        if( to > s.reserved ) {
          to = s.reserved;
        }
        if( !os::commit( s.data + s.end, to - s.end ) ) {
          return false;
        }
        const usize old_end = s.end;
        store_relaxed( s.end, to < s.cap ? to : s.cap );
        poison_new( s.data + old_end, s.end - old_end );
        return true;
      }

      // The slow path: the push doesn't fit in what is usable now. An arena with end < cap
      // grows; the fixed kinds (end == cap) are full. nullptr when the push doesn't fit below
      // cap or the OS refuses the commit.
      STYX_NOINLINE inline void *push_slow( arena_state &s, usize size, usize align ) {
        const usize start = aligned_pos( s, align );
        if( s.end == s.cap || !fits( start, size, s.cap ) || !grow( s, start + size ) ) {
          return nullptr;
        }
        store_relaxed( s.pos, start + size );
        unpoison( s.data + start, size );
        return s.data + start;
      }

      [[noreturn]] STYX_NOINLINE inline void push_fail(
        const arena_state &s, usize size, usize align, const char *kind
      ) {
        char msg[256];
        if( s.end < s.cap && fits( aligned_pos( s, align ), size, s.cap ) ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: %s: the OS refused to commit memory for a push of %zu bytes (align %zu) at "
            "position %zu",
            kind, size, align, s.pos
          );
        } else {
          std::snprintf(
            msg, sizeof msg, "styx: %s full: push of %zu bytes (align %zu) at position %zu of %zu",
            kind, size, align, s.pos, s.cap
          );
        }
        STYX_MEM_FAIL( msg );
        abort_quietly();
      }

      // `size` bytes aligned to `align` (a power of two), or nullptr when the arena is full.
      inline void *try_push( arena_state &s, usize size, usize align ) {
        const usize start = aligned_pos( s, align );
        if( STYX_LIKELY( fits( start, size, s.end ) ) ) {
          store_relaxed( s.pos, start + size );
          unpoison( s.data + start, size );
          return s.data + start;
        }
        return push_slow( s, size, align );
      }

      // As try_push, but never null: a full arena is reported through STYX_MEM_FAIL, then abort.
      inline void *push( arena_state &s, usize size, usize align, const char *kind ) {
        const usize start = aligned_pos( s, align );
        if( STYX_LIKELY( fits( start, size, s.end ) ) ) {
          store_relaxed( s.pos, start + size );
          unpoison( s.data + start, size );
          return s.data + start;
        }
        void *p = push_slow( s, size, align );
        if( p == nullptr ) {
          push_fail( s, size, align, kind );
        }
        return p;
      }

      inline void *zeroed( void *p, usize size ) {
        if( p != nullptr ) {
          set( p, 0, size );
        }
        return p;
      }

      // Moves the position down to `pos` (at or below it), freeing what was above, without
      // counting a reset: rewind_to and resize_last share it.
      inline void lower_pos( arena_state &s, usize pos ) {
        if( pos < s.pos ) {
          poison_freed( s.data + pos, s.pos - pos );
        }
        if( s.pos > s.high ) {
          store_relaxed( s.high, s.pos ); // the fill being rewound may be the peak
        }
        store_relaxed( s.pos, pos );
      }

      // Moves the position back to `pos`, ending the lifetime of everything above it, and counts
      // a reset. reset() is rewind_to( s, 0 ); last-in-first-out marks, if ever added, would
      // rewind to a saved pos.
      inline void rewind_to( arena_state &s, usize pos ) {
        lower_pos( s, pos );
        ++s.resets;
      }

      // Resizes the block at p, `old_size` bytes, to `new_size` in place when it ends at the
      // position and the new size fits below cap, committing more on a growing arena. True when
      // it did; false leaves the arena as it was. The block's end is compared as an address,
      // so a p from another arena is simply not the last block.
      inline bool resize_last( arena_state &s, void *p, usize old_size, usize new_size ) {
        const uintptr block = reinterpret_cast<uintptr>( p );
        if(
          s.data == nullptr || old_size > s.pos ||
          block + old_size != reinterpret_cast<uintptr>( s.data ) + s.pos
        ) {
          return false;
        }
        const usize start = s.pos - old_size;
        if( new_size <= old_size ) {
          lower_pos( s, start + new_size );
          return true;
        }
        if( new_size > s.end - start ) {
          if( s.end == s.cap || new_size > s.cap - start || !grow( s, start + new_size ) ) {
            return false;
          }
        }
        unpoison( s.data + s.pos, new_size - old_size );
        store_relaxed( s.pos, start + new_size );
        return true;
      }

      // Gives an arena's OS memory back, if it owns any, and leaves the state empty. A buffer goes
      // back to its owner unpoisoned. The reset count goes on, so a collection made before the
      // release sees it changed.
      inline void release( arena_state &s ) {
        tracker_list::unlink( s );
        unpoison( s.data, s.end );
        if( s.reserved != 0 ) {
          os::release( s.data - s.lead, s.reserved );
        }
        const usize resets = s.resets + 1;
        s                  = empty_state();
        s.resets           = resets;
      }

      [[noreturn]] inline void fail( const char *msg ) {
        STYX_MEM_FAIL( msg );
        abort_quietly();
      }

      // Moves the position down by `bytes`, ending the lifetime of the last pushes, and keeps the
      // memory for the pushes that follow; false, changing nothing, when fewer bytes are in use.
      // Not counted as a reset: collections made earlier keep passing the STYX_MEM_CHECK reset
      // check, so one whose memory was popped isn't caught.
      inline bool pop( arena_state &s, usize bytes ) {
        if( bytes > s.pos ) {
          return false;
        }
        lower_pos( s, s.pos - bytes );
        return true;
      }

      struct aligned_reserve {
        char *data; // null when the OS refuses
        usize reserved;
        usize lead; // from the reservation's start to data
      };

      // Reserves address space for `bytes` (a whole number of pages) of data starting at a
      // multiple of `align`. A reservation starts on the reserve granularity (64 KiB on Windows,
      // a page elsewhere); a larger alignment reserves `align` more and starts the data inside.
      inline aligned_reserve reserve_aligned( usize bytes, usize align, void *address ) {
        const aligned_reserve refused = { nullptr, 0, 0 };
        if( address != nullptr ) {
          // Exactly there, data at the reservation's start, or nothing (os::reserve_at refuses
          // an address that isn't a multiple of the reserve granularity).
          if( reinterpret_cast<uintptr>( address ) % align != 0 ) {
            return refused;
          }
          return { static_cast<char *>( os::reserve_at( address, bytes ) ), bytes, 0 };
        }
        const usize granularity = os::info().reserve_granularity;
        const usize extra       = align > granularity ? align : 0;
        if( bytes > SIZE_MAX / 2 - extra ) {
          return refused; // no address space is that large
        }
        char *base = static_cast<char *>( os::reserve( bytes + extra ) );
        if( base == nullptr ) {
          return refused;
        }
        const uintptr mask = uintptr( align - 1 );
        char         *data =
          reinterpret_cast<char *>( ( reinterpret_cast<uintptr>( base ) + mask ) & ~mask );
        return { data, bytes + extra, usize( data - base ) };
      }

      // The state of an arena over `bytes` of memory the caller owns; all of it usable at once.
      inline arena_state make_buffer( void *memory, usize bytes ) {
        poison_new( static_cast<char *>( memory ), bytes );
        arena_state s = empty_state();
        s.data        = static_cast<char *>( memory );
        s.end         = bytes;
        s.cap         = bytes;
        s.data_align  = address_align( memory );
        return s;
      }

      // Rewinds to 0 and gives the committed pages above `initial` back to the OS. `initial` is
      // a whole number of pages here (it is below end, so below cap), and the committed pages
      // run to end rounded up to a page.
      inline void reset_and_decommit( arena_state &s ) {
        rewind_to( s, 0 );
        if( s.end > s.initial ) {
          const usize top = round_up( s.end, os::info().page_size );
          // release() only unpoisons up to the new end; touching these pages faults by itself
          unpoison( s.data + s.initial, s.end - s.initial );
          os::decommit( s.data + s.initial, top - s.initial );
          store_relaxed( s.end, s.initial );
        }
      }

      // The state of a fixed arena of `bytes`, its data aligned to `align`: reserved and
      // committed at once, at `address` if it isn't null (see place_at). An OS refusal goes
      // through STYX_MEM_FAIL, then abort; unless `must` is false, which returns an empty state
      // instead (data null), for try_place.
      inline arena_state make_fixed(
        usize bytes, usize align, const char *kind, void *address = nullptr, bool must = true
      ) {
        if( bytes == 0 ) {
          return empty_state();
        }
        const usize           page  = os::info().page_size;
        const usize           body  = bytes > SIZE_MAX / 2 ? bytes : round_up( bytes, page );
        const aligned_reserve space = reserve_aligned( body, align, address );
        char                 *data  = space.data;
        if( data != nullptr && !os::commit( data, body ) ) {
          os::release( data - space.lead, space.reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          if( !must ) {
            return empty_state();
          }
          char msg[192];
          if( address != nullptr ) {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes at %p", kind, body, address
            );
          } else {
            std::snprintf( msg, sizeof msg, "styx: %s: the OS refused %zu bytes", kind, body );
          }
          fail( msg );
        }
        poison_new( data, bytes );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = bytes;
        s.cap         = bytes;
        s.reserved    = space.reserved;
        s.lead        = space.lead;
        s.data_align  = address_align( data );
        return s;
      }

      // Goes through STYX_MEM_FAIL, then abort, unless an arena can grow from `initial` to `cap`
      // bytes by `step`.
      inline void check_growing_sizes( usize initial, usize step, usize cap, const char *kind ) {
        if( initial > cap || ( step == 0 && initial < cap ) ) {
          char msg[192];
          std::snprintf(
            msg, sizeof msg,
            "styx: %s: bad sizes: initial %zu, step %zu, cap %zu (need initial <= cap, and step "
            "> 0 when initial < cap)",
            kind, initial, step, cap
          );
          fail( msg );
        }
      }

      // How much of a growing arena is usable from the start: `initial` in whole pages, or all of
      // `cap` if that is less (the last page is then committed whole, but ends at cap).
      inline usize first_commit( usize initial, usize cap ) {
        const usize first = round_up( initial, os::info().page_size );
        return first > cap ? cap : first;
      }

      // The state of a growing arena over the `reserved` bytes at `data`, of which the first
      // `first` are committed.
      inline arena_state growing_state(
        char *data, usize first, usize step, usize cap, usize reserved
      ) {
        poison_new( data, first );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = first;
        s.cap         = cap;
        s.step        = step > SIZE_MAX / 2 ? reserved : round_up( step, os::info().page_size );
        s.initial     = first;
        s.reserved    = reserved;
        s.data_align  = address_align( data );
        return s;
      }

      // The state of a growing arena, its data aligned to `align`: `cap` bytes reserved,
      // `initial` committed, at `address` if it isn't null (see place_at). Bad sizes or an OS
      // refusal go through STYX_MEM_FAIL, then abort; unless `must` is false, when an OS
      // refusal returns an empty state instead (data null), for try_place.
      inline arena_state make_growing(
        usize initial, usize step, usize cap, usize align, const char *kind,
        void *address = nullptr, bool must = true
      ) {
        check_growing_sizes( initial, step, cap, kind );
        if( cap == 0 ) {
          return empty_state();
        }
        const usize           page  = os::info().page_size;
        const usize           body  = cap > SIZE_MAX / 2 ? cap : round_up( cap, page );
        const usize           first = first_commit( initial, cap );
        const aligned_reserve space = reserve_aligned( body, align, address );
        char                 *data  = space.data;
        if( data != nullptr && first != 0 && !os::commit( data, round_up( first, page ) ) ) {
          os::release( data - space.lead, space.reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          if( !must ) {
            return empty_state();
          }
          char msg[192];
          if( address != nullptr ) {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes (%zu reserved) at %p", kind,
              round_up( first, page ), body, address
            );
          } else {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes (%zu reserved)", kind,
              round_up( first, page ), body
            );
          }
          fail( msg );
        }
        arena_state s = growing_state( data, first, step, cap, body );
        s.reserved    = space.reserved; // with what the alignment took, before and after
        s.lead        = space.lead;
        return s;
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <type_traits>


// The typed pushes' shared code (namespace styx::mem::helpers, not part of the API): element
// sizes and the typed pushes, which construct T in what the untyped pushes return. The typed
// classes in typed_arena.h, and the untyped arenas' push<T> members, are thin one-line calls
// into these. Code outside styx::mem calls them at its own risk: they may change without
// notice.

namespace styx {
  namespace mem {
    namespace helpers {
      // n elements of `size` bytes, or SIZE_MAX (which never fits) if that overflows.
      inline usize array_bytes( usize n, usize size ) {
        return n > SIZE_MAX / size ? SIZE_MAX : n * size;
      }

      // n elements of `size` bytes, for a typed arena's sizes; an overflow goes through
      // STYX_MEM_FAIL, then abort.
      inline usize element_bytes( usize n, usize size, const char *kind ) {
        if( n > SIZE_MAX / size ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: %zu elements of %zu bytes is more than memory can hold",
            kind, n, size
          );
          fail( msg );
        }
        return n * size;
      }

      // STYX_MEM_CHECK (opt-in, any build): the typed arenas' operator[] checks that the index is
      // below count(), i.e. that the element lies below the position, and reports through
      // STYX_MEM_FAIL, then aborts, if not. Without it, operator[] is a plain index.
      inline void check_index( const arena_state &s, usize i, usize size, const char *kind ) {
#if defined( STYX_MEM_CHECK )
        if( i >= s.pos / size ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: index %zu out of range (count %zu)", kind, i, s.pos / size
          );
          fail( msg );
        }
#else
        (void)s;
        (void)i;
        (void)size;
        (void)kind;
#endif
      }

      // The arenas never run destructors, so every typed push takes only trivially destructible
      // types. The typed classes check it too, for a clearer error at the class.
      // The typed arenas' pop: n elements of `size` bytes, or false when fewer are there.
      inline bool typed_pop( arena_state &s, usize n, usize size ) {
        return n <= s.pos / size && pop( s, n * size );
      }
      // The typed arenas' last(): the last element, or nullptr when there is none.
      inline void *typed_last( const arena_state &s, usize size ) {
        return s.pos >= size ? s.data + s.pos - size : nullptr;
      }

      template <class T> void check_type() {
        static_assert(
          std::is_trivially_destructible<T>::value,
          "styx arenas never run destructors: T must be trivially destructible"
        );
      }

      template <class T> T *construct( void *p ) {
        check_type<T>();
        return p == nullptr ? nullptr : new( p ) T;
      }
      template <class T> T *construct( void *p, const T &value ) {
        check_type<T>();
        return p == nullptr ? nullptr : new( p ) T( value );
      }
      // As construct, for the pushes that never return null (push_array( 0 ) on an empty arena
      // returns null, but constructs nothing): no null check, so the compiler doesn't test the
      // arena's data on every push.
      template <class T> T *place( void *p ) {
        check_type<T>();
        return new( p ) T;
      }
      template <class T> T *place( void *p, const T &value ) {
        check_type<T>();
        return new( p ) T( value );
      }
      template <class T> T *place_array( void *p, usize n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        for( usize i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }
      // n elements copy-constructed from values[0..n), which must not lie in the pushed range.
      // A type whose copy constructor is trivial (it copies the bytes) is copied with mem::copy,
      // as std::uninitialized_copy uses memcpy: the compilers don't turn the loop into a copy as
      // fast for large blocks (explorations/arena_fill).
      template <class T> T *place_copies( void *p, const T *values, usize n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        if constexpr( std::is_trivially_copy_constructible<T>::value ) {
          if( n != 0 ) {
            mem::copy( static_cast<void *>( a ), values, n * sizeof( T ) );
          }
        } else {
          for( usize i = 0; i < n; ++i ) {
            new( a + i ) T( values[i] );
          }
        }
        return a;
      }
      template <class T> T *construct_copies( void *p, const T *values, usize n ) {
        return p == nullptr ? nullptr : place_copies<T>( p, values, n );
      }
      template <class T> T *construct_array( void *p, usize n ) {
        check_type<T>();
        if( p == nullptr ) {
          return nullptr;
        }
        T *a = static_cast<T *>( p );
        for( usize i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }

      // The typed arenas' fast path. A typed arena's data starts at a multiple of alignof( T )
      // and every push is a whole number of elements, so pos is always a multiple of
      // sizeof( T ), itself a multiple of alignof( T ): the next push starts at pos, with no
      // alignment step. Only the fit is checked (pos <= end always). What doesn't fit takes the
      // untyped slow path, whose alignment step then changes nothing.
      inline void *try_push_packed( arena_state &s, usize size, usize align ) {
        if( STYX_LIKELY( size <= s.end - s.pos ) ) {
          char *p = s.data + s.pos;
          store_relaxed( s.pos, s.pos + size );
          unpoison( p, size );
          return p;
        }
        return push_slow( s, size, align );
      }
      inline void *push_packed( arena_state &s, usize size, usize align, const char *kind ) {
        if( STYX_LIKELY( size <= s.end - s.pos ) ) {
          char *p = s.data + s.pos;
          store_relaxed( s.pos, s.pos + size );
          unpoison( p, size );
          return p;
        }
        void *p = push_slow( s, size, align );
        if( p == nullptr ) {
          push_fail( s, size, align, kind );
        }
        return p;
      }

      // The raw push for a typed push: packed for a typed arena (pos is always a whole number of
      // elements), aligned for an untyped arena, whose pos may be anywhere.
      template <bool packed>
      void *push_for( arena_state &s, usize size, usize align, const char *kind ) {
        if constexpr( packed ) {
          return push_packed( s, size, align, kind );
        } else {
          return push( s, size, align, kind );
        }
      }
      template <bool packed> void *try_push_for( arena_state &s, usize size, usize align ) {
        if constexpr( packed ) {
          return try_push_packed( s, size, align );
        } else {
          return try_push( s, size, align );
        }
      }

      // The typed pushes, over an arena's state; `kind` names the arena in failure messages.
      // `packed` is true for the typed arenas, false for the untyped arenas' push<T>.
      template <class T, bool packed = true> T *typed_push( arena_state &s, const char *kind ) {
        return place<T>( push_for<packed>( s, sizeof( T ), alignof( T ), kind ) );
      }
      template <class T, bool packed = true>
      T *typed_push( arena_state &s, const T &value, const char *kind ) {
        return place<T>( push_for<packed>( s, sizeof( T ), alignof( T ), kind ), value );
      }
      template <class T, bool packed = true>
      T *typed_push_array( arena_state &s, usize n, const char *kind ) {
        return place_array<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_copies( arena_state &s, const T *values, usize n, const char *kind ) {
        return place_copies<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), values, n
        );
      }
      template <class T, bool packed = true>
      T *typed_try_push_copies( arena_state &s, const T *values, usize n ) {
        return construct_copies<T>(
          try_push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ) ), values, n
        );
      }
      template <class T, bool packed = true> T *typed_try_push( arena_state &s ) {
        return construct<T>( try_push_for<packed>( s, sizeof( T ), alignof( T ) ) );
      }
      template <class T, bool packed = true> T *typed_try_push( arena_state &s, const T &value ) {
        return construct<T>( try_push_for<packed>( s, sizeof( T ), alignof( T ) ), value );
      }
      template <class T, bool packed = true> T *typed_try_push_array( arena_state &s, usize n ) {
        return construct_array<T>(
          try_push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ) ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_zeroed( arena_state &s, const char *kind ) {
        void *p = push_for<packed>( s, sizeof( T ), alignof( T ), kind );
        set<sizeof( T )>( p, 0 );
        return place<T>( p );
      }
      template <class T, bool packed = true>
      T *typed_push_array_zeroed( arena_state &s, usize n, const char *kind ) {
        const usize bytes = array_bytes( n, sizeof( T ) );
        return construct_array<T>(
          zeroed( push_for<packed>( s, bytes, alignof( T ), kind ), bytes ), n
        );
      }
      template <class T, bool packed = true> T *typed_try_push_zeroed( arena_state &s ) {
        return construct<T>(
          zeroed( try_push_for<packed>( s, sizeof( T ), alignof( T ) ), sizeof( T ) )
        );
      }
      template <class T, bool packed = true>
      T *typed_try_push_array_zeroed( arena_state &s, usize n ) {
        const usize bytes = array_bytes( n, sizeof( T ) );
        return construct_array<T>(
          zeroed( try_push_for<packed>( s, bytes, alignof( T ) ), bytes ), n
        );
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx

namespace styx {
  namespace mem {
    // arena_ref

    inline void *arena_ref::push_bytes( usize size, usize align ) {
      return helpers::push( *s_, size, align, "arena" );
    }
    inline void *arena_ref::try_push_bytes( usize size, usize align ) {
      return helpers::try_push( *s_, size, align );
    }
    inline void *arena_ref::push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::push( *s_, size, align, "arena" ), size );
    }
    inline void *arena_ref::try_push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::try_push( *s_, size, align ), size );
    }
    template <class T> inline T *arena_ref::push() {
      return helpers::typed_push<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push( const T &value ) {
      return helpers::typed_push<T, false>( *s_, value, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( usize n ) {
      return helpers::typed_push_array<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( const T *values, usize n ) {
      return helpers::typed_push_copies<T, false>( *s_, values, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push() {
      return helpers::typed_try_push<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( *s_, value );
    }
    template <class T> inline T *arena_ref::try_push_array( usize n ) {
      return helpers::typed_try_push_array<T, false>( *s_, n );
    }
    template <class T> inline T *arena_ref::try_push_array( const T *values, usize n ) {
      return helpers::typed_try_push_copies<T, false>( *s_, values, n );
    }
    template <class T> inline T *arena_ref::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push_array_zeroed( usize n ) {
      return helpers::typed_push_array_zeroed<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push_array_zeroed( usize n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( *s_, n );
    }
    inline bool arena_ref::resize_last( void *p, usize old_size, usize new_size ) {
      return helpers::resize_last( *s_, p, old_size, new_size );
    }
    inline usize arena_ref::pos() const { return s_->pos; }
    inline usize arena_ref::capacity() const { return s_->cap; }
    inline usize arena_ref::high_water() const { return helpers::high_water( *s_ ); }
    inline usize arena_ref::reset_count() const { return s_->resets; }
    inline bool  arena_ref::same_arena( const arena_ref &other ) const { return s_ == other.s_; }
    inline bool  arena_ref::pop( usize bytes ) { return helpers::pop( *s_, bytes ); }

    // buffer_arena

    inline buffer_arena::buffer_arena( void *memory, usize bytes, memory_tracker *tracker )
    : s_( helpers::make_buffer( memory, bytes ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline buffer_arena::~buffer_arena() { helpers::release( s_ ); }
    inline buffer_arena::buffer_arena( buffer_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline buffer_arena &buffer_arena::operator=( buffer_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // lets go of the old buffer
      return *this;
    }
    inline void *buffer_arena::push_bytes( usize size, usize align ) {
      return helpers::push( s_, size, align, "buffer_arena" );
    }
    inline void *buffer_arena::try_push_bytes( usize size, usize align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *buffer_arena::push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "buffer_arena" ), size );
    }
    inline void *buffer_arena::try_push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *buffer_arena::push() {
      return helpers::typed_push<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( usize n ) {
      return helpers::typed_push_array<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( const T *values, usize n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *buffer_arena::try_push_array( usize n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *buffer_arena::try_push_array( const T *values, usize n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *buffer_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array_zeroed( usize n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push_array_zeroed( usize n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline usize buffer_arena::pos() const { return s_.pos; }
    inline usize buffer_arena::capacity() const { return s_.cap; }
    inline usize buffer_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void  buffer_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool  buffer_arena::pop( usize bytes ) { return helpers::pop( s_, bytes ); }
    inline void  buffer_arena::release() {
      helpers::release( s_ ); // reserved == 0: lets go of the buffer without freeing it
    }
    inline buffer_arena::operator arena_ref() { return arena_ref( s_ ); }

    // fixed_arena

    inline fixed_arena::fixed_arena( usize bytes, memory_tracker *tracker )
    : s_( helpers::make_fixed( bytes, 1, "fixed_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline fixed_arena::fixed_arena( place_at at, usize bytes, memory_tracker *tracker )
    : s_( helpers::make_fixed( bytes, 1, "fixed_arena", at.address ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline fixed_arena::fixed_arena( const arena_state &s, memory_tracker *tracker ) : s_( s ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline placed_fixed_arena fixed_arena::try_place(
      place_at at, usize bytes, memory_tracker *tracker
    ) {
      const arena_state s      = helpers::make_fixed( bytes, 1, "fixed_arena", at.address, false );
      const bool        placed = s.data != nullptr || bytes == 0;
      return placed_fixed_arena{ fixed_arena( s, tracker ), placed };
    }
    inline fixed_arena::~fixed_arena() { helpers::release( s_ ); }
    inline fixed_arena::fixed_arena( fixed_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline fixed_arena &fixed_arena::operator=( fixed_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *fixed_arena::push_bytes( usize size, usize align ) {
      return helpers::push( s_, size, align, "fixed_arena" );
    }
    inline void *fixed_arena::try_push_bytes( usize size, usize align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *fixed_arena::push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "fixed_arena" ), size );
    }
    inline void *fixed_arena::try_push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *fixed_arena::push() {
      return helpers::typed_push<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( usize n ) {
      return helpers::typed_push_array<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( const T *values, usize n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *fixed_arena::try_push_array( usize n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *fixed_arena::try_push_array( const T *values, usize n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *fixed_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array_zeroed( usize n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push_array_zeroed( usize n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline usize        fixed_arena::pos() const { return s_.pos; }
    inline usize        fixed_arena::capacity() const { return s_.cap; }
    inline usize        fixed_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void         fixed_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool         fixed_arena::pop( usize bytes ) { return helpers::pop( s_, bytes ); }
    inline void         fixed_arena::release() { helpers::release( s_ ); }
    inline fixed_arena::operator arena_ref() { return arena_ref( s_ ); }

    // growing_arena

    inline growing_arena::growing_arena(
      usize initial, usize step, usize cap, memory_tracker *tracker
    )
    : s_( helpers::make_growing( initial, step, cap, 1, "growing_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline growing_arena::growing_arena(
      place_at at, usize initial, usize step, usize cap, memory_tracker *tracker
    )
    : s_( helpers::make_growing( initial, step, cap, 1, "growing_arena", at.address ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline growing_arena::growing_arena( const arena_state &s, memory_tracker *tracker ) : s_( s ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline placed_growing_arena growing_arena::try_place(
      place_at at, usize initial, usize step, usize cap, memory_tracker *tracker
    ) {
      const arena_state s =
        helpers::make_growing( initial, step, cap, 1, "growing_arena", at.address, false );
      const bool placed = s.data != nullptr || cap == 0;
      return placed_growing_arena{ growing_arena( s, tracker ), placed };
    }
    inline growing_arena::~growing_arena() { helpers::release( s_ ); }
    inline growing_arena::growing_arena( growing_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline growing_arena &growing_arena::operator=( growing_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *growing_arena::push_bytes( usize size, usize align ) {
      return helpers::push( s_, size, align, "growing_arena" );
    }
    inline void *growing_arena::try_push_bytes( usize size, usize align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *growing_arena::push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "growing_arena" ), size );
    }
    inline void *growing_arena::try_push_bytes_zeroed( usize size, usize align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *growing_arena::push() {
      return helpers::typed_push<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( usize n ) {
      return helpers::typed_push_array<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( const T *values, usize n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *growing_arena::try_push_array( usize n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *growing_arena::try_push_array( const T *values, usize n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *growing_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array_zeroed( usize n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push_array_zeroed( usize n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline usize          growing_arena::pos() const { return s_.pos; }
    inline usize          growing_arena::capacity() const { return s_.cap; }
    inline usize          growing_arena::committed() const { return s_.end; }
    inline usize          growing_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void           growing_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool           growing_arena::pop( usize bytes ) { return helpers::pop( s_, bytes ); }
    inline void           growing_arena::reset_and_decommit() { helpers::reset_and_decommit( s_ ); }
    inline void           growing_arena::release() { helpers::release( s_ ); }
    inline growing_arena::operator arena_ref() { return arena_ref( s_ ); }
  } // namespace mem
} // namespace styx

// memory_tracker's members (memory_tracker.h), after the helpers they read the arenas with.

// memory_tracker's shared code (namespace styx::mem::helpers, not part of the API): reading one
// arena's numbers for update() and for_each. The list the tracked arenas form
// (helpers::tracker_list) is in arena_helpers.inl, since every arena's release uses it. Code
// outside styx::mem calls these at its own risk: they may change without notice.

namespace styx {
  namespace mem {
    namespace helpers {
      // One arena's numbers, read with relaxed loads: the arena may be pushed to on another
      // thread meanwhile. Committed and reserved are the arena's own OS memory (0 for a buffer).
      inline arena_stats read_stats( const arena_state &s ) {
        const usize pos  = load_relaxed( s.pos );
        const usize high = load_relaxed( s.high );
        const usize end  = load_relaxed( s.end );
        const bool  os   = s.reserved != 0;
        return arena_stats{ pos, pos > high ? pos : high, os ? end : 0, s.reserved };
      }

      inline void raise( usize &peak, usize value ) {
        if( value > peak ) {
          peak = value;
        }
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx

namespace styx {
  namespace mem {
    inline memory_tracker::~memory_tracker() { helpers::tracker_list::clear( *this ); }

    inline memory_tracker::memory_tracker( memory_tracker &&other ) noexcept
    : head_( other.head_ ), last_( other.last_ ) {
      helpers::tracker_list::adopt( *this );
      other.head_ = nullptr;
      other.last_ = memory_report{};
    }

    inline memory_tracker &memory_tracker::operator=( memory_tracker &&other ) noexcept {
      if( this != &other ) {
        helpers::tracker_list::clear( *this ); // its own arenas become untracked
        head_ = other.head_;
        last_ = other.last_;
        helpers::tracker_list::adopt( *this );
        other.head_ = nullptr;
        other.last_ = memory_report{};
      }
      return *this;
    }

    inline memory_report memory_tracker::update() {
      memory_report r = last_;
      r.arenas        = 0;
      r.in_use        = 0;
      r.peaks         = 0;
      r.committed     = 0;
      r.reserved      = 0;
      for( const arena_state *s = head_; s != nullptr; s = s->link.next ) {
        const arena_stats a = helpers::read_stats( *s );
        ++r.arenas;
        r.in_use += a.in_use;
        r.peaks += a.peak;
        r.committed += a.committed;
        r.reserved += a.reserved;
      }
      helpers::raise( r.in_use_peak, r.in_use );
      helpers::raise( r.committed_peak, r.committed );
      helpers::raise( r.reserved_peak, r.reserved );
      last_ = r;
      return last_;
    }

    template <class F> void memory_tracker::for_each( F f ) const {
      for( const arena_state *s = head_; s != nullptr; s = s->link.next ) {
        f( helpers::read_stats( *s ) );
      }
    }
  } // namespace mem
} // namespace styx
#include <cstring>


namespace styx {
  namespace mem {
    // Numbers packed one after another into bytes, without padding, or read back from them. One
    // function that passes a record's fields in turn does both, so the two can't drift apart:
    //
    //   void pass_ball( mem::byte_stream &s, ball &b ) {
    //     mem::pass( s, b.radius );
    //     mem::pass( s, b.colour );
    //   }
    //
    // The bytes are the machine's own, little-endian on all that styx supports.
    struct byte_stream {
      uint8       *to;   // where to write, or nullptr when reading
      const uint8 *from; // where to read, or nullptr when writing
      usize        size, at;
      bool         ended; // there was no room for something passed: that is 0 where it was read
    };

    inline byte_stream write_stream( uint8 *to, usize size ) {
      return byte_stream{ to, nullptr, size, 0, false };
    }
    inline byte_stream read_stream( const uint8 *from, usize size ) {
      return byte_stream{ nullptr, from, size, 0, false };
    }

    inline void pass_bytes( byte_stream &s, void *data, usize count ) {
      if( s.ended || s.size - s.at < count ) {
        s.ended = true;
        if( s.to == nullptr ) {
          mem::set( data, 0, count );
        }
        return;
      }
      if( s.to != nullptr ) {
        std::memcpy( s.to + s.at, data, count );
      } else {
        std::memcpy( data, s.from + s.at, count );
      }
      s.at += count;
    }

    inline void pass( byte_stream &s, uint8 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, uint32 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, uint64 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, int64 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, fp64 &v ) { pass_bytes( s, &v, sizeof v ); }

    // Rounded to a fp32 on the way.
    inline void pass_rounded( byte_stream &s, fp64 &v ) {
      fp32 f = s.to != nullptr ? fp32( v ) : 0;
      pass_bytes( s, &f, sizeof f );
      if( s.to == nullptr ) {
        v = f;
      }
    }

    // A flag as one byte.
    inline void pass_flag( byte_stream &s, bool &v ) {
      uint8 b = s.to != nullptr && v ? 1 : 0; // what is read into may be unset
      pass( s, b );
      if( s.to == nullptr ) {
        v = b != 0;
      }
    }
  } // namespace mem
} // namespace styx
#include <cstring>


namespace styx {
  namespace mem {
    // A 64-bit sum of the bytes, to tell damaged data from whole: two blocks of one size that
    // differ within one 8-byte word, counted from the start, never have the same sum, and others
    // all but never. It is no protection against someone who changes both. The size isn't in it:
    // zeros added at the end may leave it as it is. To sum several blocks as one, give each the sum
    // of those before as `start`.
    inline uint64 checksum( const uint8 *data, usize size, uint64 start = 0 ) {
      uint64 h = start;
      for( usize at = 0; at < size; at += 8 ) {
        uint64      word = 0;
        const usize left = size - at;
        std::memcpy( &word, data + at, left < 8 ? left : 8 );
        h = ( h ^ word ) * 0x9e3779b97f4a7c15ull;
        h ^= h >> 32;
      }
      return h;
    }
  } // namespace mem
} // namespace styx
#include <cstddef>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <stdlib.h> // _byteswap_ulong, _byteswap_uint64
#endif

#include <cstddef>


// styx::mem::equal: whether n bytes known at run time are the same, without the standard library.
//
//   mem::equal( a, b, n )              true when the n bytes at a and b are the same
//   mem::equal<MaxWidth>( a, b, n )    the same with registers no wider than MaxWidth bytes
//
// It is built as the run-time mem::copy is (copy.h). Below 256 bytes one branch per factor of 4
// in n picks blocks of 4, 16 or 64 bytes; four blocks, overlapping where they meet, are XORed
// pairwise, ORed together and tested once, with no further branch; a block wider than the
// register is a run of registers. 0 to 3 bytes compare the first, middle and last byte. From 256
// bytes a loop compares four registers per step and stops at the first difference, and four
// registers ending at the end finish it. At v4 (MaxWidth 64) everything below 64 bytes is one
// compare of two masked loads, which read nothing past n, with no branch on the length. Both
// paths are calls, as memcmp is.
//
// For random lengths up to 255 bytes the C runtimes' memcmp was 1.5-13x slower. From 255 bytes
// clang's (zig's, about a byte per cycle) was 14-37x slower and MSVC's 1.1-2.5x
// (explorations/mem_equal). equal tells only whether the bytes are the same; for an order, use
// memcmp.
//
// MaxWidth is a power of two of at least 4, clamped to the level's widest register for integer
// XOR: 64 bytes at v4, 32 at v3, 16 at v1, v2 and avx (256-bit integer XOR needs AVX2), 8 at the
// scalar level.
namespace styx {
  namespace mem {
#if defined( VECMATH_HAS_AVX512 )
    constexpr usize equal_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr usize equal_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
    constexpr usize equal_max_width = 16;
#else
    constexpr usize equal_max_width = 8;
#endif
    // From this many bytes equal loops with an early exit (equal_detail::long_n).
    constexpr usize equal_long_min = 256;

    namespace equal_detail {
      // One register of W bytes: diff( a, b ) is zero where the bytes at a and b agree, either
      // ORs two, any tells whether one has a bit set.
      template <usize W> struct lane;
      template <class Int> struct int_lane {
        using reg = Int;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          Int x, y;
          copy<sizeof( Int )>( &x, a );
          copy<sizeof( Int )>( &y, b );
          return Int( x ^ y );
        }
        static reg  either( reg x, reg y ) { return Int( x | y ); }
        static bool any( reg x ) { return x != 0; }
      };
      template <> struct lane<4> : int_lane<unsigned int> {};
      template <> struct lane<8> : int_lane<unsigned long long> {};
#if defined( VECMATH_HAS_SSE2 )
      template <> struct lane<16> {
        using reg = __m128i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm_xor_si128(
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) ),
            _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) )
          );
        }
        static reg  either( reg x, reg y ) { return _mm_or_si128( x, y ); }
        static bool any( reg x ) {
#if defined( VECMATH_HAS_SSE4 )
          return _mm_testz_si128( x, x ) == 0;
#else
          return _mm_movemask_epi8( _mm_cmpeq_epi8( x, _mm_setzero_si128() ) ) != 0xFFFF;
#endif
        }
      };
#endif
#if defined( VECMATH_HAS_NEON )
      template <> struct lane<16> {
        using reg = uint8x16_t;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return veorq_u8( vld1q_u8( a ), vld1q_u8( b ) );
        }
        static reg  either( reg x, reg y ) { return vorrq_u8( x, y ); }
        static bool any( reg x ) { return vmaxvq_u32( vreinterpretq_u32_u8( x ) ) != 0; }
      };
#endif
#if defined( VECMATH_HAS_AVX2 )
      template <> struct lane<32> {
        using reg = __m256i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm256_xor_si256(
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) ),
            _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) )
          );
        }
        static reg  either( reg x, reg y ) { return _mm256_or_si256( x, y ); }
        static bool any( reg x ) { return _mm256_testz_si256( x, x ) == 0; }
      };
#endif
#if defined( VECMATH_HAS_AVX512 )
      template <> struct lane<64> {
        using reg = __m512i;
        static reg diff( const unsigned char *a, const unsigned char *b ) {
          return _mm512_xor_si512( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
        }
        static reg  either( reg x, reg y ) { return _mm512_or_si512( x, y ); }
        static bool any( reg x ) { return _mm512_test_epi64_mask( x, x ) != 0; }
      };
#endif

      // The difference of the V bytes at a and b, in registers of W (V a multiple of W).
      template <usize V, usize W>
      inline typename lane<W>::reg block( const unsigned char *a, const unsigned char *b ) {
        if constexpr( V == W ) {
          return lane<W>::diff( a, b );
        } else {
          return lane<W>::either(
            block<V / 2, W>( a, b ), block<V / 2, W>( a + V / 2, b + V / 2 )
          );
        }
      }

      // n bytes, V <= n < 4 V, in four blocks of V as copy_detail::quad lays them out: at the
      // start, at m, ending m before the end and ending at the end, where m is V when n >= 2 V
      // and 0 below. One test of all four.
      template <usize V, usize W>
      inline bool quad( const unsigned char *a, const unsigned char *b, usize n ) {
        constexpr usize w    = V < W ? V : W;
        using L              = lane<w>;
        usize           m    = ( n & ( 2 * V ) ) / 2;
        usize           last = n - V;
        typename L::reg d    = L::either(
          L::either( block<V, w>( a, b ), block<V, w>( a + m, b + m ) ),
          L::either( block<V, w>( a + last - m, b + last - m ), block<V, w>( a + last, b + last ) )
        );
        return !L::any( d );
      }

      // n < 256 bytes: a branch per factor of 4 in n and none inside a class, as
      // copy_detail::short_n. Out of line, as memcmp is a call.
      template <usize W>
      STYX_NOINLINE bool short_n( const unsigned char *a, const unsigned char *b, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        // At v4 everything below 64 bytes is one compare with masked loads, which read nothing
        // past n: no branch on the length below 64 (0 to 63 random bytes 1.1-1.3 ns against
        // 1.4-2.1 for the classes; explorations/mem_equal).
        if constexpr( W == 64 ) {
          if( n < 64 ) {
            const __mmask64 k = _bzhi_u64( ~0ull, unsigned( n ) );
            return _mm512_cmpneq_epi8_mask(
                     _mm512_maskz_loadu_epi8( k, a ), _mm512_maskz_loadu_epi8( k, b )
                   ) == 0;
          }
          return quad<64, W>( a, b, n );
        } else
#endif
        {
          if( n < 4 ) {
            if( n == 0 ) {
              return true;
            }
            return ( ( a[0] ^ b[0] ) | ( a[n / 2] ^ b[n / 2] ) | ( a[n - 1] ^ b[n - 1] ) ) == 0;
          }
          if( n < 16 ) {
            return quad<4, W>( a, b, n );
          }
          if( n < 64 ) {
            return quad<16, W>( a, b, n );
          }
          return quad<64, W>( a, b, n );
        }
      }

      // n >= 4 W bytes: four registers per step until the first difference, then four ending at
      // the end (overlapping the last step).
      template <usize W>
      STYX_NOINLINE bool long_n( const unsigned char *a, const unsigned char *b, usize n ) {
        using L = lane<W>;
        for( usize i = 0; i + 4 * W <= n; i += 4 * W ) {
          if( L::any( block<4 * W, W>( a + i, b + i ) ) ) {
            return false;
          }
        }
        return !L::any( block<4 * W, W>( a + n - 4 * W, b + n - 4 * W ) );
      }
    } // namespace equal_detail

    static_assert(
      equal_long_min >= 4 * equal_max_width && equal_long_min <= 256,
      "mem::equal: the long path needs 4 registers, and short_n compares below 256 bytes"
    );

    template <usize MaxWidth = equal_max_width>
    inline bool equal( const void *a, const void *b, usize n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 4,
        "mem::equal: MaxWidth must be a power of two of at least 4"
      );
      constexpr usize      w  = MaxWidth < equal_max_width ? MaxWidth : equal_max_width;
      const unsigned char *pa = static_cast<const unsigned char *>( a );
      const unsigned char *pb = static_cast<const unsigned char *>( b );
      if( n >= equal_long_min ) {
        return equal_detail::long_n<w>( pa, pb, n );
      }
      return equal_detail::short_n<w>( pa, pb, n );
    }
  } // namespace mem
} // namespace styx

// styx::mem::compare: the order of n bytes known at run time, as memcmp gives it, without the
// standard library.
//
//   mem::compare( a, b, n )              -1, 0 or 1 by the first byte that differs, read as
//                                        unsigned (-1 when a's is smaller); 0 when none does
//   mem::compare<MaxWidth>( a, b, n )    the same with registers no wider than MaxWidth bytes
//
// It keeps mem::equal's classes (equal.h). Below 4 bytes the first, middle and last byte make one
// big-endian number, and 4 to 15 bytes two overlapping words read big-endian (byte-swapped), so
// comparing them as numbers orders the bytes by the first that differs. From 16 to 255 bytes four
// blocks of 16 or 64 bytes, in ascending order and overlapping where they meet, each give a mask
// of the bytes that differ; the first block with a difference holds the first differing byte,
// which a chain of conditional moves picks with no branch. At v4 everything below 64 bytes is one
// compare with masked loads, which don't read past n, so there is no branch on the length at
// all. From 256 bytes a loop compares four registers per step and stops at the first difference.
// Both paths are calls, as memcmp is.
//
// For random lengths up to 255 bytes the C runtimes' memcmp was 1.4-10x slower, clang's (zig's,
// about a byte per cycle) far slower at every size. MSVC's memcmp is faster at fixed sizes of 16
// to 63 bytes (up to 1.1 ns), where every branch predicts, and at v2 from 64 to 255 bytes, where
// the UCRT picks its AVX2 code at run time; from 256 bytes mem::compare is faster at every
// level, except a long compare whose first difference lies 512 bytes to 1 KiB in at v4 (0.8x)
// and 128 bytes to 1 KiB in at v2 (0.87-0.93x) (explorations/mem_equal, compare.cpp).
//
// MaxWidth is a power of two of at least 8, clamped to the level's widest register for integer
// compares: 64 bytes at v4, 32 at v3, 16 at v1, v2 and avx, 8 at the scalar level, where blocks
// from 16 bytes are a loop of big-endian 8-byte words.
namespace styx {
  namespace mem {
#if defined( VECMATH_HAS_AVX512 )
    constexpr usize compare_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr usize compare_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 ) || defined( VECMATH_HAS_NEON )
    constexpr usize compare_max_width = 16;
#else
    constexpr usize compare_max_width = 8;
#endif
    // From this many bytes compare loops with an early exit (compare_detail::long_n).
    constexpr usize compare_long_min = 256;

    namespace compare_detail {
      using u32 = unsigned int;
      using u64 = unsigned long long;

      inline u32 load_be32( const unsigned char *p ) {
        u32 x;
        copy<4>( &x, p );
#if defined( __clang__ ) || defined( __GNUC__ )
        return __builtin_bswap32( x );
#elif defined( _MSC_VER )
        return _byteswap_ulong( x );
#else
#error "styx: mem::compare needs a byte swap for this compiler"
#endif
      }
      inline u64 load_be64( const unsigned char *p ) {
        u64 x;
        copy<8>( &x, p );
#if defined( __clang__ ) || defined( __GNUC__ )
        return __builtin_bswap64( x );
#elif defined( _MSC_VER )
        return _byteswap_uint64( x );
#else
#error "styx: mem::compare needs a byte swap for this compiler"
#endif
      }
      template <class T> inline int order( T x, T y ) { return ( x > y ) - ( x < y ); }

      // The order of a[i] and b[i], with no branch; i == n (no difference) reads byte 0, which
      // then agrees (n > 0).
      inline int order_at( const unsigned char *a, const unsigned char *b, usize i, usize n ) {
        usize j = i == n ? 0 : i;
        return order( a[j], b[j] );
      }

      // Below 16 bytes, with no branch inside each class: the bytes as big-endian numbers.
      inline int short_order( const unsigned char *a, const unsigned char *b, usize n ) {
        if( n < 4 ) {
          if( n == 0 ) {
            return 0;
          }
          u32 x = ( u32( a[0] ) << 16 ) | ( u32( a[n / 2] ) << 8 ) | a[n - 1];
          u32 y = ( u32( b[0] ) << 16 ) | ( u32( b[n / 2] ) << 8 ) | b[n - 1];
          return order( x, y );
        }
        if( n < 8 ) {
          u64 x = ( u64( load_be32( a ) ) << 32 ) | load_be32( a + n - 4 );
          u64 y = ( u64( load_be32( b ) ) << 32 ) | load_be32( b + n - 4 );
          return order( x, y );
        }
        u64 x0 = load_be64( a ), y0 = load_be64( b );
        u64 x1 = load_be64( a + n - 8 ), y1 = load_be64( b + n - 8 );
        return x0 != y0 ? order( x0, y0 ) : order( x1, y1 );
      }

      // n >= 8 bytes as big-endian 8-byte words, the last one ending at n (the scalar level).
      inline int words( const unsigned char *a, const unsigned char *b, usize n ) {
        for( usize i = 0; i + 8 < n; i += 8 ) {
          u64 x = load_be64( a + i ), y = load_be64( b + i );
          if( x != y ) {
            return order( x, y );
          }
        }
        return order( load_be64( a + n - 8 ), load_be64( b + n - 8 ) );
      }

      // The mask of the bytes that differ in the W bytes at a and b, bit i for byte i.
      template <usize W> inline u64 neq( const unsigned char *a, const unsigned char *b );
#if defined( VECMATH_HAS_SSE2 )
      template <> inline u64 neq<16>( const unsigned char *a, const unsigned char *b ) {
        __m128i x = _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) );
        __m128i y = _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) );
        return u64( unsigned( _mm_movemask_epi8( _mm_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFu );
      }
#endif
#if defined( VECMATH_HAS_NEON )
      template <> inline u64 neq<16>( const unsigned char *a, const unsigned char *b ) {
        static constexpr uint8_t bits[16] = { 1, 2, 4, 8, 16, 32, 64, 128,
                                              1, 2, 4, 8, 16, 32, 64, 128 };
        uint8x16_t               eq       = vceqq_u8( vld1q_u8( a ), vld1q_u8( b ) );
        uint8x16_t               masked   = vbicq_u8( vld1q_u8( bits ), eq );
        uint8x16_t               p1       = vpaddq_u8( masked, masked );
        uint8x16_t               p2       = vpaddq_u8( p1, p1 );
        uint8x16_t               p3       = vpaddq_u8( p2, p2 );
        return u64( vgetq_lane_u16( vreinterpretq_u16_u8( p3 ), 0 ) );
      }
#endif
#if defined( VECMATH_HAS_AVX2 )
      template <> inline u64 neq<32>( const unsigned char *a, const unsigned char *b ) {
        __m256i x = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( a ) );
        __m256i y = _mm256_loadu_si256( reinterpret_cast<const __m256i *>( b ) );
        return u64( unsigned( _mm256_movemask_epi8( _mm256_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFFFFFu );
      }
#endif
#if defined( VECMATH_HAS_AVX512 )
      template <> inline u64 neq<64>( const unsigned char *a, const unsigned char *b ) {
        return _mm512_cmpneq_epi8_mask( _mm512_loadu_si512( a ), _mm512_loadu_si512( b ) );
      }
#endif

      // The mask of the V <= 64 bytes that differ, in registers of W.
      template <usize V, usize W>
      inline u64 block_neq( const unsigned char *a, const unsigned char *b ) {
#if defined( VECMATH_HAS_NEON )
        if constexpr( W == 16 && V == 64 ) {
          static constexpr uint8_t bits[16] = { 1, 2, 4, 8, 16, 32, 64, 128,
                                                1, 2, 4, 8, 16, 32, 64, 128 };
          const uint8x16_t         bv       = vld1q_u8( bits );
          uint8x16_t               m0 = vbicq_u8( bv, vceqq_u8( vld1q_u8( a ), vld1q_u8( b ) ) );
          uint8x16_t m1    = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 16 ), vld1q_u8( b + 16 ) ) );
          uint8x16_t m2    = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 32 ), vld1q_u8( b + 32 ) ) );
          uint8x16_t m3    = vbicq_u8( bv, vceqq_u8( vld1q_u8( a + 48 ), vld1q_u8( b + 48 ) ) );
          uint8x16_t p01   = vpaddq_u8( m0, m1 );
          uint8x16_t p23   = vpaddq_u8( m2, m3 );
          uint8x16_t q0123 = vpaddq_u8( p01, p23 );
          uint8x16_t r     = vpaddq_u8( q0123, q0123 );
          return vgetq_lane_u64( vreinterpretq_u64_u8( r ), 0 );
        }
#endif
        if constexpr( V == W ) {
          return neq<W>( a, b );
        } else {
          return block_neq<V / 2, W>( a, b ) |
                 ( block_neq<V / 2, W>( a + V / 2, b + V / 2 ) << ( V / 2 ) );
        }
      }

      // at plus the first differing byte of the V bytes there, or first when they agree: a
      // conditional move, not a branch (the top bit keeps the bit scan defined for no difference).
      template <usize V, usize W>
      inline usize first_at(
        const unsigned char *a, const unsigned char *b, usize at, usize first
      ) {
        u64   d = block_neq<V, W>( a + at, b + at );
        usize i = at + styx::helpers::lowest_bit( d | ( u64( 1 ) << 63 ) );
        return d != 0 ? i : first;
      }

      // n from V to 4 V: four blocks of V at 0, q, q2 and n - V, with q = ( n - V ) / 3 rounded
      // up and q2 = 2 q no further than n - V, so they are in ascending order and no gap is wider
      // than V. The first block in that order with a difference holds the first differing byte
      // (every byte before it lies in an earlier block, or earlier in this one), so a chain from
      // the last block to the first finds it. Taking the least index over blocks in mem::equal's
      // layout instead, MSVC branched on which block differed, which mispredicts (7-13 against
      // 3.5 ns for differing bytes of 16 to 64).
      template <usize V, usize W>
      inline int quad( const unsigned char *a, const unsigned char *b, usize n ) {
        constexpr usize w     = V < W ? V : W;
        usize           last  = n - V;
        usize           q     = ( last + 2 ) / 3;
        usize           q2    = 2 * q < last ? 2 * q : last;
        usize           first = n;
        first                 = first_at<V, w>( a, b, last, first );
        first                 = first_at<V, w>( a, b, q2, first );
        first                 = first_at<V, w>( a, b, q, first );
        first                 = first_at<V, w>( a, b, 0, first );
        return order_at( a, b, first, n );
      }

      // n < 256 bytes: a branch per factor of 4 in n, as mem::equal. Out of line, as memcmp is.
      template <usize W>
      STYX_NOINLINE int short_n( const unsigned char *a, const unsigned char *b, usize n ) {
#if defined( VECMATH_HAS_AVX512 )
        if constexpr( W == 64 ) {
          if( n < 64 ) {
            // The sign from the bytes' own compares at the lowest differing bit, so nothing past
            // n is read even for n == 0.
            __mmask64 k    = _bzhi_u64( ~u64( 0 ), unsigned( n ) );
            __m512i   x    = _mm512_maskz_loadu_epi8( k, a );
            __m512i   y    = _mm512_maskz_loadu_epi8( k, b );
            u64       d    = _mm512_cmpneq_epi8_mask( x, y );
            u64       low  = d & ( u64( 0 ) - d );
            u64       less = _mm512_cmplt_epu8_mask( x, y );
            return int( ( d & ~less & low ) != 0 ) - int( ( less & low ) != 0 );
          }
        }
#endif
        if( n < 16 ) {
          return short_order( a, b, n );
        }
        if constexpr( W == 8 ) {
          return words( a, b, n );
        } else {
          if( n < 64 ) {
            return quad<16, W>( a, b, n );
          }
          return quad<64, W>( a, b, n );
        }
      }

      // n >= 256 bytes: four registers per step until the first difference, then four ending at
      // the end (overlapping the last step). Each step is tested once, as mem::equal's loop does
      // (four XORs ORed together); in the step that differs, a chain of conditional moves picks the
      // first differing byte, as in quad. Testing each register with a branch instead cost the
      // middle sizes, where the branch on which register differs is random, and the loop itself
      // ran slower (explorations/mem_equal, the flip table).
      template <usize W>
      STYX_NOINLINE int long_n( const unsigned char *a, const unsigned char *b, usize n ) {
        if constexpr( W == 8 ) {
          return words( a, b, n );
        } else {
          using L = equal_detail::lane<W>;
          for( usize i = 0;; i += 4 * W ) {
            usize at = i + 4 * W <= n ? i : n - 4 * W;
            if( !L::any( equal_detail::block<4 * W, W>( a + at, b + at ) ) ) {
              if( at + 4 * W >= n ) {
                return 0;
              }
              continue;
            }
            usize first = n;
            first       = first_at<W, W>( a, b, at + 3 * W, first );
            first       = first_at<W, W>( a, b, at + 2 * W, first );
            first       = first_at<W, W>( a, b, at + W, first );
            first       = first_at<W, W>( a, b, at, first );
            return order_at( a, b, first, n );
          }
        }
      }
    } // namespace compare_detail

    static_assert(
      compare_long_min >= 4 * compare_max_width && compare_long_min <= 256,
      "mem::compare: the long path needs 4 registers, and short_n compares below 256 bytes"
    );

    template <usize MaxWidth = compare_max_width>
    inline int compare( const void *a, const void *b, usize n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 8,
        "mem::compare: MaxWidth must be a power of two of at least 8"
      );
      constexpr usize      w  = MaxWidth < compare_max_width ? MaxWidth : compare_max_width;
      const unsigned char *pa = static_cast<const unsigned char *>( a );
      const unsigned char *pb = static_cast<const unsigned char *>( b );
      if( n >= compare_long_min ) {
        return compare_detail::long_n<w>( pa, pb, n );
      }
      return compare_detail::short_n<w>( pa, pb, n );
    }
  } // namespace mem
} // namespace styx
#include <cstddef>
#include <cstdint>

#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>


namespace styx {
  namespace mem {
    // Typed arenas: an array of one type T that grows at the end, shrinks there with pop and is
    // emptied all at once.
    // One class template per arena kind, plus typed_arena_ref<T> to pass to subfunctions. They
    // hold the same arena_state as the untyped arenas and share all their code: each member is
    // a one-line call to a function in helpers/ (namespace helpers, not part of the API) with
    // T's size and alignment.
    //
    // The data starts at a multiple of alignof( T ) and every push is a whole number of
    // elements, so element i is at data() + i with no padding, count() is pos / sizeof( T ), and
    // the elements form one array: data()[0 .. count()).
    //
    // Pushes construct the elements with placement new, so the objects formally exist. Nothing
    // ever runs a destructor: T must be trivially destructible, which every styx type is.
    //
    // Sizes and counts are in elements. The pushes are the same in every typed class:
    //   push()                 one element, default-initialised
    //   push( value )          one element, copied from value
    //   push_array( n )        n contiguous elements, default-initialised
    //   push_array( values, n )  n contiguous elements, copied from values[0 .. n)
    //   push_zeroed(), push_array_zeroed( n )   the bytes zeroed, then default-initialised
    // push… never returns null: a full arena is reported through STYX_MEM_FAIL, then abort.
    // try_push… returns nullptr instead.
    //
    // last() is the last element, or nullptr when there is none, and pop( n = 1 ) ends the last
    // n elements, or returns false and changes nothing when fewer are there. Read the element
    // through last() before popping it: a popped element is poisoned like reset memory.
    //
    //   while( const item *t = stack.last() ) {
    //     use( *t );
    //     stack.pop();
    //   }
    //
    // pop is a partial reset whose memory the next pushes reuse, as the untyped arenas' pop (see
    // arena_state): it keeps the memory, isn't counted as a reset and isn't thread safe. Every
    // class has both, typed_arena_ref too.

    // A non-owning handle to any typed arena of T, for subfunctions that push into an array the
    // caller owns: push and read, but no reset (the lifetime belongs to the owner, as with
    // arena_ref). It points at the state inside its arena object, so it must not be kept
    // across a move of the arena.
    template <class T> class typed_arena_ref {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      explicit typed_arena_ref( arena_state &s ) : s_( &s ) {}

      T *push() { return helpers::typed_push<T>( *s_, "typed arena" ); }
      T *push( const T &value ) { return helpers::typed_push<T>( *s_, value, "typed arena" ); }
      T *push_array( usize n ) { return helpers::typed_push_array<T>( *s_, n, "typed arena" ); }
      T *try_push() { return helpers::typed_try_push<T>( *s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( *s_, value ); }
      T *try_push_array( usize n ) { return helpers::typed_try_push_array<T>( *s_, n ); }
      T *push_array( const T *values, usize n ) {
        return helpers::typed_push_copies<T>( *s_, values, n, "typed arena" );
      }
      T *try_push_array( const T *values, usize n ) {
        return helpers::typed_try_push_copies<T>( *s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( *s_, "typed arena" ); }
      T *push_array_zeroed( usize n ) {
        return helpers::typed_push_array_zeroed<T>( *s_, n, "typed arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( *s_ ); }
      T *try_push_array_zeroed( usize n ) {
        return helpers::typed_try_push_array_zeroed<T>( *s_, n );
      }
      usize    count() const { return ( *s_ ).pos / sizeof( T ); }
      bool     pop( usize n = 1 ) { return helpers::typed_pop( *s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( *s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( *s_, sizeof( T ) ) );
      }
      // the most elements held at any time since creation
      usize    high_water() const { return helpers::high_water( *s_ ) / sizeof( T ); }
      usize    capacity() const { return ( *s_ ).cap / sizeof( T ); }
      T       *data() { return reinterpret_cast<T *>( ( *s_ ).data ); }
      const T *data() const { return reinterpret_cast<const T *>( ( *s_ ).data ); }
      T       &operator[]( usize i ) {
        helpers::check_index( *s_, i, sizeof( T ), "typed arena" );
        return data()[i];
      }
      const T &operator[]( usize i ) const {
        helpers::check_index( *s_, i, sizeof( T ), "typed arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }

      private:
      arena_state *s_;
    };

    // An array of T over memory the caller owns: `count` elements at `memory`. It never frees
    // that memory and never grows.
    template <class T> class typed_buffer_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      typed_buffer_arena( T *memory, usize count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_buffer(
            memory, helpers::element_bytes( count, sizeof( T ), "typed_buffer_arena" )
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_buffer_arena() { helpers::release( s_ ); } // lets go of the buffer
      typed_buffer_arena( const typed_buffer_arena & )            = delete;
      typed_buffer_arena &operator=( const typed_buffer_arena & ) = delete;
      typed_buffer_arena( typed_buffer_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_buffer_arena &operator=( typed_buffer_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // lets go of the old buffer
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_buffer_arena" ); }
      T *push( const T &value ) {
        return helpers::typed_push<T>( s_, value, "typed_buffer_arena" );
      }
      T *push_array( usize n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( usize n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, usize n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_buffer_arena" );
      }
      T *try_push_array( const T *values, usize n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_buffer_arena" ); }
      T *push_array_zeroed( usize n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( usize n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      usize count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      usize    high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      usize    capacity() const { return s_.cap / sizeof( T ); }
      T       *data() { return reinterpret_cast<T *>( s_.data ); }
      const T *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T       &operator[]( usize i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      const T &operator[]( usize i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( usize n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void release() { helpers::release( s_ ); } // lets go of the buffer; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };

    // An array of up to `count` T taken from the OS at creation (reserved and committed at
    // once) and given back by the destructor or release(). It never grows; capacity() is
    // exactly `count`. If the OS refuses, construction reports through STYX_MEM_FAIL and aborts.
    template <class T> class typed_fixed_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      explicit typed_fixed_arena( usize count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_fixed(
            helpers::element_bytes( count, sizeof( T ), "typed_fixed_arena" ), alignof( T ),
            "typed_fixed_arena"
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      // At `at.address` (see place_at); an address in use is reported through STYX_MEM_FAIL,
      // then abort.
      typed_fixed_arena( place_at at, usize count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_fixed(
            helpers::element_bytes( count, sizeof( T ), "typed_fixed_arena" ), alignof( T ),
            "typed_fixed_arena", at.address
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_fixed_arena() { helpers::release( s_ ); }
      typed_fixed_arena( const typed_fixed_arena & )            = delete;
      typed_fixed_arena &operator=( const typed_fixed_arena & ) = delete;
      typed_fixed_arena( typed_fixed_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_fixed_arena &operator=( typed_fixed_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_fixed_arena" ); }
      T *push( const T &value ) { return helpers::typed_push<T>( s_, value, "typed_fixed_arena" ); }
      T *push_array( usize n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( usize n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, usize n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_fixed_arena" );
      }
      T *try_push_array( const T *values, usize n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_fixed_arena" ); }
      T *push_array_zeroed( usize n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( usize n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      usize count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      usize    high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      usize    capacity() const { return s_.cap / sizeof( T ); }
      T       *data() { return reinterpret_cast<T *>( s_.data ); }
      const T *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T       &operator[]( usize i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      const T &operator[]( usize i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( usize n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void release() { helpers::release( s_ ); } // gives the memory back to the OS; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };

    // An array of T over `cap` elements of reserved address space, committed as it fills:
    // `initial` elements at creation, then at least `step` elements at a time. As growing_arena,
    // with sizes in elements (in bytes they are rounded up to whole pages). The array never
    // moves, so pointers into it stay valid as it grows.
    template <class T> class typed_growing_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      typed_growing_arena( usize initial, usize step, usize cap, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_growing(
            helpers::element_bytes( initial, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( step, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( cap, sizeof( T ), "typed_growing_arena" ), alignof( T ),
            "typed_growing_arena"
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      // At `at.address` (see place_at); an address in use is reported through STYX_MEM_FAIL,
      // then abort.
      typed_growing_arena(
        place_at at, usize initial, usize step, usize cap, memory_tracker *tracker = nullptr
      )
      : s_(
          helpers::make_growing(
            helpers::element_bytes( initial, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( step, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( cap, sizeof( T ), "typed_growing_arena" ), alignof( T ),
            "typed_growing_arena", at.address
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_growing_arena() { helpers::release( s_ ); }
      typed_growing_arena( const typed_growing_arena & )            = delete;
      typed_growing_arena &operator=( const typed_growing_arena & ) = delete;
      typed_growing_arena( typed_growing_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_growing_arena &operator=( typed_growing_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_growing_arena" ); }
      T *push( const T &value ) {
        return helpers::typed_push<T>( s_, value, "typed_growing_arena" );
      }
      T *push_array( usize n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( usize n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, usize n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_growing_arena" );
      }
      T *try_push_array( const T *values, usize n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_growing_arena" ); }
      T *push_array_zeroed( usize n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( usize n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      usize count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      usize    high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      usize    capacity() const { return s_.cap / sizeof( T ); }
      T       *data() { return reinterpret_cast<T *>( s_.data ); }
      const T *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T       &operator[]( usize i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      const T &operator[]( usize i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      usize    committed() const { return s_.end / sizeof( T ); } // fit without a commit
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends every element's lifetime; O(1)
      bool     pop( usize n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void reset_and_decommit() { helpers::reset_and_decommit( s_ ); } // and pages above initial
      void release() { helpers::release( s_ ); } // gives the memory back to the OS; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };
  } // namespace mem
} // namespace styx

namespace styx {
  namespace mem {
    // A region: one reservation at a fixed address that holds a header, the bookkeeping of the
    // arenas inside it, and their memory. Each arena gets its own slice of the region's
    // address space, committed as it fills, like a growing arena. Code pushes into them through
    // arena references, as collections do.
    //
    // Because the arenas' bookkeeping lives in the region, not in an object the caller holds,
    // arena references to them stay valid when the region object moves, and everything a
    // collection points at (its data and its arena) is inside the region. A region whose data
    // points only into itself can therefore be dumped and restored at the same address by a
    // later run, every pointer valid. The header's root slots hold the caller's top-level
    // objects, so a restored run can find them.
    //
    // What may point out of a region: styx's own types store pointers only into the arena they
    // were built in (a hull's arrays, a collection's data), into the arena whose reference they
    // hold, or to something the caller gave them: a shape's hull, a text slice's characters.
    // So everything stays inside when the hulls, the texts and the arenas are the region's
    // own; a slice of a string literal or a shape over a hull elsewhere points out. The
    // tracker links of the region's arenas point out too, and a restore clears them.
    //
    // Layout, from the region's address:
    //
    //   region_header      the region's size, its arenas' count and the roots
    //   arena_state[n]     the bookkeeping of up to n arenas (max_arenas at creation)
    //   (to a page)
    //   arena slices       each arena's cap, rounded up to a page, in the order they were added
    //
    // The header and bookkeeping are committed at creation; each arena commits `initial` when
    // added and grows by `step`, as a growing arena does. Bad sizes, a region too small for its
    // header, and an arena that doesn't fit in the space or the slots left are reported
    // through STYX_MEM_FAIL, then abort; space_left() and arenas_left() say what still fits.
    constexpr uint32 region_root_count = 8;

    struct region_header {
      uint64 magic;                    // region_magic, so a restore can tell a region from noise
      char  *base;                     // the region's first byte: this header
      usize  bytes;                    // the reservation, from base
      usize  used;                     // bytes from base handed out so far (header and slices)
      uint32 arena_count;              // arenas added
      uint32 arena_capacity;           // max_arenas
      void  *roots[region_root_count]; // the caller's top-level objects; null when unset
    };

    constexpr uint64 region_magic = 0x6e6f69676572'7873ull; // "sxregion", little-endian

    // ---- Dumps ----
    //
    // A region is dumped through a write function and restored through a read function the
    // caller gives, each called with the caller's context pointer; styx does no file I/O. Each
    // returns false when it couldn't move all `bytes`.
    typedef bool ( *region_write_fn )( void *context, const void *data, usize bytes );
    typedef bool ( *region_read_fn )( void *context, void *data, usize bytes );

    // What a dump must match to be restored: styx's layout fingerprint, for the highest layer
    // whose types the region holds (mem::layout_fingerprint, col::layout_fingerprint or
    // geometric::layout_fingerprint), and the caller's own layout version, bumped whenever a
    // struct it stores in the region changes. Code changes that leave layouts alone keep dumps
    // loadable.
    struct region_layout {
      uint64 styx;
      uint64 caller;
    };

    enum region_restore_status : uint32 {
      region_restored       = 0,
      region_read_failed    = 1, // the read function returned false
      region_not_a_dump     = 2, // no dump header, or a format this build doesn't read
      region_other_machine  = 3, // dumped with another pointer size or page size
      region_layout_differs = 4, // the layout fingerprint or version differs (and was checked)
      region_address_in_use = 5, // something in this process already holds the dump's range
      region_corrupt        = 6, // the header or the arenas' bookkeeping doesn't add up
      region_out_of_memory  = 7, // the OS refused memory for the head or an arena
    };

    enum region_layout_check : uint32 {
      region_check_layout,      // refuse a dump whose layout differs
      region_skip_layout_check, // restore it anyway, at the caller's risk (0.6 of the plan)
    };

    // The start of a dump. The head of the region (its header and bookkeeping) follows, then
    // each arena's used bytes in order.
    struct region_dump_header {
      uint64 magic;  // region_dump_magic
      uint32 format; // region_dump_format
      uint32 pointer_bytes;
      uint64 page_size;
      uint64 styx_layout;
      uint64 caller_layout;
      uint64 base;       // the region's address
      uint64 bytes;      // its reservation
      uint64 head_bytes; // header and bookkeeping, a whole number of pages
      uint32 arena_count;
      uint32 arena_capacity;
    };

    constexpr uint64 region_dump_magic  = 0x31706d75'64727873ull; // "sxrdump1", little-endian
    constexpr uint32 region_dump_format = 1;

    // ---- Layout fingerprints ----
    //
    // A 64-bit hash of the sizes, alignments and member offsets of the types a layer can put in
    // a region, computed at compile time. Each layer's includes the layers below it, so a region
    // holding hulls passes geometric::layout_fingerprint(). The CPU level and options change it
    // only where they change a layout (a vec3's size, say).
    constexpr uint64 layout_basis = 0xcbf29ce484222325ull;
    constexpr uint64 layout_mix( uint64 h, uint64 v ) {
      for( int i = 0; i < 8; ++i ) {
        h ^= ( v >> ( 8 * i ) ) & 0xff;
        h *= 0x100000001b3ull;
      }
      return h;
    }
#define STYX_LAYOUT_TYPE( h, T ) \
  h = styx::mem::layout_mix( styx::mem::layout_mix( h, sizeof( T ) ), alignof( T ) )
#define STYX_LAYOUT_FIELD( h, T, f ) \
  h = styx::mem::layout_mix( styx::mem::layout_mix( h, offsetof( T, f ) ), sizeof( T::f ) )

    constexpr uint64 layout_fingerprint() {
      uint64 h = layout_basis;
      h        = layout_mix( h, sizeof( void * ) );
      h        = layout_mix( h, sizeof( usize ) );
      STYX_LAYOUT_TYPE( h, arena_state );
      STYX_LAYOUT_FIELD( h, arena_state, data );
      STYX_LAYOUT_FIELD( h, arena_state, pos );
      STYX_LAYOUT_FIELD( h, arena_state, end );
      STYX_LAYOUT_FIELD( h, arena_state, cap );
      STYX_LAYOUT_FIELD( h, arena_state, step );
      STYX_LAYOUT_FIELD( h, arena_state, initial );
      STYX_LAYOUT_FIELD( h, arena_state, reserved );
      STYX_LAYOUT_FIELD( h, arena_state, lead );
      STYX_LAYOUT_FIELD( h, arena_state, data_align );
      STYX_LAYOUT_FIELD( h, arena_state, high );
      STYX_LAYOUT_FIELD( h, arena_state, resets );
      STYX_LAYOUT_FIELD( h, arena_state, link );
      STYX_LAYOUT_TYPE( h, arena_ref );
      STYX_LAYOUT_TYPE( h, region_header );
      STYX_LAYOUT_FIELD( h, region_header, magic );
      STYX_LAYOUT_FIELD( h, region_header, base );
      STYX_LAYOUT_FIELD( h, region_header, bytes );
      STYX_LAYOUT_FIELD( h, region_header, used );
      STYX_LAYOUT_FIELD( h, region_header, arena_count );
      STYX_LAYOUT_FIELD( h, region_header, arena_capacity );
      STYX_LAYOUT_FIELD( h, region_header, roots );
      return h;
    }

    struct placed_region;
    struct restored_region;

    class region {
      public:
      // A region of `bytes` at `at.address` (a multiple of os::info().reserve_granularity), with
      // room for the bookkeeping of `max_arenas` arenas. An address in use is reported through
      // STYX_MEM_FAIL, then abort; try_place reports it instead. Arenas added later are linked
      // to `tracker` if it isn't null.
      region( place_at at, usize bytes, uint32 max_arenas, memory_tracker *tracker = nullptr );
      // As the constructor, but an address the OS refuses returns an empty region and placed
      // false (bad sizes still abort).
      static placed_region try_place(
        place_at at, usize bytes, uint32 max_arenas, memory_tracker *tracker = nullptr
      );
      ~region();
      region( const region & )            = delete;
      region &operator=( const region & ) = delete;
      region( region &&other ) noexcept;
      region &operator=( region &&other ) noexcept;

      // Adds an arena with a slice of `cap` bytes (rounded up to a page), `initial` committed
      // now and at least `step` more at a time as it fills; the sizes mean what they mean for a
      // growing arena. The reference stays valid for the region's life, across moves.
      arena_ref add_arena( usize initial, usize step, usize cap );

      // As add_arena, sized in elements of T, for an arena that holds one array of T: its
      // typed reference has count(), operator[] and data() as a typed growing arena has.
      template <class T> typed_arena_ref<T> add_typed_arena( usize initial, usize step, usize cap );
      // The i-th arena added, typed. It must hold only T (its position a whole number of T),
      // as one added by add_typed_arena<T> does; anything else is reported through
      // STYX_MEM_FAIL.
      template <class T> typed_arena_ref<T> typed_arena( uint32 i );

      uint32    arena_count() const;
      arena_ref arena( uint32 i );              // the i-th arena added
      void      reset( uint32 i );              // ends the lifetime of everything in arena i; O(1)
      void      reset_and_decommit( uint32 i ); // and gives its pages above initial back
      void      reset_all();

      void  set_root( uint32 i, void *p ); // i < region_root_count
      void *root( uint32 i ) const;

      char  *base() const;       // the region's address; null when empty
      usize  size() const;       // its reservation in bytes
      usize  used() const;       // bytes handed out to the header and arenas
      usize  space_left() const; // the largest cap add_arena can still take
      uint32 arenas_left() const;

      void release(); // gives the whole reservation back now; every arena reference ends; empty

      // Writes the region through `write`: a region_dump_header with `layout`, the head, and
      // each arena's used bytes (not its free or uncommitted space). False when write fails.
      // Nothing may push into the region meanwhile.
      bool dump( region_write_fn write, void *context, region_layout layout ) const;
      // Rebuilds a dumped region at its address in this process, with every pointer in it valid
      // again (pointers into the region only, see above). The status says why it failed, and
      // then the region is empty and nothing is reserved. The arenas' tracker links are cleared,
      // then linked to `tracker` if it isn't null. Their reset counts and peaks are the dump's.
      static restored_region restore(
        region_read_fn read, void *context, region_layout layout,
        region_layout_check check = region_check_layout, memory_tracker *tracker = nullptr
      );

      private:
      explicit region( region_header *h, memory_tracker *tracker );
      static restored_region restore_failed(
        char *base, usize bytes, region_restore_status why, region_layout dumped,
        memory_tracker *tracker
      );
      arena_state *states() const;
      arena_state &state( uint32 i, const char *what ) const;

      region_header  *h_;
      memory_tracker *tracker_;
    };

    // region::try_place's result: the region, and whether it got its address (when not, the
    // region is empty and holds no memory).
    struct placed_region {
      region r;
      bool   placed;
    };

    // region::restore's result: the region (empty unless restored), why, and the layout the dump
    // was taken with (zero when the header couldn't be read).
    struct restored_region {
      region                r;
      region_restore_status status;
      region_layout         dumped;
    };
  } // namespace mem
} // namespace styx

#include <cstdio>

namespace styx {
  namespace mem {
    namespace helpers {
      // Bytes from the region's start to its first arena slice: the header and max_arenas
      // states, rounded up to a page. 0 when max_arenas is too large for any address space.
      inline usize region_head_bytes( uint32 max_arenas ) {
        const usize page = os::info().page_size;
        const usize raw  = sizeof( region_header ) + alignof( arena_state ) +
                           usize( max_arenas ) * sizeof( arena_state );
        return round_up( raw, page );
      }

      inline arena_state *region_states( region_header *h ) {
        const uintptr after = reinterpret_cast<uintptr>( h + 1 );
        const uintptr mask  = uintptr( alignof( arena_state ) - 1 );
        return reinterpret_cast<arena_state *>( ( after + mask ) & ~mask );
      }

      // Reserves the region and commits its header and bookkeeping; the header filled in, no
      // arenas. Null when the OS refuses (the address in use or misaligned), unless `must`,
      // which reports through STYX_MEM_FAIL. Bad sizes always do.
      inline region_header *make_region(
        void *address, usize bytes, uint32 max_arenas, bool must
      ) {
        char        msg[192];
        const usize head = region_head_bytes( max_arenas );
        if( bytes > SIZE_MAX / 2 || head >= bytes ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: region: bad sizes: %zu bytes can't hold the header of %u arenas (%zu bytes) "
            "and any arena",
            bytes, unsigned( max_arenas ), head
          );
          fail( msg );
        }
        const usize body = round_up( bytes, os::info().page_size );
        char       *base = static_cast<char *>( os::reserve_at( address, body ) );
        if( base != nullptr && !os::commit( base, head ) ) {
          os::release( base, body );
          base = nullptr;
        }
        if( base == nullptr ) {
          if( !must ) {
            return nullptr;
          }
          std::snprintf(
            msg, sizeof msg, "styx: region: the OS refused %zu bytes at %p", body, address
          );
          fail( msg );
        }
        region_header *h  = reinterpret_cast<region_header *>( base );
        h->magic          = region_magic;
        h->base           = base;
        h->bytes          = body;
        h->used           = head;
        h->arena_count    = 0;
        h->arena_capacity = max_arenas;
        for( uint32 i = 0; i < region_root_count; ++i ) {
          h->roots[i] = nullptr;
        }
        return h;
      }

      // Gives a region's reservation back; its arenas leave their tracker first.
      inline void release_region( region_header *h ) {
        if( h == nullptr ) {
          return;
        }
        arena_state *s = region_states( h );
        for( uint32 i = 0; i < h->arena_count; ++i ) {
          tracker_list::unlink( s[i] );
          unpoison( s[i].data, s[i].end );
        }
        os::release( h->base, h->bytes );
      }
    } // namespace helpers

    inline region::region( place_at at, usize bytes, uint32 max_arenas, memory_tracker *tracker )
    : h_( helpers::make_region( at.address, bytes, max_arenas, true ) ), tracker_( tracker ) {}

    inline region::region( region_header *h, memory_tracker *tracker )
    : h_( h ), tracker_( tracker ) {}

    inline placed_region region::try_place(
      place_at at, usize bytes, uint32 max_arenas, memory_tracker *tracker
    ) {
      region_header *h = helpers::make_region( at.address, bytes, max_arenas, false );
      return placed_region{ region( h, tracker ), h != nullptr };
    }

    inline region::~region() { helpers::release_region( h_ ); }

    // The arenas' bookkeeping is in the region, so a move hands over the pointer and nothing in
    // the region changes.
    inline region::region( region &&other ) noexcept : h_( other.h_ ), tracker_( other.tracker_ ) {
      other.h_ = nullptr;
    }
    inline region &region::operator=( region &&other ) noexcept {
      if( this != &other ) {
        helpers::release_region( h_ );
        h_       = other.h_;
        tracker_ = other.tracker_;
        other.h_ = nullptr;
      }
      return *this;
    }

    inline arena_state *region::states() const { return helpers::region_states( h_ ); }

    inline arena_state &region::state( uint32 i, const char *what ) const {
      if( h_ == nullptr || i >= h_->arena_count ) {
        char msg[128];
        std::snprintf(
          msg, sizeof msg, "styx: region: %s: no arena %u (%u added)", what, unsigned( i ),
          unsigned( h_ == nullptr ? 0 : h_->arena_count )
        );
        helpers::fail( msg );
      }
      return states()[i];
    }

    inline arena_ref region::add_arena( usize initial, usize step, usize cap ) {
      char msg[192];
      helpers::check_growing_sizes( initial, step, cap, "region" );
      if( cap == 0 ) {
        helpers::fail( "styx: region: an arena needs a cap above 0" );
      }
      if( h_ == nullptr || h_->arena_count == h_->arena_capacity || cap > space_left() ) {
        std::snprintf(
          msg, sizeof msg,
          "styx: region: no room for an arena of %zu bytes (%zu bytes and %u "
          "arenas left)",
          cap, space_left(), unsigned( arenas_left() )
        );
        helpers::fail( msg );
      }
      const usize page  = os::info().page_size;
      const usize slice = helpers::round_up( cap, page );
      const usize first = helpers::first_commit( initial, cap );
      char       *data  = h_->base + h_->used;
      if( first != 0 && !os::commit( data, helpers::round_up( first, page ) ) ) {
        std::snprintf(
          msg, sizeof msg, "styx: region: the OS refused to commit %zu bytes",
          helpers::round_up( first, page )
        );
        helpers::fail( msg );
      }
      // The slice is the grow limit; the region, not the arena, releases it.
      arena_state &s = states()[h_->arena_count];
      s              = helpers::growing_state( data, first, step, cap, slice );
      h_->used += slice;
      h_->arena_count += 1;
      helpers::tracker_list::link( s, tracker_ );
      return arena_ref( s );
    }

    template <class T>
    typed_arena_ref<T> region::add_typed_arena( usize initial, usize step, usize cap ) {
      add_arena(
        helpers::element_bytes( initial, sizeof( T ), "region" ),
        helpers::element_bytes( step, sizeof( T ), "region" ),
        helpers::element_bytes( cap, sizeof( T ), "region" )
      );
      return typed_arena_ref<T>( states()[h_->arena_count - 1] );
    }

    template <class T> typed_arena_ref<T> region::typed_arena( uint32 i ) {
      arena_state &s = state( i, "typed_arena" );
      if( s.pos % sizeof( T ) != 0 ) {
        char msg[128];
        std::snprintf(
          msg, sizeof msg,
          "styx: region: typed_arena: arena %u holds %zu bytes, not a whole number of %zu-byte "
          "elements",
          unsigned( i ), s.pos, sizeof( T )
        );
        helpers::fail( msg );
      }
      return typed_arena_ref<T>( s );
    }

    inline uint32    region::arena_count() const { return h_ == nullptr ? 0 : h_->arena_count; }
    inline arena_ref region::arena( uint32 i ) { return arena_ref( state( i, "arena" ) ); }
    inline void      region::reset( uint32 i ) { helpers::rewind_to( state( i, "reset" ), 0 ); }
    inline void      region::reset_and_decommit( uint32 i ) {
      helpers::reset_and_decommit( state( i, "reset_and_decommit" ) );
    }
    inline void region::reset_all() {
      for( uint32 i = 0; i < arena_count(); ++i ) {
        helpers::rewind_to( states()[i], 0 );
      }
    }

    inline void region::set_root( uint32 i, void *p ) {
      if( h_ == nullptr || i >= region_root_count ) {
        helpers::fail( "styx: region: set_root: no such root slot" );
      }
      h_->roots[i] = p;
    }
    inline void *region::root( uint32 i ) const {
      if( h_ == nullptr || i >= region_root_count ) {
        helpers::fail( "styx: region: root: no such root slot" );
      }
      return h_->roots[i];
    }

    inline char  *region::base() const { return h_ == nullptr ? nullptr : h_->base; }
    inline usize  region::size() const { return h_ == nullptr ? 0 : h_->bytes; }
    inline usize  region::used() const { return h_ == nullptr ? 0 : h_->used; }
    inline usize  region::space_left() const { return h_ == nullptr ? 0 : h_->bytes - h_->used; }
    inline uint32 region::arenas_left() const {
      return h_ == nullptr ? 0 : h_->arena_capacity - h_->arena_count;
    }

    inline void region::release() {
      helpers::release_region( h_ );
      h_ = nullptr;
    }

    inline bool region::dump( region_write_fn write, void *context, region_layout layout ) const {
      if( h_ == nullptr ) {
        helpers::fail( "styx: region: dump: the region is empty" );
      }
      region_dump_header d;
      d.magic          = region_dump_magic;
      d.format         = region_dump_format;
      d.pointer_bytes  = sizeof( void * );
      d.page_size      = os::info().page_size;
      d.styx_layout    = layout.styx;
      d.caller_layout  = layout.caller;
      d.base           = reinterpret_cast<uintptr>( h_->base );
      d.bytes          = h_->bytes;
      d.head_bytes     = helpers::region_head_bytes( h_->arena_capacity );
      d.arena_count    = h_->arena_count;
      d.arena_capacity = h_->arena_capacity;
      if( !write( context, &d, sizeof d ) || !write( context, h_->base, d.head_bytes ) ) {
        return false;
      }
      const arena_state *s = states();
      for( uint32 i = 0; i < h_->arena_count; ++i ) {
        // `write` reads all of it, also the bytes a push skipped to align what it handed out
        helpers::unpoison( s[i].data, s[i].pos );
        if( s[i].pos != 0 && !write( context, s[i].data, s[i].pos ) ) {
          return false;
        }
      }
      return true;
    }

    namespace helpers {
      // A dumped head as read back: does it describe the region `d` says it is? Checks the
      // header against the dump header and each arena's bookkeeping against the region's
      // bounds, so a damaged dump can't make the restore commit or read outside the region.
      inline bool region_head_sane( const region_header *h, const region_dump_header &d ) {
        const uintptr base = uintptr( d.base );
        if(
          h->magic != region_magic || reinterpret_cast<uintptr>( h->base ) != base ||
          h->bytes != d.bytes || h->arena_count != d.arena_count ||
          h->arena_capacity != d.arena_capacity || h->used < d.head_bytes || h->used > d.bytes
        ) {
          return false;
        }
        const usize        page  = os::info().page_size;
        const arena_state *s     = region_states( const_cast<region_header *>( h ) );
        uintptr            slice = base + d.head_bytes; // where arena i's slice must start
        for( uint32 i = 0; i < h->arena_count; ++i ) {
          const uintptr data = reinterpret_cast<uintptr>( s[i].data );
          if(
            data != slice || s[i].reserved != round_up( s[i].cap, page ) || s[i].cap == 0 ||
            s[i].pos > s[i].end || s[i].end > s[i].cap ||
            ( s[i].end != s[i].cap && s[i].end % page != 0 ) ||
            s[i].reserved > base + h->used - data
          ) {
            return false;
          }
          slice += s[i].reserved;
        }
        return slice == base + h->used;
      }
    } // namespace helpers

    // Gives back a reservation a failed restore made, and says why it failed.
    inline restored_region region::restore_failed(
      char *base, usize bytes, region_restore_status why, region_layout dumped,
      memory_tracker *tracker
    ) {
      if( base != nullptr ) {
        os::release( base, bytes );
      }
      return restored_region{ region( nullptr, tracker ), why, dumped };
    }

    inline restored_region region::restore(
      region_read_fn read, void *context, region_layout layout, region_layout_check check,
      memory_tracker *tracker
    ) {
      region_dump_header d;
      region_layout      dumped = { 0, 0 };
      if( !read( context, &d, sizeof d ) ) {
        return restore_failed( nullptr, 0, region_read_failed, dumped, tracker );
      }
      if( d.magic != region_dump_magic || d.format != region_dump_format ) {
        return restore_failed( nullptr, 0, region_not_a_dump, dumped, tracker );
      }
      dumped = region_layout{ d.styx_layout, d.caller_layout };
      if( d.pointer_bytes != sizeof( void * ) || d.page_size != os::info().page_size ) {
        return restore_failed( nullptr, 0, region_other_machine, dumped, tracker );
      }
      if(
        check == region_check_layout &&
        ( d.styx_layout != layout.styx || d.caller_layout != layout.caller )
      ) {
        return restore_failed( nullptr, 0, region_layout_differs, dumped, tracker );
      }
      if(
        d.arena_count > d.arena_capacity || d.arena_capacity > ( 1u << 24 ) ||
        d.head_bytes != helpers::region_head_bytes( d.arena_capacity ) || d.head_bytes >= d.bytes ||
        d.bytes > SIZE_MAX / 2 || d.base == 0 || d.base % os::info().reserve_granularity != 0 ||
        d.bytes % os::info().page_size != 0
      ) {
        return restore_failed( nullptr, 0, region_corrupt, dumped, tracker );
      }
      const usize bytes = usize( d.bytes );
      char       *base =
        static_cast<char *>( os::reserve_at( reinterpret_cast<void *>( d.base ), bytes ) );
      if( base == nullptr ) {
        return restore_failed( nullptr, 0, region_address_in_use, dumped, tracker );
      }
      if( !os::commit( base, usize( d.head_bytes ) ) ) {
        return restore_failed( base, bytes, region_out_of_memory, dumped, tracker );
      }
      if( !read( context, base, usize( d.head_bytes ) ) ) {
        return restore_failed( base, bytes, region_read_failed, dumped, tracker );
      }
      region_header *h = reinterpret_cast<region_header *>( base );
      if( !helpers::region_head_sane( h, d ) ) {
        return restore_failed( base, bytes, region_corrupt, dumped, tracker );
      }
      const usize  page = os::info().page_size;
      arena_state *s    = helpers::region_states( h );
      for( uint32 i = 0; i < h->arena_count; ++i ) {
        s[i].link = arena_link{ nullptr, nullptr, nullptr };
        if( s[i].end != 0 && !os::commit( s[i].data, helpers::round_up( s[i].end, page ) ) ) {
          return restore_failed( base, bytes, region_out_of_memory, dumped, tracker );
        }
        if( s[i].pos != 0 && !read( context, s[i].data, s[i].pos ) ) {
          return restore_failed( base, bytes, region_read_failed, dumped, tracker );
        }
      }
      // Only now that nothing can fail: restore_failed gives the memory back as it is, and memory
      // released while poisoned would stay poisoned for whoever gets its address next.
      for( uint32 i = 0; i < h->arena_count; ++i ) {
        helpers::poison_new( s[i].data + s[i].pos, s[i].end - s[i].pos );
        helpers::tracker_list::link( s[i], tracker );
      }
      return restored_region{ region( h, tracker ), region_restored, dumped };
    }
  } // namespace mem
} // namespace styx

#endif // STYX_LAYER_MEMORY

#ifndef STYX_LAYER_COLLECTIONS
#define STYX_LAYER_COLLECTIONS

// styx::col: collections on styx's arenas. They take their memory from an arena the caller
// owns, through mem::arena_ref, and never free it: what they leave behind stays until the
// arena's reset. Their operations are free functions, found by argument-dependent lookup;
// code that uses many of them can pull them in with `using namespace styx::col`.
//
//   slice<T>          a view of elements of any type: pointer and count
//   str_slice         a view of UTF-8 text: pointer and size in bytes, no zero byte promised
//   str               finished text: a str_slice whose byte after the end is zero
//   string_builder    appends text into an arena and finishes it as a str
//   fixed_array<T>    an array whose capacity is given when it is made
//   block_array<T>    an array that grows in fixed blocks behind a directory
//   scan_array<T>     an array searched for keys in a range without reading all of it
//   (the dedicated array is mem::typed_growing_arena<T>, with view() for its slice)
//   heap<T, Order>    a binary heap on one of the arrays: the item that comes first at the top
//   hash_map<K, V>    a hash map with its entries in insertion order, erase by marking
//   fixed_unstable_map<K, V>  a hash map of a fixed capacity whose erase reuses the place, by
//                     moving other entries
//   ring_buffer<T>    slots of a power-of-two count, indexed by a position that wraps around
//   fifo_queue<T>     first in, first out, on a ring_buffer
//   block_ring<T>     contiguous blocks of any size on a ring, released oldest first
//
// Bounds and lifetime checks run only under STYX_MEM_CHECK, as the arenas' own.


#include <cstddef>
#include <new>
#include <type_traits>

#include <cstddef>
#include <cstdio>


// The arrays' shared code (namespace styx::col::helpers, not part of the API): their failure
// reports and the block array's directory, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // A push past a fixed array's capacity: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void array_full( usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_array full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }

      // The largest power of two of elements of `size` bytes that fits in `block_bytes`, at
      // least 1.
      constexpr usize elements_per_block( usize size, usize block_bytes ) {
        usize n = 1;
        while( n * 2 * size <= block_bytes ) {
          n *= 2;
        }
        return n;
      }

      // log2 of a power of two.
      constexpr usize log2( usize power_of_two ) {
        usize s = 0;
        while( ( usize( 1 ) << s ) < power_of_two ) {
          ++s;
        }
        return s;
      }

      // A size given to a block array whose size is fixed at compile time, and not the same.
      [[noreturn]] inline void block_size_mismatch( usize given, usize fixed ) {
        char msg[160];
        std::snprintf(
          msg, sizeof msg, "styx: block_array: block size %zu given, fixed at %zu", given, fixed
        );
        mem::helpers::fail( msg );
      }

      // A block array's elements per block and its log2: constants when the block size is fixed
      // at compile time (BlockBytes > 0), so indexing shifts and masks by immediates; fields set
      // from the size given at run time when BlockBytes is 0.
      template <class T, usize BlockBytes> struct block_geometry {
        static constexpr usize per_block = elements_per_block( sizeof( T ), BlockBytes );
        static constexpr usize shift     = log2( per_block );

        explicit block_geometry( usize block_bytes ) {
          if( block_bytes != BlockBytes ) {
            block_size_mismatch( block_bytes, BlockBytes );
          }
        }
      };

      template <class T> struct block_geometry<T, 0> {
        usize per_block; // elements per block, a power of two
        usize shift;     // log2( per_block )

        explicit block_geometry( usize block_bytes )
        : per_block( elements_per_block( sizeof( T ), block_bytes ) ), shift( log2( per_block ) ) {}
      };

      // A block array's directory of block pointers.
      struct directory {
        void **blocks;
        usize  cap;
      };

      // Room for one more block pointer: the same directory, or a new one twice as large (4 to
      // start) with the `count` pointers copied over. The old one stays until the arena's reset.
      inline directory grow_directory(
        mem::arena_ref a, void **blocks, usize count, usize cap, const char *kind
      ) {
        if( count < cap ) {
          return directory{ blocks, cap };
        }
        const usize new_cap = cap != 0 ? cap * 2 : 4;
        void      **d       = static_cast<void **>( a.push_bytes(
          mem::helpers::element_bytes( new_cap, sizeof( void * ), kind ), alignof( void * )
        ) );
        if( count != 0 ) {
          mem::copy( d, blocks, count * sizeof( void * ) );
        }
        return directory{ d, new_cap };
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
#include <cstddef>

#include <cstddef>
#include <cstdio>


// The collections' shared checks (namespace styx::col::helpers, not part of the API). They
// report through the arenas' failure hook, STYX_MEM_FAIL, then abort, and compile to nothing
// without STYX_MEM_CHECK.

namespace styx {
  namespace col {
    namespace helpers {
      // An index below `count`, or a report naming the collection `kind`.
      inline void check_index( usize i, usize count, const char *kind ) {
#if defined( STYX_MEM_CHECK )
        if( i >= count ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: index %zu out of range (count %zu)", kind, i, count
          );
          mem::helpers::fail( msg );
        }
#else
        (void)i;
        (void)count;
        (void)kind;
#endif
      }

      // A collection holding memory from `a` (data non-null) checks that the arena hasn't been
      // reset or released since it took it, when the count was `resets`.
      inline void check_resets(
        mem::arena_ref a, const void *data, usize resets, const char *kind
      ) {
#if defined( STYX_MEM_CHECK )
        if( data != nullptr && a.reset_count() != resets ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: its arena was reset or released under it", kind
          );
          mem::helpers::fail( msg );
        }
#else
        (void)a;
        (void)data;
        (void)resets;
        (void)kind;
#endif
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // A view of `count` elements of T at `data`: it owns nothing, never grows and has no arena.
    // Built as an aggregate: slice<int>{ p, n }. operator[] checks the index under
    // STYX_MEM_CHECK; begin and end make it usable in a range-for loop.
    template <class T> struct slice {
      T    *data;
      usize count;

      T &operator[]( usize i ) const {
        helpers::check_index( i, count, "slice" );
        return data[i];
      }
    };

    template <class T> T *begin( slice<T> s ) { return s.data; }
    template <class T> T *end( slice<T> s ) { return s.data + s.count; }
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // Arrays come in three kinds, by how they may grow (none ever moves an element, so pointers
    // to elements stay valid until the arena's reset):
    //
    //   fixed_array<T>               its capacity is given when it is made and never grows, so
    //                                many can share one arena; its data is one slice
    //   mem::typed_growing_arena<T>  the dedicated array: an arena of its own that grows in
    //                                place up to its cap, one slice at any time (view())
    //   block_array<T, BlockBytes>   grows without limit on a shared arena, in fixed blocks
    //                                behind a directory; no single slice, read block by block
    //
    // T must be trivially destructible: the arenas never run destructors. Pushes construct the
    // elements in place, as the typed arenas' do. The arrays hold an arena_ref and must not
    // outlive a move of their arena; under STYX_MEM_CHECK they check indexes and that the arena
    // hasn't been reset under them. They can be moved, which leaves the source empty, but not
    // copied: two arrays would push into one buffer.
    // Their fields are public, as a slice's are: nothing hides, the caller keeps them sensible.

    // An array of at most `cap` elements, taken from the arena at once when it is made. Pushing
    // past the capacity is reported through STYX_MEM_FAIL, then abort; try_push returns nullptr
    // instead.
    //
    // The fields are public: elements can be written into data directly and count set after, and
    // a.count = 0 empties it. Keep count <= cap. arena and resets exist for the STYX_MEM_CHECK
    // check that the arena wasn't reset under the array.
    template <class T> struct fixed_array {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      usize          count;
      usize          cap;
      usize          resets; // the arena's reset count when data was taken

      fixed_array( mem::arena_ref a, usize capacity )
      : arena( a ),
        data(
          static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( capacity, sizeof( T ), "fixed_array" ), alignof( T )
          ) )
        ),
        count( 0 ), cap( capacity ), resets( a.reset_count() ) {}
      fixed_array( const fixed_array & )            = delete;
      fixed_array &operator=( const fixed_array & ) = delete;
      fixed_array( fixed_array &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old elements stay in their arena until its reset.
      fixed_array &operator=( fixed_array &&other ) noexcept {
        if( this != &other ) {
          take( other );
        }
        return *this;
      }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }
      T *try_push( const T &value ) {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        if( count == cap ) {
          return nullptr;
        }
        return new( data + count++ ) T( value );
      }

      // Ends the last n elements, whose memory the next pushes reuse; false, changing nothing,
      // when fewer are there.
      bool pop( usize n = 1 ) {
        if( n > count ) {
          return false;
        }
        count -= n;
        return true;
      }
      // The last element, or nullptr when there is none: read it here before popping it.
      T *last() const { return count != 0 ? data + count - 1 : nullptr; }
      // Ends every element, as block_array's clear() does.
      void clear() { count = 0; }

      T &operator[]( usize i ) const {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        helpers::check_index( i, count, "fixed_array" );
        return data[i];
      }
      T *begin() const { return data; }
      T *end() const { return data + count; }

      private:
      void take( fixed_array &other ) {
        arena       = other.arena;
        data        = other.data;
        count       = other.count;
        cap         = other.cap;
        resets      = other.resets;
        other.data  = nullptr;
        other.count = 0;
        other.cap   = 0;
      }
      T *slot() {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        if( count == cap ) {
          helpers::array_full( cap );
        }
        return data + count++;
      }
    };

    // An array on a shared arena that grows without limit: its elements sit in blocks of
    // per_block elements (the largest power of two that fits in the block size, at least one)
    // behind a directory of block pointers. Growing pushes a new block, and when the directory
    // is full a new one twice as large; no element moves. Every array takes at least one block,
    // so it suits a few large arrays, not many small ones.
    //
    // The block size is BlockBytes, 4 KB (a page) by default, fixed at compile time so that
    // indexing shifts and masks by constants. block_array<T, 0> takes it at run time instead,
    // from the constructor, at the cost of loading it: Quickhull built 3-15% slower that way.
    //
    //   block_array<particle>        a( arena );          // 4 KB blocks
    //   block_array<particle, 16384> b( arena );          // 16 KB blocks
    //   block_array<particle, 0>     c( arena, bytes );   // chosen at run time
    //
    // There is no single slice. operator[] loads the directory first, which is fine for lookups
    // but 3-62 times slower than a pointer loop for reading everything (explorations/
    // block_reads); read everything block by block instead, which is as fast as a contiguous
    // array:
    //
    //   for( usize k = 0; k < a.blocks; ++k ) {
    //     for( particle &p : a.block( k ) ) { ... }
    //   }
    //
    // last() is the last element (nullptr when empty), pop( n ) ends the last n elements and
    // clear() all of them, but both keep the blocks, and later pushes fill them again before
    // taking new ones, so an array emptied and refilled in a loop takes memory only for the
    // largest fill. Pointers to ended elements then point at the new ones.
    //
    // The fields are public; change them only together: block k is dir[k], every block but the
    // last in use holds per_block elements, the blocks from `blocks` up to `taken` are kept for
    // reuse, and count fills blocks of the dir_cap the directory has room for. Blocks of 1 KB
    // or more start on a 64-byte line; smaller ones only as T needs, so tiny blocks waste
    // nothing on padding.
    template <class T, usize BlockBytes = 4096>
    struct block_array : helpers::block_geometry<T, BlockBytes> {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );
      using geometry = helpers::block_geometry<T, BlockBytes>;
      using geometry::per_block;
      using geometry::shift;

      mem::arena_ref arena;
      void         **dir;     // the blocks, each T[per_block]; null before the first push
      usize          blocks;  // blocks in use
      usize          taken;   // blocks taken from the arena: in use, then kept by clear()
      usize          dir_cap; // block pointers the directory has room for
      usize          count;   // elements
      usize          resets;  // the arena's reset count when the directory was first taken

      // block_bytes is needed only with BlockBytes 0; otherwise it must be BlockBytes, so that
      // code can pass the size to an array of either kind.
      explicit block_array(
        mem::arena_ref a, usize block_bytes = BlockBytes != 0 ? BlockBytes : 4096
      )
      : geometry( block_bytes ), arena( a ), dir( nullptr ), blocks( 0 ), taken( 0 ), dir_cap( 0 ),
        count( 0 ), resets( a.reset_count() ) {}
      block_array( const block_array & )            = delete;
      block_array &operator=( const block_array & ) = delete;
      block_array( block_array &&other ) noexcept : geometry( other ), arena( other.arena ) {
        take( other );
      }
      // The old elements stay in their arena until its reset.
      block_array &operator=( block_array &&other ) noexcept {
        if( this != &other ) {
          take( other );
        }
        return *this;
      }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }

      // Ends the last n elements, keeping their blocks for the pushes that follow; false,
      // changing nothing, when fewer are there.
      bool pop( usize n = 1 ) {
        if( n > count ) {
          return false;
        }
        count -= n;
        blocks = ( count + per_block - 1 ) >> shift;
        return true;
      }
      // The last element, or nullptr when there is none: read it here before popping it.
      T *last() const {
        return count != 0 ? static_cast<T *>( dir[( count - 1 ) >> shift] ) +
                              ( ( count - 1 ) & ( per_block - 1 ) ) :
                            nullptr;
      }
      // Empties the array and keeps its blocks for the pushes that follow.
      void clear() {
        count  = 0;
        blocks = 0;
      }

      T &operator[]( usize i ) const {
        helpers::check_resets( arena, dir, resets, "block_array" );
        helpers::check_index( i, count, "block_array" );
        return static_cast<T *>( dir[i >> shift] )[i & ( per_block - 1 )];
      }

      // Block k's elements: per_block of them, fewer in the last block.
      slice<T> block( usize k ) const {
        helpers::check_index( k, blocks, "block_array block" );
        return slice<T>{
          static_cast<T *>( dir[k] ), k + 1 < blocks ? per_block : count - ( k << shift )
        };
      }

      private:
      void take( block_array &other ) {
        static_cast<geometry &>( *this ) = other;
        arena                            = other.arena;
        dir                              = other.dir;
        blocks                           = other.blocks;
        taken                            = other.taken;
        dir_cap                          = other.dir_cap;
        count                            = other.count;
        resets                           = other.resets;
        other.dir                        = nullptr;
        other.blocks                     = 0;
        other.taken                      = 0;
        other.dir_cap                    = 0;
        other.count                      = 0;
      }
      T *slot() {
        helpers::check_resets( arena, dir, resets, "block_array" );
        const usize in_block = count & ( per_block - 1 );
        if( in_block == 0 ) {
          if( blocks == taken ) {
            if( dir == nullptr ) {
              resets = arena.reset_count();
            }
            const helpers::directory d =
              helpers::grow_directory( arena, dir, taken, dir_cap, "block_array" );
            dir               = d.blocks;
            dir_cap           = d.cap;
            const usize bytes = per_block * sizeof( T );
            const usize line  = bytes >= 1024 && alignof( T ) < 64 ? 64 : alignof( T );
            dir[taken]        = arena.push_bytes( bytes, line );
            ++taken;
          }
          ++blocks;
        }
        ++count;
        return static_cast<T *>( dir[blocks - 1] ) + in_block;
      }
    };

    // The elements as one slice: a fixed array's, or a typed growing arena's (the dedicated
    // array).
    template <class T> slice<T> view( const fixed_array<T> &a ) {
      return slice<T>{ a.data, a.count };
    }
    template <class T> slice<T> view( mem::typed_growing_arena<T> &a ) {
      return slice<T>{ a.data(), a.count() };
    }
    template <class T> slice<const T> view( const mem::typed_growing_arena<T> &a ) {
      return slice<const T>{ a.data(), a.count() };
    }
  } // namespace col
} // namespace styx
#include <utility>

#include <cstddef>

namespace styx {
  namespace col {
    namespace helpers {
      // A heap in items[0 .. count): entry i's children are 2 i + 1 and 2 i + 2, and none comes
      // before its parent. Items is anything with operator[]: a pointer or an array. The moved
      // entry is held back and written once, at its place.

      // Entry i down to its place, below every child that comes before it.
      template <class T, class Items, class Order>
      void sift_down( Items &items, usize i, usize count, const Order &order ) {
        const T moved = items[i];
        for( ;; ) {
          usize c = 2 * i + 1;
          if( c >= count ) {
            break;
          }
          if( c + 1 < count && order.before( items[c + 1], items[c] ) ) {
            ++c;
          }
          if( !order.before( items[c], moved ) ) {
            break;
          }
          items[i] = items[c];
          i        = c;
        }
        items[i] = moved;
      }

      // Entry i up to its place, above every parent it comes before.
      template <class T, class Items, class Order>
      void sift_up( Items &items, usize i, const Order &order ) {
        const T moved = items[i];
        while( i > 0 ) {
          const usize up = ( i - 1 ) / 2;
          if( !order.before( moved, items[up] ) ) {
            break;
          }
          items[i] = items[up];
          i        = up;
        }
        items[i] = moved;
      }

      // Any entries made a heap, in time linear in their count.
      template <class T, class Items, class Order>
      void make_heap( Items &items, usize count, const Order &order ) {
        for( usize i = count / 2; i-- > 0; ) {
          sift_down<T>( items, i, count, order );
        }
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // A binary heap: the item that comes first by `order` is always at the top, and pushing or
    // popping one takes about log2 n steps. For work taken best first: the face with the furthest
    // point, the next event.
    //
    // Order says which of two items comes first, so the caller chooses what the top is:
    //
    //   struct furthest {
    //     bool before( const candidate &a, const candidate &b ) const { return a.dist > b.dist; }
    //   };
    //   col::heap<candidate, furthest> h( col::block_array<candidate>( arena ) );
    //   h.push( c );
    //   const candidate best = h.pop();
    //
    // before() must be false for two equal items. An Order may hold what it compares by, such as a
    // pointer to the keys of items that are indices. Which of several equal items comes out first
    // depends on the order of the pushes, but is the same every time.
    //
    // The items sit in `items`, a block_array that grows or a fixed_array of a known capacity,
    // with which a push and a pop take about a sixth less time.
    // Both fields are public: items can be pushed into it directly, or their keys changed, with
    // settle() after.
    template <class T, class Order, class Array = block_array<T>> struct heap {
      Array items; // items[0] is the top
      Order order;

      explicit heap( Array &&empty, const Order &by = Order() )
      : items( std::move( empty ) ), order( by ) {}

      usize    count() const { return items.count; }
      const T &top() const { return items[0]; }

      void push( const T &value ) {
        items.push( value );
        helpers::sift_up<T>( items, items.count - 1, order );
      }

      // Takes the top out and returns it. The heap must not be empty.
      T pop() {
        const T first = items[0], last = items[items.count - 1];
        items.pop();
        if( items.count > 0 ) {
          items[0] = last;
          helpers::sift_down<T>( items, 0, items.count, order );
        }
        return first;
      }

      // The top moved down to its place, after its key changed to one that comes later.
      void settle_top() { helpers::sift_down<T>( items, 0, items.count, order ); }

      // Every item put in place, after any change: cheaper than pushing them one by one.
      void settle() { helpers::make_heap<T>( items, items.count, order ); }
    };
  } // namespace col
} // namespace styx
#include <cstddef>
#include <cstdint>

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <cstddef>
#include <cstdint>

// The hash map's slot table, kept apart from the map's template so the growth strategy can be
// swapped without touching it. A slot is 64 bits: the entry's index in the high half, its hash
// tag in the low half. Tag 0 is an empty slot. A live tag has bit 0 set; erasing clears it, so
// an erased slot never matches a lookup's tag but still continues a probe. A tag's home slot
// comes from its own bits, so rebuilding the table needs no key and no hash.

namespace styx {
  namespace col {
    namespace helpers {
      struct slot_table {
        uint64 *slots; // null before the first insert
        usize   mask;  // slot count - 1; the slot count is a power of two
        usize   used;  // slots not empty: live and erased
      };

      inline uint32 live_tag( uint64 hash ) { return uint32( hash >> 32 ) | 1u; }
      inline uint32 erased_tag( uint32 tag ) {
        const uint32 t = tag & ~1u;
        return t != 0 ? t : 2u; // never 0, which would end probes early
      }
      inline usize home_slot( uint32 tag, usize mask ) { return usize( tag >> 1 ) & mask; }

      // The first empty slot on a tag's way, for a key that the table doesn't have.
      inline usize empty_slot( const slot_table &t, uint32 tag ) {
        usize i = home_slot( tag, t.mask );
        while( t.slots[i] != 0 ) {
          i = ( i + 1 ) & t.mask;
        }
        return i;
      }

      // Whether one more slot can be used without passing 3/4 full.
      inline bool slots_have_room( const slot_table &t ) {
        return t.slots != nullptr && ( t.used + 1 ) * 4 <= ( t.mask + 1 ) * 3;
      }

      // A table with room for `live` entries at most 3/8 full (so a full table doubles), at
      // least 16 slots; the old table's live slots are placed into it and the old one is left
      // in the arena. Adds the bytes taken to `bytes`.
      inline slot_table rebuild_slots(
        mem::arena_ref a, const slot_table &old, usize live, usize *bytes
      ) {
        usize n = 16;
        while( live * 8 > n * 3 ) {
          n *= 2;
        }
        if( n > ( usize( 1 ) << 32 ) ) {
          mem::helpers::fail( "styx: hash_map: more than 2^32 slots" );
        }
        const usize size = mem::helpers::element_bytes( n, sizeof( uint64 ), "hash_map" );
        slot_table  t{ static_cast<uint64 *>( a.push_bytes_zeroed( size, 64 ) ), n - 1, 0 };
        *bytes += size;
        if( old.slots != nullptr ) {
          for( usize i = 0; i <= old.mask; ++i ) {
            const uint64 s = old.slots[i];
            if( ( s & 1u ) != 0 ) {
              t.slots[empty_slot( t, uint32( s ) )] = s;
              ++t.used;
            }
          }
        }
        return t;
      }

      [[noreturn]] inline void map_too_many_entries() {
        mem::helpers::fail( "styx: hash_map: more than 2^32 - 1 entries" );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx
#include <cstddef>


namespace styx {
  namespace col {
    // Text is UTF-8: every Unicode character is one to four bytes, so the text types hold bytes
    // (char) and sizes count bytes. Searching, cutting and comparing work byte by byte and stay
    // correct, since no character's bytes appear inside another's; walking characters is
    // decode_utf8's job. Case folding and normalisation are out of scope.

    // A view of `size` bytes of text at `data`: it owns nothing, and no zero byte after the end
    // is promised, since it may point into the middle of other text. data is never null.
    struct str_slice {
      const char *data;
      usize       size;

      str_slice();                                   // empty
      str_slice( const char *z );                    // a zero-terminated string, such as a literal
      str_slice( const char *p, usize n );           // n bytes at p
      explicit str_slice( slice<const char> bytes ); // bytes taken to be text

      char operator[]( usize i ) const; // the index is checked under STYX_MEM_CHECK
    };

    // Finished text: a str_slice whose byte data[size] is zero, so data can go straight to
    // printf, fopen and the OS. Functions that need the zero take a str; cutting a str gives a
    // str_slice, since the piece may not end at the zero. A string_builder or copy() makes one
    // in an arena; a literal is one too. It is never changed.
    struct str : str_slice {
      str();                         // ""
      str( const char *z );          // a zero-terminated string, such as a literal
      str( const char *p, usize n ); // p[n] must be 0 (checked under STYX_MEM_CHECK)
    };

    const char       *begin( str_slice s );
    const char       *end( str_slice s );
    slice<const char> bytes( str_slice s );

    // Pieces. Positions past the end are clamped, so these never fail: take( s, 100 ) of a
    // 5-byte s is s.
    str_slice take( str_slice s, usize n );               // the first n bytes
    str_slice drop( str_slice s, usize n );               // all but the first n bytes
    str_slice take_last( str_slice s, usize n );          // the last n bytes
    str_slice drop_last( str_slice s, usize n );          // all but the last n bytes
    str_slice sub( str_slice s, usize start, usize end ); // bytes [start, end)
    str_slice trim( str_slice s );       // without leading and trailing ASCII white space
    str_slice trim_start( str_slice s ); // without leading ASCII white space
    str_slice trim_end( str_slice s );   // without trailing ASCII white space

    // Searching: the index of the first (or last) match, or s.size when there is none, so
    // take( s, find( s, ',' ) ) is everything before the first comma, or all of s.
    usize find( str_slice s, char c );
    usize find( str_slice s, str_slice what ); // an empty `what` is found at 0
    usize find_last( str_slice s, char c );
    bool  contains( str_slice s, str_slice what );
    bool  starts_with( str_slice s, str_slice prefix );
    bool  ends_with( str_slice s, str_slice suffix );

    // s cut at the first separator: the text before it and after it, and whether there was
    // one. Without a separator, before is all of s and after is empty. Splitting a line into
    // fields is a loop of cuts.
    struct cut_res {
      str_slice before;
      str_slice after;
      bool      found;
    };
    cut_res cut( str_slice s, char sep );
    cut_res cut( str_slice s, str_slice sep );

    // Byte-wise comparison: negative, zero or positive as a sorts before, equal to or after b
    // (a prefix sorts first). For UTF-8 this is code point order.
    int  compare( str_slice a, str_slice b );
    bool operator==( str_slice a, str_slice b );
    bool operator!=( str_slice a, str_slice b );
    bool operator<( str_slice a, str_slice b );

    // A 64-bit hash of the bytes, for hash maps: 8 bytes at a time, each mixed in with a folded
    // 128-bit multiply, then splitmix64's finalizer. Not seeded, so not for keys an attacker
    // chooses.
    uint64 hash( str_slice s );

    // Numbers at the start of s, as std::from_chars reads them: no leading white space or '+',
    // and doubles in fixed or scientific form, or inf or nan. ok is false when s doesn't start
    // with a number or it doesn't fit the type; rest is the text after the number (all of s
    // when not ok).
    template <class T> struct parsed {
      T         value;
      str_slice rest;
      bool      ok;
    };
    typedef parsed<int64>  parsed_int64;
    typedef parsed<uint64> parsed_uint64;
    typedef parsed<fp64>   parsed_fp64;

    parsed_int64  parse_int64( str_slice s );
    parsed_uint64 parse_uint64( str_slice s );
    parsed_fp64   parse_fp64( str_slice s );

    // UTF-8. decode_utf8 reads the character starting at byte i (i < s.size): its code point and
    // its size in bytes. Bytes that aren't valid UTF-8 (a stray continuation byte, a cut-off or
    // overlong sequence, a surrogate, a value above U+10FFFF) decode one byte at a time as
    // U+FFFD with valid false, so a walk always moves on:
    //   for( usize i = 0; i < s.size; i += decode_utf8( s, i ).size ) { ... }
    // encode_utf8 gives a code point's bytes (U+FFFD for one that isn't a valid character).
    struct code_point {
      char32_t value;
      usize    size;
      bool     valid;
    };
    struct utf8_bytes {
      char  bytes[4];
      usize size;
    };
    code_point decode_utf8( str_slice s, usize i );
    utf8_bytes encode_utf8( char32_t c );
    bool       valid_utf8( str_slice s );
    usize      count_code_points( str_slice s ); // an invalid byte counts as one

    // s copied into the arena with a zero byte after it.
    str copy( mem::arena_ref a, str_slice s );
  } // namespace col
} // namespace styx

#include <charconv>
#include <cstring>
#include <system_error>

#include <cstddef>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _umul128
#endif

// The text types' shared code (namespace styx::col::helpers, not part of the API): the hash's
// finalizer, the integer formatter and the string builder's growth.

namespace styx {
  namespace col {
    namespace helpers {
      inline bool is_space( char c ) {
        return c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f';
      }

      template <class W> inline W load( const char *p ) {
        W w;
        mem::copy<sizeof( W )>( &w, p );
        return w;
      }

      // Whether the n <= 32 bytes at a and b are the same, with no loop (a loop here, clang
      // vectorises and sets up in front of the map's probe, costing every find): two or four
      // overlapping 8-byte words, two overlapping 4-byte words, or the bytes that also tell texts
      // below 4 bytes apart in hash().
      inline bool same_short( const char *a, const char *b, usize n ) {
        if( n >= 8 ) {
          uint64 d = ( load<uint64>( a ) ^ load<uint64>( b ) ) |
                     ( load<uint64>( a + n - 8 ) ^ load<uint64>( b + n - 8 ) );
          if( n > 16 ) {
            d |= ( load<uint64>( a + 8 ) ^ load<uint64>( b + 8 ) ) |
                 ( load<uint64>( a + n - 16 ) ^ load<uint64>( b + n - 16 ) );
          }
          return d == 0;
        }
        if( n >= 4 ) {
          return ( ( load<uint32>( a ) ^ load<uint32>( b ) ) |
                   ( load<uint32>( a + n - 4 ) ^ load<uint32>( b + n - 4 ) ) ) == 0;
        }
        if( n == 0 ) {
          return true;
        }
        return a[0] == b[0] && a[n >> 1] == b[n >> 1] && a[n - 1] == b[n - 1];
      }

      // a * b as 128 bits, folded to 64 by XOR of the halves: every input bit reaches many
      // output bits, unlike a plain 64-bit multiply, where the top bit only ever flips the top
      // bit (wyhash's and rapidhash's mixing step).
      inline uint64 mul_fold( uint64 a, uint64 b ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        uint64       hi;
        const uint64 lo = _umul128( a, b, &hi );
        return lo ^ hi;
#elif defined( __clang__ ) || defined( __GNUC__ )
        const unsigned __int128 r = static_cast<unsigned __int128>( a ) * b;
        return uint64( r ) ^ uint64( r >> 64 );
#else
#error "styx: mul_fold needs a 64x64->128-bit multiply for this compiler"
#endif
      }

      // Two digits per entry: "00" "01" ... "99".
      constexpr char k_digit_pairs[] = "0001020304050607080910111213141516171819"
                                       "2021222324252627282930313233343536373839"
                                       "4041424344454647484950515253545556575859"
                                       "6061626364656667686970717273747576777879"
                                       "8081828384858687888990919293949596979899";

      // The number of decimal digits of v (1 to 20).
      inline usize digit_count( uint64 v ) {
        usize  n = 1;
        uint64 p = 10;
        while( n < 20 && v >= p ) {
          ++n;
          p *= 10;
        }
        return n;
      }

      // Writes v's digits at p, two at a time from the end; returns how many (at most 20).
      inline usize format_uint( char *p, uint64 v ) {
        const usize n = digit_count( v );
        char       *e = p + n;
        while( v >= 100 ) {
          const usize r = usize( v % 100 );
          v /= 100;
          e -= 2;
          e[0] = k_digit_pairs[2 * r];
          e[1] = k_digit_pairs[2 * r + 1];
        }
        if( v >= 10 ) {
          e -= 2;
          e[0] = k_digit_pairs[2 * v];
          e[1] = k_digit_pairs[2 * v + 1];
        } else {
          e[-1] = char( '0' + v );
        }
        return n;
      }

      // As format_uint, with a '-' for a negative v; at most 20 bytes.
      inline usize format_int( char *p, int64 v ) {
        if( v < 0 ) {
          p[0] = '-';
          return 1 + format_uint( p + 1, 0 - uint64( v ) );
        }
        return format_uint( p, uint64( v ) );
      }

      // A string builder's buffer: its bytes and how many it can hold.
      struct text_block {
        char *data;
        usize cap;
      };

      // The smallest buffer a builder starts with.
      constexpr usize k_min_text_block = 32;

      // A buffer of at least `need` bytes holding the `size` bytes of `data` (null when there is
      // none yet, cap 0): twice the capacity, or `need` if more. It grows in place when the
      // buffer is still the arena's last push, and otherwise is a new push with the bytes copied
      // over; the old buffer stays until the arena's reset.
      inline text_block grow_text(
        mem::arena_ref a, char *data, usize size, usize cap, usize need
      ) {
        usize new_cap = cap * 2;
        if( new_cap < need ) {
          new_cap = need;
        }
        if( new_cap < k_min_text_block ) {
          new_cap = k_min_text_block;
        }
        if( data != nullptr && a.resize_last( data, cap, new_cap ) ) {
          return text_block{ data, new_cap };
        }
        char *p = static_cast<char *>( a.push_bytes( new_cap, 1 ) );
        if( size != 0 ) {
          mem::copy( p, data, size );
        }
        return text_block{ p, new_cap };
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // str_slice and str

    inline str_slice::str_slice() : data( "" ), size( 0 ) {}
    inline str_slice::str_slice( const char *z ) : data( z ), size( std::strlen( z ) ) {}
    inline str_slice::str_slice( const char *p, usize n ) : data( p ), size( n ) {}
    inline str_slice::str_slice( slice<const char> bytes )
    : data( bytes.count != 0 ? bytes.data : "" ), size( bytes.count ) {}
    inline char str_slice::operator[]( usize i ) const {
      helpers::check_index( i, size, "str_slice" );
      return data[i];
    }

    inline str::str() : str_slice() {}
    inline str::str( const char *z ) : str_slice( z ) {}
    inline str::str( const char *p, usize n ) : str_slice( p, n ) {
#if defined( STYX_MEM_CHECK )
      if( p[n] != 0 ) {
        mem::helpers::fail( "styx: str: the byte after the end is not zero" );
      }
#endif
    }

    inline const char       *begin( str_slice s ) { return s.data; }
    inline const char       *end( str_slice s ) { return s.data + s.size; }
    inline slice<const char> bytes( str_slice s ) { return slice<const char>{ s.data, s.size }; }

    // Pieces

    inline str_slice take( str_slice s, usize n ) {
      return str_slice( s.data, n < s.size ? n : s.size );
    }
    inline str_slice drop( str_slice s, usize n ) {
      const usize k = n < s.size ? n : s.size;
      return str_slice( s.data + k, s.size - k );
    }
    inline str_slice take_last( str_slice s, usize n ) {
      return drop( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice drop_last( str_slice s, usize n ) {
      return take( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice sub( str_slice s, usize start, usize end ) {
      const usize e = end < s.size ? end : s.size;
      const usize b = start < e ? start : e;
      return str_slice( s.data + b, e - b );
    }
    inline str_slice trim_start( str_slice s ) {
      usize i = 0;
      while( i < s.size && helpers::is_space( s.data[i] ) ) {
        ++i;
      }
      return str_slice( s.data + i, s.size - i );
    }
    inline str_slice trim_end( str_slice s ) {
      usize n = s.size;
      while( n > 0 && helpers::is_space( s.data[n - 1] ) ) {
        --n;
      }
      return str_slice( s.data, n );
    }
    inline str_slice trim( str_slice s ) { return trim_end( trim_start( s ) ); }

    // Searching

    inline usize find( str_slice s, char c ) {
      if( s.size == 0 ) {
        return 0;
      }
      const void *p = std::memchr( s.data, c, s.size );
      return p != nullptr ? usize( static_cast<const char *>( p ) - s.data ) : s.size;
    }
    inline usize find( str_slice s, str_slice what ) {
      if( what.size == 0 ) {
        return 0;
      }
      if( what.size > s.size ) {
        return s.size;
      }
      const usize last = s.size - what.size; // the last start that fits
      usize       i    = 0;
      while( i <= last ) {
        const void *p = std::memchr( s.data + i, what.data[0], last - i + 1 );
        if( p == nullptr ) {
          return s.size;
        }
        i = usize( static_cast<const char *>( p ) - s.data );
        if( mem::equal( s.data + i, what.data, what.size ) ) {
          return i;
        }
        ++i;
      }
      return s.size;
    }
    inline usize find_last( str_slice s, char c ) {
      for( usize i = s.size; i > 0; --i ) {
        if( s.data[i - 1] == c ) {
          return i - 1;
        }
      }
      return s.size;
    }
    inline bool contains( str_slice s, str_slice what ) {
      return what.size == 0 || find( s, what ) != s.size;
    }
    inline bool starts_with( str_slice s, str_slice prefix ) {
      return prefix.size <= s.size && mem::equal( s.data, prefix.data, prefix.size );
    }
    inline bool ends_with( str_slice s, str_slice suffix ) {
      return suffix.size <= s.size &&
             mem::equal( s.data + s.size - suffix.size, suffix.data, suffix.size );
    }

    inline cut_res cut( str_slice s, char sep ) {
      const usize i = find( s, sep );
      if( i == s.size ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + 1 ), true };
    }
    inline cut_res cut( str_slice s, str_slice sep ) {
      const usize i = find( s, sep );
      if( i == s.size && sep.size != 0 ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + sep.size ), true };
    }

    // Comparing and hashing

    inline int compare( str_slice a, str_slice b ) {
      const usize n = a.size < b.size ? a.size : b.size;
      const int   c = mem::compare( a.data, b.data, n );
      if( c != 0 ) {
        return c;
      }
      if( a.size < b.size ) {
        return -1;
      }
      return a.size > b.size ? 1 : 0;
    }
    // Texts up to 32 bytes, as map keys mostly are, are compared here a word at a time: a call to
    // memcmp cost the hash map about 3 ns per hit with clang and MSVC. Longer ones go to
    // mem::equal.
    STYX_FORCE_INLINE bool operator==( str_slice a, str_slice b ) {
      const usize n = a.size;
      if( n != b.size ) {
        return false;
      }
      if( n > 32 ) {
        return mem::equal( a.data, b.data, n );
      }
      return helpers::same_short( a.data, b.data, n );
    }
    inline bool operator!=( str_slice a, str_slice b ) { return !( a == b ); }
    inline bool operator<( str_slice a, str_slice b ) { return compare( a, b ) < 0; }

    // The length seeds the state, each 8-byte word is mixed in with a folded 128-bit multiply,
    // and the last 1-8 bytes are read as two overlapping 4-byte loads or three single bytes
    // (which, given the length, tell every text apart), so nothing is read outside the text.
    // Forced inline: MSVC called it on every find, passing the text through memory.
    STYX_FORCE_INLINE uint64 hash( str_slice s ) {
      const uint64 k1 = 0x9e3779b97f4a7c15ull;
      const uint64 k2 = 0xd6e8feb86659fd93ull;
      const char  *p  = s.data;
      usize        n  = s.size;
      uint64       h  = helpers::mul_fold( uint64( n ) ^ k1, k2 );
      while( n > 8 ) {
        uint64 w;
        mem::copy<8>( &w, p );
        h = helpers::mul_fold( w ^ k1, h ^ k2 );
        p += 8;
        n -= 8;
      }
      uint64 w = 0;
      if( n >= 4 ) {
        uint32 a;
        uint32 b;
        mem::copy<4>( &a, p );
        mem::copy<4>( &b, p + n - 4 );
        w = uint64( a ) | ( uint64( b ) << 32 );
      } else if( n > 0 ) {
        const unsigned char *q = reinterpret_cast<const unsigned char *>( p );
        w = ( uint64( q[0] ) << 16 ) | ( uint64( q[n >> 1] ) << 8 ) | uint64( q[n - 1] );
      }
      return styx::helpers::mix( helpers::mul_fold( w ^ k1, h ^ k2 ) );
    }

    // Numbers

    namespace helpers {
      template <class T> inline parsed<T> parse_number( str_slice s ) {
        T                            v = 0;
        const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
        if( r.ec != std::errc() ) {
          return parsed<T>{ 0, s, false };
        }
        return parsed<T>{ v, str_slice( r.ptr, usize( s.data + s.size - r.ptr ) ), true };
      }
    } // namespace helpers
    inline parsed_int64  parse_int64( str_slice s ) { return helpers::parse_number<int64>( s ); }
    inline parsed_uint64 parse_uint64( str_slice s ) { return helpers::parse_number<uint64>( s ); }
    inline parsed_fp64   parse_fp64( str_slice s ) { return helpers::parse_number<fp64>( s ); }

    // UTF-8

    inline code_point decode_utf8( str_slice s, usize i ) {
      helpers::check_index( i, s.size, "decode_utf8" );
      const code_point     bad  = code_point{ 0xFFFD, 1, false };
      const unsigned char *p    = reinterpret_cast<const unsigned char *>( s.data ) + i;
      const usize          left = s.size - i;
      const unsigned       c0   = p[0];
      if( c0 < 0x80 ) {
        return code_point{ char32_t( c0 ), 1, true };
      }
      usize    n;
      char32_t cp;
      char32_t min; // the smallest code point that needs n bytes: below it is overlong
      if( ( c0 & 0xE0 ) == 0xC0 ) {
        n   = 2;
        cp  = c0 & 0x1F;
        min = 0x80;
      } else if( ( c0 & 0xF0 ) == 0xE0 ) {
        n   = 3;
        cp  = c0 & 0x0F;
        min = 0x800;
      } else if( ( c0 & 0xF8 ) == 0xF0 ) {
        n   = 4;
        cp  = c0 & 0x07;
        min = 0x10000;
      } else {
        return bad; // a continuation byte, or 0xF8-0xFF
      }
      if( left < n ) {
        return bad;
      }
      for( usize k = 1; k < n; ++k ) {
        if( ( p[k] & 0xC0 ) != 0x80 ) {
          return bad;
        }
        cp = ( cp << 6 ) | ( p[k] & 0x3F );
      }
      if( cp < min || cp > 0x10FFFF || ( cp >= 0xD800 && cp <= 0xDFFF ) ) {
        return bad;
      }
      return code_point{ cp, n, true };
    }

    inline utf8_bytes encode_utf8( char32_t c ) {
      if( c > 0x10FFFF || ( c >= 0xD800 && c <= 0xDFFF ) ) {
        c = 0xFFFD;
      }
      utf8_bytes b = { { 0, 0, 0, 0 }, 0 };
      if( c < 0x80 ) {
        b.bytes[0] = char( c );
        b.size     = 1;
      } else if( c < 0x800 ) {
        b.bytes[0] = char( 0xC0 | ( c >> 6 ) );
        b.bytes[1] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 2;
      } else if( c < 0x10000 ) {
        b.bytes[0] = char( 0xE0 | ( c >> 12 ) );
        b.bytes[1] = char( 0x80 | ( ( c >> 6 ) & 0x3F ) );
        b.bytes[2] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 3;
      } else {
        b.bytes[0] = char( 0xF0 | ( c >> 18 ) );
        b.bytes[1] = char( 0x80 | ( ( c >> 12 ) & 0x3F ) );
        b.bytes[2] = char( 0x80 | ( ( c >> 6 ) & 0x3F ) );
        b.bytes[3] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 4;
      }
      return b;
    }

    inline bool valid_utf8( str_slice s ) {
      usize i = 0;
      while( i < s.size ) {
        const code_point c = decode_utf8( s, i );
        if( !c.valid ) {
          return false;
        }
        i += c.size;
      }
      return true;
    }

    inline usize count_code_points( str_slice s ) {
      usize n = 0;
      for( usize i = 0; i < s.size; i += decode_utf8( s, i ).size ) {
        ++n;
      }
      return n;
    }

    inline str copy( mem::arena_ref a, str_slice s ) {
      char *p = static_cast<char *>( a.push_bytes( s.size + 1, 1 ) );
      if( s.size != 0 ) {
        mem::copy( p, s.data, s.size );
      }
      p[s.size] = 0;
      return str( p, s.size );
    }
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // The hash of a map key. Integers, enums and pointers are mixed with splitmix64's
    // finalizer, str_slice and str with hash(). Specialise it for other key types:
    //
    //   template <> struct key_hash<my_key> {
    //     static uint64 of( const my_key &k ) { ... }
    //   };
    //
    // Keys are compared with ==.
    template <class K, class Enable = void> struct key_hash;
    template <class K>
    struct key_hash<K, typename std::enable_if<std::is_integral<K>::value>::type> {
      static uint64 of( K k ) { return styx::helpers::mix( uint64( k ) ); }
    };
    template <class K> struct key_hash<K, typename std::enable_if<std::is_enum<K>::value>::type> {
      static uint64 of( K k ) {
        return styx::helpers::mix(
          uint64( static_cast<typename std::underlying_type<K>::type>( k ) )
        );
      }
    };
    template <class K> struct key_hash<K *> {
      static uint64 of( const K *k ) { return styx::helpers::mix( uint64( uintptr( k ) ) ); }
    };
    template <> struct key_hash<str_slice> {
      STYX_FORCE_INLINE static uint64 of( str_slice k ) { return hash( k ); }
    };
    template <> struct key_hash<str> {
      STYX_FORCE_INLINE static uint64 of( str_slice k ) { return hash( k ); }
    };

    // A hash map on an arena: open addressing with linear probing over a power-of-two slot
    // table at most 3/4 full, and the entries (key, value) appended in insertion order into
    // blocks of EntriesPerBlock behind a directory. Entries never move, so a pointer to a value
    // stays valid until the arena's reset. Nothing is taken until the first insert, unless a
    // reserve is given.
    //
    // String keys are views: the map keeps the str_slice, not the characters, so they must
    // outlive it (copy them into an arena first if they don't).
    //
    // Erase marks the entry and never compacts: an erased entry stays in its block until the
    // arena's reset, and inserting its key again appends a new entry. When the slot table is
    // full, it is rebuilt from the live entries only, at most 3/8 full, which doubles it when
    // nothing was erased; the old table stays in the arena. The public fields report what
    // that leaves behind, so a caller can poll for waste and copy_live() into a fresh arena at
    // a time that suits it. The slot table is private: its growth strategy may change.
    //
    // Memory per entry: the entry itself (sizeof(entry)) plus an erased bit, in blocks of
    // EntriesPerBlock, so the last block may be mostly empty; and 8 bytes per slot, with 4/3 to
    // 8/3 slots per live entry (11 to 21 bytes). A map that grew also leaves its old slot
    // tables behind, at most as much again, so it takes sizeof(entry) + 11 to 43 bytes per
    // entry; a reserve that covers every insert leaves none. The directory adds 16 bytes per
    // block at most. The first insert takes one whole block and a 16-slot table. `bytes` says
    // what a map has taken.
    //
    // K and V must be trivially destructible. The map holds an arena_ref and must not outlive
    // a move of its arena; under STYX_MEM_CHECK it checks that the arena wasn't reset under
    // it. It can be moved, which leaves the source empty, but not copied.
    template <class K, class V, usize EntriesPerBlock = 256> class hash_map {
      static_assert(
        std::is_trivially_destructible<K>::value && std::is_trivially_destructible<V>::value,
        "styx arenas never run destructors: K and V must be trivially destructible"
      );
      static_assert(
        EntriesPerBlock != 0 && ( EntriesPerBlock & ( EntriesPerBlock - 1 ) ) == 0,
        "hash_map: EntriesPerBlock must be a power of two"
      );

      public:
      struct entry {
        K key;
        V value;
      };
      struct insert_res {
        V   *value;
        bool inserted; // false: the key was there, and its value is unchanged
      };

      // Reports, all kept current in constant time.
      usize count    = 0; // live entries
      usize appended = 0; // entries ever appended, erased ones included
      usize bytes    = 0; // bytes taken from the arena, old slot tables included (not the
                          // padding the arena adds to align them)

      // `reserve` is a hint: that many inserts won't rebuild the slot table.
      explicit hash_map( mem::arena_ref a, usize reserve = 0 );
      hash_map( const hash_map & )            = delete;
      hash_map &operator=( const hash_map & ) = delete;
      hash_map( hash_map &&other ) noexcept;
      hash_map &operator=( hash_map &&other ) noexcept; // what this held stays in its arena

      V   *find( const K &k ) const; // the value of `k`, or nullptr
      bool contains( const K &k ) const { return find( k ) != nullptr; }
      // Adds `k` with `value` unless it is there; either way returns its value.
      insert_res insert( const K &k, const V &value );
      V         &operator[]( const K &k ); // the value of `k`, added value-initialised if absent
      bool       erase( const K &k );      // marks `k`'s entry erased; false if it wasn't there

      // Diagnostics: the slot table's size and how many of its slots are used (live and
      // erased). Not part of any promise.
      usize slot_count() const { return table_.slots != nullptr ? table_.mask + 1 : 0; }
      usize slots_used() const { return table_.used; }

      // Iteration visits the live entries in insertion order, reading the blocks in order.
      class iterator {
        public:
        iterator() = default; // the end
        explicit iterator( const hash_map *m );
        entry    &operator*() const { return e_[i_]; }
        entry    *operator->() const { return e_ + i_; }
        iterator &operator++() {
          advance();
          return *this;
        }
        bool operator==( const iterator &o ) const { return e_ == o.e_ && i_ == o.i_; }
        bool operator!=( const iterator &o ) const { return !( *this == o ); }

        private:
        void enter( usize k );
        void load_word();
        void advance();

        const hash_map *m_      = nullptr;
        entry          *e_      = nullptr; // the block's entries; null at the end
        const uint64   *erased_ = nullptr; // the block's erased words
        uint64          w_      = 0;       // live bits of word j_ not visited yet
        usize           i_      = 0;       // the entry in the block
        usize           j_      = 0;       // the erased word
        usize           n_      = 0;       // entries in the block
        usize           k_      = 0;       // the block
      };
      iterator begin() const;
      iterator end() const { return iterator(); }

      private:
      struct block {
        entry  e[EntriesPerBlock];
        uint64 erased[( EntriesPerBlock + 63 ) / 64]; // a set bit per erased entry
      };
      struct probe {
        usize slot;  // where the key is, or the empty slot that ends its probe
        usize index; // the entry's index, when found
        bool  found;
      };

      entry &at( usize i ) const {
        return static_cast<block *>( dir_[i / EntriesPerBlock] )->e[i % EntriesPerBlock];
      }
      void  check() const { helpers::check_resets( arena_, table_.slots, resets_, "hash_map" ); }
      probe find_slot( const K &k, uint32 tag ) const;
      insert_res slot_for( const K &k );
      void       add_block();
      void       take( hash_map &o );

      mem::arena_ref      arena_;
      helpers::slot_table table_   = { nullptr, 0, 0 };
      void              **dir_     = nullptr; // the entry blocks
      usize               dir_cap_ = 0;
      usize               resets_  = 0;
    };

    // A new map on `a` holding `m`'s live entries in the same order, with no erased entries
    // and a slot table sized for them: the way to drop what erases and growth left behind.
    template <class K, class V, usize E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m );
  } // namespace col
} // namespace styx

#include <cstddef>
#include <cstdint>
#include <new>

namespace styx {
  namespace col {
    template <class K, class V, usize E>
    hash_map<K, V, E>::hash_map( mem::arena_ref a, usize reserve )
    : arena_( a ), resets_( a.reset_count() ) {
      if( reserve != 0 ) {
        // A table at most 3/8 full for half the reserve is at most 3/4 full for all of it.
        table_ = helpers::rebuild_slots( arena_, table_, ( reserve + 1 ) / 2, &bytes );
      }
    }

    template <class K, class V, usize E>
    hash_map<K, V, E>::hash_map( hash_map &&other ) noexcept : arena_( other.arena_ ) {
      take( other );
    }

    template <class K, class V, usize E>
    hash_map<K, V, E> &hash_map<K, V, E>::operator=( hash_map &&other ) noexcept {
      if( this != &other ) {
        take( other );
      }
      return *this;
    }

    template <class K, class V, usize E> V *hash_map<K, V, E>::find( const K &k ) const {
      check();
      if( table_.slots == nullptr ) {
        return nullptr;
      }
      // The probe written out rather than through find_slot: MSVC keeps it tighter.
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      usize        i   = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const uint64 s = table_.slots[i];
        if( uint32( s ) == tag ) {
          entry &e = at( usize( s >> 32 ) );
          if( e.key == k ) {
            return &e.value;
          }
        } else if( s == 0 ) {
          return nullptr;
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::insert( const K &k, const V &value ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V( value );
      }
      return r;
    }

    template <class K, class V, usize E> V &hash_map<K, V, E>::operator[]( const K &k ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V();
      }
      return *r.value;
    }

    template <class K, class V, usize E> bool hash_map<K, V, E>::erase( const K &k ) {
      check();
      if( table_.slots == nullptr ) {
        return false;
      }
      const probe p = find_slot( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      if( !p.found ) {
        return false;
      }
      const uint64 s       = table_.slots[p.slot];
      table_.slots[p.slot] = ( s & ~uint64( 0xffffffffu ) ) | helpers::erased_tag( uint32( s ) );
      const usize off      = p.index % E;
      static_cast<block *>( dir_[p.index / E] )->erased[off / 64] |= uint64( 1 ) << ( off % 64 );
      --count;
      return true;
    }

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::iterator hash_map<K, V, E>::begin() const {
      check();
      return iterator( this );
    }

    // --- iteration ----------------------------------------------------------------------------

    // The live entries of a block are the clear bits of its erased words. w_ holds the live bits
    // of word j_ not visited yet; each step takes its lowest bit, so a random pattern of erased
    // entries costs no mispredicted branch per entry.

    template <class K, class V, usize E>
    hash_map<K, V, E>::iterator::iterator( const hash_map *m ) : m_( m ) {
      if( m->appended != 0 ) {
        enter( 0 );
        advance();
      }
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::iterator::enter( usize k ) {
      block      *b    = static_cast<block *>( m_->dir_[k] );
      const usize left = m_->appended - k * E;
      k_               = k;
      e_               = b->e;
      erased_          = b->erased;
      n_               = left < E ? left : E;
      j_               = 0;
      load_word();
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::iterator::load_word() {
      uint64      w    = ~erased_[j_];
      const usize rest = n_ - j_ * 64;
      if( rest < 64 ) {
        w &= ( uint64( 1 ) << rest ) - 1;
      }
      w_ = w;
    }

    // On to the next live entry, or to the end (e_ null). Forced inline: MSVC otherwise calls it
    // per entry with the iterator in memory.
    template <class K, class V, usize E>
    STYX_FORCE_INLINE void hash_map<K, V, E>::iterator::advance() {
      while( w_ == 0 ) {
        ++j_;
        if( j_ * 64 < n_ ) {
          load_word();
        } else if( ( k_ + 1 ) * E < m_->appended ) {
          enter( k_ + 1 );
        } else {
          e_ = nullptr;
          i_ = 0;
          return;
        }
      }
      i_ = j_ * 64 + styx::helpers::lowest_bit( w_ );
      w_ &= w_ - 1;
    }

    // --- private --------------------------------------------------------------------------------

    template <class K, class V, usize E>
    typename hash_map<K, V, E>::probe hash_map<K, V, E>::find_slot( const K &k, uint32 tag ) const {
      usize i = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const uint64 s = table_.slots[i];
        if( s == 0 ) {
          return probe{ i, 0, false };
        }
        if( uint32( s ) == tag ) {
          const usize index = usize( s >> 32 );
          if( at( index ).key == k ) {
            return probe{ i, index, true };
          }
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    // The value slot of `k`: its own if it is there, else a new entry with the key set and the
    // value not yet constructed.
    template <class K, class V, usize E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::slot_for( const K &k ) {
      check();
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      probe        p   = { 0, 0, false };
      if( table_.slots == nullptr ) {
        resets_ = arena_.reset_count();
      } else {
        p = find_slot( k, tag );
        if( p.found ) {
          return insert_res{ &at( p.index ).value, false };
        }
      }
      if( !helpers::slots_have_room( table_ ) ) {
        table_ = helpers::rebuild_slots( arena_, table_, count, &bytes );
        p.slot = helpers::empty_slot( table_, tag );
      }
      const usize index = appended;
      if( index % E == 0 ) {
        add_block();
      }
      entry &e = at( index );
      new( &e.key ) K( k );
      table_.slots[p.slot] = ( uint64( index ) << 32 ) | tag;
      ++table_.used;
      ++appended;
      ++count;
      return insert_res{ &e.value, true };
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::add_block() {
      if( appended >= 0xffffffffu ) {
        helpers::map_too_many_entries();
      }
      const usize              n = appended / E;
      const helpers::directory d = helpers::grow_directory( arena_, dir_, n, dir_cap_, "hash_map" );
      if( d.blocks != dir_ ) {
        bytes += d.cap * sizeof( void * );
      }
      dir_     = d.blocks;
      dir_cap_ = d.cap;
      dir_[n] =
        arena_.push_bytes_zeroed( sizeof( block ), alignof( block ) > 64 ? alignof( block ) : 64 );
      bytes += sizeof( block );
    }

    template <class K, class V, usize E> void hash_map<K, V, E>::take( hash_map &o ) {
      count      = o.count;
      appended   = o.appended;
      bytes      = o.bytes;
      arena_     = o.arena_;
      table_     = o.table_;
      dir_       = o.dir_;
      dir_cap_   = o.dir_cap_;
      resets_    = o.resets_;
      o.count    = 0;
      o.appended = 0;
      o.bytes    = 0;
      o.table_   = helpers::slot_table{ nullptr, 0, 0 };
      o.dir_     = nullptr;
      o.dir_cap_ = 0;
    }

    template <class K, class V, usize E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m ) {
      hash_map<K, V, E> r( a, m.count );
      for( const typename hash_map<K, V, E>::entry &e : m ) {
        r.insert( e.key, e.value );
      }
      return r;
    }
  } // namespace col
} // namespace styx
#include <cstddef>
#include <new>
#include <type_traits>

#include <cstddef>
#include <cstdio>

// The rings' shared code (namespace styx::col::helpers, not part of the API): their capacity
// and failure reports, kept out of the templates.

namespace styx {
  namespace col {
    namespace helpers {
      // The smallest power of two at least n, 0 for 0.
      inline usize ring_capacity( usize n ) {
        if( n == 0 ) {
          return 0;
        }
        usize c = 1;
        while( c < n ) {
          c *= 2;
        }
        return c;
      }

      // A push onto a full ring: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void ring_full( const char *kind, usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: %s full: capacity %zu", kind, capacity );
        mem::helpers::fail( msg );
      }

      // STYX_MEM_CHECK: a block ring's release to a position outside first .. next.
      inline void check_release( usize p, usize first, usize next ) {
#if defined( STYX_MEM_CHECK )
        if( p < first || p > next ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: block_ring: release to %zu outside %zu .. %zu", p, first, next
          );
          mem::helpers::fail( msg );
        }
#else
        (void)p;
        (void)first;
        (void)next;
#endif
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // Collections over a ring: an array whose index wraps around, so that position i is slot
    // i % capacity. Positions only grow, which is what makes them easy to reason about: a later
    // element always has a higher position, and the slot it takes is found by the wrap.
    //
    //   ring_buffer<T>   the ring itself: slots of a power-of-two count, indexed by position
    //   fifo_queue<T>    first in, first out, on a ring_buffer: push at the back, pop the front
    //   block_ring<T>    contiguous blocks of any size, released oldest first: a block that
    //                    would cross the ring's end starts the next lap instead
    //
    // As the arrays, they take their memory from an arena at once when made, never grow, need
    // a trivially destructible T, keep their state in public fields, move but don't copy, and
    // check indexes and the arena's resets under STYX_MEM_CHECK. A capacity of 0 makes an empty
    // one that takes no memory, every push failing.

    // Slots of a power-of-two count (the capacity asked for, rounded up), indexed by any
    // position: r[i] is slot i & mask. The slots start unset; it holds no count and no
    // positions, the code that uses it does.
    template <class T> struct ring_buffer {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      usize          cap;    // slots, a power of two (0 for an empty ring)
      usize          mask;   // cap - 1
      usize          resets; // the arena's reset count when data was taken

      ring_buffer( mem::arena_ref a, usize capacity )
      : arena( a ), data( nullptr ), cap( helpers::ring_capacity( capacity ) ),
        mask( cap != 0 ? cap - 1 : 0 ), resets( a.reset_count() ) {
        if( cap != 0 ) {
          data = static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( cap, sizeof( T ), "ring_buffer" ), alignof( T )
          ) );
        }
      }
      ring_buffer( const ring_buffer & )            = delete;
      ring_buffer &operator=( const ring_buffer & ) = delete;
      ring_buffer( ring_buffer &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old slots stay in their arena until its reset.
      ring_buffer &operator=( ring_buffer &&other ) noexcept {
        if( this != &other ) {
          take( other );
        }
        return *this;
      }

      T &operator[]( usize i ) const {
        helpers::check_resets( arena, data, resets, "ring_buffer" );
        helpers::check_index( 0, cap, "ring_buffer" ); // an empty ring has no slots
        return data[i & mask];
      }

      private:
      void take( ring_buffer &other ) {
        arena      = other.arena;
        data       = other.data;
        cap        = other.cap;
        mask       = other.mask;
        resets     = other.resets;
        other.data = nullptr;
        other.cap  = 0;
        other.mask = 0;
      }
    };

    // First in, first out on a ring_buffer: elements are pushed at the back and leave from the
    // front. first is the front's position and next the position the next push takes, so the
    // queue holds next - first elements, and both only grow. Pushing onto a full queue is
    // reported through STYX_MEM_FAIL, then abort; try_push returns nullptr instead.
    template <class T> struct fifo_queue {
      ring_buffer<T> ring;
      usize          first; // the front's position
      usize          next;  // the position the next push takes

      fifo_queue( mem::arena_ref a, usize capacity ) : ring( a, capacity ), first( 0 ), next( 0 ) {}
      fifo_queue( const fifo_queue & )            = delete;
      fifo_queue &operator=( const fifo_queue & ) = delete;
      fifo_queue( fifo_queue &&other ) noexcept
      : ring( static_cast<ring_buffer<T> &&>( other.ring ) ), first( other.first ),
        next( other.next ) {
        other.first = other.next = 0;
      }
      fifo_queue &operator=( fifo_queue &&other ) noexcept {
        if( this != &other ) {
          ring        = static_cast<ring_buffer<T> &&>( other.ring );
          first       = other.first;
          next        = other.next;
          other.first = other.next = 0;
        }
        return *this;
      }

      usize count() const { return next - first; }
      bool  empty() const { return next == first; }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }
      T *try_push( const T &value ) {
        if( next - first == ring.cap ) {
          return nullptr;
        }
        return new( &ring[next++] ) T( value );
      }

      // Ends the n elements at the front; false, changing nothing, when fewer are there.
      bool pop( usize n = 1 ) {
        if( n > next - first ) {
          return false;
        }
        first += n;
        return true;
      }
      // The front (oldest) and back (newest) elements, or nullptr when there are none.
      T *front() const { return next != first ? &ring[first] : nullptr; }
      T *back() const { return next != first ? &ring[next - 1] : nullptr; }
      // Ends every element.
      void clear() { first = next; }

      // The element k places from the front.
      T &operator[]( usize k ) const {
        helpers::check_index( k, next - first, "fifo_queue" );
        return ring[first + k];
      }

      private:
      T *slot() {
        if( next - first == ring.cap ) {
          helpers::ring_full( "fifo_queue", ring.cap );
        }
        return &ring[next++];
      }
    };

    // Contiguous blocks of elements, of any size, on a ring of cap elements, released oldest
    // first: a buffer for data that dies in the order it was made, such as the points a step
    // hands to the next ones. first is the position of the oldest element kept and next the
    // position after the newest block; both only grow, and position i is element i % cap. A
    // block that would cross the ring's end starts at the next lap instead, and the elements it
    // skips count as used until released, so a later block always has a higher position.
    //
    // try_push( n ) gives a block of n elements, or nullptr when they don't fit; the block then
    // starts at position next - n. release( p ) ends every element before position p (the start
    // of the oldest block still needed, or next for all of them). The elements start unset.
    template <class T> struct block_ring {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      usize          cap;    // elements
      usize          first;  // the position of the oldest element kept
      usize          next;   // the position after the newest block
      usize          slot;   // next % cap, kept so a push needn't divide (cap at a lap's end)
      usize          resets; // the arena's reset count when data was taken

      block_ring( mem::arena_ref a, usize capacity )
      : arena( a ), data( nullptr ), cap( capacity ), first( 0 ), next( 0 ), slot( 0 ),
        resets( a.reset_count() ) {
        if( cap != 0 ) {
          data = static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( cap, sizeof( T ), "block_ring" ), alignof( T )
          ) );
        }
      }
      block_ring( const block_ring & )            = delete;
      block_ring &operator=( const block_ring & ) = delete;
      block_ring( block_ring &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old elements stay in their arena until its reset.
      block_ring &operator=( block_ring &&other ) noexcept {
        if( this != &other ) {
          take( other );
        }
        return *this;
      }

      // n contiguous elements after the newest block, or nullptr when they don't fit.
      T *try_push( usize n ) {
        helpers::check_resets( arena, data, resets, "block_ring" );
        if( n > cap ) {
          return nullptr;
        }
        usize at  = next;
        usize off = slot;
        if( off + n > cap ) { // it would cross the ring's end: the next lap
          at += cap - off;
          off = 0;
        }
        if( first == next ) { // nothing kept: the skipped elements needn't count
          first = at;
        }
        if( at + n - first > cap ) {
          return nullptr;
        }
        next = at + n;
        slot = off + n;
        return data + off;
      }
      // The same, reporting a block that doesn't fit through STYX_MEM_FAIL, then abort.
      T *push( usize n ) {
        T *b = try_push( n );
        if( b == nullptr ) {
          helpers::ring_full( "block_ring", cap );
        }
        return b;
      }

      // Ends every element before position p, which must lie between first and next.
      void release( usize p ) {
        helpers::check_release( p, first, next );
        first = p;
      }
      // Ends every element.
      void clear() { first = next; }
      // Elements kept, counting the ones blocks skipped at a lap's end.
      usize used() const { return next - first; }

      private:
      void take( block_ring &other ) {
        arena       = other.arena;
        data        = other.data;
        cap         = other.cap;
        first       = other.first;
        next        = other.next;
        slot        = other.slot;
        resets      = other.resets;
        other.data  = nullptr;
        other.cap   = 0;
        other.first = 0;
        other.next  = 0;
        other.slot  = 0;
      }
    };
  } // namespace col
} // namespace styx
#include <cmath> // INFINITY
#include <cstddef>
#include <type_traits>

#include <cmath> // INFINITY
#include <cstddef>


// scan_array's comparisons (namespace styx::col::helpers, not part of the API). The key of an
// entry is the fp32 it starts with.

namespace styx {
  namespace col {
    namespace helpers {
      // The smallest and largest of some keys, passing by NaN.
      struct key_range {
        fp32 smallest, largest;
      };
      // Of none: no search finds anything in it.
      constexpr key_range no_keys = { INFINITY, -INFINITY };

      // least or most when key is NaN.
      inline fp32 smaller_key( fp32 least, fp32 key ) { return key < least ? key : least; }
      inline fp32 larger_key( fp32 most, fp32 key ) { return key > most ? key : most; }

      inline key_range with_key( key_range r, fp32 key ) {
        return key_range{ smaller_key( r.smallest, key ), larger_key( r.largest, key ) };
      }
      inline key_range both_ranges( key_range a, key_range b ) {
        return key_range{
          smaller_key( a.smallest, b.smallest ), larger_key( a.largest, b.largest )
        };
      }

      template <class T> inline fp32 key_of( const T &entry ) {
        return *reinterpret_cast<const fp32 *>( &entry );
      }

      // A bit for each i below 16 with high[i] at least `least` and low[i] at most `most`; none for
      // NaN. With both the same array, the values from least to most.
      inline uint32 between_16( const fp32 *high, fp32 least, const fp32 *low, fp32 most ) {
#if defined( VECMATH_HAS_AVX512 )
        const __mmask16 up =
          _mm512_cmp_ps_mask( _mm512_loadu_ps( high ), _mm512_set1_ps( least ), _CMP_GE_OQ );
        return _mm512_mask_cmp_ps_mask(
          up, _mm512_loadu_ps( low ), _mm512_set1_ps( most ), _CMP_LE_OQ
        );
#elif defined( VECMATH_HAS_AVX )
        const __m256 bottom = _mm256_set1_ps( least ), top = _mm256_set1_ps( most );
        uint32       found = 0;
        for( uint32 i = 0; i < 16; i += 8 ) {
          const __m256 up   = _mm256_cmp_ps( _mm256_loadu_ps( high + i ), bottom, _CMP_GE_OQ );
          const __m256 down = _mm256_cmp_ps( _mm256_loadu_ps( low + i ), top, _CMP_LE_OQ );
          found |= uint32( _mm256_movemask_ps( _mm256_and_ps( up, down ) ) ) << i;
        }
        return found;
#elif defined( VECMATH_HAS_SSE2 )
        const __m128 bottom = _mm_set1_ps( least ), top = _mm_set1_ps( most );
        uint32       found = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          const __m128 up   = _mm_cmpge_ps( _mm_loadu_ps( high + i ), bottom );
          const __m128 down = _mm_cmple_ps( _mm_loadu_ps( low + i ), top );
          found |= uint32( _mm_movemask_ps( _mm_and_ps( up, down ) ) ) << i;
        }
        return found;
#elif defined( VECMATH_HAS_NEON )
        const uint32      bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t  bit     = vld1q_u32( bits );
        const float32x4_t bottom = vdupq_n_f32( least ), top = vdupq_n_f32( most );
        uint32            found = 0;
        for( uint32 i = 0; i < 16; i += 4 ) {
          const uint32x4_t up   = vcgeq_f32( vld1q_f32( high + i ), bottom );
          const uint32x4_t down = vcleq_f32( vld1q_f32( low + i ), top );
          found |= vaddvq_u32( vandq_u32( vandq_u32( up, down ), bit ) ) << i;
        }
        return found;
#else
        uint32 found = 0;
        for( uint32 i = 0; i < 16; ++i ) {
          found |= ( uint32( high[i] >= least ) & uint32( low[i] <= most ) ) << i;
        }
        return found;
#endif
      }

#if defined( VECMATH_HAS_SSE2 )
      // The keys of four entries.
      template <class T> inline __m128 keys_of_4( const T *e ) {
        if constexpr( sizeof( T ) == sizeof( fp32 ) ) {
          return _mm_loadu_ps( reinterpret_cast<const fp32 *>( e ) );
        } else {
          const __m128 a = _mm_load_ss( reinterpret_cast<const fp32 *>( e ) );
          const __m128 b = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 1 ) );
          const __m128 c = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 2 ) );
          const __m128 d = _mm_load_ss( reinterpret_cast<const fp32 *>( e + 3 ) );
          return _mm_movelh_ps( _mm_unpacklo_ps( a, b ), _mm_unpacklo_ps( c, d ) );
        }
      }
#endif

      // A bit for each of 64 entries with a key from least to most.
      template <class T> inline uint64 keys_between( const T *entries, fp32 least, fp32 most ) {
        uint64 found = 0;
        if constexpr( sizeof( T ) == sizeof( fp32 ) ) { // the keys lie together
          const fp32 *keys = reinterpret_cast<const fp32 *>( entries );
          for( uint32 i = 0; i < 64; i += 16 ) {
            found |= uint64( between_16( keys + i, least, keys + i, most ) ) << i;
          }
        } else {
#if defined( VECMATH_HAS_SSE2 )
          const __m128 bottom = _mm_set1_ps( least ), top = _mm_set1_ps( most );
          for( uint32 i = 0; i < 64; i += 4 ) {
            const __m128 keys = keys_of_4( entries + i );
            const __m128 is = _mm_and_ps( _mm_cmpge_ps( keys, bottom ), _mm_cmple_ps( keys, top ) );
            found |= uint64( _mm_movemask_ps( is ) ) << i;
          }
#else
          for( uint32 i = 0; i < 64; ++i ) {
            const fp32 key = key_of( entries[i] );
            found |= uint64( uint32( key >= least ) & uint32( key <= most ) ) << i;
          }
#endif
        }
        return found;
      }

      // The range of n entries' keys. Four at a time, as one running range would make each key wait
      // for the one before.
      template <class T> inline key_range range_of( const T *entries, usize n ) {
        key_range r[4] = { no_keys, no_keys, no_keys, no_keys };
        usize     i    = 0;
#if defined( VECMATH_HAS_SSE2 )
        __m128 low = _mm_set1_ps( INFINITY ), high = _mm_set1_ps( -INFINITY );
        for( ; i + 4 <= n; i += 4 ) {
          const __m128 keys = keys_of_4( entries + i );
          low               = _mm_min_ps( keys, low ); // the second one when a key is NaN
          high              = _mm_max_ps( keys, high );
        }
        alignas( 16 ) fp32 smallest[4], largest[4];
        _mm_store_ps( smallest, low );
        _mm_store_ps( largest, high );
        for( uint32 k = 0; k < 4; ++k ) {
          r[k] = key_range{ smallest[k], largest[k] };
        }
#else
        for( ; i + 4 <= n; i += 4 ) {
          for( uint32 k = 0; k < 4; ++k ) {
            r[k] = with_key( r[k], key_of( entries[i + k] ) );
          }
        }
#endif
        for( ; i < n; ++i ) {
          r[0] = with_key( r[0], key_of( entries[i] ) );
        }
        return both_ranges( both_ranges( r[0], r[1] ), both_ranges( r[2], r[3] ) );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    template <class T> struct scan_array;

    // A search through a scan_array, made by its search(). It changes nothing; the array must not
    // change while it runs.
    template <class T> struct scan_search {
      const scan_array<T> *array;
      fp32                 least, most;
      usize                index;   // of the entry next() gave last
      usize                block;   // the block being read
      uint64               entries; // a bit for each entry of it still to give
      usize                group;   // the first of the 16 blocks being opened
      uint32               open;    // a bit for each of them still to open
      usize                ahead;   // the first block not yet looked at

      // The next entry with a key from least to most, in the array's order; nullptr after the last.
      const T *next();
    };

    // An array for finding the few entries with a key in some range without reading all of them:
    // the contacts that hit hard, the timers that are due. An entry's key is the fp32 it starts
    // with:
    //
    //   struct hit {
    //     fp32   speed; // the key
    //     uint32 a, b;
    //   };
    //   col::scan_array<hit> hits( arena );
    //   hits.push( hit{ 3, a, b } );
    //   col::scan_search<hit> s = hits.search( 2 ); // at least 2; ( 2, 5 ) for 2 to 5
    //   while( const hit *h = s.next() ) { ... }
    //
    // It is the entries, in blocks of 64, and the largest and smallest key of each block. A search
    // sweeps those and reads only the blocks that may hold something. That is fast when few blocks
    // do: for the largest or the smallest keys, and for any others when neighbours are alike. When
    // most blocks do, as for a middle range of keys in no order, a plain array is as good. One call
    // of next() finds just the first.
    //
    // A key that is NaN is never found. Keys rounded from fp64 can fall just outside a range whose
    // ends were rounded too: round the ends outwards, for none to be missed.
    //
    // It grows as block_array does: blocks from a shared arena behind a directory, so no entry
    // ever moves. pop(), clear() and a smaller resize() keep the blocks, and later pushes fill them
    // again. It takes nothing before the first push; then 64 T at a time, and 16 bytes per block
    // for the directory and the largest and smallest keys, which start with room for 16 blocks and
    // double, the old ones staying in the arena.
    //
    // Entries are read through operator[] and changed with set(), which keeps its block's
    // largest and smallest key right. The fields are public: many entries can also be written
    // straight into the blocks, with update_block() after. Several threads can fill one array that
    // way, after a resize(), each its own blocks.
    template <class T> struct scan_array {
      static_assert(
        std::is_trivially_copyable<T>::value && std::is_standard_layout<T>::value &&
          sizeof( T ) >= sizeof( fp32 ) && alignof( T ) >= alignof( fp32 ),
        "a scan_array's T must be a plain struct that starts with an fp32, the key"
      );
      static constexpr usize per_block = 64;

      mem::arena_ref arena;
      T            **dir;      // the blocks, each T[per_block]; null before the first push
      fp32          *largest;  // the largest key of each block in use
      fp32          *smallest; // and the smallest
      usize          blocks;   // blocks in use
      usize          taken;    // blocks taken from the arena: in use, then kept for reuse
      usize          dir_cap;  // blocks that those three have room for, a multiple of 16
      usize          count;    // entries
      usize          resets;   // the arena's reset count when the directory was first taken

      explicit scan_array( mem::arena_ref a )
      : arena( a ), dir( nullptr ), largest( nullptr ), smallest( nullptr ), blocks( 0 ),
        taken( 0 ), dir_cap( 0 ), count( 0 ), resets( a.reset_count() ) {}
      scan_array( const scan_array & )            = delete;
      scan_array &operator=( const scan_array & ) = delete;
      scan_array( scan_array &&other ) noexcept : arena( other.arena ) { take( other ); }
      // The old entries stay in their arena until its reset.
      scan_array &operator=( scan_array &&other ) noexcept;

      // Adds one entry. Many at once are faster with push_all().
      const T *push( const T &value );
      // nullptr, changing nothing, when the arena is full.
      const T *try_push( const T &value );
      void     push_all( const T *values, usize n );

      // Takes the blocks for n entries in all, in one piece if there are several to take.
      void reserve( usize n );

      // Makes the count n. Entries added are whatever the memory held: write each one, then call
      // update_block() for each block they are in, before the next search.
      void resize( usize n );

      // Finds block k's largest and smallest key again, after its entries were written to directly.
      void update_block( usize k );

      // Changes entry i. Reads its whole block again only when its key was the largest or
      // the smallest and isn't any more.
      void set( usize i, const T &value );

      // Ends the last n entries; false, changing nothing, when fewer are there.
      bool pop( usize n = 1 );
      void clear();

      const T &operator[]( usize i ) const;

      // Block k's entries: per_block of them, fewer in the last block.
      slice<T> block( usize k ) const;

      // The entries with a key of at least x, in the array's order, through next().
      scan_search<T> search( fp32 x ) const { return search( x, INFINITY ); }

      // Those with a key from least to most, both included. search( -INFINITY, x ) gives all of at
      // most x.
      scan_search<T> search( fp32 least, fp32 most ) const;

      private:
      static constexpr usize blocks_for( usize n );
      helpers::key_range     range_of_block( usize k ) const;
      void                   keep_range( usize k, helpers::key_range r );
      void                   take( scan_array &other );
      const T               *add( const T &value );
      void                  *bytes( usize n, usize size, usize align, bool must );

      // Takes blocks up to `want` in all. When the arena is full: false, with nothing changed that
      // shows, or its failure if it must.
      bool make_room( usize want, bool must );
    };
  } // namespace col
} // namespace styx

#include <cmath> // INFINITY
#include <new>

namespace styx {
  namespace col {
    template <class T>
    inline scan_array<T> &scan_array<T>::operator=( scan_array &&other ) noexcept {
      if( this != &other ) {
        arena = other.arena;
        take( other );
      }
      return *this;
    }

    template <class T> inline const T *scan_array<T>::push( const T &value ) {
      if( count == taken * per_block ) {
        make_room( taken + 1, true );
      }
      return add( value );
    }

    template <class T> inline const T *scan_array<T>::try_push( const T &value ) {
      if( count == taken * per_block && !make_room( taken + 1, false ) ) {
        return nullptr;
      }
      return add( value );
    }

    template <class T> inline void scan_array<T>::push_all( const T *values, usize n ) {
      reserve( count + n );
      while( n != 0 ) {
        const usize in_block = count % per_block;
        const usize left     = per_block - in_block;
        const usize now      = n < left ? n : left;
        mem::copy( dir[count / per_block] + in_block, values, now * sizeof( T ) );
        if( in_block == 0 ) {
          keep_range( blocks++, helpers::no_keys );
        }
        const helpers::key_range more = helpers::range_of( values, now );
        keep_range( blocks - 1, helpers::both_ranges( range_of_block( blocks - 1 ), more ) );
        count += now;
        values += now;
        n -= now;
      }
    }

    template <class T> inline void scan_array<T>::reserve( usize n ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      if( blocks_for( n ) > taken ) {
        make_room( blocks_for( n ), true );
      }
    }

    template <class T> inline void scan_array<T>::resize( usize n ) {
      reserve( n );
      const usize old = blocks;
      const bool  cut = n < count;
      count           = n;
      blocks          = blocks_for( n );
      for( usize k = old; k < blocks; ++k ) {
        keep_range( k, helpers::no_keys );
      }
      if( cut && n % per_block != 0 ) {
        update_block( blocks - 1 );
      }
    }

    template <class T> inline void scan_array<T>::update_block( usize k ) {
      const slice<T> b = block( k );
      keep_range( k, helpers::range_of( b.data, b.count ) );
    }

    template <class T> inline void scan_array<T>::set( usize i, const T &value ) {
      const T     v   = value; // which may be entry i itself
      const fp32  was = helpers::key_of( ( *this )[i] ), key = helpers::key_of( v );
      const usize k         = i / per_block;
      dir[k][i % per_block] = v;
      if( ( was == largest[k] && !( key >= was ) ) || ( was == smallest[k] && !( key <= was ) ) ) {
        update_block( k );
      } else {
        keep_range( k, helpers::with_key( range_of_block( k ), key ) );
      }
    }

    template <class T> inline bool scan_array<T>::pop( usize n ) {
      if( n > count ) {
        return false;
      }
      resize( count - n );
      return true;
    }

    template <class T> inline void scan_array<T>::clear() {
      count  = 0;
      blocks = 0;
    }

    template <class T> inline const T &scan_array<T>::operator[]( usize i ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      helpers::check_index( i, count, "scan_array" );
      return dir[i / per_block][i % per_block];
    }

    template <class T> inline slice<T> scan_array<T>::block( usize k ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      helpers::check_index( k, blocks, "scan_array block" );
      return slice<T>{ dir[k], k + 1 < blocks ? per_block : count - k * per_block };
    }

    template <class T> inline scan_search<T> scan_array<T>::search( fp32 least, fp32 most ) const {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      return scan_search<T>{ this, least, most, 0, 0, 0, 0, 0, 0 };
    }

    template <class T> constexpr usize scan_array<T>::blocks_for( usize n ) {
      return n / per_block + ( n % per_block != 0 ? 1 : 0 );
    }

    template <class T> inline helpers::key_range scan_array<T>::range_of_block( usize k ) const {
      return helpers::key_range{ smallest[k], largest[k] };
    }

    template <class T> inline void scan_array<T>::keep_range( usize k, helpers::key_range r ) {
      smallest[k] = r.smallest;
      largest[k]  = r.largest;
    }

    template <class T> inline void scan_array<T>::take( scan_array &other ) {
      dir            = other.dir;
      largest        = other.largest;
      smallest       = other.smallest;
      blocks         = other.blocks;
      taken          = other.taken;
      dir_cap        = other.dir_cap;
      count          = other.count;
      resets         = other.resets;
      other.dir      = nullptr;
      other.largest  = nullptr;
      other.smallest = nullptr;
      other.blocks   = 0;
      other.taken    = 0;
      other.dir_cap  = 0;
      other.count    = 0;
    }

    template <class T> inline const T *scan_array<T>::add( const T &value ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      const usize k = count / per_block;
      const T    *e = new( dir[k] + count % per_block ) T( value );
      if( k == blocks ) {
        keep_range( k, helpers::no_keys );
        ++blocks;
      }
      keep_range( k, helpers::with_key( range_of_block( k ), helpers::key_of( *e ) ) );
      ++count;
      return e;
    }

    template <class T>
    inline void *scan_array<T>::bytes( usize n, usize size, usize align, bool must ) {
      const usize all = mem::helpers::element_bytes( n, size, "scan_array" );
      return must ? arena.push_bytes( all, align ) : arena.try_push_bytes( all, align );
    }

    template <class T> STYX_NOINLINE bool scan_array<T>::make_room( usize want, bool must ) {
      helpers::check_resets( arena, dir, resets, "scan_array" );
      if( dir == nullptr ) {
        resets = arena.reset_count();
      }
      if( want > dir_cap ) {
        const usize twice = dir_cap * 2;
        const usize cap   = ( ( want > twice ? want : twice ) + 15 ) / 16 * 16;
        T         **d     = static_cast<T **>( bytes( cap, sizeof( T * ), alignof( T * ), must ) );
        fp32       *l     = // the largest, then the smallest
          d == nullptr ? nullptr :
                         static_cast<fp32 *>( bytes( cap, 2 * sizeof( fp32 ), 64, must ) );
        if( l == nullptr ) {
          return false;
        }
        if( taken != 0 ) {
          mem::copy( d, dir, taken * sizeof( T * ) );
          mem::copy( l, largest, blocks * sizeof( fp32 ) );
          mem::copy( l + cap, smallest, blocks * sizeof( fp32 ) );
        }
        dir      = d;
        largest  = l;
        smallest = l + cap;
        dir_cap  = cap;
      }
      const usize line  = alignof( T ) < 64 ? 64 : alignof( T );
      const usize n     = want - taken;
      T          *fresh = static_cast<T *>( bytes( n, per_block * sizeof( T ), line, must ) );
      if( fresh == nullptr ) {
        return false;
      }
      for( usize i = 0; i < n; ++i ) {
        dir[taken + i] = fresh + i * per_block;
      }
      taken = want;
      return true;
    }

    template <class T> inline const T *scan_search<T>::next() {
      const scan_array<T> &a = *array;
      while( entries == 0 ) {
        while( open == 0 ) {
          if( ahead >= a.blocks ) {
            return nullptr;
          }
          const usize left = a.blocks - ahead;
          open = helpers::between_16( a.largest + ahead, least, a.smallest + ahead, most );
          open &= left < 16 ? ( uint32( 1 ) << left ) - 1 : 0xffffu; // the rest hold anything
          group = ahead;
          ahead += 16;
        }
        block = group + styx::helpers::lowest_bit( open );
        open &= open - 1;
        entries              = helpers::keys_between( a.dir[block], least, most );
        const usize in_block = a.count - block * a.per_block;
        if( in_block < a.per_block ) {
          entries &= ( uint64( 1 ) << in_block ) - 1;
        }
      }
      const usize i = styx::helpers::lowest_bit( entries );
      entries &= entries - 1;
      index = block * a.per_block + i;
      return a.dir[block] + i;
    }
  } // namespace col
} // namespace styx
#include <cstddef>


namespace styx {
  namespace col {
    // Builds text in an arena by appending pieces, then finishes it as a str:
    //
    //   col::string_builder b( arena );
    //   b.append( "kernel " );
    //   b.append_int( k );
    //   const col::str name = b.finish();
    //
    // Its buffer grows by doubling: in place while it is the arena's last push, otherwise by a
    // new push with the text copied over, leaving the old buffer until the arena's reset.
    // finish() adds the zero byte, gives the unused bytes back when the buffer is still last,
    // and leaves the builder empty for the next text. Anything else pushed to the arena while
    // building makes the next growth copy; it is still correct.
    //
    // The builder holds an arena_ref, so it must not outlive a move of its arena. Under
    // STYX_MEM_CHECK every append and finish checks that the arena hasn't been reset since the
    // buffer was taken. It can be moved, which leaves the source empty, but not copied: two
    // builders would append into one buffer.
    class string_builder {
      public:
      explicit string_builder( mem::arena_ref a );
      string_builder( const string_builder & )            = delete;
      string_builder &operator=( const string_builder & ) = delete;
      string_builder( string_builder &&other ) noexcept;
      string_builder &operator=( string_builder &&other ) noexcept; // drops what this held

      void append( str_slice s ); // also a str
      // A literal, or another char array holding a zero-terminated string. A literal's length
      // is known when compiling, so its copy is inline moves rather than a call.
      template <usize N> void append( const char ( &z )[N] );
      void                    append( char c );
      void append_code_point( char32_t c ); // as UTF-8; U+FFFD for one that isn't a character
      void append_int( int64 v );
      void append_uint( uint64 v );
      void append_fp64( fp64 v ); // the shortest text that reads back as v (std::to_chars)
      void append_fixed( fp64 v, int decimals ); // as printf's "%.*f" (std::to_chars)

      usize     size() const;     // bytes appended so far
      str_slice contents() const; // the text so far; valid until the next append
      str       finish();         // the finished text; the builder is then empty

      private:
      void  take( string_builder &other );
      char *room( usize n ); // where n more bytes go, with one more for the zero after
      void  grow( usize n ); // room's growth

      mem::arena_ref arena_;
      char          *data_; // null until the first append after construction or finish()
      usize          size_;
      usize          cap_;
      usize          resets_; // the arena's reset count when data_ was taken
    };
  } // namespace col
} // namespace styx

#include <charconv>
#include <cstring>
#include <system_error>

namespace styx {
  namespace col {
    inline string_builder::string_builder( mem::arena_ref a )
    : arena_( a ), data_( nullptr ), size_( 0 ), cap_( 0 ), resets_( a.reset_count() ) {}

    inline string_builder::string_builder( string_builder &&other ) noexcept
    : arena_( other.arena_ ) {
      take( other );
    }
    inline string_builder &string_builder::operator=( string_builder &&other ) noexcept {
      if( this != &other ) {
        take( other );
      }
      return *this;
    }
    inline void string_builder::take( string_builder &other ) {
      arena_      = other.arena_;
      data_       = other.data_;
      size_       = other.size_;
      cap_        = other.cap_;
      resets_     = other.resets_;
      other.data_ = nullptr;
      other.size_ = 0;
      other.cap_  = 0;
    }

    // Forced inline: MSVC called room for every append, which made a join of names 1.4-1.6x as
    // slow as with an inline check and std::memcpy; now it is 0.9-1.0x. grow is left to the
    // compiler: forced out of line it cost clang 0.2-0.6 ns per name (explorations/arena_string).
    STYX_FORCE_INLINE char *string_builder::room( usize n ) {
      helpers::check_resets( arena_, data_, resets_, "string_builder" );
      if( n >= cap_ - size_ ) {
        grow( n );
      }
      return data_ + size_;
    }
    inline void string_builder::grow( usize n ) {
      if( data_ == nullptr ) {
        resets_ = arena_.reset_count();
      }
      const helpers::text_block b = helpers::grow_text( arena_, data_, size_, cap_, size_ + n + 1 );
      data_                       = b.data;
      cap_                        = b.cap;
    }

    inline void string_builder::append( str_slice s ) {
      if( s.size == 0 ) {
        return;
      }
      char *p = room( s.size );
      mem::copy( p, s.data, s.size );
      size_ += s.size;
    }
    // Forced inline, a literal's strlen is folded when compiling, so only the copy of N - 1
    // bytes remains: with ", " a join of names was 12-30% slower than with std::memcpy on
    // MSVC, which has no way to see that a run-time mem::copy's length is a constant
    // (explorations/arena_string). Another array is copied up to its zero, as a str_slice of it
    // would be; long ones take the run-time copy.
    template <usize N> STYX_FORCE_INLINE void string_builder::append( const char ( &z )[N] ) {
      const usize n = std::strlen( z );
      if constexpr( N - 1 < mem::copy_large_min ) {
        if( n == N - 1 ) {
          if constexpr( N > 1 ) {
            char *p = room( N - 1 );
            mem::copy<N - 1>( p, z );
            size_ += N - 1;
          }
          return;
        }
      }
      append( str_slice( z, n ) );
    }
    inline void string_builder::append( char c ) {
      *room( 1 ) = c;
      ++size_;
    }
    inline void string_builder::append_code_point( char32_t c ) {
      const utf8_bytes b = encode_utf8( c );
      char            *p = room( b.size );
      for( usize i = 0; i < b.size; ++i ) {
        p[i] = b.bytes[i];
      }
      size_ += b.size;
    }
    inline void string_builder::append_int( int64 v ) {
      size_ += helpers::format_int( room( 20 ), v );
    }
    inline void string_builder::append_uint( uint64 v ) {
      size_ += helpers::format_uint( room( 20 ), v );
    }
    inline void string_builder::append_fp64( fp64 v ) {
      const usize                n = 32; // the longest is 24: -1.7976931348623157e+308
      char                      *p = room( n );
      const std::to_chars_result r = std::to_chars( p, p + n, v );
      size_ += usize( r.ptr - p );
    }
    inline void string_builder::append_fixed( fp64 v, int decimals ) {
      if( decimals < 0 ) {
        decimals = 0;
      }
      // Below 1e15 the integer part has at most 16 digits; a larger value can take 309.
      usize n = 24 + usize( decimals );
      for( int attempt = 0; attempt < 2; ++attempt ) {
        char                      *p = room( n );
        const std::to_chars_result r =
          std::to_chars( p, p + n, v, std::chars_format::fixed, decimals );
        if( r.ec == std::errc() ) {
          size_ += usize( r.ptr - p );
          return;
        }
        n = 320 + usize( decimals );
      }
    }

    inline usize     string_builder::size() const { return size_; }
    inline str_slice string_builder::contents() const {
      return data_ != nullptr ? str_slice( data_, size_ ) : str_slice();
    }
    inline str string_builder::finish() {
      if( data_ == nullptr ) {
        return str();
      }
      helpers::check_resets( arena_, data_, resets_, "string_builder" );
      data_[size_] = 0;                             // room() always keeps a byte for it
      arena_.resize_last( data_, cap_, size_ + 1 ); // gives the rest back if still last
      const str s( data_, size_ );
      data_ = nullptr;
      size_ = 0;
      cap_  = 0;
      return s;
    }
  } // namespace col
} // namespace styx
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <cstddef>
#include <cstdio>

// The fixed unstable map's internals that don't depend on its types (namespace
// styx::col::helpers, not part of the API). Its tags are the hash map's (map_helpers.inl).

namespace styx {
  namespace col {
    namespace helpers {
      // The slots for `capacity` entries: a power of two, at least 4, at most 3/4 full.
      inline usize unstable_map_slots( usize capacity ) {
        if( capacity > ( usize( 1 ) << 31 ) / 4 * 3 ) {
          mem::helpers::fail( "styx: fixed_unstable_map: more than 2^31 slots" );
        }
        usize n = 4;
        while( capacity * 4 > n * 3 ) {
          n *= 2;
        }
        return n;
      }

      // One entry too many: reported through STYX_MEM_FAIL, then abort.
      [[noreturn]] inline void unstable_map_full( usize capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_unstable_map full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }
    } // namespace helpers
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // A hash map of at most `cap` entries, taken from the arena at once when it is made. Erasing
    // frees the entry's place for the next insert, so entries can come and go for ever in the same
    // memory; hash_map (map.h) keeps every entry it ever had until the arena's reset.
    //
    // The price is in the name: an erase moves other entries to close the gap, so it ends every
    // pointer to a value and every iterator. Inserts move nothing. When pointers must last or the
    // number of entries has no known bound, use hash_map.
    //
    // Open addressing with linear probing over a power-of-two number of slots, at most 3/4 full,
    // the entries in the slots themselves. An erase moves each entry that probed past the gap back
    // into it, so no marks of erased entries are left and lookups never slow down with age.
    //
    // Memory: sizeof( entry ) + 4 bytes per slot, at least 4 slots, 4/3 to 8/3 slots per entry
    // of the capacity.
    //
    // Inserting into a full map is reported through STYX_MEM_FAIL, then abort; try_insert gives a
    // null value instead. Keys are hashed by key_hash and compared with ==, as hash_map's, and
    // string keys are views here too. K and V must be trivially destructible. As the arrays, it
    // holds an arena_ref and must not outlive a move of its arena, checks under STYX_MEM_CHECK that
    // the arena wasn't reset, and can be moved, which leaves the source empty, but not copied.
    template <class K, class V> struct fixed_unstable_map {
      static_assert(
        std::is_trivially_destructible<K>::value && std::is_trivially_destructible<V>::value,
        "styx arenas never run destructors: K and V must be trivially destructible"
      );

      struct entry {
        K key;
        V value;
      };
      struct insert_res {
        V   *value;    // valid until the next erase
        bool inserted; // false: the key was there, and its value is unchanged
      };

      // For reading; only the members below may change them.
      mem::arena_ref arena;
      entry         *entries; // one per slot
      uint32        *tags;    // one per slot: a part of the key's hash, 0 in an empty slot
      usize          count;
      usize          cap;
      usize          mask;   // the number of slots - 1
      usize          resets; // the arena's reset count when the memory was taken

      fixed_unstable_map( mem::arena_ref a, usize capacity );
      fixed_unstable_map( const fixed_unstable_map & )            = delete;
      fixed_unstable_map &operator=( const fixed_unstable_map & ) = delete;
      fixed_unstable_map( fixed_unstable_map &&other ) noexcept;
      // What this held stays in its arena until its reset.
      fixed_unstable_map &operator=( fixed_unstable_map &&other ) noexcept;

      V   *find( const K &k ) const; // the value of `k`, or nullptr
      bool contains( const K &k ) const { return find( k ) != nullptr; }
      // Adds `k` with `value` unless it is there; either way returns its value.
      insert_res insert( const K &k, const V &value );
      insert_res try_insert( const K &k, const V &value ); // a null value when it doesn't fit
      V         &operator[]( const K &k ); // the value of `k`, added value-initialised if absent
      bool       erase( const K &k );      // false if it wasn't there; moves other entries
      void       clear();                  // erases every entry, in time linear in the slots

      // Iteration visits the entries slot by slot: in no useful order, and in time linear in the
      // slots. It must not erase or insert.
      struct iterator {
        const fixed_unstable_map *map;
        usize                     slot;

        entry    &operator*() const { return map->entries[slot]; }
        entry    *operator->() const { return map->entries + slot; }
        iterator &operator++() {
          slot = map->live_from( slot + 1 );
          return *this;
        }
        bool operator==( const iterator &o ) const { return slot == o.slot; }
        bool operator!=( const iterator &o ) const { return slot != o.slot; }
      };
      iterator begin() const { return iterator{ this, live_from( 0 ) }; }
      iterator end() const { return iterator{ this, slots() }; }

      private:
      usize slots() const { return tags != nullptr ? mask + 1 : 0; }
      usize live_from( usize slot ) const; // the first slot in use from this one on, or slots()
      void  check() const { helpers::check_resets( arena, tags, resets, "fixed_unstable_map" ); }
      usize slot_of( const K &k, uint32 tag ) const;
      insert_res place_for( const K &k );
      void       take( fixed_unstable_map &other );
    };
  } // namespace col
} // namespace styx

#include <new>

namespace styx {
  namespace col {
    template <class K, class V>
    fixed_unstable_map<K, V>::fixed_unstable_map( mem::arena_ref a, usize capacity )
    : arena( a ), entries( nullptr ), tags( nullptr ), count( 0 ), cap( capacity ),
      mask( helpers::unstable_map_slots( capacity ) - 1 ), resets( a.reset_count() ) {
      const usize n = mask + 1;
      entries       = static_cast<entry *>( a.push_bytes(
        mem::helpers::element_bytes( n, sizeof( entry ), "fixed_unstable_map" ), alignof( entry )
      ) );
      tags =
        static_cast<uint32 *>( a.push_bytes_zeroed( n * sizeof( uint32 ), alignof( uint32 ) ) );
    }

    template <class K, class V>
    fixed_unstable_map<K, V>::fixed_unstable_map( fixed_unstable_map &&other ) noexcept
    : arena( other.arena ) {
      take( other );
    }

    template <class K, class V>
    fixed_unstable_map<K, V> &fixed_unstable_map<K, V>::operator=(
      fixed_unstable_map &&other
    ) noexcept {
      if( this != &other ) {
        take( other );
      }
      return *this;
    }

    template <class K, class V> V *fixed_unstable_map<K, V>::find( const K &k ) const {
      check();
      if( count == 0 ) {
        return nullptr;
      }
      const usize i = slot_of( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      return tags[i] != 0 ? &entries[i].value : nullptr;
    }

    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::try_insert(
      const K &k, const V &value
    ) {
      const insert_res r = place_for( k );
      if( r.inserted ) {
        new( r.value ) V( value );
      }
      return r;
    }

    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::insert(
      const K &k, const V &value
    ) {
      const insert_res r = try_insert( k, value );
      if( r.value == nullptr ) {
        helpers::unstable_map_full( cap );
      }
      return r;
    }

    template <class K, class V> V &fixed_unstable_map<K, V>::operator[]( const K &k ) {
      const insert_res r = place_for( k );
      if( r.value == nullptr ) {
        helpers::unstable_map_full( cap );
      }
      if( r.inserted ) {
        new( r.value ) V();
      }
      return *r.value;
    }

    template <class K, class V> bool fixed_unstable_map<K, V>::erase( const K &k ) {
      check();
      if( count == 0 ) {
        return false;
      }
      usize gap = slot_of( k, helpers::live_tag( key_hash<K>::of( k ) ) );
      if( tags[gap] == 0 ) {
        return false;
      }
      // Each entry from the gap to the next empty slot moves into the gap, unless its home slot
      // lies after it: a lookup of it would then no longer pass there.
      for( usize i = ( gap + 1 ) & mask; tags[i] != 0; i = ( i + 1 ) & mask ) {
        const usize home = helpers::home_slot( tags[i], mask );
        if( ( ( i - home ) & mask ) >= ( ( i - gap ) & mask ) ) {
          new( entries + gap ) entry( entries[i] );
          tags[gap] = tags[i];
          gap       = i;
        }
      }
      tags[gap] = 0;
      --count;
      return true;
    }

    template <class K, class V> void fixed_unstable_map<K, V>::clear() {
      check();
      const usize n = slots();
      for( usize i = 0; i < n; ++i ) {
        tags[i] = 0;
      }
      count = 0;
    }

    // --- private --------------------------------------------------------------------------------

    template <class K, class V> usize fixed_unstable_map<K, V>::live_from( usize slot ) const {
      const usize n = slots();
      while( slot < n && tags[slot] == 0 ) {
        ++slot;
      }
      return slot;
    }

    // The slot that holds `k`, or the empty one that ends its probe. There is always an empty one,
    // as at most 3/4 are used.
    template <class K, class V>
    usize fixed_unstable_map<K, V>::slot_of( const K &k, uint32 tag ) const {
      usize i = helpers::home_slot( tag, mask );
      while( tags[i] != 0 && !( tags[i] == tag && entries[i].key == k ) ) {
        i = ( i + 1 ) & mask;
      }
      return i;
    }

    // The value slot of `k`: its own if it is there, else a new entry with the key set and the
    // value not yet constructed; null when the map is full.
    template <class K, class V>
    typename fixed_unstable_map<K, V>::insert_res fixed_unstable_map<K, V>::place_for(
      const K &k
    ) {
      check();
      if( tags == nullptr ) {
        return insert_res{ nullptr, false };
      }
      const uint32 tag = helpers::live_tag( key_hash<K>::of( k ) );
      const usize  i   = slot_of( k, tag );
      if( tags[i] != 0 ) {
        return insert_res{ &entries[i].value, false };
      }
      if( count == cap ) {
        return insert_res{ nullptr, false };
      }
      new( &entries[i].key ) K( k );
      tags[i] = tag;
      ++count;
      return insert_res{ &entries[i].value, true };
    }

    template <class K, class V> void fixed_unstable_map<K, V>::take( fixed_unstable_map &other ) {
      arena         = other.arena;
      entries       = other.entries;
      tags          = other.tags;
      count         = other.count;
      cap           = other.cap;
      mask          = other.mask;
      resets        = other.resets;
      other.entries = nullptr;
      other.tags    = nullptr;
      other.count   = 0;
      other.cap     = 0;
      other.mask    = 0;
    }
  } // namespace col
} // namespace styx

namespace styx {
  namespace col {
    // The layout fingerprint of the collections layer (region.h, "Layout fingerprints"): the
    // memory layer's and the collections' own. A collection's layout doesn't depend on its
    // element type, so one instance stands for each. hash_map, block_array, scan_array and
    // string_builder have private members or a base with members, so only their size and alignment
    // count.
    constexpr uint64 layout_fingerprint() {
      typedef fixed_array<uint64> array_t;
      typedef ring_buffer<uint64> ring_t;
      typedef fifo_queue<uint64>  fifo_t;
      typedef block_ring<uint64>  block_ring_t;
      typedef slice<uint64>       slice_t;
      uint64                      h = mem::layout_fingerprint();
      STYX_LAYOUT_TYPE( h, array_t );
      STYX_LAYOUT_FIELD( h, array_t, arena );
      STYX_LAYOUT_FIELD( h, array_t, data );
      STYX_LAYOUT_FIELD( h, array_t, count );
      STYX_LAYOUT_FIELD( h, array_t, cap );
      STYX_LAYOUT_FIELD( h, array_t, resets );
      STYX_LAYOUT_TYPE( h, ring_t );
      STYX_LAYOUT_FIELD( h, ring_t, arena );
      STYX_LAYOUT_FIELD( h, ring_t, data );
      STYX_LAYOUT_FIELD( h, ring_t, cap );
      STYX_LAYOUT_FIELD( h, ring_t, mask );
      STYX_LAYOUT_FIELD( h, ring_t, resets );
      STYX_LAYOUT_TYPE( h, fifo_t );
      STYX_LAYOUT_FIELD( h, fifo_t, ring );
      STYX_LAYOUT_FIELD( h, fifo_t, first );
      STYX_LAYOUT_FIELD( h, fifo_t, next );
      STYX_LAYOUT_TYPE( h, block_ring_t );
      STYX_LAYOUT_FIELD( h, block_ring_t, arena );
      STYX_LAYOUT_FIELD( h, block_ring_t, data );
      STYX_LAYOUT_FIELD( h, block_ring_t, cap );
      STYX_LAYOUT_FIELD( h, block_ring_t, first );
      STYX_LAYOUT_FIELD( h, block_ring_t, next );
      STYX_LAYOUT_FIELD( h, block_ring_t, slot );
      STYX_LAYOUT_FIELD( h, block_ring_t, resets );
      STYX_LAYOUT_TYPE( h, slice_t );
      STYX_LAYOUT_FIELD( h, slice_t, data );
      STYX_LAYOUT_FIELD( h, slice_t, count );
      STYX_LAYOUT_TYPE( h, str_slice );
      STYX_LAYOUT_FIELD( h, str_slice, data );
      STYX_LAYOUT_FIELD( h, str_slice, size );
      STYX_LAYOUT_TYPE( h, str );
      typedef fixed_unstable_map<uint64, uint64> unstable_t;
      STYX_LAYOUT_TYPE( h, unstable_t );
      STYX_LAYOUT_FIELD( h, unstable_t, arena );
      STYX_LAYOUT_FIELD( h, unstable_t, entries );
      STYX_LAYOUT_FIELD( h, unstable_t, tags );
      STYX_LAYOUT_FIELD( h, unstable_t, count );
      STYX_LAYOUT_FIELD( h, unstable_t, cap );
      STYX_LAYOUT_FIELD( h, unstable_t, mask );
      STYX_LAYOUT_FIELD( h, unstable_t, resets );
      typedef hash_map<uint64, uint64> map_t;
      typedef block_array<uint64>      block_array_t;
      typedef scan_array<uint64>       scan_array_t;
      STYX_LAYOUT_TYPE( h, map_t );
      STYX_LAYOUT_TYPE( h, block_array_t );
      STYX_LAYOUT_TYPE( h, scan_array_t );
      STYX_LAYOUT_TYPE( h, string_builder );
      return h;
    }
  } // namespace col
} // namespace styx

#endif // STYX_LAYER_COLLECTIONS

#ifndef STYX_LAYER_THREADS
#define STYX_LAYER_THREADS

// styx::thr: a thread pool, and jobs with types on top of it.
//
//   pool        threads that wait for work; run_pieces cuts a loop into pieces for them
//   start, start_all, run_all, wait, wait_all, is_done
//               a job is a function from an argument struct to a result, waited for like a promise

#include <atomic>
#include <cstring>
#include <new>
#include <type_traits>


#include <atomic>


#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

// What the threads of a pool tell each other, each message in a cache line of its own.
namespace styx {
  namespace thr {
    struct worker;

    // Does what lies from `from` up to `to`. `data` is the thread's own copy of what was given.
    typedef void ( *piece_fn )( void *data, uint32 from, uint32 to, worker &me );

    constexpr usize message_room = 32; // bytes of data that go along with a message

    namespace helpers {
      constexpr uint32 slot_room  = 32; // groups that can be under way at once
      constexpr uint32 queue_room = 64; // single jobs of one thread that can lie in its queue
      constexpr uint32 stack_room = 64; // branches of one thread that can be under way

      // The data that goes along with a piece_fn: copied as a whole.
      struct message {
        alignas( 8 ) unsigned char bytes[message_room];
      };

      // What one thread is told about a group, and what it tells back. There is one for each
      // thread in each slot.
      struct alignas( 64 ) line {
        // The next piece of this thread's part, and in the upper half the end of the part. Any
        // thread may take pieces from it.
        std::atomic<uint64> pieces;
        // These belong to the group whose pieces are above. Read only by one who has taken a piece
        // and not yet counted it as done: until then the group can't end, and nobody writes them.
        piece_fn fn;
        message  what;
        uint32   count, grain;
        // For the thread itself:
        std::atomic<uint16> look; // whose parts to look through after its own: all below this
        std::atomic<uint16> turn; // changes when there is something new
        std::atomic<uint32> done; // pieces this thread has done in the slot, ever
      };
      static_assert( sizeof( line ) == 64, "one trip between the cores" );

      // Only for the one who has the slot, except `waiter`.
      struct alignas( 64 ) slot {
        std::atomic<uint32> waiter; // 1 + the index of the one who sleeps until it is over
        uint32              pieces; // in all its groups, ever
      };

      enum box_state : uint32 {
        box_free,
        box_held,   // by the one who gives a job
        box_full,   // a job nobody has begun
        box_taken,  // somebody is at it
        box_wanted, // the same, and the one who gave it sleeps until it is done
        box_done,
      };

      // A single job: in the mailbox of the thread it goes to, or in its giver's queue for any.
      struct alignas( 64 ) box {
        std::atomic<uint32> state;
        // In a mailbox: 1 while its thread looks for work. Only that thread writes it.
        std::atomic<uint32> idle;
        piece_fn            fn;
        message             what;
        // Written by the one who takes it, for the one who waits: which jobs it had started before,
        // and who it is, see taker_of(). 0 in `taker` until then.
        uint64              older;
        uint32              giver; // the index of the one who waits for it
        std::atomic<uint32> taker;
      };
      static_assert( sizeof( box ) == 64, "one trip between the cores" );

      enum branch_state : uint32 {
        branch_waiting,
        branch_done,
        branch_wanted, // somebody is at it, and the one who made it sleeps until it is done
        branch_taken,  // and all above: somebody is at it, see taker_of()
      };

      // The second half of a both(), on the stack of the thread that made it. What it needs lies in
      // the frame of that call.
      struct alignas( 64 ) branch {
        std::atomic<uint32> state;
        void ( *run )( void *frame, worker &me );
        void  *frame;
        uint64 older; // as in a box
      };

      // What belongs to a thread, in three lines by who uses them and how often they change.
      struct alignas( 64 ) seat {
        // Others use these too, and they change only when it sleeps or wakes.
        os::semaphore bed;     // where it sleeps when it waits for a job
        os::semaphore gate;    // where it sleeps without work
        uint64        to_wake; // the threads that it wakes when it wakes, a bit each
        box          *queue;   // its jobs that no thread was free for
        branch       *stack;
        // Only it uses these, all the time.
        alignas( 64 ) uint64 queue_taken; // the places in its queue that are in use, a bit each
        uint32     last_asked;            // whom it gave a single job last
        uint32     height;                // branches on its stack
        uint32     split;                 // those below it are shared, as in `ends`
        os::thread thread;
        // What others look at when they have nothing to do. First the jobs in its queue that nobody
        // has begun with, a bit each.
        alignas( 64 ) std::atomic<uint64> queued;
        // The first shared branch that nobody has taken, and in the upper half their end.
        std::atomic<uint64> ends;
        std::atomic<uint32> asked; // 1 when somebody wants it to share more
      };
    } // namespace helpers
  } // namespace thr
} // namespace styx

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace styx {
  namespace thr {
    struct pool;

    // A thread, as the work it runs sees it. Every call that hands out work or waits says which
    // thread asks: pool::outside for the one that made the pool, and what a job was given for a
    // job.
    struct worker {
      pool          *of;
      uint32         index;   // below the pool's thread count; no two that run at once share one
      mem::arena_ref scratch; // its own; put back to where it was after every piece
    };

    struct pool_options {
      uint32       threads    = 0;    // with the one that made the pool; 0: one per CPU. At most 64
      fp64         spin       = 5e-5; // s that a thread without work keeps looking before it sleeps
      os::priority level      = os::priority_normal; // of the pool's own threads
      uint32       jobs_ahead = 4;                   // how far ahead to call a job's fetch function
      usize        scratch_room = usize( 1 ) << 30;  // bytes each thread's scratch may grow to
      // Ties each thread to a core: the one that makes the pool to the first, until the pool ends,
      // the next to the second, and round again when there are more threads than cores. For a pool
      // with at most as many threads as cores: otherwise the OS puts two on one core at times.
      //
      // For one pool at a time, as each begins at the first core. On Linux, other threads that the
      // tied one starts meanwhile are tied with it, so make other pools before this one.
      bool own_cores = false;
    };

    // Threads that wait for work. The thread that makes it is one of them, as `outside`, and does
    // its part whenever it waits. Only that thread may use `outside`, and it ends the pool, after
    // all that was started has been waited for.
    //
    // Different kinds of work can have a pool each, such as a simulation and loading files.
    //
    // Takes from the arena 10.5 KiB per thread and 2 KiB, which must stay until the pool ends. Each
    // thread's scratch arena is its own and commits 64 KiB at a time. With fewer threads to be had
    // from the OS than asked for, `threads` says how many there are.
    struct pool {
      worker       outside;
      pool_options options;
      uint32       threads;
      os::cpu_set  before; // where the thread that made it could run, when that is tied

      // Set once, apart from what changes, as every thread reads them all the time.
      helpers::line      *lines; // for each slot one per thread
      helpers::slot      *slots;
      helpers::box       *mail;  // one per thread
      helpers::seat      *seats; // one per thread
      mem::growing_arena *scratches;

      // Lines that all threads look at while they wait, and that change seldom.
      alignas( 64 ) std::atomic<uint32> bell; // changes with every group
      std::atomic<uint32> slots_used;         // threads look at the slots below it
      std::atomic<uint32> awake;              // how many keep_awake calls hold
      std::atomic<bool>   ending;
      alignas( 64 ) std::atomic<uint64> dozing;      // a bit for each that sleeps or is about to
      alignas( 64 ) std::atomic<uint32> slots_taken; // a bit each; only those who give work look

      explicit pool( mem::arena_ref arena, const pool_options &o = pool_options() );
      ~pool();
      pool( const pool & )            = delete;
      pool &operator=( const pool & ) = delete;
    };

    // Calls fn for 0 up to count, `grain` at a time, on up to `most_threads` threads, and returns
    // when all is done. A grain of 0 gives some 8 pieces per thread of the pool. `data` is copied
    // for each thread: at most 32 bytes, so a pointer to anything larger. For short, even loops one
    // piece per thread is best, and a loop pays from about half a microsecond; otherwise several
    // each, so that uneven work evens out.
    template <class D>
    void run_pieces(
      worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads = ~0u
    );

    // Wakes all threads and keeps them looking for work, for a part of the program with many small
    // jobs, until it is called with false: one for each call with true. The caller goes on at once;
    // the threads take some 20 us to wake. Meanwhile they keep their CPUs busy, so leave some CPUs
    // free: with a thread on every one the OS now and then stops one of them, and all that wait
    // for it, for 10 ms or more.
    void keep_awake( pool &p, bool on );

    // Asks for the cache lines of `bytes` at p, without waiting for them.
    void fetch( const void *p, usize bytes = 1 );
  } // namespace thr
} // namespace styx

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // prefetches
#endif

// How a pool hands out work. Included by ../pool.h.
//
// A group is `count` things to do, cut into pieces of `grain`. Its opener writes a message into a
// line of each thread's own and rings the bell. The threads take pieces from their own lines, then
// from the others', and count what they did in their own; the one who waits adds up the counts.
//
// A single job goes to one thread that looks for work, in its mailbox, and nobody else notices.
// When none does, it goes into its giver's own queue, for the first one that comes free. So threads
// that are all busy starting jobs don't disturb each other.
//
// Work that nobody has begun with is always taken back by the one who waits for it, so nothing
// depends on a thread that sleeps or is busy.

namespace styx {
  namespace thr {
    namespace helpers {
      constexpr uint32 no_slot     = ~0u;
      constexpr uint64 all_threads = ~uint64( 0 ); // a bit each

      // Work under way: a group, a single job in a box, or nothing (then it is over).
      struct work {
        box   *single;
        uint32 slot;   // of a group, or no_slot
        uint32 target; // the sum of all threads' `done` when the group is over
        uint32 most;   // threads that have a part
      };

      // Counts how long a thread has waited for something.
      struct spin {
        int64  start;
        uint32 turns;
      };

      // Pauses once; false when `most` seconds have gone. Reads the clock now and then only, as
      // that takes longer than a pause.
      inline bool turn( spin &s, fp64 most ) {
        os::pause();
        if( most <= 0 ) {
          return false;
        }
        if( s.turns++ % 16 != 0 ) {
          return true;
        }
        if( s.turns == 1 ) {
          s.start = os::ticks();
        }
        return fp64( os::ticks() - s.start ) * os::tick_seconds() < most;
      }

      // `data` as a message.
      template <class D> message message_of( const D &data ) {
        static_assert(
          sizeof( D ) <= message_room && std::is_trivially_copyable<D>::value,
          "data is copied into each thread's line: give a pointer to something larger"
        );
        message m;
        std::memcpy( m.bytes, &data, sizeof( D ) );
        return m;
      }

      // The first that nobody has taken and the end, of a thread's pieces or its shared branches.
      // Both are in one atomic value: the first in its lower half, so that adding 1 takes it.
      struct ends {
        uint32 first, end;
      };
      inline uint64 packed( uint32 first, uint32 end ) { return uint64( end ) << 32 | first; }
      inline ends   unpacked( uint64 both ) { return { uint32( both ), uint32( both >> 32 ) }; }
      inline bool   any_left( uint64 both ) {
        const ends e = unpacked( both );
        return e.first < e.end;
      }

      inline line &line_of( pool &p, uint32 slot, uint32 thread ) {
        return p.lines[slot * p.threads + thread];
      }

      // ---- Sleeping ----

      // Wakes these threads, whose bits in `dozing` the caller has cleared. Only the first of them
      // directly: that one wakes the others, which takes long.
      inline void rouse( pool &p, uint64 who ) {
        if( who != 0 ) {
          seat &first   = p.seats[styx::helpers::lowest_bit( who )];
          first.to_wake = who & ( who - 1 );
          first.gate.post( 1 );
        }
      }

      // Wakes those of the threads in `who`, a bit each, that sleep, and at most n of them.
      inline void wake( pool &p, uint64 who, uint32 n ) {
        uint64 asleep = p.dozing.load( std::memory_order_seq_cst );
        uint64 some   = 0;
        do {
          uint64 left = asleep & who;
          for( uint32 i = 0; i < n && left != 0; ++i ) {
            left &= left - 1;
          }
          some = asleep & who & ~left;
        } while( some != 0 && !p.dozing.compare_exchange_weak( asleep, asleep & ~some ) );
        rouse( p, some );
      }

      inline bool any_queued( const pool &p, std::memory_order o ) {
        for( uint32 i = 0; i < p.threads; ++i ) {
          const bool shared = any_left( p.seats[i].ends.load( o ) );
          if( p.seats[i].queued.load( o ) != 0 || shared ) {
            return true;
          }
        }
        return false;
      }

      // Whether there is something for this thread since it saw the bell at `seen`.
      inline bool anything( const pool &p, const box &mail, uint32 seen, std::memory_order o ) {
        return p.bell.load( o ) != seen || mail.state.load( o ) == box_full || any_queued( p, o );
      }

      // Asks a thread to share the branches it has.
      inline void ask( seat &other ) {
        if( other.asked.load( std::memory_order_relaxed ) == 0 ) {
          other.asked.store( 1, std::memory_order_relaxed );
        }
      }

      // The thread sets its bit in `dozing`. Whoever clears it again, to wake the thread, posts its
      // gate once; only when the thread clears it itself does it not go through the gate.
      inline void sleep( pool &p, const box &mail, uint32 index, uint32 seen ) {
        const uint64 bit = uint64( 1 ) << index;
        p.dozing.fetch_or( bit, std::memory_order_seq_cst );
        for( uint32 i = 0; i < p.threads; ++i ) {
          ask( p.seats[i] );
        }
        if(
          ( anything( p, mail, seen, std::memory_order_seq_cst ) ||
            p.awake.load( std::memory_order_seq_cst ) != 0 ) &&
          ( p.dozing.fetch_and( ~bit, std::memory_order_seq_cst ) & bit ) != 0
        ) {
          return;
        }
        seat &own = p.seats[index];
        own.gate.wait();
        // It wakes four, who share the others between them. With 16 threads that is as soon done as
        // one semaphore for all; two or fifteen each take some 10% longer.
        uint64 part[4] = {};
        uint32 k       = 0;
        for( uint64 rest = own.to_wake; rest != 0; rest &= rest - 1 ) {
          part[k++ % 4] |= rest & ( ~rest + 1 );
        }
        for( uint32 i = 0; i < 4; ++i ) {
          rouse( p, part[i] );
        }
      }

      // Takes what a piece of work pushed off the thread's scratch arena again, if anything.
      inline void put_back( worker &me, usize mark ) {
        const usize pushed = me.scratch.pos() - mark;
        if( pushed != 0 ) {
          me.scratch.pop( pushed );
        }
      }

      // ---- Groups ----

      inline void do_piece(
        piece_fn fn, message &what, uint32 from, uint32 count, uint32 grain, worker &me
      ) {
        const usize mark = me.scratch.pos();
        fn( what.bytes, from, count - from < grain ? count : from + grain, me );
        put_back( me, mark );
      }

      // Takes pieces from one thread's part until none are left. Returns how many.
      inline uint32 take_from( line &l, worker &me ) {
        uint32   n     = 0;
        piece_fn fn    = nullptr;
        uint32   count = 0, grain = 0;
        message  what;
        for( ;; ) {
          if( !any_left( l.pieces.load( std::memory_order_relaxed ) ) ) {
            return n;
          }
          const ends now = unpacked( l.pieces.fetch_add( 1, std::memory_order_acquire ) );
          if( now.first >= now.end ) {
            return n;
          }
          if( n++ == 0 ) {
            fn    = l.fn;
            count = l.count;
            grain = l.grain;
            what  = l.what;
          }
          do_piece( fn, what, now.first * grain, count, grain, me );
        }
      }

      // Its own part first, then those of the threads below `look`. Then counts them all as done,
      // after which the group may be over and its slot in use for another.
      inline void do_pieces( uint32 s, uint32 look, worker &me ) {
        pool  &p = *me.of;
        uint32 n = take_from( line_of( p, s, me.index ), me );
        for( uint32 k = 1; k <= look; ++k ) {
          n += take_from( line_of( p, s, ( me.index + k ) % look ), me );
        }
        if( n != 0 ) {
          line_of( p, s, me.index ).done.fetch_add( n, std::memory_order_seq_cst );
          const uint32 waiter = p.slots[s].waiter.load( std::memory_order_seq_cst );
          if( waiter != 0 ) {
            p.seats[waiter - 1].bed.post( 1 );
          }
        }
      }

      inline bool group_done( pool &p, const work &w ) {
        uint32 done = 0;
        for( uint32 i = 0; i < p.threads; ++i ) {
          done += line_of( p, w.slot, i ).done.load( std::memory_order_seq_cst );
        }
        return done == w.target;
      }

      inline uint32 grain_for( uint32 count, uint32 grain, uint32 threads ) {
        const uint32 own = count / ( threads * 8 );
        if( grain != 0 ) {
          return grain;
        }
        return own != 0 ? own : 1;
      }

      // Tells the threads about fn over 0 to count, `grain` at a time, on `most_threads` at most.
      // Without others to help, or a slot, it does everything at once. `waits`: the caller goes on
      // to wait for it, so it gets a part too even when there are few pieces.
      inline work open_group(
        worker &me, piece_fn fn, message what, uint32 count, uint32 grain, uint32 most_threads,
        bool waits
      ) {
        pool        &p      = *me.of;
        const uint32 pieces = count / grain + ( count % grain != 0 ? 1 : 0 );
        const uint32 most   = most_threads < p.threads ? most_threads : p.threads;
        work         w      = { nullptr, no_slot, 0, most };
        if( most > 1 && pieces > ( waits ? 1u : 0u ) ) {
          uint32 taken = p.slots_taken.load( std::memory_order_relaxed );
          while( taken != ~0u && w.slot == no_slot ) {
            const uint32 s = styx::helpers::lowest_bit( taken ^ ~0u );
            if(
              p.slots_taken.compare_exchange_weak(
                taken, taken | 1u << s, std::memory_order_acquire, std::memory_order_relaxed
              )
            ) {
              w.slot = s;
            }
          }
        }
        if( w.slot == no_slot ) {
          for( uint32 i = 0; i < pieces; ++i ) {
            do_piece( fn, what, i * grain, count, grain, me );
          }
          return w;
        }
        slot &s = p.slots[w.slot];
        s.pieces += pieces;
        w.target = s.pieces;
        // To look through the others' lines costs as much as all the rest. When none has more than
        // one piece, only the one who waits does it, for threads that are late.
        const uint32 look = waits && pieces <= most ? 0 : most;
        // With fewer pieces than threads, the others get them before the one who asks.
        const uint32 shift = !waits && pieces < most ? me.index + 1 : 0;
        const uint32 parts = pieces < most ? pieces : most;
        // The others needn't know of it when they have no part and nothing to look for.
        const uint32 told = look != 0 ? most : parts;
        w.most            = told;
        uint64 who        = 0; // those with a part
        for( uint32 k = told; k-- > 0; ) {
          const uint32 from = k < parts ? uint32( uint64( pieces ) * k / parts ) : 0;
          const uint32 to   = k < parts ? uint32( uint64( pieces ) * ( k + 1 ) / parts ) : 0;
          const uint32 at   = ( k + shift ) % most;
          line        &l    = line_of( p, w.slot, at );
          who |= uint64( k < parts ? 1 : 0 ) << at;
          l.fn    = fn;
          l.count = count;
          l.grain = grain;
          l.what  = what;
          l.look.store( uint16( look ), std::memory_order_relaxed );
          l.pieces.store( packed( from, to ), std::memory_order_release );
          l.turn.store(
            uint16( l.turn.load( std::memory_order_relaxed ) + 1 ), std::memory_order_release
          );
        }
        uint32 used = p.slots_used.load( std::memory_order_relaxed );
        while( used <= w.slot && !p.slots_used.compare_exchange_weak( used, w.slot + 1 ) ) {
        }
        p.bell.fetch_add( 1, std::memory_order_seq_cst );
        wake( p, who, parts );
        return w;
      }

      // Helps until every piece is taken, then waits for the threads still at work on theirs.
      inline void wait_group( worker &me, const work &w ) {
        pool &p = *me.of;
        do_pieces( w.slot, w.most, me );
        spin s    = { 0, 0 };
        bool more = true;
        while( more && !group_done( p, w ) ) {
          more = turn( s, p.options.spin );
        }
        if( !more ) {
          slot &at = p.slots[w.slot];
          at.waiter.store( me.index + 1, std::memory_order_seq_cst );
          while( !group_done( p, w ) ) {
            p.seats[me.index].bed.wait(); // may be for something earlier: look again
          }
          at.waiter.store( 0, std::memory_order_seq_cst );
        }
        p.slots_taken.fetch_and( ~( 1u << w.slot ), std::memory_order_release );
      }

      // ---- Single jobs ----

      inline void fill( box &b, piece_fn fn, const message &what, uint32 giver ) {
        b.fn    = fn;
        b.what  = what;
        b.giver = giver;
        b.taker.store( 0, std::memory_order_relaxed );
      }

      // Tells who has taken something: its index, and how high its stack was then.
      inline uint32 taker_of( const worker &me ) {
        return branch_taken + ( me.of->seats[me.index].height << 8 | me.index );
      }

      // While `taker` is at what this thread waits for: does one of the jobs or branches it has
      // made for that, and nothing older. Implemented in branch_helpers.inl.
      inline bool help( worker &me, uint32 taker, uint64 older );
      // Takes the first branch that thread shares, unless it is below `from`, and runs it.
      inline bool take_branch( seat &other, uint32 from, worker &me );

      // Gives the job to a thread that looks for work. Null when there is none.
      inline box *send( worker &me, piece_fn fn, const message &what ) {
        pool        &p      = *me.of;
        uint32      &last   = p.seats[me.index].last_asked;
        const uint32 others = p.threads - 1;
        for( uint32 k = 0; k < others; ++k ) {
          const uint32 at = last + k < others ? last + k : last + k - others;
          box         &b  = p.mail[at + 1];
          if(
            b.idle.load( std::memory_order_relaxed ) == 0 ||
            b.state.load( std::memory_order_relaxed ) != box_free
          ) {
            continue;
          }
          uint32 seen = box_free;
          if( !b.state.compare_exchange_strong(
                seen, box_held, std::memory_order_acquire, std::memory_order_relaxed
              ) ) {
            continue;
          }
          fill( b, fn, what, me.index );
          b.state.store( box_full, std::memory_order_seq_cst );
          last = at;
          // One that was falling asleep may have looked before the job was there.
          if( ( p.dozing.load( std::memory_order_seq_cst ) >> ( at + 1 ) & 1 ) == 0 ) {
            return &b;
          }
          seen = box_full;
          if( !b.state.compare_exchange_strong(
                seen, box_held, std::memory_order_acquire, std::memory_order_relaxed
              ) ) {
            return &b; // it saw it after all
          }
          b.state.store( box_free, std::memory_order_release );
        }
        return nullptr;
      }

      // Puts the job in the thread's own queue. Null when that is full.
      inline box *enqueue( worker &me, piece_fn fn, const message &what ) {
        seat &own = me.of->seats[me.index];
        if( own.queue_taken == ~uint64( 0 ) ) {
          return nullptr;
        }
        const uint32 i   = styx::helpers::lowest_bit( ~own.queue_taken );
        const uint64 bit = uint64( 1 ) << i;
        box         &b   = own.queue[i];
        own.queue_taken |= bit;
        fill( b, fn, what, me.index );
        // The bit first, so that one who takes the job also clears its bit. A bit left behind would
        // keep all threads looking.
        own.queued.fetch_or( bit, std::memory_order_seq_cst );
        b.state.store( box_full, std::memory_order_release );
        wake( *me.of, all_threads, 1 );
        return &b;
      }

      // Runs the job in b, which this thread has taken, and tells the one who waits.
      inline void do_job( box &b, worker &me ) {
        const uint32 giver = b.giver;
        b.older            = me.of->seats[me.index].queue_taken;
        b.taker.store( taker_of( me ), std::memory_order_release );
        do_piece( b.fn, b.what, 0, 1, 1, me );
        if( b.state.exchange( box_done, std::memory_order_acq_rel ) == box_wanted ) {
          me.of->seats[giver].bed.post( 1 );
        }
      }

      inline bool take_job( box &b ) {
        uint32 seen = box_full;
        return b.state.load( std::memory_order_relaxed ) == box_full &&
               b.state.compare_exchange_strong(
                 seen, box_taken, std::memory_order_acquire, std::memory_order_relaxed
               );
      }

      // Runs one job from that thread's queue, if there is one that nobody else takes first, and
      // that isn't one of `not_these`.
      inline bool do_queued( seat &other, uint64 not_these, worker &me ) {
        for( uint64 some = other.queued.load( std::memory_order_acquire ) & ~not_these; some != 0;
             some &= some - 1 ) {
          const uint32 i = styx::helpers::lowest_bit( some );
          if( take_job( other.queue[i] ) ) {
            other.queued.fetch_and( ~( uint64( 1 ) << i ), std::memory_order_relaxed );
            do_job( other.queue[i], me );
            return true;
          }
        }
        return false;
      }

      // The bit of a box in this thread's queue: 0 for a mailbox.
      inline uint64 queue_bit( const seat &own, const box &b ) {
        const bool queued = &b >= own.queue && &b < own.queue + queue_room;
        return queued ? uint64( 1 ) << ( &b - own.queue ) : 0;
      }

      // Gives the box back for the next job. Only for the one who gave the job.
      inline void clear_box( worker &me, box &b ) {
        seat &own = me.of->seats[me.index];
        b.state.store( box_free, std::memory_order_release );
        own.queue_taken &= ~queue_bit( own, b );
      }

      // Takes the job back and runs it if nobody has begun with it, otherwise waits for it.
      inline void wait_single( worker &me, box &b ) {
        pool &p = *me.of;
        if( take_job( b ) ) {
          const uint64 bit = queue_bit( p.seats[me.index], b );
          if( bit != 0 ) {
            p.seats[me.index].queued.fetch_and( ~bit, std::memory_order_relaxed );
          }
          const piece_fn fn   = b.fn;
          message        what = b.what;
          clear_box( me, b );
          do_piece( fn, what, 0, 1, 1, me );
          return;
        }
        spin s    = { 0, 0 };
        bool more = true;
        while( more && b.state.load( std::memory_order_acquire ) != box_done ) {
          const uint32 taker = b.taker.load( std::memory_order_acquire );
          if( taker != 0 && help( me, taker, b.older ) ) {
            s = { 0, 0 };
          } else {
            more = turn( s, p.options.spin );
          }
        }
        if( !more ) {
          uint32 seen = box_taken;
          if( b.state.compare_exchange_strong( seen, box_wanted, std::memory_order_acquire ) ) {
            while( b.state.load( std::memory_order_acquire ) != box_done ) {
              p.seats[me.index].bed.wait(); // may be for something earlier: look again
            }
          }
        }
        clear_box( me, b );
      }

      // ---- Both ----

      inline work open_single( worker &me, piece_fn fn, message what ) {
        work w = { nullptr, no_slot, 0, 0 };
        if( me.of->threads > 1 ) {
          // With older jobs in its queue it lies behind them: in a tree of jobs they are larger.
          if( me.of->seats[me.index].queued.load( std::memory_order_relaxed ) == 0 ) {
            w.single = send( me, fn, what );
          }
          if( w.single == nullptr ) {
            w.single = enqueue( me, fn, what );
          }
        }
        if( w.single == nullptr ) {
          do_piece( fn, what, 0, 1, 1, me );
        }
        return w;
      }

      inline void wait_for( worker &me, work &w ) {
        if( w.single != nullptr ) {
          wait_single( me, *w.single );
          w.single = nullptr;
        } else if( w.slot != no_slot ) {
          wait_group( me, w );
          w.slot = no_slot;
        }
      }

      inline bool over( worker &me, const work &w ) {
        if( w.single != nullptr ) {
          return w.single->state.load( std::memory_order_acquire ) == box_done;
        }
        return w.slot == no_slot || group_done( *me.of, w );
      }

      // ---- The threads ----

      inline void run_thread( void *data ) {
        worker      &me = *static_cast<worker *>( data );
        pool        &p  = *me.of;
        box         &b  = p.mail[me.index];
        const uint32 i  = me.index;
        if( p.options.level != os::priority_normal ) { // Linux: else as the one that made the pool
          os::set_priority( p.options.level );
        }
        if( p.options.own_cores ) {
          os::stay_on( os::core_cpus( i % os::core_count() ) );
        }
        uint16 last_turn[slot_room] = {};
        uint32 at                   = i; // whose queue it looked at last
        for( ;; ) {
          // The bell first: it rings after `ending` is set, so one who sees no end sees it ring
          // later.
          const uint32 seen = p.bell.load( std::memory_order_seq_cst );
          if( p.ending.load( std::memory_order_seq_cst ) ) {
            return;
          }
          const uint32 used = p.slots_used.load( std::memory_order_relaxed );
          bool         did  = false;
          for( uint32 s = 0; s < used; ++s ) {
            line        &l    = line_of( p, s, i );
            const uint16 last = l.turn.load( std::memory_order_acquire );
            if( last != last_turn[s] ) {
              last_turn[s] = last;
              do_pieces( s, l.look.load( std::memory_order_relaxed ), me );
              did = true;
            }
          }
          if( take_job( b ) ) {
            do_job( b, me );
            did = true;
          }
          if( did ) {
            continue;
          }
          b.idle.store( 1, std::memory_order_relaxed );
          spin s     = { 0, 0 };
          bool more  = true;
          bool found = false;
          while( more && !found ) {
            more  = turn( s, p.options.spin ) || p.awake.load( std::memory_order_relaxed ) != 0;
            found = p.bell.load( std::memory_order_relaxed ) != seen ||
                    b.state.load( std::memory_order_relaxed ) == box_full;
            // Two of the queues each time: to look at all of them would double what a loop costs.
            for( uint32 k = 0; k < 2 && !found; ++k ) {
              at               = at + 1 < p.threads ? at + 1 : 0;
              seat      &other = p.seats[at];
              const bool some  = any_left( other.ends.load( std::memory_order_relaxed ) );
              if( some || other.queued.load( std::memory_order_relaxed ) != 0 ) {
                b.idle.store( 0, std::memory_order_relaxed );
                if( !some || !take_branch( other, 0, me ) ) {
                  do_queued( other, 0, me );
                }
                found = true;
              } else {
                ask( other );
              }
            }
          }
          b.idle.store( 0, std::memory_order_relaxed );
          if( !found ) {
            sleep( p, b, i, seen );
          }
        }
      }

      // Ends the first n of the pool's own threads.
      inline void end_threads( pool &p, uint32 n ) {
        p.ending.store( true, std::memory_order_seq_cst );
        p.bell.fetch_add( 1, std::memory_order_seq_cst );
        wake( p, all_threads, p.threads );
        for( uint32 i = 1; i <= n; ++i ) {
          os::join_thread( p.seats[i].thread );
        }
      }

      // Starts p.threads - 1 of them, or none and returns how many the OS had.
      inline uint32 start_threads( pool &p, worker *workers ) {
        for( uint32 i = 1; i < p.threads; ++i ) {
          p.seats[i].thread = os::thread{ run_thread, workers + i, 0 };
          if( !os::start_thread( p.seats[i].thread ) ) {
            end_threads( p, i - 1 );
            p.ending.store( false, std::memory_order_seq_cst );
            return i - 1;
          }
        }
        return p.threads - 1;
      }

      template <class T> T *zeroed_lines( usize count, mem::arena_ref arena ) {
        static_assert( sizeof( T ) % 64 == 0, "lines of their own" );
        T *all = static_cast<T *>( arena.push_bytes( count * sizeof( T ), 64 ) );
        for( usize i = 0; i < count; ++i ) {
          new( all + i ) T();
        }
        return all;
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx


// How both() shares its second halves. Included by ../pool.h.
//
// Each thread has a stack of them. The lower ones are shared, and threads without work take the
// lowest, which is the largest in a tree. The upper ones only their owner knows of, so to make and
// run one costs a few ns. A thread that finds nothing to take asks, and the owner sees that the
// next time it makes one, and shares half of what it has. After Lace (see ATTRIBUTIONS.md).

namespace styx {
  namespace thr {
    namespace helpers {
      // Shares the lower half of what only this thread knows of.
      inline void share( pool &p, seat &own ) {
        const uint32 more = ( own.height - own.split + 1 ) / 2;
        own.split += more;
        // Those who sleep have asked too, and go on asking.
        const bool some_sleep = p.dozing.load( std::memory_order_relaxed ) != 0;
        own.asked.store( some_sleep ? 1 : 0, std::memory_order_relaxed );
        own.ends.fetch_add( packed( 0, more ), std::memory_order_seq_cst );
        wake( p, all_threads, 1 );
      }

      inline bool take_branch( seat &other, uint32 from, worker &me ) {
        uint64     seen   = other.ends.load( std::memory_order_acquire );
        const ends shared = unpacked( seen );
        if( shared.first >= shared.end ) {
          ask( other );
          return false;
        }
        if( shared.first < from || !other.ends.compare_exchange_strong( seen, seen + 1 ) ) {
          return false;
        }
        branch &b = other.stack[shared.first];
        b.older   = me.of->seats[me.index].queue_taken;
        b.state.store( taker_of( me ), std::memory_order_release );
        if( shared.first + 1 < shared.end ) {
          wake( *me.of, all_threads, 1 ); // there is more, so the woken wake others
        }
        const usize mark = me.scratch.pos();
        b.run( b.frame, me );
        put_back( me, mark );
        if( b.state.exchange( branch_done, std::memory_order_acq_rel ) == branch_wanted ) {
          other.bed.post( 1 );
        }
        return true;
      }

      inline bool help( worker &me, uint32 taker, uint64 older ) {
        seat &other = me.of->seats[( taker - branch_taken ) & 0xff];
        return take_branch( other, ( taker - branch_taken ) >> 8, me ) ||
               do_queued( other, older, me );
      }

      // Puts a branch on the stack. False when that is full.
      inline bool push_branch( worker &me, void ( *run )( void *, worker & ), void *frame ) {
        seat &own = me.of->seats[me.index];
        if( own.height == stack_room ) {
          return false;
        }
        branch &b = own.stack[own.height++];
        b.state.store( branch_waiting, std::memory_order_relaxed );
        b.run   = run;
        b.frame = frame;
        if( own.asked.load( std::memory_order_relaxed ) != 0 ) {
          share( *me.of, own );
        }
        return true;
      }

      // Waits for a branch that another thread has taken.
      inline void wait_branch( worker &me, seat &own, branch &b ) {
        pool  &p     = *me.of;
        spin   s     = { 0, 0 };
        uint32 state = b.state.load( std::memory_order_acquire );
        while( state != branch_done ) {
          if( state >= branch_taken && help( me, state, b.older ) ) {
            s = { 0, 0 };
          } else if( !turn( s, p.options.spin ) && state >= branch_taken ) {
            if( b.state.compare_exchange_strong( state, branch_wanted ) ) {
              while( b.state.load( std::memory_order_acquire ) != branch_done ) {
                own.bed.wait(); // may be for something earlier: look again
              }
            }
          }
          state = b.state.load( std::memory_order_acquire );
        }
      }

      // Takes the last branch off the stack. True when it is for the caller to run, false when
      // another thread has done it.
      inline bool pop_branch( worker &me ) {
        seat        &own = me.of->seats[me.index];
        const uint32 at  = own.height - 1;
        if( at >= own.split ) {
          own.height = at;
          return true;
        }
        uint64 seen = own.ends.load( std::memory_order_acquire );
        while( uint32( seen ) <= at ) {
          // Nobody has it. It and half of the others are private again.
          const uint32 first = uint32( seen ), end = first + ( at - first ) / 2;
          if( own.ends.compare_exchange_weak( seen, packed( first, end ) ) ) {
            own.split  = end;
            own.height = at;
            return true;
          }
        }
        // It keeps its place until it is done, as this thread may make others while it waits.
        wait_branch( me, own, own.stack[at] );
        // All shared ones were taken, so nobody else changes `ends` now.
        own.height = at;
        own.split  = at;
        own.ends.store( packed( at, at ), std::memory_order_release );
        return false;
      }

      // What lies on the caller's stack during a both().
      template <class R, class A> struct both_call {
        R ( *fn )( const A &, worker & );
        const A *b;
        alignas( R ) unsigned char result[sizeof( R )];

        static void run( void *frame, worker &me ) {
          both_call &c = *static_cast<both_call *>( frame );
          new( c.result ) R( c.fn( *c.b, me ) );
        }
      };
      template <class A> struct both_call<void, A> {
        void ( *fn )( const A &, worker & );
        const A *b;

        static void run( void *frame, worker &me ) {
          both_call &c = *static_cast<both_call *>( frame );
          c.fn( *c.b, me );
        }
      };

      // Runs the second half if nobody has, after the first.
      template <class C> void end_both( worker &me, C &c, bool pushed ) {
        if( !pushed || pop_branch( me ) ) {
          const usize mark = me.scratch.pos();
          C::run( &c, me );
          put_back( me, mark );
        }
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx

namespace styx {
  namespace thr {
    inline pool::pool( mem::arena_ref arena, const pool_options &o )
    : outside{ this, 0, arena }, options( o ),
      threads( o.threads != 0 ? o.threads : os::cpu_count() ), before{}, bell( 0 ), slots_used( 0 ),
      awake( 0 ), ending( false ), dozing( 0 ), slots_taken( 0 ) {
      threads = threads < 64 ? threads : 64; // a bit each in `dozing`
      lines = helpers::zeroed_lines<helpers::line>( usize( threads ) * helpers::slot_room, arena );
      slots = helpers::zeroed_lines<helpers::slot>( helpers::slot_room, arena );
      mail  = helpers::zeroed_lines<helpers::box>( threads, arena );
      helpers::box *queues =
        helpers::zeroed_lines<helpers::box>( usize( threads ) * helpers::queue_room, arena );
      helpers::branch *stacks =
        helpers::zeroed_lines<helpers::branch>( usize( threads ) * helpers::stack_room, arena );
      seats     = helpers::zeroed_lines<helpers::seat>( threads, arena );
      scratches = static_cast<mem::growing_arena *>(
        arena.push_bytes( threads * sizeof( mem::growing_arena ), alignof( mem::growing_arena ) )
      );
      worker *workers =
        static_cast<worker *>( arena.push_bytes( threads * sizeof( worker ), alignof( worker ) ) );
      for( uint32 i = 0; i < threads; ++i ) {
        new( scratches + i ) mem::growing_arena( 1 << 16, 1 << 16, options.scratch_room );
        new( workers + i ) worker{ this, i, mem::arena_ref( scratches[i] ) };
        seats[i].queue = queues + usize( i ) * helpers::queue_room;
        seats[i].stack = stacks + usize( i ) * helpers::stack_room;
      }
      outside.scratch   = mem::arena_ref( scratches[0] );
      const uint32 room = threads;
      uint32       own  = helpers::start_threads( *this, workers );
      while( own + 1 < threads ) { // the OS has no more: with as many as it had
        threads = own + 1;
        own     = helpers::start_threads( *this, workers );
      }
      for( uint32 i = threads; i < room; ++i ) {
        scratches[i].~growing_arena();
        seats[i].~seat();
      }
      // Last, as on Linux the new threads would be tied with it.
      if( options.own_cores ) {
        before = os::stay_on( os::core_cpus( 0 ) );
      }
    }

    inline pool::~pool() {
      os::stay_on( before );
      helpers::end_threads( *this, threads - 1 );
      for( uint32 i = 0; i < threads; ++i ) {
        scratches[i].~growing_arena();
        seats[i].~seat();
      }
    }

    template <class D>
    void run_pieces(
      worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads
    ) {
      grain           = helpers::grain_for( count, grain, me.of->threads );
      helpers::work w = helpers::open_group(
        me, fn, helpers::message_of( data ), count, grain, most_threads, true
      );
      helpers::wait_for( me, w );
    }

    inline void keep_awake( pool &p, bool on ) {
      if( !on ) {
        p.awake.fetch_sub( 1, std::memory_order_seq_cst );
        return;
      }
      p.awake.fetch_add( 1, std::memory_order_seq_cst );
      helpers::wake( p, helpers::all_threads, p.threads );
    }

    inline void fetch( const void *p, usize bytes ) {
      const uintptr first = reinterpret_cast<uintptr>( p ) / 64 * 64;
      for( uintptr at = first; at < reinterpret_cast<uintptr>( p ) + bytes; at += 64 ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        __builtin_prefetch( reinterpret_cast<const void *>( at ) );
#elif defined( _M_ARM64 )
        __prefetch( reinterpret_cast<const void *>( at ) );
#elif defined( _MSC_VER )
        _mm_prefetch( reinterpret_cast<const char *>( at ), _MM_HINT_T0 );
#else
#error "styx: no prefetch for this compiler; add it to threads/pool.inl"
#endif
      }
    }
  } // namespace thr
} // namespace styx


namespace styx {
  namespace thr {
    // Jobs with types. A job is a function from an argument struct to a result:
    //
    //   cell_data load_cell( const load_args &a, thr::worker &me );
    //
    //   thr::job<cell_data> j = thr::start( me, load_cell, { "a.bin", 7 }, arena ); // goes on
    //   cell_data          &c = thr::wait( me, j );
    //
    //   thr::jobs<contact>  js = thr::start_all( me, find_contact, arguments, arena );
    //   col::slice<contact> cs = thr::wait( me, js ); // in the arguments' order
    //   col::slice<contact> cs = thr::run_all( me, find_contact, arguments, arena ); // both at
    //   once
    //
    // Whoever waits does what nobody has begun with of what it waits for, and nothing else, so it
    // never ends up in something long. A job may start jobs of its own and wait for them, with the
    // `me` it was given.
    //
    // Results lie in the arena given, with 24 bytes for each start or start_all, and the argument
    // of a single job if it is larger than 16 bytes. The arena must stay as it is until the job was
    // waited for. Arguments given as a slice aren't copied and must stay too. Every job started
    // must be waited for, by the thread that started it. Results and arguments need no destructors.
    //
    // For work that splits itself in two again and again, both() is cheaper than start and wait.
    //
    // Each thread has room for 64 single jobs of its own that no thread was free for when they were
    // started, and the pool for 32 calls of start_all and run_all. Each keeps its place until it
    // was waited for. Beyond that, start and start_all do the work themselves before they return.

    template <class R> struct job {
      helpers::work *w;
      R             *result; // there once the job was waited for
    };
    template <class R> struct jobs {
      helpers::work *w;
      R             *results;
      uint32         count;
    };
    template <> struct job<void> {
      helpers::work *w;
    };
    template <> struct jobs<void> {
      helpers::work *w;
      uint32         count;
    };

    // Asks for the memory that a job with these arguments will read, with fetch(). The pool calls
    // it for the jobs a few places ahead of the one a thread is at (pool_options::jobs_ahead). It
    // pays when many arguments point to memory spread out; arrays in order the CPU fetches ahead by
    // itself.
    template <class A> using fetch_fn = void ( * )( const A & );

    // What both() gives.
    template <class R> struct two {
      R a, b;
    };

    // T, where a call shouldn't guess it, so that { ... } works as an argument.
    template <class T> struct given {
      typedef T type;
    };

    // Starts fn( args, a thread ) and goes on.
    template <class R, class A>
    job<R> start(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &args,
      mem::arena_ref arena
    );

    // Starts a job for each of the arguments and goes on. `grain`: how many of them a thread takes
    // at a time; 0: an eighth of an even share.
    template <class R, class A>
    jobs<R> start_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
    );

    // Waits until it is done, and gives the result.
    template <class R> R            &wait( worker &me, const job<R> &j );
    template <class R> col::slice<R> wait( worker &me, const jobs<R> &js );
    inline void                      wait( worker &me, const job<void> &j );
    inline void                      wait( worker &me, const jobs<void> &js );

    // Waits for jobs of any kinds. Their results are then at job::result and jobs::results.
    template <class... J> void wait_all( worker &me, const J &...js );

    // Whether wait would return at once. Without waiting: for a loop that looks now and then
    // whether something has been loaded.
    template <class J> bool is_done( worker &me, const J &j );

    // Calls fn with a and with b, and returns when both are done. For work that splits itself, such
    // as a sort or a walk down a tree, where fn calls both() again for its halves:
    //
    //   uint64 sum_of( const range &r, thr::worker &me ) {
    //     if( r.to - r.from < 100 ) { ... }
    //     const uint32           m = ( r.from + r.to ) / 2;
    //     const thr::two<uint64> s = thr::both( me, sum_of, { r.from, m }, { m, r.to } );
    //     return s.a + s.b;
    //   }
    //
    // Costs a few ns as long as no other thread is without work: b stays with this thread until one
    // asks, which is noticed at the next both() inside a. So a single long job that calls no both()
    // is better given with start(). Takes nothing from an arena.
    template <class R, class A>
    two<R> both(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    );
    template <class A>
    void both(
      worker &me, void ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    );

    // Starts and waits. Takes only the results' room from the arena.
    template <class R, class A>
    col::slice<R> run_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
    );
    template <class A>
    void run_all(
      worker                                   &me, void ( *fn )( const A &, worker & ),
      typename given<col::slice<const A>>::type args, uint32 grain = 0,
      typename given<fetch_fn<A>>::type ahead = nullptr
    );
  } // namespace thr
} // namespace styx


// What a typed job puts in a message to a thread. Included by ../jobs.h.

namespace styx {
  namespace thr {
    namespace helpers {
      // Jobs over a slice of arguments.
      template <class R, class A> struct many_call {
        R ( *fn )( const A &, worker & );
        fetch_fn<A> ahead; // or nullptr
        const A    *args;
        R          *results; // nullptr for void

        static void piece( void *data, uint32 from, uint32 to, worker &me ) {
          const many_call c  = *static_cast<const many_call *>( data );
          const uint32    by = c.ahead != nullptr ? me.of->options.jobs_ahead : 0;
          for( uint32 i = from; i < to && i - from < by; ++i ) {
            c.ahead( c.args[i] );
          }
          for( uint32 i = from; i < to; ++i ) {
            if( by != 0 && to - i > by ) {
              c.ahead( c.args[i + by] );
            }
            if constexpr( std::is_void<R>::value ) {
              c.fn( c.args[i], me );
            } else {
              new( c.results + i ) R( c.fn( c.args[i], me ) );
            }
          }
        }
      };

      // A single job whose argument goes along.
      template <class R, class A> struct one_call {
        R ( *fn )( const A &, worker & );
        R *result; // nullptr for void
        A  args;

        static void piece( void *data, uint32, uint32, worker &me ) {
          const one_call &c = *static_cast<const one_call *>( data );
          if constexpr( std::is_void<R>::value ) {
            c.fn( c.args, me );
          } else {
            new( c.result ) R( c.fn( c.args, me ) );
          }
        }
      };

      template <class R> R *room_for( usize count, mem::arena_ref arena ) {
        if constexpr( std::is_void<R>::value ) {
          return nullptr;
        } else {
          static_assert( std::is_trivially_destructible<R>::value, "arenas run no destructors" );
          return static_cast<R *>( arena.push_bytes( count * sizeof( R ), alignof( R ) ) );
        }
      }

      template <class R> job<R> job_of( work *w, R *result ) {
        if constexpr( std::is_void<R>::value ) {
          (void)result;
          return job<R>{ w };
        } else {
          return job<R>{ w, result };
        }
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx

namespace styx {
  namespace thr {
    template <class R, class A>
    job<R> start(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &args,
      mem::arena_ref arena
    ) {
      static_assert( std::is_trivially_destructible<A>::value, "arenas run no destructors" );
      typedef helpers::one_call<R, A> with_args;
      helpers::work                  *w      = arena.push_array<helpers::work>( 1 );
      R                              *result = helpers::room_for<R>( 1, arena );
      if constexpr(
        sizeof( with_args ) <= message_room && alignof( with_args ) <= 8 &&
        std::is_trivially_copyable<A>::value
      ) {
        const with_args c = { fn, result, args };
        *w                = helpers::open_single( me, with_args::piece, helpers::message_of( c ) );
      } else {
        typedef helpers::many_call<R, A> call;
        const A   *copy = new( arena.push_bytes( sizeof( A ), alignof( A ) ) ) A( args );
        const call c    = { fn, nullptr, copy, result };
        *w              = helpers::open_single( me, call::piece, helpers::message_of( c ) );
      }
      return helpers::job_of<R>( w, result );
    }

    template <class R, class A>
    jobs<R> start_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain, typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<R, A> call;
      const uint32                     count = uint32( args.count );
      helpers::work                   *w     = arena.push_array<helpers::work>( 1 );
      const call c = { fn, ahead, args.data, helpers::room_for<R>( count, arena ) };
      if( count == 1 ) {
        *w = helpers::open_single( me, call::piece, helpers::message_of( c ) );
      } else {
        grain = helpers::grain_for( count, grain, me.of->threads );
        *w    = helpers::open_group(
          me, call::piece, helpers::message_of( c ), count, grain, ~0u, false
        );
      }
      if constexpr( std::is_void<R>::value ) {
        return jobs<R>{ w, count };
      } else {
        return jobs<R>{ w, c.results, count };
      }
    }

    template <class R> R &wait( worker &me, const job<R> &j ) {
      helpers::wait_for( me, *j.w );
      return *j.result;
    }
    template <class R> col::slice<R> wait( worker &me, const jobs<R> &js ) {
      helpers::wait_for( me, *js.w );
      return col::slice<R>{ js.results, js.count };
    }
    inline void wait( worker &me, const job<void> &j ) { helpers::wait_for( me, *j.w ); }
    inline void wait( worker &me, const jobs<void> &js ) { helpers::wait_for( me, *js.w ); }
    template <class... J> void wait_all( worker &me, const J &...js ) {
      ( helpers::wait_for( me, *js.w ), ... );
    }

    template <class J> bool is_done( worker &me, const J &j ) { return helpers::over( me, *j.w ); }

    template <class R, class A>
    two<R> both(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    ) {
      static_assert( std::is_trivially_destructible<R>::value, "as for the other jobs" );
      typedef helpers::both_call<R, A> call;
      call                             c;
      c.fn               = fn;
      c.b                = &b;
      const bool  pushed = helpers::push_branch( me, call::run, &c );
      const usize mark   = me.scratch.pos();
      const R     first  = fn( a, me );
      helpers::put_back( me, mark );
      helpers::end_both( me, c, pushed );
      return two<R>{ first, *reinterpret_cast<R *>( c.result ) };
    }
    template <class A>
    void both(
      worker &me, void ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    ) {
      typedef helpers::both_call<void, A> call;
      call                                c      = { fn, &b };
      const bool                          pushed = helpers::push_branch( me, call::run, &c );
      const usize                         mark   = me.scratch.pos();
      fn( a, me );
      helpers::put_back( me, mark );
      helpers::end_both( me, c, pushed );
    }

    template <class R, class A>
    col::slice<R> run_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain, typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<R, A> call;
      const uint32                     count = uint32( args.count );
      const call c = { fn, ahead, args.data, helpers::room_for<R>( count, arena ) };
      run_pieces( me, call::piece, c, count, grain );
      return col::slice<R>{ c.results, count };
    }
    template <class A>
    void run_all(
      worker                                   &me, void ( *fn )( const A &, worker & ),
      typename given<col::slice<const A>>::type args, uint32 grain,
      typename given<fetch_fn<A>>::type ahead
    ) {
      typedef helpers::many_call<void, A> call;
      const uint32                        count = uint32( args.count );
      const call                          c     = { fn, ahead, args.data, nullptr };
      run_pieces( me, call::piece, c, count, grain );
    }
  } // namespace thr
} // namespace styx

#endif // STYX_LAYER_THREADS
