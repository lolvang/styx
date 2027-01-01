#pragma once
// styx_util.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, base, os, util.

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

    inline uint32 cpu_count() {
      styx_win32_size own = 0, all = 0;
      GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
      uint32 n = 0;
      for( ; own != 0; own &= own - 1 ) {
        ++n;
      }
      return n != 0 ? n : 1;
    }

    namespace helpers {
      struct core {
        cpu_set cpus;
        uint32  below; // how many cores come before it; all of them when there is no such core
      };

      inline core find_core( uint32 index ) {
        core            c   = { {}, 0 };
        styx_win32_size own = 0, all = 0;
        GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
        win32_processor_info info[512]; // 64 CPUs at most, and what they share
        unsigned long        bytes = sizeof( info );
        if( !GetLogicalProcessorInformation(
              reinterpret_cast<struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION *>( info ), &bytes
            ) ) {
          bytes = 0;
        }
        const uint32 n = uint32( bytes / sizeof( info[0] ) );
        while( own != 0 ) {
          const styx_win32_size lowest = own & ( ~own + 1 );
          styx_win32_size       shared = lowest;
          for( uint32 i = 0; i < n; ++i ) {
            if( info[i].relation == 0 && ( info[i].cpus & lowest ) != 0 ) {
              shared = info[i].cpus & own;
            }
          }
          if( c.below == index ) {
            c.cpus.bits[0] = shared;
            return c;
          }
          ++c.below;
          own &= ~shared;
        }
        return c;
      }
    } // namespace helpers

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

      inline bool has_cpu( const cpu_set &s, uint32 cpu ) {
        return ( s.bits[cpu / 64] >> ( cpu % 64 ) & 1 ) != 0;
      }

      // The CPUs that share this one's core, with itself; from a list such as "0,16" or "0-1".
      inline cpu_set siblings_of( uint32 cpu ) {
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

      struct core {
        cpu_set cpus;
        uint32  below; // how many cores come before it; all of them when there is no such core
      };

      inline core find_core( uint32 index ) {
        core    c    = { {}, 0 };
        cpu_set left = own_cpus();
        for( uint32 cpu = 0; cpu < 1024; ++cpu ) {
          if( !has_cpu( left, cpu ) ) {
            continue;
          }
          cpu_set shared = siblings_of( cpu );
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

#ifndef STYX_LAYER_UTIL
#define STYX_LAYER_UTIL


namespace styx {
  // Random number generators, made to be fast and good enough for tests, simulations and games;
  // not for cryptography. Two families with the same interface:
  //
  //   xor_shift::Rng32   4 bytes of state, period 2^32 - 1
  //   xor_shift::Rng64   8 bytes,          period 2^64 - 1
  //   split_mix::Rng32   8 bytes,          period 2^64
  //   split_mix::Rng64   8 bytes,          period 2^64
  //
  // The seed picks the start; any seed will do, 0 too, and seeds next to each other (1, 2, 3)
  // give unrelated numbers.
  //
  //   next()                 the next 32 or 64 random bits
  //   frand(), drand()       a number in [0, 1), in steps of 2^-24 (frand) and of 2^-53, or 2^-32
  //                          from an Rng32 (drand)
  //   frand( lower, upper )  the same between lower and upper; rounding may give upper itself
  //
  // Which one: split_mix is as fast or faster wherever the compiler can work on several numbers at
  // once, since its state only counts. xor_shift::Rng32 is the smallest, but never repeats a
  // number within its period, which 32 random bits would do now and then, and the lowest bits of
  // xor_shift's next() are weaker than the others (linear in the state; frand and drand are led by
  // the high ones).

  namespace split_mix {
    // The high half of Rng64's numbers.
    struct Rng32 {
      uint64 state;

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    // splitmix64: the state counts in steps of an odd constant, so it passes every value once, and
    // each number is the count scrambled.
    struct Rng64 {
      uint64 state;

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace split_mix

  namespace xor_shift {
    // The state goes through three shifts, whose period is full (every value but 0), and each
    // number is the state times a constant. The product must not become the state: that splits
    // the period into many shorter ones.
    struct Rng32 {
      uint32 state; // never 0, where it would stay

      explicit Rng32( uint32 seed );
      void   reseed( uint32 seed );
      uint32 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      uint64 state; // never 0

      explicit Rng64( uint64 seed );
      void   reseed( uint64 seed );
      uint64 next();
      fp32   frand();
      fp64   drand();
      fp32   frand( fp32 lower, fp32 upper );
      fp64   drand( fp64 lower, fp64 upper );
    };
  } // namespace xor_shift
} // namespace styx


namespace styx {
  namespace split_mix {
    namespace helpers {
      constexpr uint64 step = 0x9E3779B97F4A7C15; // 2^64 over the golden ratio, odd

      // The high bits of a number as a fraction in [0, 1). They go through signed integers, which
      // convert in one instruction at every CPU level, and are exact, so 1 never comes out.
      inline fp32 unit_fp32( uint32 bits ) { return fp32( int32( bits >> 8 ) ) * 0x1p-24f; }
      inline fp32 unit_fp32( uint64 bits ) { return fp32( int32( bits >> 40 ) ) * 0x1p-24f; }
      inline fp64 unit_fp64( uint32 bits ) { return fp64( int64( bits ) ) * 0x1p-32; }
      inline fp64 unit_fp64( uint64 bits ) { return fp64( int64( bits >> 11 ) ) * 0x1p-53; }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state += helpers::step;
      return uint32( styx::helpers::mix( state ) >> 32 );
    }
    inline uint64 Rng64::next() {
      state += helpers::step;
      return styx::helpers::mix( state );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = seed; }
    inline fp32 Rng32::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = seed; }
    inline fp32 Rng64::frand() { return helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace split_mix

  namespace xor_shift {
    namespace helpers {
      // One step of the state. The period of the shifts is full: test/random_test.h checks it.
      inline uint32 shift_step( uint32 state ) {
        state ^= state << 3;
        state ^= state >> 13;
        state ^= state << 7;
        return state;
      }
      inline uint64 shift_step( uint64 state ) {
        state ^= state >> 12;
        state ^= state << 25;
        state ^= state >> 27;
        return state;
      }

      // The state for a seed: scrambled, so that seeds next to each other start far apart, and
      // not 0.
      inline uint64 seed_state( uint64 seed ) {
        const uint64 s = styx::helpers::mix( seed + split_mix::helpers::step );
        return s != 0 ? s : split_mix::helpers::step;
      }
      inline uint32 seed_state( uint32 seed ) {
        const uint32 s = uint32( seed_state( uint64( seed ) ) >> 32 );
        return s != 0 ? s : uint32( split_mix::helpers::step >> 32 );
      }
    } // namespace helpers

    inline uint32 Rng32::next() {
      state = helpers::shift_step( state );
      return state * uint32( 0x69069 );
    }
    inline uint64 Rng64::next() {
      state = helpers::shift_step( state );
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    inline Rng32::Rng32( uint32 seed ) { reseed( seed ); }
    inline void Rng32::reseed( uint32 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng32::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng32::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    inline Rng64::Rng64( uint64 seed ) { reseed( seed ); }
    inline void Rng64::reseed( uint64 seed ) { state = helpers::seed_state( seed ); }
    inline fp32 Rng64::frand() { return split_mix::helpers::unit_fp32( next() ); }
    inline fp64 Rng64::drand() { return split_mix::helpers::unit_fp64( next() ); }
    inline fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      const fp32 range  = upper - lower;
      const fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    inline fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      const fp64 range  = upper - lower;
      const fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
  } // namespace xor_shift
} // namespace styx


namespace styx {
  namespace timer {
    // Elapsed time in seconds, over the OS's monotonic clock (styx::os::ticks). tick() returns
    // the seconds since construction or since the previous tick().
    struct Timer {
      Timer();
      fp64  tick();
      fp64  s_freq;
      int64 last;
    };
  } // namespace timer
} // namespace styx


namespace styx {
  namespace timer {
    inline Timer::Timer() : s_freq( os::tick_seconds() ), last( os::ticks() ) {}

    inline fp64 Timer::tick() {
      const int64 now     = os::ticks();
      const int64 elapsed = now - last;
      last                = now;
      return elapsed * s_freq;
    }
  } // namespace timer
} // namespace styx

#include <cstdio>

#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#define STYX_CPUINFO_X86 1
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#define STYX_CPUINFO_ARM64 1
#if defined( __APPLE__ )
#include <sys/sysctl.h>
#endif
#endif

#if defined( STYX_CPUINFO_X86 ) && !defined( _XCR_XFEATURE_ENABLED_MASK )
#define _XCR_XFEATURE_ENABLED_MASK 0
#endif

namespace styx {
  namespace helpers {
#if defined( STYX_CPUINFO_X86 )
    // CPUID and XGETBV for runtime feature detection. MSVC has intrinsics for both. clang and gcc
    // use <cpuid.h> and inline asm instead, because their _xgetbv intrinsic only compiles when the
    // target already enables xsave (e.g. -march=native), which a generic x86-64 build does not.
    // The four registers CPUID returns.
    struct cpuid_res {
      int eax, ebx, ecx, edx;
    };

#if defined( _MSC_VER ) && !defined( __clang__ )
    inline cpuid_res cpuid( int leaf ) {
      int r[4]; // the intrinsic itself writes into an array
      __cpuidex( r, leaf, 0 );
      cpuid_res res = { r[0], r[1], r[2], r[3] };
      return res;
    }
    inline unsigned long long xgetbv( unsigned int xcr ) { return _xgetbv( xcr ); }
#else
    inline cpuid_res cpuid( int leaf ) {
      unsigned int a, b, c, d; // __cpuid_count is a macro that assigns to its last 4 arguments
      __cpuid_count( (unsigned int)leaf, 0, a, b, c, d );
      cpuid_res res = { (int)a, (int)b, (int)c, (int)d };
      return res;
    }
    inline unsigned long long xgetbv( unsigned int xcr ) {
      unsigned int lo, hi;
      __asm__ volatile( "xgetbv" : "=a"( lo ), "=d"( hi ) : "c"( xcr ) );
      return ( (unsigned long long)hi << 32 ) | lo;
    }
#endif

    // What the OS saves of the registers when it switches threads, as bits of XCR0: AVX needs those
    // of xmm and ymm, AVX-512 also its masks and both parts of zmm. All must be set.
    constexpr unsigned long long avx_state    = 0x6;
    constexpr unsigned long long avx512_state = 0xe6;

    inline bool saves_state( unsigned long long xcr0, unsigned long long state ) {
      return ( xcr0 & state ) == state;
    }
#elif defined( STYX_CPUINFO_ARM64 ) && defined( __APPLE__ )
    inline int sysctl_int( const char *name ) {
      int    v    = 0;
      size_t size = sizeof( v );
      if( sysctlbyname( name, &v, &size, nullptr, 0 ) != 0 ) {
        return 0;
      }
      return v;
    }
#endif
  } // namespace helpers

  // What the CPU has, asked for when it is constructed. Each flag is false where it doesn't apply.
  struct cpuinfo {
    //  Misc. (x86-64)
    bool MMX         = false;
    bool x64         = false;
    bool ABM         = false; // Advanced Bit Manipulation
    bool RDRAND      = false;
    bool BMI1        = false;
    bool BMI2        = false;
    bool ADX         = false;
    bool PREFETCHWT1 = false;


    //  SIMD: 128-bit (x86-64)
    bool SSE   = false;
    bool SSE2  = false;
    bool SSE3  = false;
    bool SSSE3 = false;
    bool SSE41 = false;
    bool SSE42 = false;
    bool SSE4a = false;
    bool AES   = false;
    bool SHA   = false;


    //  SIMD: 256-bit (x86-64)
    bool AVX  = false;
    bool XOP  = false;
    bool FMA3 = false;
    bool FMA4 = false;
    bool AVX2 = false;


    //  SIMD: 512-bit (x86-64)
    bool AVX512F    = false; //  AVX512 Foundation
    bool AVX512CD   = false; //  AVX512 Conflict Detection
    bool AVX512PF   = false; //  AVX512 Prefetch
    bool AVX512ER   = false; //  AVX512 Exponential + Reciprocal
    bool AVX512VL   = false; //  AVX512 Vector Length Extensions
    bool AVX512BW   = false; //  AVX512 Byte + Word
    bool AVX512DQ   = false; //  AVX512 Doubleword + Quadword
    bool AVX512IFMA = false; //  AVX512 Integer 52-bit Fused Multiply-Add
    bool AVX512VBMI = false; //  AVX512 Vector Byte Manipulation Instructions


    //  ARM64 (Apple Silicon / AArch64)
    bool ARM64       = false;
    bool NEON        = false;
    bool ARM_FMA     = false;
    bool ARM_FP16    = false;
    bool ARM_DOTPROD = false;
    bool ARM_I8MM    = false;
    bool ARM_BF16    = false;
    bool ARM_SME     = false;
    bool ARM_SME2    = false;
    bool ARM_SME_F64 = false;
    int  ARM_SME_SVL = 0; // Streaming SVE vector length in bytes (0 if no SME)


    cpuinfo() {
#if defined( STYX_CPUINFO_X86 )
      helpers::cpuid_res info                = helpers::cpuid( 0 );
      int                nIds                = info.eax;
      bool               osUsesXSAVE_XRSTORE = false;

      info            = helpers::cpuid( 0x80000000 );
      unsigned nExIds = info.eax;

      //  Detect Features
      if( nIds >= 0x00000001 ) {
        info = helpers::cpuid( 0x00000001 );
        MMX  = ( info.edx & ( (int)1 << 23 ) ) != 0;
        SSE  = ( info.edx & ( (int)1 << 25 ) ) != 0;
        SSE2 = ( info.edx & ( (int)1 << 26 ) ) != 0;
        SSE3 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

        SSSE3 = ( info.ecx & ( (int)1 << 9 ) ) != 0;
        SSE41 = ( info.ecx & ( (int)1 << 19 ) ) != 0;
        SSE42 = ( info.ecx & ( (int)1 << 20 ) ) != 0;
        AES   = ( info.ecx & ( (int)1 << 25 ) ) != 0;

        AVX  = ( info.ecx & ( (int)1 << 28 ) ) != 0;
        FMA3 = ( info.ecx & ( (int)1 << 12 ) ) != 0;

        RDRAND = ( info.ecx & ( (int)1 << 30 ) ) != 0;

        osUsesXSAVE_XRSTORE = ( info.ecx & ( (int)1 << 27 ) ) != 0;
      }
      if( nIds >= 0x00000007 ) {
        info = helpers::cpuid( 0x00000007 );
        AVX2 = ( info.ebx & ( (int)1 << 5 ) ) != 0;

        BMI1        = ( info.ebx & ( (int)1 << 3 ) ) != 0;
        BMI2        = ( info.ebx & ( (int)1 << 8 ) ) != 0;
        ADX         = ( info.ebx & ( (int)1 << 19 ) ) != 0;
        SHA         = ( info.ebx & ( (int)1 << 29 ) ) != 0;
        PREFETCHWT1 = ( info.ecx & ( (int)1 << 0 ) ) != 0;

        AVX512F    = ( info.ebx & ( (int)1 << 16 ) ) != 0;
        AVX512CD   = ( info.ebx & ( (int)1 << 28 ) ) != 0;
        AVX512PF   = ( info.ebx & ( (int)1 << 26 ) ) != 0;
        AVX512ER   = ( info.ebx & ( (int)1 << 27 ) ) != 0;
        AVX512VL   = ( info.ebx & ( (int)1 << 31 ) ) != 0;
        AVX512BW   = ( info.ebx & ( (int)1 << 30 ) ) != 0;
        AVX512DQ   = ( info.ebx & ( (int)1 << 17 ) ) != 0;
        AVX512IFMA = ( info.ebx & ( (int)1 << 21 ) ) != 0;
        AVX512VBMI = ( info.ecx & ( (int)1 << 1 ) ) != 0;
      }
      if( nExIds >= 0x80000001 ) {
        info  = helpers::cpuid( 0x80000001 );
        x64   = ( info.edx & ( (int)1 << 29 ) ) != 0;
        ABM   = ( info.ecx & ( (int)1 << 5 ) ) != 0;
        SSE4a = ( info.ecx & ( (int)1 << 6 ) ) != 0;
        FMA4  = ( info.ecx & ( (int)1 << 16 ) ) != 0;
        XOP   = ( info.ecx & ( (int)1 << 11 ) ) != 0;
      }
      bool avx_256_sup = false;
      bool avx_512_sup = false;

      // Checking for AVX requires 3 things:
      // 1) CPUID indicates that the OS uses XSAVE and XRSTORE
      //     instructions (allowing saving YMM registers on context
      //     switch)
      // 2) CPUID indicates support for AVX
      // 3) XGETBV indicates the AVX registers will be saved and
      //     restored on context switch
      //
      // Note that XGETBV is only available on 686 or later CPUs, so
      // the instruction needs to be conditionally run.
      if( osUsesXSAVE_XRSTORE ) {
        // Check if the OS will save the YMM registers
        unsigned long long xcrFeatureMask = helpers::xgetbv( _XCR_XFEATURE_ENABLED_MASK );
        avx_256_sup = helpers::saves_state( xcrFeatureMask, helpers::avx_state );
        avx_512_sup = helpers::saves_state( xcrFeatureMask, helpers::avx512_state );
      }
      AVX  = AVX && avx_256_sup;
      AVX2 = AVX2 && avx_256_sup;
      FMA3 = FMA3 && avx_256_sup; // these work on ymm registers too
      FMA4 = FMA4 && avx_256_sup;
      XOP  = XOP && avx_256_sup;

      AVX512F    = AVX512F && avx_512_sup;
      AVX512CD   = AVX512CD && avx_512_sup;
      AVX512PF   = AVX512PF && avx_512_sup;
      AVX512ER   = AVX512ER && avx_512_sup;
      AVX512VL   = AVX512VL && avx_512_sup;
      AVX512BW   = AVX512BW && avx_512_sup;
      AVX512DQ   = AVX512DQ && avx_512_sup;
      AVX512IFMA = AVX512IFMA && avx_512_sup;
      AVX512VBMI = AVX512VBMI && avx_512_sup;
#elif defined( STYX_CPUINFO_ARM64 )
      ARM64   = true;
      NEON    = true; // Mandatory in AArch64
      ARM_FMA = true; // Mandatory in AArch64
#if defined( __APPLE__ )
      NEON        = helpers::sysctl_int( "hw.optional.arm.AdvSIMD" ) != 0 ||
                    helpers::sysctl_int( "hw.optional.neon" ) != 0;
      ARM_FP16    = helpers::sysctl_int( "hw.optional.arm.FEAT_FP16" ) != 0;
      ARM_DOTPROD = helpers::sysctl_int( "hw.optional.arm.FEAT_DotProd" ) != 0;
      ARM_I8MM    = helpers::sysctl_int( "hw.optional.arm.FEAT_I8MM" ) != 0;
      ARM_BF16    = helpers::sysctl_int( "hw.optional.arm.FEAT_BF16" ) != 0;
      ARM_SME     = helpers::sysctl_int( "hw.optional.arm.FEAT_SME" ) != 0;
      ARM_SME2    = helpers::sysctl_int( "hw.optional.arm.FEAT_SME2" ) != 0;
      ARM_SME_F64 = helpers::sysctl_int( "hw.optional.arm.FEAT_SME_F64F64" ) != 0;
      ARM_SME_SVL = ARM_SME ? helpers::sysctl_int( "hw.optional.arm.sme_max_svl_b" ) : 0;
#endif
#endif
    }

    void print_support() const {
#if defined( STYX_CPUINFO_ARM64 )
      printf( "ARM64        = %s\n", ARM64 ? "true" : "false" );
      printf( "NEON         = %s\n", NEON ? "true" : "false" );
      printf( "ARM_FMA      = %s\n", ARM_FMA ? "true" : "false" );
      printf( "ARM_FP16     = %s\n", ARM_FP16 ? "true" : "false" );
      printf( "ARM_DOTPROD  = %s\n", ARM_DOTPROD ? "true" : "false" );
      printf( "ARM_I8MM     = %s\n", ARM_I8MM ? "true" : "false" );
      printf( "ARM_BF16     = %s\n", ARM_BF16 ? "true" : "false" );
      printf( "ARM_SME      = %s\n", ARM_SME ? "true" : "false" );
      printf( "ARM_SME2     = %s\n", ARM_SME2 ? "true" : "false" );
      printf( "ARM_SME_F64  = %s\n", ARM_SME_F64 ? "true" : "false" );
      printf( "ARM_SME_SVL  = %d bytes\n", ARM_SME_SVL );
#else
      printf( "MMX          = %s\n", MMX ? "true" : "false" );
      printf( "x64          = %s\n", x64 ? "true" : "false" );
      printf( "ABM          = %s\n", ABM ? "true" : "false" );
      printf( "RDRAND       = %s\n", RDRAND ? "true" : "false" );
      printf( "BMI1         = %s\n", BMI1 ? "true" : "false" );
      printf( "BMI2         = %s\n", BMI2 ? "true" : "false" );
      printf( "ADX          = %s\n", ADX ? "true" : "false" );
      printf( "PREFETCHWT1  = %s\n", PREFETCHWT1 ? "true" : "false" );

      printf( "\nSIMD: 128-bit operations:\n" );
      printf( "SSE          = %s\n", SSE ? "true" : "false" );
      printf( "SSE2         = %s\n", SSE2 ? "true" : "false" );
      printf( "SSE3         = %s\n", SSE3 ? "true" : "false" );
      printf( "SSSE3        = %s\n", SSSE3 ? "true" : "false" );
      printf( "SSE41        = %s\n", SSE41 ? "true" : "false" );
      printf( "SSE42        = %s\n", SSE42 ? "true" : "false" );
      printf( "SSE4a        = %s\n", SSE4a ? "true" : "false" );
      printf( "AES          = %s\n", AES ? "true" : "false" );
      printf( "SHA          = %s\n", SHA ? "true" : "false" );

      printf( "\nSIMD: 256-bit operations:\n" );
      printf( "AVX          = %s\n", AVX ? "true" : "false" );
      printf( "XOP          = %s\n", XOP ? "true" : "false" );
      printf( "FMA3         = %s\n", FMA3 ? "true" : "false" );
      printf( "FMA4         = %s\n", FMA4 ? "true" : "false" );
      printf( "AVX2         = %s\n", AVX2 ? "true" : "false" );

      printf( "\nSIMD: 512-bit operations:\n" );
      printf( "AVX512F      = %s\n", AVX512F ? "true" : "false" );
      printf( "AVX512CD     = %s\n", AVX512CD ? "true" : "false" );
      printf( "AVX512PF     = %s\n", AVX512PF ? "true" : "false" );
      printf( "AVX512ER     = %s\n", AVX512ER ? "true" : "false" );
      printf( "AVX512VL     = %s\n", AVX512VL ? "true" : "false" );
      printf( "AVX512BW     = %s\n", AVX512BW ? "true" : "false" );
      printf( "AVX512DQ     = %s\n", AVX512DQ ? "true" : "false" );
      printf( "AVX512IFMA   = %s\n", AVX512IFMA ? "true" : "false" );
      printf( "AVX512VBMI   = %s\n", AVX512VBMI ? "true" : "false" );
#endif
    }
  };
} // namespace styx

#undef STYX_CPUINFO_X86
#undef STYX_CPUINFO_ARM64

#include <utility>

namespace styx {
  namespace util {
    template <class T> void swap( T &a, T &b ) {
      T tmp( std::move( a ) );
      a = std::move( b );
      b = std::move( tmp );
    }
  } // namespace util
} // namespace styx

#endif // STYX_LAYER_UTIL
