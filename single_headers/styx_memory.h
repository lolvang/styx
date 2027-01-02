#pragma once
// styx_memory.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, base, os, memory.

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
