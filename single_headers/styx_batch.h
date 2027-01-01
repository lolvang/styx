#pragma once
// styx_batch.h: generated from src/ by tools/single_header.py; edit src/, not this file.
// Any mix of styx's single headers can be included together.
// Layers: types, base, vecmath, batch.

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

#ifndef STYX_LAYER_VECMATH
#define STYX_LAYER_VECMATH
#include <cmath>
#include <cstdint>
#if defined( __x86_64__ ) || defined( _M_X64 ) || defined( __i386__ ) || defined( _M_IX86 )
#include <immintrin.h>
#elif defined( __aarch64__ ) || defined( _M_ARM64 )
#include <arm_neon.h>
#endif


#if defined( VECMATH_ALIGN_CHECK )
#ifndef VECMATH_ALIGN_FAIL
#define VECMATH_ALIGN_FAIL( msg ) ::styx::helpers::align_fail( msg )
#endif
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

// The alignment check's code (namespace styx::helpers, not part of the API), included by
// vecmath.h only with VECMATH_ALIGN_CHECK; vecmath.h documents the check and defines its macros.

namespace styx {
  namespace helpers {
    // The default VECMATH_ALIGN_FAIL: the message to stderr, then abort(). MSVC's debug runtime
    // would turn abort() into a "Debug Error" dialog, so that and its crash report are switched
    // off first; the program ends with exit code 3 as on a plain abort().
    [[noreturn]] inline void align_fail( const char *msg ) {
      std::fputs( msg, stderr );
      std::fputc( '\n', stderr );
      std::fflush( stderr );
#if defined( _MSC_VER )
      _set_abort_behavior( 0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT );
#endif
      std::abort();
    }

    inline void check_align( const void *p, usize align, const char *type ) {
      if( reinterpret_cast<uintptr>( p ) % align != 0 ) {
        char msg[192];
        std::snprintf(
          msg, sizeof msg, "styx: %s at %p is not %u-byte aligned (%s needs alignas(%u) storage)",
          type, p, (unsigned)align, type, (unsigned)align
        );
        VECMATH_ALIGN_FAIL( msg );
      }
    }
  } // namespace helpers
} // namespace styx
#endif

// No implicit fusion inside vecmath: only fmadd, fmsub, fnmadd and the FMA intrinsics fuse, so a
// level's results don't depend on what the compiler contracts. clang contracts a * b + c within a
// statement by default; on targets with FMA that is turned off here and restored at the end of
// this file, so user code is unaffected. On targets without FMA there is nothing to contract, and
// the pragma would only change clang's vectorising (slower). MSVC never contracts at -fp:precise.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define VECMATH_CONTRACT_OFF
#endif

// Unrolls the next loop completely: the level code's loops over a matrix's rows run a fixed 2 to 4
// times. gcc -O2 keeps such a loop (it unrolls whole loops only at -O3), and then keeps the result
// in memory: the double mat3 a + b at v1 took 5.4 ns back to back against 0.56 unrolled, and the
// chains double skinning, 4 bones at v1 16.0 ns against 7.1. clang and MSVC unroll them anyway
// (clang's own pragma changed none of their code). Any other compiler stops here.
#if defined( __clang__ )
#define VECMATH_UNROLL
#elif defined( __GNUC__ )
#define VECMATH_UNROLL _Pragma( "GCC unroll 4" )
#elif defined( _MSC_VER )
#define VECMATH_UNROLL
#else
#error "vecmath: no loop unrolling for this compiler; add it to VECMATH_UNROLL in vecmath.h"
#endif

namespace styx {
  namespace helpers {
    // Internal: a public one would hide, or be hidden by, a program's own.
    constexpr fp64 pi = 3.14159265358979323846;
  } // namespace helpers
} // namespace styx

// define FEPS and DEPS as 4*machine_epsilon for binary32 and binary64
#define FEPS ( fp32( 4 * 1.19e-07 ) )
#define DEPS ( fp64( 4 * 2.22e-16 ) )

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef abs_def
#define abs_def( a ) ( ( ( a ) > 0 ) ? ( a ) : ( -( a ) ) )
#endif



// Speed options. Each is on when defined empty or non-zero and off when defined as 0, so
// -DVECMATH_FAST_TRIG=0 keeps quality trigonometry even with VECMATH_FAST_SIMD. The code tests the
// _ON forms. ( 0 - X - 1 ) is 1 for an empty X and -1 for X = 0.
//   VECMATH_FAST_SIMD: each operation may use its fastest SIMD algorithm, as long as it is as
//     stable and about as precise, even when that changes the order of the computation. Results
//     then differ between levels and from the scalar code in the last bits. Without it the SIMD
//     code follows the scalar formulas bit for bit. README.md here lists the operations it changes.
//     It turns on VECMATH_FAST_TRIG unless that is defined as 0.
//   VECMATH_FAST_TRIG: see sincos.inl.
#if defined( VECMATH_FAST_SIMD )
#if ( 0 - VECMATH_FAST_SIMD - 1 ) != -1
#define VECMATH_FAST_SIMD_ON
#endif
#endif
#if defined( VECMATH_FAST_TRIG )
#if ( 0 - VECMATH_FAST_TRIG - 1 ) != -1
#define VECMATH_FAST_TRIG_ON
#endif
#elif defined( VECMATH_FAST_SIMD_ON )
#define VECMATH_FAST_TRIG_ON
#endif

namespace styx {
  // Read one lane of a SIMD register, at the levels that have it (__m128 from v1, __m256d from
  // avx). MSVC exposes lanes as union members, clang and gcc as vector subscripts.
#if defined( VECMATH_HAS_SSE2 )
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp32 lane( const __m128 &v, int i ) { return v.m128_f32[i]; }
#else
  inline fp32 lane( const __m128 &v, int i ) { return v[i]; }
#endif
#endif
#if defined( VECMATH_HAS_AVX )
#if defined( _MSC_VER ) && !defined( __clang__ )
  inline fp64 lane( const __m256d &v, int i ) { return v.m256d_f64[i]; }
#else
  inline fp64 lane( const __m256d &v, int i ) { return v[i]; }
#endif
#endif
#if defined( VECMATH_HAS_NEON )
  inline fp32 lane( const float32x4_t &v, int i ) { return v[i]; }
  inline fp64 lane( const float64x2_t &v, int i ) { return v[i]; }
#endif

  inline fp32 reps( fp32 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return e > 0 ? std::ldexp( FEPS, e ) : FEPS;
  }

  inline fp64 reps( fp64 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return e > 0 ? std::ldexp( DEPS, e ) : DEPS;
  }

  // By the larger of the two, so that the order doesn't matter.
  inline bool close( fp32 a, fp32 b ) {
    return abs_def( a - b ) < reps( abs_def( a ) > abs_def( b ) ? a : b );
  }

  inline bool close( fp64 a, fp64 b ) {
    return abs_def( a - b ) < reps( abs_def( a ) > abs_def( b ) ? a : b );
  }


  inline fp32  sgn( fp32 val ) { return std::copysign( 1.f, val ); }
  inline fp64  sgn( fp64 val ) { return std::copysign( 1.0, val ); }
  inline int64 sgn( int64 val ) { return int64( ( 0LL <= val ) - ( val < 0LL ) ); }
  inline int32 sgn( int32 val ) { return int32( ( 0 <= val ) - ( val < 0 ) ); }

  /*
  inline bool leq(const scalar a, const scalar b)     { return close(a, b)   || a<b;  }
  inline bool geq(const scalar a, const scalar b)     { return close(a, b)   || a>b;  }
  inline bool less(const scalar a, const scalar b)    { return !(close(a, b) || a>b); }
  inline bool greater(const scalar a, const scalar b) { return !(close(a, b) || a<b); }
  inline bool close(const vec3 &a, const vec3 &b) {
    return close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z);
  }
  inline bool operator < (const vec3 &a, const vec3 &b) {
    return a.x<b.x && a.y < b.y && a.z < b.z;
  }
  inline bool operator > (const vec3 &a, const vec3 &b) {
    return a.x > b.x && a.y > b.y && a.z > b.z;
  }
  inline bool operator <= (const vec3 &a, const vec3 &b) {
    return a.x <= b.x && a.y <= b.y && a.z <= b.z;
  }
  inline bool operator >= (const vec3 &a, const vec3 &b) {
    return a.x >= b.x && a.y >= b.y && a.z >= b.z;
  }
  */

  struct vec2;
  struct vec2f;
  struct vec3;
  struct vec3f;
  struct vec4;
  struct vec4f;
  struct quat;
  struct quatf;
  struct mat2;
  struct mat2f;
  struct mat3;
  struct mat3f;
  struct mat4;
  struct mat4f;
  // With VECMATH_ALIGN_CHECK defined before including styx (in any build), styx checks that its
  // objects sit at their type's alignment (16, 32 or 64 bytes): a misaligned one (from a cast into
  // a byte buffer, a packed struct or an allocator that ignores alignas) makes the SIMD code fault
  // with an access violation that names no cause. Checked in every default constructor and copy
  // assignment, and where mat4's zmm code loads and stores. Off by default, also in debug builds:
  // it runs on every vector operation, and debug builds of real-time code must stay fast enough to
  // run. On a misaligned object it calls VECMATH_ALIGN_FAIL( message ), by default
  // helpers::align_fail() (helpers/align_check.inl): the message to stderr, then abort() (without
  // MSVC's debug dialog). Define it before including styx to report it another way, e.g. to a log
  // or a breakpoint.
#if defined( VECMATH_ALIGN_CHECK )
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ::styx::helpers::check_align( ptr, alignof( T ), #T )
#else
#define VECMATH_CHECK_ALIGN_OF( ptr, T ) ( (void)0 )
#endif
#define VECMATH_CHECK_ALIGN( T ) VECMATH_CHECK_ALIGN_OF( this, T )

  namespace helpers {
    // p, which the caller knows is N-byte aligned, with that alignment told to clang and gcc. The
    // avx code loads and stores whole matrices with the unaligned intrinsics on such a pointer:
    // clang then keeps its 32-byte accesses whole even under tunings that split unaligned ones
    // (sandybridge, x86-64-v2 + AVX), and MSVC, which unrolls loops around the aligned intrinsics
    // less (mat4f a + b at v4: 0.20 against 0.34 ns), sees plain unaligned ones.
    template <unsigned N, typename T> inline T *assume_aligned( T *p ) {
#if defined( __clang__ ) || defined( __GNUC__ )
      return static_cast<T *>( __builtin_assume_aligned( p, N ) );
#else
      return p;
#endif
    }
  } // namespace helpers

  // The storage types hold only the registers their level may use: a level never sees a register
  // type it doesn't support, in its code or in its types.
  //
  // Storage of the float types, and the type to128() returns. The SSE register .s exists from v1
  // up, with an explicit conversion for code that takes an __m128 ( ext_fn( __m128( v ) ) ). The
  // scalar build has only the elements: with an __m128 member, clang on x86-64 Linux returns these
  // types as { double, double }, and scalar results built element by element then pass through the
  // stack when copied whole (two 4-byte stores read back as one 8-byte load, which can't forward).
  struct vec_union_f {
    union alignas( 16 ) {
#if defined( VECMATH_HAS_SSE2 )
      __m128 s;
#elif defined( VECMATH_HAS_NEON )
      float32x4_t s;
#endif
      fp32 a[4];
      struct {
        fp32 x, y, z, w;
      };
      struct {
        fp32 i, j, k, r;
      };
    };
#if defined( VECMATH_HAS_SSE2 )
    explicit operator __m128() const { return s; }
#elif defined( VECMATH_HAS_NEON )
    explicit operator float32x4_t() const { return s; }
#endif
  };
  // Storage of the double types, and the type the conversion API passes (to256d(), constructors
  // and assignments from it, matN rows), so e.g. vec4( v3 ) and v3 = v4 just work. The SSE halves
  // .h exist from v1 up, the AVX register .s (and the explicit conversion to __m256d) from avx up:
  // MSVC moves a bare __m256d with AVX instructions even when not building for AVX, so below avx
  // no code may hold or convert to one. .a and .h compile to SSE (or scalar) code on every
  // compiler and merge into single AVX instructions where AVX is enabled.
  struct vec_union {
    union alignas( 32 ) {
#if defined( VECMATH_HAS_AVX )
      __m256d s;
#endif
      fp64 a[4];
#if defined( VECMATH_HAS_SSE2 )
      __m128d h[2]; // SSE halves: lanes 0-1 and 2-3
#elif defined( VECMATH_HAS_NEON )
      float64x2_t h[2]; // NEON halves: lanes 0-1 and 2-3
#endif
      struct {
        fp64 x, y, z, w;
      };
      struct {
        fp64 i, j, k, r;
      };
    };
#if defined( VECMATH_HAS_AVX )
    explicit operator __m256d() const { return s; }
#endif
  };

  inline fp64 clamp( fp64 a, fp64 lo, fp64 hi ) {
    fp64 t = max_define( lo, a );
    return min_define( t, hi );
  }
  inline fp32 clampf( fp32 a, fp32 lo, fp32 hi ) {
    fp32 t = max_define( lo, a );
    return min_define( t, hi );
  }

} // namespace styx

// Internal helpers used by more than one instruction-set folder (namespace styx::helpers).

// Multiply-adds on four floats, fused where the level has FMA (namespace styx::helpers, not
// part of the API): used by the sse and the avx code.

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // a * b + c and a * b - c on four floats: fused with FMA (one rounding), else a product and a
    // sum (two), as fmadd and fmsub.
    inline __m128 mul_add_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ps( a, b, c );
#else
      return _mm_add_ps( _mm_mul_ps( a, b ), c );
#endif
    }

    inline __m128 mul_sub_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ps( a, b, c );
#else
      return _mm_sub_ps( _mm_mul_ps( a, b ), c );
#endif
    }

  } // namespace helpers
} // namespace styx
#endif

// Conversions between the storage types (namespace styx::helpers, not part of the API): used by
// conversions.inl and the code of every level. Each uses only the registers of its level: the AVX
// register from avx, the SSE registers from v1, the elements in the scalar build.

namespace styx {
  namespace helpers {
    // float_below takes this much of a float's size, and this, off it: one or two floats,
    // or more of them below about 1e-30.
    constexpr fp32 float_step_ratio = 1.2e-7f, float_step_least = 1e-37f;


    inline vec_union make_vec_union( fp64 a, fp64 b, fp64 c, fp64 d ) {
      vec_union r;
      r.a[0] = a;
      r.a[1] = b;
      r.a[2] = c;
      r.a[3] = d;
      return r;
    }

    inline vec_union_f make_vec_union_f( fp32 a, fp32 b, fp32 c, fp32 d ) {
      vec_union_f r;
      r.a[0] = a;
      r.a[1] = b;
      r.a[2] = c;
      r.a[3] = d;
      return r;
    }

#if defined( VECMATH_HAS_SSE2 )
    inline vec_union_f make_vec_union_f( const __m128 &v ) {
      vec_union_f r;
      r.s = v;
      return r;
    }
#elif defined( VECMATH_HAS_NEON )
    inline vec_union_f make_vec_union_f( const float32x4_t &v ) {
      vec_union_f r;
      r.s = v;
      return r;
    }
#endif

    // 4 floats -> 4 doubles, 4 doubles -> 4 floats: from and to an SSE/NEON register, and
    // between the storage types at every level.
#if defined( VECMATH_HAS_SSE2 )
    inline vec_union cvt_vec_union( const __m128 &v ) {
      vec_union r;
#if defined( VECMATH_HAS_AVX )
      r.s = _mm256_cvtps_pd( v );
#else
      r.h[0] = _mm_cvtps_pd( v );
      r.h[1] = _mm_cvtps_pd( _mm_movehl_ps( v, v ) );
#endif
      return r;
    }
    inline __m128 cvt_m128( const vec_union &v ) {
#if defined( VECMATH_HAS_AVX )
      return _mm256_cvtpd_ps( v.s );
#else
      return _mm_movelh_ps( _mm_cvtpd_ps( v.h[0] ), _mm_cvtpd_ps( v.h[1] ) );
#endif
    }
    inline vec_union   cvt_vec_union( const vec_union_f &v ) { return cvt_vec_union( v.s ); }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( cvt_m128( v ) );
    }
#elif defined( VECMATH_HAS_NEON )
    inline vec_union cvt_vec_union( const float32x4_t &v ) {
      vec_union r;
      r.h[0] = vcvt_f64_f32( vget_low_f32( v ) );
      r.h[1] = vcvt_high_f64_f32( v );
      return r;
    }
    inline float32x4_t cvt_f32x4( const vec_union &v ) {
      return vcvt_high_f32_f64( vcvt_f32_f64( v.h[0] ), v.h[1] );
    }
    inline vec_union   cvt_vec_union( const vec_union_f &v ) { return cvt_vec_union( v.s ); }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( cvt_f32x4( v ) );
    }
#else
    inline vec_union cvt_vec_union( const vec_union_f &v ) {
      return make_vec_union( v.a[0], v.a[1], v.a[2], v.a[3] );
    }
    inline vec_union_f cvt_vec_union_f( const vec_union &v ) {
      return make_vec_union_f( (fp32)v.a[0], (fp32)v.a[1], (fp32)v.a[2], (fp32)v.a[3] );
    }
#endif

  } // namespace helpers
} // namespace styx

// fmadd, fmsub and fnmadd on scalars (namespace styx::helpers, not part of the API), used by the
// scalar code of every folder.

namespace styx {
  namespace helpers {

    // a * b + c, a * b - c and c - a * b, fused (one rounding) with VECMATH_HAS_FMA, else a
    // multiply and an add. The scalar code writes every multiply-add it fuses with these. Without
    // FMA the product is its own statement, so clang doesn't fuse it either when the CPU has FMA
    // but the level doesn't (e.g. v2 built for a v3 CPU).
#if defined( VECMATH_HAS_FMA )
    // The compiler's own fused multiply-add, one instruction with FMA enabled: __builtin_fma in
    // clang and gcc (clang-cl too), the CRT's fma in MSVC, which MSVC compiles inline with
    // /arch:AVX2 and up (it calls the CRT only with /fp:strict). Not _mm_fmadd_sd and friends:
    // those need SSE registers, which the scalar build doesn't have, and MSVC keeps the move that
    // clears the upper lanes after each one (one more cycle per step of a Horner chain: MSVC's
    // scalar sin_cos took 5.4 ns per call, against 3.8 with this). Any other compiler stops here,
    // so the build says what to add instead of quietly losing the fused rounding. The negations
    // are exact, and the compilers fold them into vfmsub and vfnmadd.
#if defined( __clang__ ) || defined( __GNUC__ )
#define VECMATH_FMA64( a, b, c ) __builtin_fma( a, b, c )
#define VECMATH_FMA32( a, b, c ) __builtin_fmaf( a, b, c )
#elif defined( _MSC_VER )
#define VECMATH_FMA64( a, b, c ) ::fma( a, b, c )
#define VECMATH_FMA32( a, b, c ) ::fmaf( a, b, c )
#else
#error "vecmath: no fused multiply-add for this compiler; add its builtin in helpers/fma.inl"
#endif
    inline fp32 fmadd( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( a, b, c ); }
    inline fp32 fmsub( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( a, b, -c ); }
    inline fp32 fnmadd( fp32 a, fp32 b, fp32 c ) { return VECMATH_FMA32( -a, b, c ); }
    inline fp64 fmadd( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( a, b, c ); }
    inline fp64 fmsub( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( a, b, -c ); }
    inline fp64 fnmadd( fp64 a, fp64 b, fp64 c ) { return VECMATH_FMA64( -a, b, c ); }
#undef VECMATH_FMA64
#undef VECMATH_FMA32
#else
    inline fp32 fmadd( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return p + c;
    }
    inline fp32 fmsub( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return p - c;
    }
    inline fp32 fnmadd( fp32 a, fp32 b, fp32 c ) {
      fp32 p = a * b;
      return c - p;
    }
    inline fp64 fmadd( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return p + c;
    }
    inline fp64 fmsub( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return p - c;
    }
    inline fp64 fnmadd( fp64 a, fp64 b, fp64 c ) {
      fp64 p = a * b;
      return c - p;
    }
#endif

  } // namespace helpers
} // namespace styx

// Lane masks and constants of the 128-bit registers (namespace styx::helpers, not part of the
// API), used by the sse and the avx code. _ps: four floats [ x y z w ]; _pd: two doubles (the
// halves the sse code keeps the double types in).

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // All bits set in the named lanes, zero elsewhere.
    inline __m128 mask_xy_ps() { return _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) ); }
    inline __m128 mask_xyz_ps() { return _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) ); }

    // x with the other lanes cleared to +0: after an operation that turns zero lanes into -0 or NaN
    // (0 s for negative or infinite s, 0 / s, 0 / 0).
    inline __m128 keep_xy_ps( const __m128 &x ) { return _mm_and_ps( x, mask_xy_ps() ); }
    inline __m128 keep_xyz_ps( const __m128 &x ) { return _mm_and_ps( x, mask_xyz_ps() ); }

    // -0 in the named lanes (sign flips with xor), +0 elsewhere.
    inline __m128 signs_xy_ps() { return _mm_setr_ps( -0.f, -0.f, 0.f, 0.f ); }
    inline __m128 signs_xyz_ps() { return _mm_setr_ps( -0.f, -0.f, -0.f, 0.f ); }
    inline __m128 signs_ps() { return _mm_setr_ps( -0.f, -0.f, -0.f, -0.f ); }

    // 1 in the named lanes, +0 elsewhere.
    inline __m128 ones_xy_ps() { return _mm_setr_ps( 1.f, 1.f, 0.f, 0.f ); }
    inline __m128 ones_xyz_ps() { return _mm_setr_ps( 1.f, 1.f, 1.f, 0.f ); }
    inline __m128 ones_ps() { return _mm_setr_ps( 1.f, 1.f, 1.f, 1.f ); }

    // Two doubles: -0 in both lanes, in the low or in the high lane only; 1 in both.
    inline __m128d signs_pd() { return _mm_set1_pd( -0.0 ); }
    inline __m128d signs_lo_pd() { return _mm_setr_pd( -0.0, 0.0 ); }
    inline __m128d signs_hi_pd() { return _mm_setr_pd( 0.0, -0.0 ); }
    inline __m128d ones_pd() { return _mm_set1_pd( 1.0 ); }

    // [ v0 +0 ]: lane 0 of v, the high lane +0 (the high half of a vec3, a mat3 row).
    inline __m128d zero_hi_pd( const __m128d &v ) { return _mm_move_sd( _mm_setzero_pd(), v ); }

    // [ x1 x0 ].
    inline __m128d swap_pd( const __m128d &x ) { return _mm_shuffle_pd( x, x, 0x1 ); }

  } // namespace helpers
} // namespace styx
#endif


// The 2x2 block products of the mat4f inverse, on four floats (namespace styx::helpers, not
// part of the API): used by sse/mat4f_sse.inl and avx/mat4f_avx.inl. Fused with FMA, which only
// the avx levels have.

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register, for inverse.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ]. With FMA each lane fuses its first product.
    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ]
    inline __m128 mat2_mul( __m128 a, __m128 b ) {
      __m128 b0303 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return mul_add_ps( a, b0303, _mm_mul_ps( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m128 mat2_adj_mul( __m128 a, __m128 b ) {
      __m128 a3300 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m128 a1122 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 1, 1 ) ); // [ a1 a1 a2 a2 ]
      __m128 b2301 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return mul_sub_ps( a3300, b, _mm_mul_ps( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m128 mat2_mul_adj( __m128 a, __m128 b ) {
      __m128 b3030 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return mul_sub_ps( a, b3030, _mm_mul_ps( a1032, b2121 ) );
    }

  } // namespace helpers
} // namespace styx
#endif

// The operations of a whole mat2f in one register, used by sse/mat2f_sse.inl and avx/mat2f_avx.inl
// (namespace styx::helpers, not part of the API). m is a whole mat2f, [ m00 m01 m10 m11 ]. Fused
// with FMA where the level has it, as the scalar version on an FMA build.

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // Row n of m as a vec2f's register, [ mn0 mn1 0 0 ].
    inline __m128 m2f_row( const __m128 &m, uint32 n ) {
      __m128 zero = _mm_setzero_ps();
      return n == 0 ? _mm_movelh_ps( m, zero ) : _mm_movehl_ps( zero, m );
    }

    // Row n of the matrix whose elements are a, [ mn0 mn1 0 0 ], by an 8-byte load (a load port,
    // not a shuffle).
    inline __m128 m2f_row_load( const fp32 *a, uint32 n ) {
      return _mm_castpd_ps( _mm_load_sd( (const double *)( a + 2 * n ) ) );
    }

    // m00 m11 - m01 m10 in lane 0, as the scalar version.
    inline __m128 m2f_det( const __m128 &m ) {
      __m128 ms = _mm_shuffle_ps( m, m, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ m11 m10 m01 m00 ]
      __m128 p  = _mm_mul_ps( m, ms );                               // [ m00 m11, m01 m10, .. ]
      __m128 p1 = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ss( m, ms, p1 );
#else
      return _mm_sub_ss( p, p1 );
#endif
    }

    // a * b: element ( i, j ) is a[i][0] b[0][j] + a[i][1] b[1][j], as in the scalar version
    // (with FMA fmadd( a[i][0], b[0][j], a[i][1] b[1][j] )).
    inline __m128 m2f_product( const __m128 &a, const __m128 &b ) {
      __m128 x0 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ a00 a00 a10 a10 ]
      __m128 x1 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 3, 3, 1, 1 ) ); // [ a01 a01 a11 a11 ]
      __m128 b0 = _mm_movelh_ps( b, b );                             // [ b00 b01 b00 b01 ]
      __m128 b1 = _mm_movehl_ps( b, b );                             // [ b10 b11 b10 b11 ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ps( x0, b0, _mm_mul_ps( x1, b1 ) );
#else
      return _mm_add_ps( _mm_mul_ps( x0, b0 ), _mm_mul_ps( x1, b1 ) );
#endif
    }

  } // namespace helpers
} // namespace styx
#endif


// atan2: the angle of the point ( x, y ) from the positive x axis, -pi to pi.
//
// The same algorithm on every compiler and level, from + - * / alone, so it gives the same bits
// everywhere within an FMA family (the compiler may fuse a multiply and an add where the level
// has FMA), as libm's atan2 doesn't: MSVC's runtime switches to its own FMA code on CPUs that
// have it. Within 1-2 ulp of the C library.
//
// Method (Cephes, Stephen L. Moshier): atan of |t| = |y / x| is reduced to |t| <= 0.66 by
// atan( t ) = pi/2 - atan( 1 / t ) above tan( 3 pi / 8 ) and pi/4 + atan( ( t - 1 ) / ( t + 1 ) )
// above 0.66, then a rational function of t^2 gives it; pi/2 and pi/4 are added with the bits a
// double drops from them (more_bits) so the sum stays accurate. atan2 then adds pi or -pi for
// x < 0. Zeros, infinities and NaN go to std::atan2, for its signs and special cases.

namespace styx {
  namespace helpers {
    namespace atan2_helpers {
      const fp64 pi_2      = 1.57079632679489661923;      // pi / 2
      const fp64 pi_4      = 7.85398163397448309616e-1;   // pi / 4
      const fp64 tan_3pi_8 = 2.41421356237309504880;      // tan( 3 pi / 8 )
      const fp64 more_bits = 6.123233995736765886130e-17; // pi / 2 - double( pi / 2 )

      // atan( t ) for t >= 0 and finite.
      inline fp64 atan_positive( fp64 t ) {
        fp64 base  = 0;
        fp64 extra = 0;
        if( t > tan_3pi_8 ) {
          base  = pi_2;
          extra = more_bits;
          t     = -1 / t;
        } else if( t > 0.66 ) {
          base  = pi_4;
          extra = 0.5 * more_bits;
          t     = ( t - 1 ) / ( t + 1 );
        }
        const fp64 z = t * t;
        const fp64 p = ( ( ( -8.750608600031904122785e-1 * z - 1.615753718733365076637e1 ) * z -
                           7.500855792314704667340e1 ) *
                           z -
                         1.228866684490136173410e2 ) *
                         z -
                       6.485021904942025371773e1;
        const fp64 q =
          ( ( ( ( z + 2.485846490142306297962e1 ) * z + 1.650270098316988542046e2 ) * z +
              4.328810604912902668951e2 ) *
              z +
            4.853903996359136964868e2 ) *
            z +
          1.945506571482613964425e2;
        return base + ( t * ( z * p / q ) + t + extra );
      }
    } // namespace atan2_helpers
  } // namespace helpers

  inline fp64 atan2( fp64 y, fp64 x ) {
    if( !( std::fabs( x ) < HUGE_VAL && std::fabs( y ) < HUGE_VAL ) || x == 0 || y == 0 ) {
      return std::atan2( y, x ); // inf, NaN and zeros, with their signs
    }
    const fp64 a = helpers::atan2_helpers::atan_positive( std::fabs( y / x ) );
    // The first quadrant's angle a, turned into ( x, y )'s quadrant.
    const fp64 pi = 2 * helpers::atan2_helpers::pi_2;
    const fp64 mb = 2 * helpers::atan2_helpers::more_bits;
    fp64       r  = x > 0 ? a : ( pi - a ) + mb;
    return y < 0 ? -r : r;
  }
} // namespace styx

// Trigonometry: sin and cos of one angle, computed together.
//
// Quality vs speed, chosen with one define (default: quality):
//   default            Same algorithm on every compiler and SIMD path. Double: polynomial with an
//                      exact range reduction, within 1-2 ulp of the C library, and within 1 ulp
//                      near the zeros of sin/cos. Float: computed in double and rounded, so it is
//                      correctly rounded.
//   VECMATH_FAST_TRIG  Float on MSVC only: Intel SVML (_mm_sincos_ps, up to 2 ulp), about 1.5x
//                      faster there. Everything else keeps the default, which was as fast or faster
//                      in the chains benchmark (SVML double, and clang's float polynomial at the
//                      levels with FMA, were slower; see explorations/sincos). On with
//                      VECMATH_FAST_SIMD too, unless defined as 0 (see vecmath.h).
//
// Method (Cephes, Stephen L. Moshier): |x| = j*pi/4 + r with j even and |r| <= pi/4; sin(r) and
// cos(r) are short minimax polynomials and j selects which one is sin or cos and the signs.
// The reduction r = |x| - j*pi/4 must keep r accurate when it is tiny (near the zeros of sin and
// cos), which needs pi/4 to more bits than a double holds:
//   - with FMA: pi/4 = A + B + C, each subtraction one fused multiply-add (one rounding);
//   - without FMA: pi/4 split in 5 parts whose first 4 have <= 22 significant bits, so every
//     product j * part is exact for an int32 j and only the subtractions round.
// With FMA every Horner step of the polynomials is fused too (same accuracy, ~15% faster).
// "With FMA" is VECMATH_HAS_FMA, so the results follow the level's family, like the rest of
// vecmath (v1, v2 and avx give the same bits when built for a CPU with FMA).
// |x| >= 1e9 (j must fit in an int32), inf and NaN go to std::sin / std::cos.
// Only SSE2 (and FMA with VECMATH_HAS_FMA) is used, so this works on every path, including the
// scalar ones.

namespace styx {
  // Sine and cosine of the same angle, returned together by sin_cos.
  struct sincos_res64 { // sin_cos( fp64 )
    fp64 sin, cos;
  };
  struct sincos_res32 { // sin_cos( fp32 )
    fp32 sin, cos;
  };
} // namespace styx


// The polynomial sin_cos of sincos.inl (namespace styx::helpers::sincos, not part of the API).

namespace styx {
  namespace helpers {
    namespace sincos {

      static const double FOPI = 1.27323954473516268615; // 4/pi

      // pi/4 = A + B + C to 2.8e-50 (each the nearest double to what is left), for FMA
      static const double PIO4_A = 0.7853981633974483, PIO4_B = 3.061616997868383e-17,
                          PIO4_C = -7.486924524295849e-34;
      // pi/4 in 5 parts, parts 1-4 with <= 22 significant bits (sum error 8.8e-45), without FMA
      static const double PIO4_X1 = 0.785398006439209, PIO4_X2 = 1.569582082083798e-07,
                          PIO4_X3 = 3.111685984834994e-14, PIO4_X4 = 1.0111329792051767e-21,
                          PIO4_X5 = 1.4519279869896803e-28;

      // double polynomial coefficients (Cephes sin.c)
      static const double S0 = 1.58962301576546568060e-10, S1 = -2.50507477628578072866e-8,
                          S2 = 2.75573136213857245213e-6, S3 = -1.98412698295895385996e-4,
                          S4 = 8.33333333332211858878e-3, S5 = -1.66666666666666307295e-1;
      static const double C0 = -1.13585365213876817300e-11, C1 = 2.08757008419747316778e-9,
                          C2 = -2.75573141792967388112e-7, C3 = 2.48015872888517045348e-5,
                          C4 = -1.38888888888730564116e-3, C5 = 4.16666666666665929218e-2;

      static const double MAX_ARG = 1e9; // beyond this the octant no longer fits in an int32

#if defined( VECMATH_HAS_SSE2 )
      // a * b + c: one fused multiply-add with VECMATH_HAS_FMA, else a multiply and an add
      inline __m128d horner( __m128d a, __m128d b, __m128d c ) {
#if defined( VECMATH_HAS_FMA )
        return _mm_fmadd_pd( a, b, c );
#else
        return _mm_add_pd( _mm_mul_pd( a, b ), c );
#endif
      }

      inline __m128i even( __m128i j ) {
        return _mm_and_si128( _mm_add_epi32( j, _mm_set1_epi32( 1 ) ), _mm_set1_epi32( ~1 ) );
      }

      // sin and cos of angle (|angle| < MAX_ARG), computed in SSE2 registers (v1 and up)
      inline sincos_res64 sincos_poly( __m128d x ) {
        __m128d sign_sin = _mm_and_pd( x, _mm_set1_pd( -0.0 ) );
        x                = _mm_andnot_pd( _mm_set1_pd( -0.0 ), x );

        __m128i j =
          even( _mm_cvttpd_epi32( _mm_mul_pd( x, _mm_set1_pd( FOPI ) ) ) ); // [j0, j1, 0, 0]
        __m128d y = _mm_cvtepi32_pd( j );
        // each j in both 32-bit halves of its 64-bit lane, so 32-bit masks are 64-bit masks
        __m128i jj = _mm_shuffle_epi32( j, _MM_SHUFFLE( 1, 1, 0, 0 ) );

#if defined( VECMATH_HAS_FMA )
        x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_A ), x );
        x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_B ), x );
        x = _mm_fnmadd_pd( y, _mm_set1_pd( PIO4_C ), x );
#else
        x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X1 ) ) );
        x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X2 ) ) );
        x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X3 ) ) );
        x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X4 ) ) );
        x = _mm_sub_pd( x, _mm_mul_pd( y, _mm_set1_pd( PIO4_X5 ) ) );
#endif

        __m128d swap_sin =
          _mm_castsi128_pd( _mm_slli_epi64( _mm_and_si128( jj, _mm_set1_epi32( 4 ) ), 61 ) );
        __m128d poly_mask = _mm_castsi128_pd(
          _mm_cmpeq_epi32( _mm_and_si128( jj, _mm_set1_epi32( 2 ) ), _mm_setzero_si128() )
        );
        __m128d sign_cos = _mm_castsi128_pd( _mm_slli_epi64(
          _mm_andnot_si128( _mm_sub_epi32( jj, _mm_set1_epi32( 2 ) ), _mm_set1_epi32( 4 ) ), 61
        ) );
        sign_sin         = _mm_xor_pd( sign_sin, swap_sin );

        __m128d z  = _mm_mul_pd( x, x );
        __m128d yc = _mm_set1_pd( C0 );
        yc         = horner( yc, z, _mm_set1_pd( C1 ) );
        yc         = horner( yc, z, _mm_set1_pd( C2 ) );
        yc         = horner( yc, z, _mm_set1_pd( C3 ) );
        yc         = horner( yc, z, _mm_set1_pd( C4 ) );
        yc         = horner( yc, z, _mm_set1_pd( C5 ) );
        yc         = _mm_mul_pd( _mm_mul_pd( yc, z ), z );
        yc =
          _mm_add_pd( _mm_sub_pd( yc, _mm_mul_pd( z, _mm_set1_pd( 0.5 ) ) ), _mm_set1_pd( 1.0 ) );
        __m128d ys = _mm_set1_pd( S0 );
        ys         = horner( ys, z, _mm_set1_pd( S1 ) );
        ys         = horner( ys, z, _mm_set1_pd( S2 ) );
        ys         = horner( ys, z, _mm_set1_pd( S3 ) );
        ys         = horner( ys, z, _mm_set1_pd( S4 ) );
        ys         = horner( ys, z, _mm_set1_pd( S5 ) );
        ys         = horner( _mm_mul_pd( ys, z ), x, x );

        // octants 0, 1 (mod 4): sin = ys, cos = yc; otherwise swapped
        sincos_res64 r;
        r.sin = _mm_cvtsd_f64( _mm_xor_pd(
          _mm_or_pd( _mm_and_pd( poly_mask, ys ), _mm_andnot_pd( poly_mask, yc ) ), sign_sin
        ) );
        r.cos = _mm_cvtsd_f64( _mm_xor_pd(
          _mm_or_pd( _mm_and_pd( poly_mask, yc ), _mm_andnot_pd( poly_mask, ys ) ), sign_cos
        ) );
        return r;
      }
      inline sincos_res64 sincos_poly( fp64 angle ) { return sincos_poly( _mm_set1_pd( angle ) ); }

#else
      // The bits of a double, and back.
      union f64_bits {
        fp64   d;
        uint64 u;
      };

      // The same operations in plain doubles and integers, for the scalar build (no SSE
      // registers): the same bits as the SSE2 code, fused where it fuses (helpers::fmadd). The
      // octant pick and the signs are bit masks on the results, as in the SSE2 code: they compile
      // the same way wherever the function is inlined. A ternary select was faster back to back
      // in isolation, but became a branch in clang's v3 kernels and AVX-512 mask moves at v4,
      // despite __builtin_unpredictable (chains' orbit camera 1-1.5 ns slower at v3 and v4, clang
      // and MSVC). A branch follows the angle's octant, so it mispredicts on varied angles (as
      // branches, clang's v3 scalar build took 3.5 ns per sin_cos on 16 repeating angles but 7.4
      // on random ones, against 4.2 for the SSE2 code on both).
      STYX_FORCE_INLINE sincos_res64 sincos_poly( fp64 angle ) {
        f64_bits a;
        a.d             = angle;
        uint64 sign_sin = a.u & 0x8000000000000000ull;
        fp64   x        = std::fabs( angle );
        uint64 j        = ( uint64( int32( x * FOPI ) ) + 1 ) & ~uint64( 1 ); // even
        // j as a double, exactly: j in the low bits of 2^52, then 2^52 subtracted. Not
        // fp64( j ): that is cvtsi2sd, which writes only the low half of its register, and where
        // clang picks a register the function got untouched from its caller, the conversion
        // waits for the caller's last write there (see sin_cos( fp32 ) in sincos.inl). This is a
        // move that writes the whole register.
        f64_bits yb;
        yb.u   = 0x4330000000000000ull | j;
        fp64 y = yb.d - 4503599627370496.0;

#if defined( VECMATH_HAS_FMA )
        // x - y * A as y * -A + x: the same bits, and MSVC then needs no xor to negate y
        x = fmadd( y, -PIO4_A, x );
        x = fmadd( y, -PIO4_B, x );
        x = fmadd( y, -PIO4_C, x );
#else
        x = x - y * PIO4_X1;
        x = x - y * PIO4_X2;
        x = x - y * PIO4_X3;
        x = x - y * PIO4_X4;
        x = x - y * PIO4_X5;
#endif

        sign_sin ^= ( j & 4 ) << 61;
        uint64 sign_cos = ( ~( j - 2 ) & 4 ) << 61;
        uint64 poly     = ( ( j & 2 ) >> 1 ) - 1; // all ones in octants 0, 1 (mod 4)

        fp64 z  = x * x;
        fp64 yc = C0;
        yc      = fmadd( yc, z, C1 );
        yc      = fmadd( yc, z, C2 );
        yc      = fmadd( yc, z, C3 );
        yc      = fmadd( yc, z, C4 );
        yc      = fmadd( yc, z, C5 );
        yc      = yc * z * z;
        yc      = ( yc - z * 0.5 ) + 1.0;
        fp64 ys = S0;
        ys      = fmadd( ys, z, S1 );
        ys      = fmadd( ys, z, S2 );
        ys      = fmadd( ys, z, S3 );
        ys      = fmadd( ys, z, S4 );
        ys      = fmadd( ys, z, S5 );
        ys      = fmadd( ys * z, x, x );

        // octants 0, 1 (mod 4): sin = ys, cos = yc; otherwise swapped
        f64_bits sb, cb, rs, rc;
        sb.d = ys;
        cb.d = yc;
        rs.u = ( ( sb.u & poly ) | ( cb.u & ~poly ) ) ^ sign_sin;
        rc.u = ( ( cb.u & poly ) | ( sb.u & ~poly ) ) ^ sign_cos;
        sincos_res64 r;
        r.sin = rs.d;
        r.cos = rc.d;
        return r;
      }
#endif

    } // namespace sincos
  } // namespace helpers
} // namespace styx

namespace styx {


  // sin and cos of x: the polynomial, on every compiler and level.
  inline sincos_res64 sin_cos( fp64 x ) {
    if( !( std::fabs( x ) < helpers::sincos::MAX_ARG ) ) { // also inf and NaN
      sincos_res64 r;
      r.sin = std::sin( x );
      r.cos = std::cos( x );
      return r;
    }
    return helpers::sincos::sincos_poly( x );
  }

#if defined( VECMATH_FAST_TRIG_ON ) && defined( _MSC_VER ) && !defined( __clang__ ) && \
  defined( VECMATH_HAS_SSE2 )
  // fast float, MSVC from v1 up: Intel SVML (its functions take SSE registers and need SSE2)
  inline sincos_res32 sin_cos( fp32 x ) {
    __m128       cv;
    sincos_res32 r;
    r.sin = _mm_cvtss_f32( _mm_sincos_ps( &cv, _mm_set1_ps( x ) ) );
    r.cos = _mm_cvtss_f32( cv );
    return r;
  }
#else
  // float through the double algorithm, rounded once: correctly rounded
  inline sincos_res32 sin_cos( fp32 x ) {
#if defined( VECMATH_HAS_SSE2 )
    // Converted with cvtps2pd, which writes the whole register. A plain fp64( x ) becomes
    // cvtss2sd, which keeps the register's upper half: where clang picks a register the function
    // got from its caller untouched (it skips the clearing xor for those), the conversion waits
    // for whatever the caller last wrote there. Seen on x86-64 Linux at v2: chains' float orbit
    // camera 24.7 against 21.6 ns, the previous call's result chained into the next.
    __m128d      xd = _mm_cvtps_pd( _mm_set1_ps( x ) );
    sincos_res64 d;
    if( !( std::fabs( _mm_cvtsd_f64( xd ) ) < helpers::sincos::MAX_ARG ) ) {
      d.sin = std::sin( _mm_cvtsd_f64( xd ) );
      d.cos = std::cos( _mm_cvtsd_f64( xd ) );
    } else {
      d = helpers::sincos::sincos_poly( xd );
    }
#else
    sincos_res64 d = sin_cos( fp64( x ) );
#endif
    sincos_res32 r;
    r.sin = fp32( d.sin );
    r.cos = fp32( d.cos );
    return r;
  }
#endif

} // namespace styx


namespace styx {

  // The whole matrix in 32 bytes, [ m00 m01 m10 m11 ], at every level: one ymm from the avx level,
  // a row per 128-bit half at the sse levels. 32-byte aligned, so it never crosses a cache line.
  // Rows and elements are handed out by value, so they need no storage of their own.
  struct alignas( 32 ) mat2 {
    vec_union _m; // a[2 * row + col]; h[k] = row k

    mat2() { VECMATH_CHECK_ALIGN( mat2 ); }
    explicit mat2( fp64 s );

    mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 );

    mat2( const vec2 &r0, const vec2 &r1 );
#if defined( VECMATH_HAS_SSE2 )
    mat2( const __m128 &r0, const __m128 &r1 );
#elif defined( VECMATH_HAS_NEON )
    mat2( const float32x4_t &r0, const float32x4_t &r1 );
#endif
    explicit mat2( const vec_union &r0, const vec_union &r1 );

    explicit mat2( const mat2f &m ); // change of precision

    mat2( const mat2 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    mat2 &operator=( const mat2 &o );
    mat2 &operator+=( const mat2 &o );
    mat2 &operator-=( const mat2 &o );
    mat2 &operator*=( const mat2 &o );
    mat2 &operator*=( fp64 o );
    mat2 &operator/=( fp64 o );

    vec2 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat2 identity();
  };

  bool operator==( const mat2 &a, const mat2 &b );
  bool operator!=( const mat2 &a, const mat2 &b );
  bool close( const mat2 &a, const mat2 &b );

  mat2 operator+( const mat2 &a, const mat2 &b ); // element-wise add
  mat2 operator-( const mat2 &a, const mat2 &b ); // element-wise subtract
  mat2 operator*( const mat2 &a, const mat2 &b ); // matrix multiplication
  vec2 operator*( const vec2 &v, const mat2 &m ); // row-vector * matrix mul
  vec2 operator*( const mat2 &m, const vec2 &v ); // matrix * columnt vector mul
  mat2 operator*( const mat2 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat2 operator*( const fp64 v, const mat2 &m );  // elemtwise multiplication by scalar
  mat2 operator/( const mat2 &m, const fp64 &s ); // elementwise division by scalar

  mat2 transpose( const mat2 &m );
  fp64 determinant( const mat2 &m );
  mat2 inverse( const mat2 &m );
  mat2 per_elem_mul( const mat2 &a, const mat2 &b );

} // namespace styx

namespace styx {

  // The whole matrix in one register, [ m00 m01 m10 m11 ], at every level: 16 bytes, no padding.
  // Rows and elements are handed out by value, so they need no storage of their own.
  struct alignas( 16 ) mat2f {
    vec_union_f _m; // a[2 * row + col]

    mat2f() { VECMATH_CHECK_ALIGN( mat2f ); }
    explicit mat2f( fp32 s );

    mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 );

    mat2f( const vec2f &r0, const vec2f &r1 );
#if defined( VECMATH_HAS_SSE2 )
    mat2f( const __m128 &r0, const __m128 &r1 );
#elif defined( VECMATH_HAS_NEON )
    mat2f( const float32x4_t &r0, const float32x4_t &r1 );
#endif
    explicit mat2f( const vec_union &r0, const vec_union &r1 );

    explicit mat2f( const mat2 &m ); // change of precision

    mat2f( const mat2f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    mat2f &operator=( const mat2f &o );
    mat2f &operator+=( const mat2f &o );
    mat2f &operator-=( const mat2f &o );
    mat2f &operator*=( const mat2f &o );
    mat2f &operator*=( fp32 o );
    mat2f &operator/=( fp32 o );

    vec2f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat2f identity();
  };

  bool operator==( const mat2f &a, const mat2f &b );
  bool operator!=( const mat2f &a, const mat2f &b );
  bool close( const mat2f &a, const mat2f &b );

  mat2f operator+( const mat2f &a, const mat2f &b ); // element-wise add
  mat2f operator-( const mat2f &a, const mat2f &b ); // element-wise subtract
  mat2f operator*( const mat2f &a, const mat2f &b ); // matrix multiplication
  vec2f operator*( const vec2f &v, const mat2f &m ); // row-vector * matrix mul
  vec2f operator*( const mat2f &m, const vec2f &v ); // matrix * column vector mul
  mat2f operator*( const mat2f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat2f operator*( const fp32 v, const mat2f &m );   // elemtwise multiplication by scalar
  mat2f operator/( const mat2f &m, const fp32 &s );  // elementwise division by scalar

  mat2f transpose( const mat2f &m );
  fp32  determinant( const mat2f &m );
  mat2f inverse( const mat2f &m );
  mat2f per_elem_mul( const mat2f &a, const mat2f &b );


} // namespace styx

namespace styx {

  // 64-byte aligned at every level, so a matrix starts on a cache line (explorations/wide_aligned);
  // 128 bytes with the padding, which nothing reads or writes.
  struct alignas( 64 ) mat3 {
    vec_union _r[3];
    fp64      _pad[4]; // unused, makes the padding explicit (MSVC warns about implicit padding)

    mat3() { VECMATH_CHECK_ALIGN( mat3 ); }
    explicit mat3( fp64 s );
    // clang-format off
      mat3(
        fp64 m00, fp64 m01, fp64 m02,
        fp64 m10, fp64 m11, fp64 m12,
        fp64 m20, fp64 m21, fp64 m22
      );
    // clang-format on
    mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 );
#if defined( VECMATH_HAS_SSE2 )
    mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
#elif defined( VECMATH_HAS_NEON )
    mat3( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 );
#endif
    explicit mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3( const mat3f &m ); // change of precision
    // The rotation matrix of q: m * v turns v as rotate( v, q ) does (up to rounding). q must have
    // length 1; for another length the matrix is the rotation scaled by |q|^2, as rotate's result.
    explicit mat3( const quat &q );

    mat3( const mat3 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    mat3 &operator=( const mat3 &o );
    mat3 &operator+=( const mat3 &o );
    mat3 &operator-=( const mat3 &o );
    mat3 &operator*=( const mat3 &o );
    mat3 &operator*=( fp64 o );
    mat3 &operator/=( fp64 o );

    vec3 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat3 identity();
  };

  bool operator==( const mat3 &a, const mat3 &b );
  bool operator!=( const mat3 &a, const mat3 &b );
  bool close( const mat3 &a, const mat3 &b );

  mat3 operator-( const mat3 &m );
  mat3 operator+( const mat3 &a, const mat3 &b ); // element-wise add
  mat3 operator-( const mat3 &a, const mat3 &b ); // element-wise subtract
  mat3 operator*( const mat3 &a, const mat3 &b ); // matrix multiplication
  vec3 operator*( const vec3 &v, const mat3 &m ); // row-vector * matrix mul
  vec3 operator*( const mat3 &m, const vec3 &v ); // matrix * columnt vector mul
  mat3 operator*( const mat3 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat3 operator*( const fp64 v, const mat3 &m );  // elemtwise multiplication by scalar
  mat3 operator/( const mat3 &m, const fp64 &s ); // elementwise division by scalar

  mat3 transpose( const mat3 &m );
  fp64 determinant( const mat3 &m );
  mat3 inverse( const mat3 &m );
  mat3 per_elem_mul( const mat3 &a, const mat3 &b );

} // namespace styx

namespace styx {

  // 64-byte aligned at every level, as mat4f: each matrix sits in one cache line, and the avx code
  // reads and writes it with aligned accesses: rows 0 and 1 in 32 bytes below v4, all 64 bytes
  // with one zmm at v4 (explorations/wide_aligned). 64 bytes with the padding, which the v4 code
  // keeps at +0.
  struct alignas( 64 ) mat3f {
    vec_union_f _r[3];
    fp32        _pad[4]; // unused, makes the padding explicit (MSVC warns about implicit padding)

    mat3f() { VECMATH_CHECK_ALIGN( mat3f ); }
    mat3f( const mat3f &o ); // the avx code copies it as its other writers store it
    explicit mat3f( fp32 s );
    // clang-format off
      mat3f(
        fp32 m00, fp32 m01, fp32 m02,
        fp32 m10, fp32 m11, fp32 m12,
        fp32 m20, fp32 m21, fp32 m22
      );
    // clang-format on
    mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 );
#if defined( VECMATH_HAS_SSE2 )
    mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
#elif defined( VECMATH_HAS_NEON )
    mat3f( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 );
#endif
    explicit mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3f( const mat3 &m ); // change of precision
    // The rotation matrix of q: m * v turns v as rotate( v, q ) does (up to rounding). q must have
    // length 1; for another length the matrix is the rotation scaled by |q|^2, as rotate's result.
    explicit mat3f( const quatf &q );

    mat3f &operator=( const mat3f &o );
    mat3f &operator+=( const mat3f &o );
    mat3f &operator-=( const mat3f &o );
    mat3f &operator*=( const mat3f &o );
    mat3f &operator*=( fp32 o );
    mat3f &operator/=( fp32 o );

    vec3f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat3f identity();
  };

  bool operator==( const mat3f &a, const mat3f &b );
  bool operator!=( const mat3f &a, const mat3f &b );
  bool close( const mat3f &a, const mat3f &b );

  mat3f operator-( const mat3f &m );
  mat3f operator+( const mat3f &a, const mat3f &b ); // element-wise add
  mat3f operator-( const mat3f &a, const mat3f &b ); // element-wise subtract
  mat3f operator*( const mat3f &a, const mat3f &b ); // matrix multiplication
  vec3f operator*( const vec3f &v, const mat3f &m ); // row-vector * matrix mul
  mat3f operator*( const mat3f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat3f operator*( const fp32 v, const mat3f &m );   // elemtwise multiplication by scalar
  vec3f operator*( const mat3f &m, const vec3f &v ); // matrix * columnt vector mul

  mat3f operator/( const mat3f &m, const fp32 &s ); // elementwise division by scalar

  mat3f transpose( const mat3f &m );
  fp32  determinant( const mat3f &m );
  mat3f inverse( const mat3f &m );
  mat3f per_elem_mul( const mat3f &a, const mat3f &b );


} // namespace styx

namespace styx {

  // 64-byte aligned on every level, so each pair of rows fills one cache line: MSVC merges row
  // operations into 64-byte ones at v4, which cost twice as much on matrices 32 bytes off
  // (explorations/mat4_align).
  struct alignas( 64 ) mat4 {
    vec_union _r[4];

    mat4() { VECMATH_CHECK_ALIGN( mat4 ); }
    mat4( const mat4 &o ); // the avx code copies it as its other writers store it
    explicit mat4( fp64 s );
    // clang-format off
    mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    );
    // clang-format on
    mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 );
#if defined( VECMATH_HAS_SSE2 )
    mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
#elif defined( VECMATH_HAS_NEON )
    mat4(
      const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
    );
#endif
    explicit mat4(
      const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
    );

    explicit mat4( const mat4f &m ); // change of precision
    // The rotation matrix of q in the upper 3x3, the rest of the identity: m * v turns v as rotate(
    // v, q ) does (up to rounding). q must have length 1; for another length the matrix is the
    // rotation scaled by |q|^2, as rotate's result.
    explicit mat4( const quat &q );
    // Rotation by q, then translation by t: m * vec4( p, 1 ) is rotate( p, q ) + t (up to
    // rounding), the local-to-world transform of an object at t turned by q. q must have length 1,
    // as above.
    mat4( const quat &q, const vec3 &t );

    mat4 &operator=( const mat4 &o );
    mat4 &operator+=( const mat4 &o );
    mat4 &operator-=( const mat4 &o );
    mat4 &operator*=( const mat4 &o );
    mat4 &operator*=( fp64 o );
    mat4 &operator/=( fp64 o );

    vec4 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat4 identity();
  };

  bool operator==( const mat4 &a, const mat4 &b );
  bool operator!=( const mat4 &a, const mat4 &b );
  bool close( const mat4 &a, const mat4 &b );

  mat4 operator+( const mat4 &m );
  mat4 operator-( const mat4 &m );

  mat4 operator+( const mat4 &a, const mat4 &b ); // Element-wise add
  mat4 operator-( const mat4 &a, const mat4 &b ); // Element-wise subtract
  mat4 operator*( const mat4 &a, const mat4 &b ); // Matrix multiplication
  vec4 operator*( const vec4 &v, const mat4 &m ); // row vector *matrix mul
  vec4 operator*( const mat4 &m, const vec4 &v ); // matrix * column vector mul
  mat4 operator*( const mat4 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat4 operator*( const fp64 v, const mat4 &m );  // elemtwise multiplication by scalar
  mat4 operator/( const mat4 &m, const fp64 &s ); // elementwise division by scalar

  mat4 transpose( const mat4 &m );
  fp64 determinant( const mat4 &m );
  mat4 inverse( const mat4 &m );
  mat4 per_elem_mul( const mat4 &a, const mat4 &b );

} // namespace styx

namespace styx {

  // 64-byte aligned on every level, so one matrix never crosses a cache line: a 64-byte load or
  // store of one that does costs about as much again (explorations/mat4f_avx).
  struct alignas( 64 ) mat4f {
    vec_union_f _r[4];

    mat4f() { VECMATH_CHECK_ALIGN( mat4f ); }
    mat4f( const mat4f &o ); // the avx code copies it as its other writers store it
    explicit mat4f( fp32 s );
    // clang-format off
      mat4f(
        fp32 m00, fp32 m01, fp32 m02, fp32 m03,
        fp32 m10, fp32 m11, fp32 m12, fp32 m13,
        fp32 m20, fp32 m21, fp32 m22, fp32 m23,
        fp32 m30, fp32 m31, fp32 m32, fp32 m33
      );
    // clang-format on
    mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 );
#if defined( VECMATH_HAS_SSE2 )
    mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
#elif defined( VECMATH_HAS_NEON )
    mat4f(
      const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
    );
#endif
    explicit mat4f(
      const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
    );

    explicit mat4f( const mat4 &m ); // change of precision
    // The rotation matrix of q in the upper 3x3, the rest of the identity: m * v turns v as rotate(
    // v, q ) does (up to rounding). q must have length 1; for another length the matrix is the
    // rotation scaled by |q|^2, as rotate's result.
    explicit mat4f( const quatf &q );
    // Rotation by q, then translation by t: m * vec4( p, 1 ) is rotate( p, q ) + t (up to
    // rounding), the local-to-world transform of an object at t turned by q. q must have length 1,
    // as above.
    mat4f( const quatf &q, const vec3f &t );

    mat4f &operator=( const mat4f &o );
    mat4f &operator+=( const mat4f &o );
    mat4f &operator-=( const mat4f &o );
    mat4f &operator*=( const mat4f &o );
    mat4f &operator*=( fp32 o );
    mat4f &operator/=( fp32 o );

    vec4f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat4f identity();
  };

  bool operator==( const mat4f &a, const mat4f &b );
  bool operator!=( const mat4f &a, const mat4f &b );
  bool close( const mat4f &a, const mat4f &b );

  mat4f operator+( const mat4f &m );
  mat4f operator-( const mat4f &m );

  mat4f operator+( const mat4f &a, const mat4f &b ); // Element-wise add
  mat4f operator-( const mat4f &a, const mat4f &b ); // Element-wise subtract
  mat4f operator*( const mat4f &a, const mat4f &b ); // Matrix multiplication
  vec4f operator*( const vec4f &v, const mat4f &m ); // row vector *matric mul
  vec4f operator*( const mat4f &m, const vec4f &v ); // matric * column vector mul
  mat4f operator*( const mat4f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat4f operator*( const fp32 v, const mat4f &m );   // elemtwise multiplication by scalar
  mat4f operator/( const mat4f &m, const fp32 &s );  // Element-wise divide by scalar

  mat4f transpose( const mat4f &m );
  fp32  determinant( const mat4f &m );
  mat4f inverse( const mat4f &m );
  mat4f per_elem_mul( const mat4f &a, const mat4f &b );

} // namespace styx

namespace styx {

  struct vec3;

  struct quat : public vec_union {
    quat() { VECMATH_CHECK_ALIGN( quat ); }
    quat( fp64 x, fp64 y, fp64 z, fp64 w );
    quat( const vec3 &v, fp64 s );
    explicit quat( fp64 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit quat( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit quat( const float32x4_t &d );
#endif
    explicit quat( const vec_union &d );
    explicit quat( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit quat( const __m256d &d );
#endif

    quat( const quat &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    quat &operator=( const quat &o );
#if defined( VECMATH_HAS_SSE2 )
    quat &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    quat &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    quat &operator=( const __m256d &o );
#endif
    quat &operator+=( const quat &o );
    quat &operator-=( const quat &o );
    quat &operator*=( const quat &o );
    quat &operator*=( fp64 o );
    quat &operator/=( const quat &o );
    quat &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;

    // generator functions
    static quat identity();
    static quat rotation( const vec3 &unit_axel, fp64 radians );
    static quat rotation_x( fp64 radians );
    static quat rotation_y( fp64 radians );
    static quat rotation_z( fp64 radians );
  };

  // Comparison operators
  bool operator==( const quat &a, const quat &b );
  bool operator!=( const quat &a, const quat &b );
  bool close( const quat &a, const quat &b );

  // Unary operators
  inline quat operator+( const quat &v ) { return v; };
  quat        operator-( const quat &v );

  // Binary operators
  quat operator+( const quat &a, const quat &b );
  quat operator-( const quat &a, const quat &b );
  quat operator*( const quat &a, const quat &b );
  quat operator*( const quat &a, fp64 b );
  quat operator*( fp64 a, const quat &b );
  quat operator/( const quat &a, fp64 b );

  // operations functions
  fp64 dot( const quat &a, const quat &b );
  fp64 len( const quat &a );
  fp64 len_sqr( const quat &a );
  quat norm( const quat &a );
  quat clamp( const quat &a, const quat &min, const quat &max );
  quat emin( const quat &a, const quat &b );
  quat emax( const quat &a, const quat &b );
  quat conj( const quat &a );
  // v turned by r: r * quat( v, 0 ) * conj( r ), the vector part. r must have length 1: a longer
  // or shorter r turns v the same way but also scales it by |r|^2. Quaternions updated by repeated
  // products drift from length 1; renormalise them (norm) now and then.
  vec3 rotate( const vec3 &v, const quat &r );
  // v turned by r with two cross products, with u = r's vector part:
  //   t = 2 cross( u, v ), result v + r.r t + cross( u, t )
  // About 1.3x faster than rotate and less accurate: about 1.35x rotate's error on average, up to
  // 2x (explorations/quat_rotate). r must have length 1, more strictly than for rotate: for
  // |r|^2 = 1 + d the result is R v + d ( R v - v ), a blend of v and the turned v R v instead of
  // a scaled rotation.
  vec3 rotate_fast( const vec3 &v, const quat &r );
  // v turned the shortest way from the direction `from` to `to`, both of length 1, for a v at right
  // angles to `from`. v as it is when the two are opposite, where no way is the shortest.
  vec3 rotate_between( const vec3 &v, const vec3 &from, const vec3 &to );
  // The rotation from r0 to r as a vector, the shorter way: its axis times its angle. Both must
  // have length 1. rotation_step( r0, rotation_delta( r, r0 ), 1 ) is r, or -r, the same turn.
  vec3 rotation_delta( const quat &r, const quat &r0 );
  // q turned by the angular velocity w over the time h: by the angle |w| h about w. q must have
  // length 1, and so has the result.
  quat rotation_step( const quat &q, const vec3 &w, fp64 h );
  // `along` the way from a to b, 0 to 1, the shorter way about: a blend of the numbers, brought
  // back to length 1. Both must have length 1. The turn keeps its axis but not quite its speed: up
  // to 0.03 degrees off an even one when a and b are 30 degrees apart, 0.9 at 90 and 8 at 180.
  quat nlerp( const quat &a, const quat &b, fp64 along );
  quat sgn( const quat &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx

namespace styx {

  struct vec3f;

  struct quatf : public vec_union_f {
    quatf() { VECMATH_CHECK_ALIGN( quatf ); }
    quatf( fp32 x, fp32 y, fp32 z, fp32 w );
    quatf( const vec3f &v, fp32 s );
    explicit quatf( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit quatf( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit quatf( const float32x4_t &d );
#endif
    explicit quatf( const vec_union &d );
    explicit quatf( const vec_union_f &d );

    quatf( const quatf &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    quatf &operator=( const quatf &o );
#if defined( VECMATH_HAS_SSE2 )
    quatf &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    quatf &operator=( const float32x4_t &o );
#endif
    quatf &operator+=( const quatf &o );
    quatf &operator-=( const quatf &o );
    quatf &operator*=( const quatf &o );
    quatf &operator*=( fp32 o );
    quatf &operator/=( const quatf &o );
    quatf &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;

    // generator functions
    static quatf identity();
    static quatf rotation( const vec3f &unit_axel, fp32 radians );
    static quatf rotation_x( fp32 radians );
    static quatf rotation_y( fp32 radians );
    static quatf rotation_z( fp32 radians );
  };

  // Comparison operators
  bool operator==( const quatf &a, const quatf &b );
  bool operator!=( const quatf &a, const quatf &b );
  bool close( const quatf &a, const quatf &b );

  // Unary operators
  inline quatf operator+( const quatf &v ) { return v; };
  quatf        operator-( const quatf &v );

  // Binary operators
  quatf operator+( const quatf &a, const quatf &b );
  quatf operator-( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, fp32 b );
  quatf operator*( fp32 a, const quatf &b );
  quatf operator/( const quatf &a, fp32 b );

  // operations functions
  fp32  dot( const quatf &a, const quatf &b );
  fp32  len( const quatf &a );
  fp32  len_sqr( const quatf &a );
  quatf norm( const quatf &a );
  quatf clamp( const quatf &a, const quatf &min, const quatf &max );
  quatf emin( const quatf &a, const quatf &b );
  quatf emax( const quatf &a, const quatf &b );
  quatf conj( const quatf &a );
  // v turned by r: r * quat( v, 0 ) * conj( r ), the vector part. r must have length 1: a longer
  // or shorter r turns v the same way but also scales it by |r|^2. Quaternions updated by repeated
  // products drift from length 1; renormalise them (norm) now and then.
  vec3f rotate( const vec3f &v, const quatf &r );
  // v turned by r with two cross products, with u = r's vector part:
  //   t = 2 cross( u, v ), result v + r.r t + cross( u, t )
  // About 1.3x faster than rotate and less accurate: about 1.35x rotate's error on average, up to
  // 2x (explorations/quat_rotate). r must have length 1, more strictly than for rotate: for
  // |r|^2 = 1 + d the result is R v + d ( R v - v ), a blend of v and the turned v R v instead of
  // a scaled rotation.
  vec3f rotate_fast( const vec3f &v, const quatf &r );
  // `along` the way from a to b, 0 to 1, the shorter way about: a blend of the numbers, brought
  // back to length 1. Both must have length 1. The turn keeps its axis but not quite its speed: up
  // to 0.03 degrees off an even one when a and b are 30 degrees apart, 0.9 at 90 and 8 at 180.
  quatf nlerp( const quatf &a, const quatf &b, fp32 along );
  quatf sgn( const quatf &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec2 : public vec_union {
    vec2() { VECMATH_CHECK_ALIGN( vec2 ); }
    vec2( fp64 x, fp64 y );
    explicit vec2( fp64 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec2( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec2( const float32x4_t &d );
#endif
    explicit vec2( const vec_union &d );
    explicit vec2( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec2( const __m256d &d );
#endif

    vec2( const vec2 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec2 &operator=( const vec2 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec2 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec2 &operator=( const __m256d &o );
#endif
    vec2 &operator+=( const vec2 &o );
    vec2 &operator+=( const fp64 s );
    vec2 &operator-=( const vec2 &o );
    vec2 &operator-=( const fp64 s );
    vec2 &operator*=( const vec2 &o );
    vec2 &operator*=( fp64 o );
    vec2 &operator/=( const vec2 &o );
    vec2 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec2 &a, const vec2 &b );
  bool operator!=( const vec2 &a, const vec2 &b );
  bool close( const vec2 &a, const vec2 &b );

  // Unary operators
  inline vec2 operator+( const vec2 &v ) { return v; };
  vec2        operator-( const vec2 &v );

  // Binary operators
  vec2 operator+( const vec2 &a, const vec2 &b );
  vec2 operator+( const vec2 &v, const fp64 s );
  vec2 operator+( const fp64 s, const vec2 &v );
  vec2 operator-( const vec2 &a, const vec2 &b );
  vec2 operator-( const vec2 &v, const fp64 s );
  vec2 operator-( const fp64 s, const vec2 &v );
  vec2 operator*( const vec2 &a, const vec2 &b );
  vec2 operator*( const vec2 &v, const fp64 s );
  vec2 operator*( const fp64 s, const vec2 &v );
  vec2 operator/( const vec2 &a, const vec2 &b );
  vec2 operator/( const vec2 &v, const fp64 s );
  vec2 operator/( const fp64 s, const vec2 &v );

  fp64 dot( const vec2 &a, const vec2 &b );
  fp64 len( const vec2 &a );
  fp64 len_sqr( const vec2 &a );
  vec2 norm( const vec2 &v );
  vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max );
  vec2 emin( const vec2 &a, const vec2 &b );
  vec2 emax( const vec2 &a, const vec2 &b );
  vec2 rot_90( const vec2 &a );
  vec2 rot_n90( const vec2 &a );
  vec2 sgn( const vec2 &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1


} // namespace styx

namespace styx {

  struct vec2f : public vec_union_f {
    vec2f() { VECMATH_CHECK_ALIGN( vec2f ); }
    vec2f( fp32 x, fp32 y );
    explicit vec2f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec2f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec2f( const float32x4_t &d );
#endif
    explicit vec2f( const vec_union &d );
    explicit vec2f( const vec_union_f &d );

    vec2f( const vec2f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec2f &operator=( const vec2f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec2f &operator=( const float32x4_t &o );
#endif
    vec2f &operator+=( const vec2f &o );
    vec2f &operator+=( const fp32 s );
    vec2f &operator-=( const vec2f &o );
    vec2f &operator-=( const fp32 s );
    vec2f &operator*=( const vec2f &o );
    vec2f &operator*=( fp32 o );
    vec2f &operator/=( const vec2f &o );
    vec2f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec2f &a, const vec2f &b );
  bool operator!=( const vec2f &a, const vec2f &b );
  bool close( const vec2f &a, const vec2f &b );

  // Unary operators
  inline vec2f operator+( const vec2f &v ) { return v; };
  vec2f        operator-( const vec2f &v );

  // Binary operators
  vec2f operator+( const vec2f &a, const vec2f &b );
  vec2f operator+( const vec2f &v, const fp32 s );
  vec2f operator+( const fp32 s, const vec2f &v );
  vec2f operator-( const vec2f &a, const vec2f &b );
  vec2f operator-( const vec2f &v, const fp32 s );
  vec2f operator-( const fp32 s, const vec2f &v );
  vec2f operator*( const vec2f &a, const vec2f &b );
  vec2f operator*( const vec2f &v, const fp32 s );
  vec2f operator*( const fp32 s, const vec2f &v );
  vec2f operator/( const vec2f &a, const vec2f &b );
  vec2f operator/( const vec2f &v, const fp32 s );
  vec2f operator/( const fp32 s, const vec2f &v );

  fp32  dot( const vec2f &a, const vec2f &b );
  fp32  len( const vec2f &a );
  fp32  len_sqr( const vec2f &a );
  vec2f norm( const vec2f &v );
  vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max );
  vec2f emin( const vec2f &a, const vec2f &b );
  vec2f emax( const vec2f &a, const vec2f &b );
  vec2f rot_90( const vec2f &a );
  vec2f rot_n90( const vec2f &a );
  vec2f sgn( const vec2f &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1


} // namespace styx

namespace styx {
  struct vec3f;

  struct vec3 : public vec_union {
    vec3() { VECMATH_CHECK_ALIGN( vec3 ); }
    vec3( fp64 x, fp64 y, fp64 z );
    explicit vec3( fp64 v );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec3( const float32x4_t &d );
#endif
    explicit vec3( const vec_union &d );
    explicit vec3( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec3( const __m256d &d );
#endif

    vec3( const vec3 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec3 &operator=( const vec3 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec3 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec3 &operator=( const __m256d &o );
#endif
    vec3 &operator+=( const vec3 &o );
    vec3 &operator+=( const fp64 v );
    vec3 &operator-=( const vec3 &o );
    vec3 &operator-=( const fp64 v );
    vec3 &operator*=( const vec3 &o );
    vec3 &operator*=( fp64 o );
    vec3 &operator/=( const vec3 &o );
    vec3 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec3 &a, const vec3 &b );
  bool operator!=( const vec3 &a, const vec3 &b );
  bool close( const vec3 &a, const vec3 &b );

  // Unary operators
  inline vec3 operator+( const vec3 &v ) { return v; };
  vec3        operator-( const vec3 &v );

  // Binary operators
  vec3 operator+( const vec3 &a, const vec3 &b );
  vec3 operator+( const vec3 &v, const fp64 s );
  vec3 operator+( const fp64 s, const vec3 &v );
  vec3 operator-( const vec3 &a, const vec3 &b );
  vec3 operator-( const vec3 &v, const fp64 s );
  vec3 operator-( const fp64 s, const vec3 &v );
  vec3 operator*( const vec3 &a, const vec3 &b );
  vec3 operator*( const vec3 &v, const fp64 s );
  vec3 operator*( const fp64 s, const vec3 &v );
  vec3 operator/( const vec3 &a, const vec3 &b );
  vec3 operator/( const vec3 &v, const fp64 s );
  vec3 operator/( const fp64 s, const vec3 &v );

  fp64 dot( const vec3 &a, const vec3 &b );
  vec3 cross( const vec3 &a, const vec3 &b );
  fp64 len( const vec3 &a );
  fp64 len_sqr( const vec3 &a );
  vec3 norm( const vec3 &v );
  vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max );
  vec3 emin( const vec3 &a, const vec3 &b );
  vec3 emax( const vec3 &a, const vec3 &b );
  vec3 sgn( const vec3 &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1
  // Whether a(n) <= b(n) for all n. Not when one of them isn't a number.
  bool all_at_most( const vec3 &a, const vec3 &b );
  // To floats, never above a: one or two floats below the closest where that is above, or about
  // 1e-37 below it for a number so close to 0 that this is more.
  vec3f float_below( const vec3 &a );
  // Whether no a(n) is an infinity or NaN.
  bool is_finite( const vec3 &a );
  // a, shortened to the length `most` if it is longer.
  vec3 clamp_len( const vec3 &a, fp64 most );


} // namespace styx

namespace styx {

  struct vec3f : public vec_union_f {
    vec3f() { VECMATH_CHECK_ALIGN( vec3f ); }
    vec3f( fp32 x, fp32 y, fp32 z );
    explicit vec3f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec3f( const float32x4_t &d );
#endif
    explicit vec3f( const vec_union &d );
    explicit vec3f( const vec_union_f &d );

    vec3f( const vec3f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec3f &operator=( const vec3f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec3f &operator=( const float32x4_t &o );
#endif
    vec3f &operator+=( const vec3f &o );
    vec3f &operator+=( const fp32 s );
    vec3f &operator-=( const vec3f &o );
    vec3f &operator-=( const fp32 s );
    vec3f &operator*=( const vec3f &o );
    vec3f &operator*=( fp32 o );
    vec3f &operator/=( const vec3f &o );
    vec3f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec3f &a, const vec3f &b );
  bool operator!=( const vec3f &a, const vec3f &b );
  bool close( const vec3f &a, const vec3f &b );

  // Unary operators
  inline vec3f operator+( const vec3f &v ) { return v; };
  vec3f        operator-( const vec3f &v );

  // Binary operators
  vec3f operator+( const vec3f &a, const vec3f &b );
  vec3f operator+( const vec3f &v, const fp32 s );
  vec3f operator+( const fp32 s, const vec3f &v );
  vec3f operator-( const vec3f &a, const vec3f &b );
  vec3f operator-( const vec3f &v, const fp32 s );
  vec3f operator-( const fp32 s, const vec3f &v );
  vec3f operator*( const vec3f &a, const vec3f &b );
  vec3f operator*( const vec3f &v, const fp32 s );
  vec3f operator*( const fp32 s, const vec3f &v );
  vec3f operator/( const vec3f &a, const vec3f &b );
  vec3f operator/( const vec3f &v, const fp32 s );
  vec3f operator/( const fp32 s, const vec3f &v );

  fp32  dot( const vec3f &a, const vec3f &b );
  vec3f cross( const vec3f &a, const vec3f &b );
  fp32  len( const vec3f &a );
  fp32  len_sqr( const vec3f &a );
  vec3f norm( const vec3f &v );
  vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max );
  vec3f emin( const vec3f &a, const vec3f &b );
  vec3f emax( const vec3f &a, const vec3f &b );
  vec3f sgn( const vec3f &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1
  // Whether a(n) <= b(n) for all n. Not when one of them isn't a number.
  bool all_at_most( const vec3f &a, const vec3f &b );


} // namespace styx

namespace styx {

  struct vec3;

  struct vec4 : public vec_union {
    vec4() { VECMATH_CHECK_ALIGN( vec4 ); }
    vec4( fp64 x, fp64 y, fp64 z, fp64 w );
    vec4( const vec3 &v, fp64 w ); // ( v.x, v.y, v.z, w )
    explicit vec4( fp64 v );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec4( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec4( const float32x4_t &d );
#endif
    explicit vec4( const vec_union &d );
    explicit vec4( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec4( const __m256d &d );
#endif

    vec4( const vec4 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec4 &operator=( const vec4 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec4 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec4 &operator=( const __m256d &o );
#endif
    vec4 &operator+=( const vec4 &o );
    vec4 &operator+=( const fp64 v );
    vec4 &operator-=( const vec4 &o );
    vec4 &operator-=( const fp64 v );
    vec4 &operator*=( const vec4 &o );
    vec4 &operator*=( fp64 o );
    vec4 &operator/=( const vec4 &o );
    vec4 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec4 &a, const vec4 &b );
  bool operator!=( const vec4 &a, const vec4 &b );
  bool close( const vec4 &a, const vec4 &b );

  // Unary operators
  inline vec4 operator+( const vec4 &v ) { return v; };
  vec4        operator-( const vec4 &v );

  // Binary operators
  vec4 operator+( const vec4 &a, const vec4 &b );
  vec4 operator+( const vec4 &v, const fp64 s );
  vec4 operator+( const fp64 s, const vec4 &v );
  vec4 operator-( const vec4 &a, const vec4 &b );
  vec4 operator-( const vec4 &v, const fp64 s );
  vec4 operator-( const fp64 s, const vec4 &v );
  vec4 operator*( const vec4 &a, const vec4 &b );
  vec4 operator*( const vec4 &v, const fp64 s );
  vec4 operator*( const fp64 s, const vec4 &v );
  vec4 operator/( const vec4 &a, const vec4 &b );
  vec4 operator/( const vec4 &v, const fp64 s );
  vec4 operator/( const fp64 s, const vec4 &v );

  fp64 dot( const vec4 &a, const vec4 &b );
  fp64 len( const vec4 &a );
  fp64 len_sqr( const vec4 &a );
  vec4 norm( const vec4 &v );
  vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max );
  vec4 emin( const vec4 &a, const vec4 &b );
  vec4 emax( const vec4 &a, const vec4 &b );
  vec4 sgn( const vec4 &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx

namespace styx {

  struct vec3f;

  struct vec4f : public vec_union_f {
    vec4f() { VECMATH_CHECK_ALIGN( vec4f ); }
    vec4f( fp32 x, fp32 y, fp32 z, fp32 w );
    vec4f( const vec3f &v, fp32 w ); // ( v.x, v.y, v.z, w )
    explicit vec4f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec4f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec4f( const float32x4_t &d );
#endif
    explicit vec4f( const vec_union &d );
    explicit vec4f( const vec_union_f &d );

    vec4f( const vec4f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec4f &operator=( const vec4f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec4f &operator=( const float32x4_t &o );
#endif
    vec4f &operator+=( const vec4f &o );
    vec4f &operator+=( const fp32 s );
    vec4f &operator-=( const vec4f &o );
    vec4f &operator-=( const fp32 s );
    vec4f &operator*=( const vec4f &o );
    vec4f &operator*=( fp32 o );
    vec4f &operator/=( const vec4f &o );
    vec4f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec4f &a, const vec4f &b );
  bool operator!=( const vec4f &a, const vec4f &b );
  bool close( const vec4f &a, const vec4f &b );

  // Unary operators
  inline vec4f operator+( const vec4f &v ) { return v; };
  vec4f        operator-( const vec4f &v );

  // Binary operators
  vec4f operator+( const vec4f &a, const vec4f &b );
  vec4f operator+( const vec4f &v, const fp32 s );
  vec4f operator+( const fp32 s, const vec4f &v );
  vec4f operator-( const vec4f &a, const vec4f &b );
  vec4f operator-( const vec4f &v, const fp32 s );
  vec4f operator-( const fp32 s, const vec4f &v );
  vec4f operator*( const vec4f &a, const vec4f &b );
  vec4f operator*( const vec4f &v, const fp32 s );
  vec4f operator*( const fp32 s, const vec4f &v );
  vec4f operator/( const vec4f &a, const vec4f &b );
  vec4f operator/( const vec4f &v, const fp32 s );
  vec4f operator/( const fp32 s, const vec4f &v );

  fp32  dot( const vec4f &a, const vec4f &b );
  fp32  len( const vec4f &a );
  fp32  len_sqr( const vec4f &a );
  vec4f norm( const vec4f &v );
  vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max );
  vec4f emin( const vec4f &a, const vec4f &b );
  vec4f emax( const vec4f &a, const vec4f &b );
  vec4f sgn( const vec4f &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx

// Float types: the avx code (with AVX2, FMA and AVX-512 branches) from the avx level; the sse code
// (with SSE4 and FMA branches) at v1 and v2; the neon code on ARM64; else the scalar code.
#if defined( VECMATH_HAS_AVX )

// mat2f from the avx level up: the whole matrix in one xmm, [ m00 m01 m10 m11 ], as at the sse
// levels (a 2x2 fills one xmm, so there is no width to gain). The same code as sse/mat2f_sse.inl,
// with FMA where the level has it, as the scalar version on an FMA build.

namespace styx {

  inline mat2f::mat2f( fp32 v ) { _m.s = _mm_set1_ps( v ); }

  // clang-format off
  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    _m.s = _mm_setr_ps( m00, m01, m10, m11 );
  }
  // clang-format on

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) { _m.s = _mm_movelh_ps( r0.s, r1.s ); }

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) { _m.s = _mm_movelh_ps( r0, r1 ); }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.s = _mm_movelh_ps( helpers::cvt_m128( r0 ), helpers::cvt_m128( r1 ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _m.s = o._m.s;
    return *this;
  }

  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _m.s = _mm_add_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _m.s = _mm_sub_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    _m.s = helpers::m2f_product( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( fp32 o ) {
    _m.s = _mm_mul_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    _m.s = _mm_div_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const {
    vec2f r;
    r.s = helpers::m2f_row( _m.s, n );
    return r;
  }

  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }

  // NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpeq_ps( a._m.s, b._m.s ) ) == 0xF;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpneq_ps( a._m.s, b._m.s ) ) != 0;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0).
  inline mat2f operator-( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_xor_ps( m._m.s, _mm_set1_ps( -0.0f ) );
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_add_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_sub_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = helpers::m2f_product( a._m.s, b._m.s );
    return r;
  }

  // Element j of v * m is v0 m[0][j] + v1 m[1][j], as in the scalar version (with FMA
  // fmadd( v0, m[0][j], v1 m[1][j] )): v0 and v1 broadcast, times the rows [ m00 m01 0 0 ] and
  // [ m10 m11 0 0 ], loaded as 8 bytes each (they only need the matrix, so a chain through v waits
  // for one shuffle, the products and the sum, and the rows take no shuffle). z and w are v0 0 + v1
  // 0, -0 or NaN for negative or infinite elements, so they are cleared to +0.
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    __m128 m0 = helpers::m2f_row_load( m._m.a, 0 );                    // [ m00 m01 0 0 ]
    __m128 m1 = helpers::m2f_row_load( m._m.a, 1 );                    // [ m10 m11 0 0 ]
    __m128 x0 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 x1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
#if defined( VECMATH_HAS_FMA )
    __m128 sum = _mm_fmadd_ps( x0, m0, _mm_mul_ps( x1, m1 ) );
#else
    __m128 sum = _mm_add_ps( _mm_mul_ps( x0, m0 ), _mm_mul_ps( x1, m1 ) );
#endif
    vec2f r;
    r.s = helpers::keep_xy_ps( sum );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i][0], v0, m[i][1] v1 ), as in the scalar version: the matrix
  // times [ v0 v1 v0 v1 ], each odd product moved under the even element before it and added to
  // that element's fused product; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 vv  = _mm_movelh_ps( v.s, v.s );                         // [ v0 v1 v0 v1 ]
    __m128 p   = _mm_mul_ps( m._m.s, vv );                          // [ p00 p01 p10 p11 ]
    __m128 odd = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 3, 3, 1, 1 ) ); // [ p01 p01 p11 p11 ]
    __m128 sum = _mm_fmadd_ps( m._m.s, vv, odd );                   // [ r0 .. r1 .. ]
    vec2f  r;
    r.s = _mm_shuffle_ps( sum, _mm_setzero_ps(), _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ r0 r1 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i][0] v0 + m[i][1] v1: the matrix times [ v0 v1 v0 v1 ], then the
  // even and odd products added, as in the scalar version; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 p    = _mm_mul_ps( m._m.s, vv );                             // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }
#endif

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    mat2f r;
    r._m.s = _mm_mul_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &v ) {
    mat2f r;
    r._m.s = _mm_div_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 3, 1, 2, 0 ) ); // [ m00 m10 m01 m11 ]
    return r;
  }

  inline fp32 determinant( const mat2f &m ) { return _mm_cvtss_f32( helpers::m2f_det( m._m.s ) ); }

  // [ m11 -m01 ; -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2f inverse( const mat2f &m ) {
    __m128 det = helpers::m2f_det( m._m.s );
    det        = _mm_shuffle_ps( det, det, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 adj = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 0, 2, 1, 3 ) ); // [ m11 m01 m10 m00 ]
    adj        = _mm_xor_ps( adj, _mm_setr_ps( 0.0f, -0.0f, -0.0f, 0.0f ) );
    mat2f r;
    r._m.s = _mm_div_ps( adj, det );
    return r;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_mul_ps( a._m.s, b._m.s );
    return r;
  }

} // namespace styx

// mat3f from the avx level up: rows 0 and 1 in one ymm, [ r0 | r1 ], row 2 in an xmm below v4,
// the whole matrix in one zmm at v4 (avx::mat3f_regs), w +0 in every row. Every operation that
// writes a matrix stores it whole, as the whole-matrix loads read it
// (avx/helpers/mat3f_avx_helpers.inl says why); determinant, m * v, v * m and, below v4, transpose
// and inverse read rows with 16-byte loads inside it. At v4 transpose and inverse (and m * v on
// MSVC) work on the whole matrix in its zmm: MSVC keeps a mat3f value in a zmm, and every row read
// was a vextractf32x4 (chains, MSVC v4: polar decomposition 19.1 -> 11.1 ns, normal matrix
// 6.3 -> 4.2; clang polar 14.7 -> 9.7). A row written through operator()( n ) is a
// 16-byte store: correct, but the next whole-matrix load waits for it. Same bits as
// sse/mat3f_sse.inl.


// The helpers of avx/mat3f_avx.inl: a mat3f as rows 0 and 1 in one ymm, [ r0 | r1 ], and row 2 in
// an xmm below v4, and as one zmm [ r0 | r1 | r2 | padding ] at v4; w is +0 in every row, and the
// padding +0. Namespace styx::avx, not part of the API.
//
// Every operation that writes a mat3f stores it the way the whole-matrix loads read it: below v4
// rows 0 and 1 with one 32-byte store and row 2 with one 16-byte store, at v4 all 64 bytes with
// one zmm store. A load takes its data straight from a pending store only when one store wrote
// all of it: a 32-byte load of rows written by two 16-byte stores waits (explorations/avx_float:
// a * b after a negation that stored three rows, 1.96 against 5.76 ns), and so does a zmm load of
// a matrix written by a 32-byte and a 16-byte store (explorations/wide_aligned: 4-7 ns). Single
// rows, and rows 0-1, are read with narrower loads inside those stores, which don't wait.
//
// The zmm layout at v4 (explorations/wide_aligned): a + b 0.41 -> 0.21 ns, a * b 0.78 -> 0.51.
// The padding goes through the element-wise arithmetic; every writer keeps it +0 (the and-masks
// below clear it with w), so it never holds a denormal.
namespace styx {
  namespace avx {

#if defined( VECMATH_HAS_AVX512 )
    struct mat3f_regs {
      __m512 z; // [ r0 | r1 | r2 | padding ]
    };
#else
    struct mat3f_regs {
      __m256 r01; // [ r0 | r1 ]
      __m128 r2;
    };
#endif

    // Rows 0 and 1 of m (mat3f is 64-byte aligned; helpers::assume_aligned says why the intrinsic
    // is the unaligned one).
    inline __m256 m3f_load01( const mat3f &m ) {
      return _mm256_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
    }

    // The whole matrix.
    inline mat3f_regs m3f_load( const mat3f &m ) {
      mat3f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
#else
      r.r01 = m3f_load01( m );
      r.r2  = m._r[2].s;
#endif
      return r;
    }

    // r01 = [ r0 | r1 ] and r2 put together (padding +0).
    inline mat3f_regs m3f_regs_of( const __m256 &r01, const __m128 &r2 ) {
      mat3f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_insertf32x8( _mm512_castps256_ps512( r01 ), _mm256_zextps128_ps256( r2 ), 1 );
#else
      r.r01 = r01;
      r.r2  = r2;
#endif
      return r;
    }

    // Stores r into m whole.
    inline void m3f_store( mat3f &m, const mat3f_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      _mm512_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.z );
#else
      _mm256_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.r01 );
      _mm_store_ps( m._r[2].a, r.r2 );
#endif
    }

    // Stores r01 = [ r0 | r1 ] and r2 into m.
    inline void m3f_store( mat3f &m, const __m256 &r01, const __m128 &r2 ) {
      m3f_store( m, m3f_regs_of( r01, r2 ) );
    }

    // A new matrix stored from r, or from r01 and r2.
    inline mat3f m3f_result( const mat3f_regs &r ) {
      mat3f m;
      m3f_store( m, r );
      return m;
    }

    inline mat3f m3f_result( const __m256 &r01, const __m128 &r2 ) {
      mat3f m;
      m3f_store( m, r01, r2 );
      return m;
    }

    // Element-wise a + b, a - b, a b, a / b, a & b and a ^ b on the whole matrix, padding included.
#if defined( VECMATH_HAS_AVX512 )
    inline mat3f_regs m3f_regs_z( const __m512 &z ) {
      mat3f_regs r;
      r.z = z;
      return r;
    }

    inline mat3f_regs m3f_add( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_add_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_sub( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_sub_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_mul( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_mul_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_div( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_div_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_and( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_and_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_xor( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_xor_ps( a.z, b.z ) );
    }

    // s in every element.
    inline mat3f_regs m3f_set1( fp32 s ) { return m3f_regs_z( _mm512_set1_ps( s ) ); }

    // All ones in x, y and z of every row, +0 in w and the padding (and-mask).
    inline mat3f_regs m3f_mask_xyz_regs() {
      return m3f_regs_z( _mm512_castsi512_ps(
        _mm512_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0, -1, -1, -1, 0, 0, 0, 0, 0 )
      ) );
    }

    // -0 in x, y and z of every row, +0 in w and the padding (xor flips the signs).
    inline mat3f_regs m3f_signs_xyz() {
      const int s = (int)0x80000000;
      return m3f_regs_z(
        _mm512_castsi512_ps( _mm512_setr_epi32( s, s, s, 0, s, s, s, 0, s, s, s, 0, 0, 0, 0, 0 ) )
      );
    }
#else
    inline mat3f_regs m3f_regs_y( const __m256 &r01, const __m128 &r2 ) {
      mat3f_regs r;
      r.r01 = r01;
      r.r2  = r2;
      return r;
    }

    inline mat3f_regs m3f_add( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_add_ps( a.r01, b.r01 ), _mm_add_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_sub( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_sub_ps( a.r01, b.r01 ), _mm_sub_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_mul( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_mul_ps( a.r01, b.r01 ), _mm_mul_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_div( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_div_ps( a.r01, b.r01 ), _mm_div_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_and( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_and_ps( a.r01, b.r01 ), _mm_and_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_xor( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_xor_ps( a.r01, b.r01 ), _mm_xor_ps( a.r2, b.r2 ) );
    }

    // s in every element.
    inline mat3f_regs m3f_set1( fp32 s ) {
      return m3f_regs_y( _mm256_set1_ps( s ), _mm_set1_ps( s ) );
    }

    // All ones in x, y and z of every row, +0 in w (and-mask).
    inline mat3f_regs m3f_mask_xyz_regs() {
      return m3f_regs_y(
        _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0 ) ),
        helpers::mask_xyz_ps()
      );
    }

    // -0 in x, y and z of every row, +0 in w (xor flips the signs).
    inline mat3f_regs m3f_signs_xyz() {
      __m128 sign = helpers::signs_xyz_ps();
      return m3f_regs_y( _mm256_set_m128( sign, sign ), sign );
    }
#endif

    // [ r0 | r1 ].
    inline __m256 m3f_from_rows( const __m128 &r0, const __m128 &r1 ) {
      return _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
    }

    // All ones in x, y and z of both rows, +0 in w (and-mask for the unused lane).
    inline __m256 m3f_mask_xyz() {
      return _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0 ) );
    }

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN
    // for negative or infinite elements, so it is cleared to +0. Lanes below: x is [ x0 x1 x2 .. ],
    // row k of b is b[k] = [ bk0 bk1 bk2 0 ].
    inline __m128 mat3f_row( const __m128 &x, const mat3f &b ) {
      __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
      __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
      __m128 x2 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ x2 x2 x2 x2 ]
#if defined( VECMATH_HAS_FMA )
      __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
      sum        = _mm_fmadd_ps( x2, b._r[2].s, sum );
#else
      __m128 sum = _mm_mul_ps( x0, b._r[0].s );                    // x0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x1, b._r[1].s ) ); // + x1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
      __m128 mask = helpers::mask_xyz_ps();
      return _mm_and_ps( sum, mask ); // w = +0
    }

    // Rows 0 and 1 of a * b at once: each row of a times b as mat3f_row does, the two rows in the
    // two halves ( [ a00 x4 | a10 x4 ] times [ b0 | b0 ], and so on), 1.3-1.6 times the
    // throughput of two mat3f_row (explorations/avx_float).
    inline __m256 m3f_product01( const mat3f &a, const mat3f &b ) {
      __m256 ra = m3f_load01( a );               // [ a0 | a1 ]
      __m256 x0 = _mm256_permute_ps( ra, 0x00 ); // [ a00 x4 | a10 x4 ]
      __m256 x1 = _mm256_permute_ps( ra, 0x55 ); // [ a01 x4 | a11 x4 ]
      __m256 x2 = _mm256_permute_ps( ra, 0xAA ); // [ a02 x4 | a12 x4 ]
      __m256 b0 = _mm256_broadcast_ps( &b._r[0].s );
      __m256 b1 = _mm256_broadcast_ps( &b._r[1].s );
      __m256 b2 = _mm256_broadcast_ps( &b._r[2].s );
#if defined( VECMATH_HAS_FMA )
      __m256 sum = _mm256_fmadd_ps( x0, b0, _mm256_mul_ps( x1, b1 ) );
      sum        = _mm256_fmadd_ps( x2, b2, sum );
#else
      __m256 sum = _mm256_mul_ps( x0, b0 );
      sum        = _mm256_add_ps( sum, _mm256_mul_ps( x1, b1 ) );
      sum        = _mm256_add_ps( sum, _mm256_mul_ps( x2, b2 ) );
#endif
      return _mm256_and_ps( sum, m3f_mask_xyz() );
    }

#if defined( VECMATH_HAS_AVX512 )
    // a * b with all three rows of a in one zmm: each row times b as mat3f_row does, the rows in
    // the first three 128-bit blocks, the rows of b broadcast to every block from memory; w and
    // the padding cleared to +0.
    inline mat3f_regs m3f_product( const mat3f &a, const mat3f &b ) {
      __m512 ra  = m3f_load( a ).z;               // [ a0 | a1 | a2 | 0 ]
      __m512 x0  = _mm512_permute_ps( ra, 0x00 ); // [ ai0 x4 ] in block i
      __m512 x1  = _mm512_permute_ps( ra, 0x55 ); // [ ai1 x4 ]
      __m512 x2  = _mm512_permute_ps( ra, 0xAA ); // [ ai2 x4 ]
      __m512 b0  = _mm512_broadcast_f32x4( b._r[0].s );
      __m512 b1  = _mm512_broadcast_f32x4( b._r[1].s );
      __m512 b2  = _mm512_broadcast_f32x4( b._r[2].s );
      __m512 sum = _mm512_fmadd_ps( x0, b0, _mm512_mul_ps( x1, b1 ) );
      sum        = _mm512_fmadd_ps( x2, b2, sum );
      return m3f_and( m3f_regs_z( sum ), m3f_mask_xyz_regs() );
    }
#else
    // a * b: rows 0 and 1 in one ymm (m3f_product01), row 2 as mat3f_row.
    inline mat3f_regs m3f_product( const mat3f &a, const mat3f &b ) {
      return m3f_regs_of( m3f_product01( a, b ), mat3f_row( a._r[2].s, b ) );
    }
#endif

  } // namespace avx
} // namespace styx

namespace styx {

  inline mat3f::mat3f( fp32 s ) {
    avx::m3f_store( *this, _mm256_setr_ps( s, s, s, 0, s, s, s, 0 ), _mm_setr_ps( s, s, s, 0 ) );
  }

  // clang-format off
  inline mat3f::mat3f(
    fp32 m00, fp32 m01, fp32 m02,
    fp32 m10, fp32 m11, fp32 m12,
    fp32 m20, fp32 m21, fp32 m22
  ) {
    avx::m3f_store( *this, _mm256_setr_ps(
      m00, m01, m02, 0,
      m10, m11, m12, 0
    ), _mm_setr_ps(
      m20, m21, m22, 0
    ) );
  }
  // clang-format on

  inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
    __m256 r01 = _mm256_and_ps( avx::m3f_from_rows( r0.s, r1.s ), avx::m3f_mask_xyz() );
    avx::m3f_store( *this, r01, helpers::keep_xyz_ps( r2.s ) );
  }

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    __m256 r01 = _mm256_and_ps( avx::m3f_from_rows( r0, r1 ), avx::m3f_mask_xyz() );
    avx::m3f_store( *this, r01, helpers::keep_xyz_ps( r2 ) );
  }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    __m256 r01 = avx::m3f_from_rows( _mm256_cvtpd_ps( r0.s ), _mm256_cvtpd_ps( r1.s ) );
    avx::m3f_store(
      *this, _mm256_and_ps( r01, avx::m3f_mask_xyz() ),
      helpers::keep_xyz_ps( _mm256_cvtpd_ps( r2.s ) )
    );
  }

  // Copies are written as every other mat3f: without this, MSVC copies a mat3f as three 16-byte
  // moves, and the next whole-matrix load waits (benchmarks/mixed: a * b of a copied input, 1.06
  // against 3.83 ns).
  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    avx::m3f_store( *this, avx::m3f_load( o ) );
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    avx::m3f_store( *this, avx::m3f_load( o ) );
    return *this;
  }

  // Whole matrix: w and the padding are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f &mat3f::operator+=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_add( avx::m3f_load( *this ), avx::m3f_load( o ) ) );
    return *this;
  }

  inline mat3f &mat3f::operator-=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_sub( avx::m3f_load( *this ), avx::m3f_load( o ) ) );
    return *this;
  }

  // avx::m3f_product computes every row before anything is stored, so a *= a works.
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_product( *this, o ) );
    return *this;
  }

  // Whole matrix times or over s, w and the padding cleared to +0.
  inline mat3f &mat3f::operator*=( fp32 o ) {
    avx::mat3f_regs r = avx::m3f_mul( avx::m3f_load( *this ), avx::m3f_set1( o ) );
    avx::m3f_store( *this, avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
    return *this;
  }

  inline mat3f &mat3f::operator/=( fp32 o ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( *this ), avx::m3f_set1( o ) );
    avx::m3f_store( *this, avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
    return *this;
  }

  inline vec3f mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }

  inline void mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    return avx::m3f_result( _mm256_setr_ps( 1, 0, 0, 0, 0, 1, 0, 0 ), _mm_setr_ps( 0, 0, 1, 0 ) );
  }

  // All four lanes of every row, as the scalar version (w is +0 in both); NaN compares unequal.
  inline bool operator==( const mat3f &a, const mat3f &b ) {
    __m128 e0 = _mm_cmpeq_ps( a._r[0].s, b._r[0].s );
    __m128 e1 = _mm_cmpeq_ps( a._r[1].s, b._r[1].s );
    __m128 e2 = _mm_cmpeq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_and_ps( _mm_and_ps( e0, e1 ), e2 ) ) == 0xF;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    __m128 n0 = _mm_cmpneq_ps( a._r[0].s, b._r[0].s );
    __m128 n1 = _mm_cmpneq_ps( a._r[1].s, b._r[1].s );
    __m128 n2 = _mm_cmpneq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_or_ps( _mm_or_ps( n0, n1 ), n2 ) ) != 0;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x, y and z only: w stays +0.
  inline mat3f operator-( const mat3f &m ) {
    return avx::m3f_result( avx::m3f_xor( avx::m3f_load( m ), avx::m3f_signs_xyz() ) );
  }

  // Whole matrix: w and the padding are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_add( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_sub( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_product( a, b ) );
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.s = avx::mat3f_row( v.s, m );
    return r;
  }

#if defined( VECMATH_HAS_AVX512 ) && defined( _MSC_VER ) && !defined( __clang__ )
  // MSVC: as the FMA version below, with the columns from one vpermps of the whole matrix: reading
  // the rows one by one made MSVC extract them from the zmm it keeps a mat3f in (vextractf32x4),
  // and the shuffles of the 4x4 transpose came on top. clang reads the rows well, and the vpermps
  // made its m * v alone 1.5x slower (0.44 -> 0.65 ns), so it keeps the FMA version.
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    __m512  t   = _mm512_permutexvar_ps( idx, avx::m3f_load( m ).z ); // [ c0 | c1 | c2 | 0 ]
    __m128  c0  = _mm512_castps512_ps128( t );
    __m128  c1  = _mm512_extractf32x4_ps( t, 1 );
    __m128  c2  = _mm512_extractf32x4_ps( t, 2 );
    __m128  x   = _mm_broadcast_ss( &v.a[0] );
    __m128  y   = _mm_broadcast_ss( &v.a[1] );
    __m128  zz  = _mm_broadcast_ss( &v.a[2] );
    __m128  sum = _mm_fmadd_ps( c0, x, _mm_mul_ps( c1, y ) );
    sum         = _mm_fmadd_ps( c2, zz, sum );
    vec3f r;
    r.s = _mm_and_ps( sum, helpers::mask_xyz_ps() ); // w = +0
    return r;
  }
#elif defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].z, v.z, fmadd( m[i].x, v.x, m[i].y v.y ) ), as in the scalar
  // version: transpose m (with a zero fourth row) and multiply-add its columns by the elements of v
  // broadcast from memory, the same shuffles as transposing the products. w is 0 * v.x .., -0 or
  // NaN for negative or infinite elements, so it is cleared to +0.
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    __m128 c0   = _mm_movelh_ps( m01l, m2l );              // [ m00 m10 m20 0 ]
    __m128 c1   = _mm_movehl_ps( m2l, m01l );              // [ m01 m11 m21 0 ]
    __m128 c2   = _mm_movelh_ps( m01h, m2h );              // [ m02 m12 m22 0 ]
    __m128 x    = _mm_broadcast_ss( &v.a[0] );             // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_broadcast_ss( &v.a[1] );             // [ v1 v1 v1 v1 ]
    __m128 z    = _mm_broadcast_ss( &v.a[2] );             // [ v2 v2 v2 v2 ]
    __m128 sum  = _mm_fmadd_ps( c0, x, _mm_mul_ps( c1, y ) );
    sum         = _mm_fmadd_ps( c2, z, sum );
    __m128 mask = helpers::mask_xyz_ps();
    vec3f  r;
    r.s = _mm_and_ps( sum, mask ); // w = +0
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }
#endif

  // Whole matrix times or over s, or over b (each element as in the scalar version), w and the
  // padding cleared.
  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    avx::mat3f_regs r = avx::m3f_mul( avx::m3f_load( m ), avx::m3f_set1( v ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( m ), avx::m3f_set1( s ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

#if defined( VECMATH_HAS_AVX512 )
  // One vpermps on the whole matrix: w and the padding come from +0 lanes.
  inline mat3f transpose( const mat3f &m ) {
    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    return avx::m3f_result( avx::m3f_regs_z( _mm512_permutexvar_ps( idx, avx::m3f_load( m ).z ) ) );
  }
#else
  // The rows with a zero fourth row, transposed as a 4x4.
  inline mat3f transpose( const mat3f &m ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    __m128 t0   = _mm_movelh_ps( m01l, m2l );              // [ m00 m10 m20 0 ]
    __m128 t1   = _mm_movehl_ps( m2l, m01l );              // [ m01 m11 m21 0 ]
    __m128 t2   = _mm_movelh_ps( m01h, m2h );              // [ m02 m12 m22 0 ]
    return avx::m3f_result( avx::m3f_from_rows( t0, t1 ), t2 );
  }
#endif

  // The scalar version's chain, with rows [ a b c ] [ d e f ] [ g h i ]:
  //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
  // added in the same order (with FMA each product fused into the sum, the first into ( b f ) g).
  // The six products of two elements are made two at a time in lanes 0 and 1; the sum is serial,
  // in lane 0.
  inline fp32 determinant( const mat3f &m ) {
    __m128 r0 = m._r[0].s;                                           // [ a b .. ]
    __m128 r1 = m._r[1].s;                                           // [ d e .. ]
    __m128 r2 = m._r[2].s;                                           // [ g h .. ]
    __m128 ed = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ e d .. ]
    __m128 ba = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ b a .. ]
    __m128 hg = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ h g .. ]
    __m128 cc = _mm_set1_ps( m._r[0].z );                            // [ c c .. ]
    __m128 ff = _mm_set1_ps( m._r[1].z );                            // [ f f .. ]
    __m128 ii = _mm_set1_ps( m._r[2].z );                            // [ i i .. ]
    __m128 pa = _mm_mul_ps( r0, ed );                                // [ ae bd .. ]
    __m128 pb = _mm_mul_ps( cc, r1 );                                // [ cd ce .. ]
    __m128 pc = _mm_mul_ps( ba, ff );                                // [ bf af .. ]
    __m128 qc = _mm_mul_ps( pc, r2 );                                // [ bfg afh .. ]
#if defined( VECMATH_HAS_FMA )
    __m128 pa1 = _mm_shuffle_ps( pa, pa, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ bd .. ]
    __m128 pb1 = _mm_shuffle_ps( pb, pb, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ ce .. ]
    __m128 pc1 = _mm_shuffle_ps( pc, pc, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ af .. ]
    __m128 s   = _mm_fmadd_ss( pa, ii, qc );                          // ae i + bfg
    s          = _mm_fmadd_ss( pb, hg, s );                           // + cd h
    s          = _mm_fnmadd_ss( pb1, r2, s );                         // - ce g
    s          = _mm_fnmadd_ss( pa1, ii, s );                         // - bd i
    s          = _mm_fnmadd_ss( pc1, hg, s );                         // - af h
#else
    __m128 qa  = _mm_mul_ps( pa, ii );                                // [ aei bdi .. ]
    __m128 qb  = _mm_mul_ps( pb, hg );                                // [ cdh ceg .. ]
    __m128 qa1 = _mm_shuffle_ps( qa, qa, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ bdi .. ]
    __m128 qb1 = _mm_shuffle_ps( qb, qb, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ ceg .. ]
    __m128 qc1 = _mm_shuffle_ps( qc, qc, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ afh .. ]
    __m128 s   = _mm_add_ss( qa, qc );                                // aei + bfg
    s          = _mm_add_ss( qb, s );                                 // cdh + ..
    s          = _mm_sub_ss( s, qb1 );                                // - ceg
    s          = _mm_sub_ss( s, qa1 );                                // - bdi
    s          = _mm_sub_ss( s, qc1 );                                // - afh
#endif
    return _mm_cvtss_f32( s );
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version, with FMA fused as its dot and cross (det = fmadd( c0x, m00, c1x m10 ) +
  // c2x m20, rot2( a ) b - a rot2( b ) = fmsub( rot2( a ), b, a rot2( b ) )). With
  // rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. Rows 0 and 1 are divided in one ymm, as they are stored: with three xmm divisions
  // MSVC put the insert for the store between them, 5% slower (explorations/avx_float). aij below
  // is det times element ij of the inverse.
#if defined( VECMATH_HAS_AVX512 )
  // The same operations on the whole matrix in one zmm, the three rows at once: the neighbour rows
  // by block shuffles ([ r1 | r2 | r0 ] and [ r2 | r0 | r1 ]), rot2 within each block, the
  // determinant's products added block to block, and the transpose by one masked vpermps.
  inline mat3f inverse( const mat3f &m ) {
    __m512 z  = avx::m3f_load( m ).z;                                    // [ r0 | r1 | r2 | 0 ]
    __m512 a  = _mm512_shuffle_f32x4( z, z, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ r1 | r2 | r0 | 0 ]
    __m512 b  = _mm512_shuffle_f32x4( z, z, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ r2 | r0 | r1 | 0 ]
    __m512 ar = _mm512_permute_ps( a, _MM_SHUFFLE( 3, 1, 0, 2 ) );       // rot2 of each row
    __m512 br = _mm512_permute_ps( b, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m512 d  = _mm512_fmsub_ps( ar, b, _mm512_mul_ps( a, br ) );  // [ d0 | d1 | d2 | 0 ]
    __m512 c  = _mm512_permute_ps( d, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ c0 | c1 | c2 | 0 ]

    __m512 p   = _mm512_mul_ps( c, z ); // [ c0 r0 | c1 r1 | c2 r2 | 0 ]
    __m512 p1  = _mm512_shuffle_f32x4( p, p, _MM_SHUFFLE( 0, 0, 0, 1 ) ); // c1 r1 in block 0
    __m512 p2  = _mm512_shuffle_f32x4( p, p, _MM_SHUFFLE( 0, 0, 0, 2 ) ); // c2 r2 in block 0
    __m512 q   = _mm512_add_ps( _mm512_fmadd_ps( c, z, p1 ), p2 );        // [ det .. ]
    __m512 det = _mm512_broadcastss_ps( _mm512_castps512_ps128( q ) );
    det        = _mm512_mask_blend_ps( 0xF888, det, _mm512_set1_ps( 1.f ) ); // 1 in w and padding

    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    __m512  t   = _mm512_maskz_permutexvar_ps( 0x0777, idx, c ); // aij, +0 in w and padding
    return avx::m3f_result( avx::m3f_regs_z( _mm512_div_ps( t, det ) ) );
  }
#else
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

#if defined( VECMATH_HAS_FMA )
    __m128 d0 = _mm_fmsub_ps( r1_rot2, r2, _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_fmsub_ps( r2_rot2, r0, _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_fmsub_ps( r0_rot2, r1, _mm_mul_ps( r0, r1_rot2 ) );
#else
    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
#endif
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

#if defined( VECMATH_HAS_FMA )
    __m128 q01 = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
#else
    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
#endif
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );           // [ det .. .. .. ]
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ det det det det ]
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );      // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    __m256 i01  = _mm256_div_ps( avx::m3f_from_rows( a0, a1 ), avx::m3f_from_rows( det, det ) );
    return avx::m3f_result( i01, _mm_div_ps( a2, det ) );
  }
#endif

  // Whole matrix: w and the padding are +0 in both, and +0 +0 = +0.
  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_mul( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

} // namespace styx

// mat4f from the avx level up. AVX is the baseline here; AVX2 (with FMA) and AVX-512 change only
// the helpers in avx/helpers/mat4f_avx_helpers.inl, never the operations.
//
// Every operation writes a matrix whole, in the widest registers the level has: two ymm (two rows
// each) below v4, one zmm at v4, and reads it the same way. A load takes its data straight from a
// pending store only when one store wrote all of it: a 64-byte load of a matrix just written by
// four 16-byte stores waits about 6 ns until the stores reach the cache (explorations/mat4f_avx).
// determinant, which works on rows, reads them with four 16-byte loads instead: each lies inside
// the whole-matrix store, which never crosses a cache line (mat4f is 64-byte aligned), so it
// doesn't wait, and taking rows out of a zmm costs more (v4: determinant 1.5 -> 1.2 ns). inverse
// does the same below v4; at v4 it works on all four 2x2 blocks in one zmm and reads M whole
// (explorations/mat4_inverse_zmm).


// The helpers of avx/mat4f_avx.inl: a mat4f in the widest registers the level has (two ymm below
// v4, one zmm at v4) and the operations on it, so the mat4f operations are written once for every
// level. All the level branches are here. Namespace styx::avx, not part of the API: every avx
// level has them (the bodies differ by level).
namespace styx {

  namespace avx {
#if defined( VECMATH_HAS_AVX512 )
    struct mat4f_regs {
      __m512 z; // [ r0 | r1 | r2 | r3 ]
    };
#else
    struct mat4f_regs {
      __m256 lo; // [ r0 | r1 ]
      __m256 hi; // [ r2 | r3 ]
    };
#endif

    // Loads m whole (mat4f is 64-byte aligned; helpers::assume_aligned says why the intrinsics are
    // the unaligned ones).
    inline mat4f_regs m4_load( const mat4f &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
#else
      r.lo = _mm256_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
      r.hi = _mm256_loadu_ps( helpers::assume_aligned<32>( m._r[2].a ) );
#endif
      return r;
    }

    // Stores r into m whole.
    inline void m4_store( mat4f &m, const mat4f_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      _mm512_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.z );
#else
      _mm256_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.lo );
      _mm256_storeu_ps( helpers::assume_aligned<32>( m._r[2].a ), r.hi );
#endif
    }

    // A new matrix stored from r.
    inline mat4f m4_result( const mat4f_regs &r ) {
      mat4f m;
      m4_store( m, r );
      return m;
    }

    // s in every element.
    inline mat4f_regs m4_set1( fp32 s ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_set1_ps( s );
#else
      r.lo = _mm256_set1_ps( s );
      r.hi = r.lo;
#endif
      return r;
    }

    // The four rows put together.
    inline mat4f_regs m4_from_rows( __m128 r0, __m128 r1, __m128 r2, __m128 r3 ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m256 lo = _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
      __m256 hi = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r3, 1 );
      r.z       = _mm512_insertf32x8( _mm512_castps256_ps512( lo ), hi, 1 );
#else
      r.lo = _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
      r.hi = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r3, 1 );
#endif
      return r;
    }

    // Row K.
    template <int K> inline __m128 m4_row( const mat4f_regs &m ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_extractf32x4_ps( m.z, K );
#else
      const __m256 &half = K < 2 ? m.lo : m.hi;
      return K % 2 ? _mm256_extractf128_ps( half, 1 ) : _mm256_castps256_ps128( half );
#endif
    }

    // Row K in every row: [ mK | mK | mK | mK ].
    template <int K> inline mat4f_regs m4_row_everywhere( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_shuffle_f32x4( m.z, m.z, K * 0x55 );
#else
      const __m256 &half = K < 2 ? m.lo : m.hi;
      r.lo               = _mm256_permute2f128_ps( half, half, ( K % 2 ) * 0x11 );
      r.hi               = r.lo;
#endif
      return r;
    }

    // Element K of each row in all of that row: row i becomes [ miK miK miK miK ].
    template <int K> inline mat4f_regs m4_splat( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_permute_ps( m.z, K * 0x55 );
#else
      r.lo = _mm256_permute_ps( m.lo, K * 0x55 );
      r.hi = _mm256_permute_ps( m.hi, K * 0x55 );
#endif
      return r;
    }

    // v in every row: [ v | v | v | v ].
    inline mat4f_regs m4_vec_everywhere( __m128 v ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_broadcast_f32x4( v );
#else
      r.lo = _mm256_insertf128_ps( _mm256_castps128_ps256( v ), v, 1 );
      r.hi = r.lo;
#endif
      return r;
    }

    // Element i of v in all of row i: [ v0 v0 v0 v0 | v1 v1 v1 v1 | v2 .. | v3 .. ].
    inline mat4f_regs m4_vec_spread( __m128 v ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m512i index = _mm512_setr_epi32( 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3 );
      r.z           = _mm512_permutexvar_ps( index, _mm512_castps128_ps512( v ) );
#else
      __m256 vv = _mm256_insertf128_ps( _mm256_castps128_ps256( v ), v, 1 ); // [ v | v ]
      r.lo      = _mm256_permutevar_ps( vv, _mm256_setr_epi32( 0, 0, 0, 0, 1, 1, 1, 1 ) );
      r.hi      = _mm256_permutevar_ps( vv, _mm256_setr_epi32( 2, 2, 2, 2, 3, 3, 3, 3 ) );
#endif
      return r;
    }

    // Element-wise a + b, a - b and a * b.
    inline mat4f_regs m4_add( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_add_ps( a.z, b.z );
#else
      r.lo = _mm256_add_ps( a.lo, b.lo );
      r.hi = _mm256_add_ps( a.hi, b.hi );
#endif
      return r;
    }

    inline mat4f_regs m4_sub( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_sub_ps( a.z, b.z );
#else
      r.lo = _mm256_sub_ps( a.lo, b.lo );
      r.hi = _mm256_sub_ps( a.hi, b.hi );
#endif
      return r;
    }

    // -a element-wise: the sign flipped, so -( +0 ) = -0 as in the scalar version.
    inline mat4f_regs m4_neg( const mat4f_regs &a ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_xor_ps( a.z, _mm512_set1_ps( -0.f ) );
#else
      r.lo = _mm256_xor_ps( a.lo, _mm256_set1_ps( -0.f ) );
      r.hi = _mm256_xor_ps( a.hi, _mm256_set1_ps( -0.f ) );
#endif
      return r;
    }

    inline mat4f_regs m4_mul( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_mul_ps( a.z, b.z );
#else
      r.lo = _mm256_mul_ps( a.lo, b.lo );
      r.hi = _mm256_mul_ps( a.hi, b.hi );
#endif
      return r;
    }

    // a * b + c, fused with FMA (one rounding), else a product and a sum (two).
    inline mat4f_regs m4_mul_add( const mat4f_regs &a, const mat4f_regs &b, const mat4f_regs &c ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_fmadd_ps( a.z, b.z, c.z );
#elif defined( VECMATH_HAS_FMA )
      r.lo = _mm256_fmadd_ps( a.lo, b.lo, c.lo );
      r.hi = _mm256_fmadd_ps( a.hi, b.hi, c.hi );
#else
      r.lo = _mm256_add_ps( _mm256_mul_ps( a.lo, b.lo ), c.lo );
      r.hi = _mm256_add_ps( _mm256_mul_ps( a.hi, b.hi ), c.hi );
#endif
      return r;
    }

    // The transpose: row i becomes column i.
    inline mat4f_regs m4_transpose( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m512i index = _mm512_setr_epi32( 0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15 );
      r.z           = _mm512_permutexvar_ps( index, m.z );
#else
      // m =
      // A B C D
      // E F G H
      // I J K L
      // M N O P
      __m256 r02 = _mm256_permute2f128_ps( m.lo, m.hi, 0x20 );           // A B C D | I J K L
      __m256 r13 = _mm256_permute2f128_ps( m.lo, m.hi, 0x31 );           // E F G H | M N O P
      __m256 t0  = _mm256_unpacklo_ps( r02, r13 );                       // A E B F | I M J N
      __m256 t1  = _mm256_unpackhi_ps( r02, r13 );                       // C G D H | K O L P
      __m256 p   = _mm256_permute2f128_ps( t0, t1, 0x20 );               // A E B F | C G D H
      __m256 q   = _mm256_permute2f128_ps( t0, t1, 0x31 );               // I M J N | K O L P
      __m256 c02 = _mm256_shuffle_ps( p, q, _MM_SHUFFLE( 1, 0, 1, 0 ) ); // A E I M | C G K O
      __m256 c13 = _mm256_shuffle_ps( p, q, _MM_SHUFFLE( 3, 2, 3, 2 ) ); // B F J N | D H L P
      r.lo       = _mm256_permute2f128_ps( c02, c13, 0x20 );             // A E I M | B F J N
      r.hi       = _mm256_permute2f128_ps( c02, c13, 0x31 );             // C G K O | D H L P
#endif
      return r;
    }

    // The sum of each row, ( ( mi0 + mi1 ) + mi2 ) + mi3, as [ row 0 row 1 row 2 row 3 ].
    inline __m128 m4_row_sums( const mat4f_regs &m ) {
#if defined( VECMATH_HAS_AVX512 )
      mat4f_regs t = m4_transpose( m ); // column k of m in row k
      __m128     x = _mm512_castps512_ps128( t.z );
      __m128     s = _mm_add_ps( x, _mm512_extractf32x4_ps( t.z, 1 ) );
      s            = _mm_add_ps( s, _mm512_extractf32x4_ps( t.z, 2 ) );
      return _mm_add_ps( s, _mm512_extractf32x4_ps( t.z, 3 ) );
#else
      // Lanes below: m is [ m0 | m1 ], [ m2 | m3 ], mi = [ mix miy miz miw ].
      __m256 t0 = _mm256_unpacklo_ps( m.lo, m.hi ); // m0x m2x m0y m2y | m1x m3x m1y m3y
      __m256 t1 = _mm256_unpackhi_ps( m.lo, m.hi ); // m0z m2z m0w m2w | m1z m3z m1w m3w
      __m128 u0 = _mm256_castps256_ps128( t0 );     // m0x m2x m0y m2y
      __m128 u1 = _mm256_extractf128_ps( t0, 1 );   // m1x m3x m1y m3y
      __m128 v0 = _mm256_castps256_ps128( t1 );     // m0z m2z m0w m2w
      __m128 v1 = _mm256_extractf128_ps( t1, 1 );   // m1z m3z m1w m3w
      __m128 x  = _mm_unpacklo_ps( u0, u1 );        // m0x m1x m2x m3x
      __m128 y  = _mm_unpackhi_ps( u0, u1 );        // m0y m1y m2y m3y
      __m128 z  = _mm_unpacklo_ps( v0, v1 );        // m0z m1z m2z m3z
      __m128 w  = _mm_unpackhi_ps( v0, v1 );        // m0w m1w m2w m3w
      return _mm_add_ps( _mm_add_ps( _mm_add_ps( x, y ), z ), w );
#endif
    }

    // Whether every element of a equals the one in b (false where either is NaN).
    inline bool m4_all_equal( const mat4f_regs &a, const mat4f_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_cmp_ps_mask( a.z, b.z, _CMP_EQ_OQ ) == 0xffff;
#else
      __m256 eq = _mm256_and_ps(
        _mm256_cmp_ps( a.lo, b.lo, _CMP_EQ_OQ ), _mm256_cmp_ps( a.hi, b.hi, _CMP_EQ_OQ )
      );
      return _mm256_movemask_ps( eq ) == 0xff;
#endif
    }

    // Whether any element of a differs from the one in b (true where either is NaN).
    inline bool m4_any_not_equal( const mat4f_regs &a, const mat4f_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_cmp_ps_mask( a.z, b.z, _CMP_NEQ_UQ ) != 0;
#else
      __m256 ne = _mm256_or_ps(
        _mm256_cmp_ps( a.lo, b.lo, _CMP_NEQ_UQ ), _mm256_cmp_ps( a.hi, b.hi, _CMP_NEQ_UQ )
      );
      return _mm256_movemask_ps( ne ) != 0;
#endif
    }

  } // namespace avx

} // namespace styx

namespace styx {

  inline mat4f::mat4f( fp32 s ) { avx::m4_store( *this, avx::m4_set1( s ) ); }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    avx::m4_store( *this, avx::m4_from_rows(
      _mm_setr_ps( m00, m01, m02, m03 ),
      _mm_setr_ps( m10, m11, m12, m13 ),
      _mm_setr_ps( m20, m21, m22, m23 ),
      _mm_setr_ps( m30, m31, m32, m33 )
    ) );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0, r1, r2, r3 ) );
  }

  // Each row rounded from double, as ( fp32 ) does.
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    // clang-format off
    avx::m4_store( *this, avx::m4_from_rows(
      _mm256_cvtpd_ps( r0.s ),
      _mm256_cvtpd_ps( r1.s ),
      _mm256_cvtpd_ps( r2.s ),
      _mm256_cvtpd_ps( r3.s )
    ) );
    // clang-format on
  }

  // Copies are written as every other mat4f: the implicit copy constructor copies row by row
  // (MSVC: 32-byte moves even at v4), and the next whole-matrix load waits on the pieces.
  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    avx::m4_store( *this, avx::m4_load( o ) );
  }

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    avx::m4_store( *this, avx::m4_load( o ) );
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    avx::m4_store( *this, avx::m4_add( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    avx::m4_store( *this, avx::m4_sub( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4f &mat4f::operator*=( fp32 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator/=( fp32 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( 1 / o ) ) );
    return *this;
  }

  inline vec4f mat4f::operator()( uint32 n ) const { return *( (const vec4f *)&_r[n] ); }

  inline void mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm_setr_ps( 1, 0, 0, 0 ),
      _mm_setr_ps( 0, 1, 0, 0 ),
      _mm_setr_ps( 0, 0, 1, 0 ),
      _mm_setr_ps( 0, 0, 0, 1 )
    ) );
    // clang-format on
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return avx::m4_all_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    return avx::m4_result( avx::m4_neg( avx::m4_load( m ) ) );
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_add( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_sub( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3], for
  // all rows at once: each element of a broadcast within its row, times the matching row of b in
  // every row. Summed as ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3 below AVX2; from AVX2 fused as
  // fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ), as the scalar version with FMA
  // (explorations/mat4f_avx).
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    avx::mat4f_regs ra  = avx::m4_load( a );
    avx::mat4f_regs rb  = avx::m4_load( b );
    avx::mat4f_regs a1  = avx::m4_splat<1>( ra );          // ai1 in row i
    avx::mat4f_regs b1  = avx::m4_row_everywhere<1>( rb ); // b[1] in every row
    avx::mat4f_regs sum = avx::m4_mul( a1, b1 );           // ai1 * b[1]
    // clang-format off
    sum = avx::m4_mul_add( avx::m4_splat<0>( ra ), avx::m4_row_everywhere<0>( rb ), sum );
    sum = avx::m4_mul_add( avx::m4_splat<2>( ra ), avx::m4_row_everywhere<2>( rb ), sum );
    sum = avx::m4_mul_add( avx::m4_splat<3>( ra ), avx::m4_row_everywhere<3>( rb ), sum );
    // clang-format on
    return avx::m4_result( sum );
  }

#if defined( VECMATH_HAS_FMA )
  // v * m = fma( v3, m[3], fma( v2, m[2], fma( v0, m[0], v1 m[1] ) ) ) as in the scalar version:
  // each element of v broadcast and multiply-added with a whole row of m. clang turns the shuffles
  // into broadcasts from memory, 8 loads with the rows: slower than without FMA when m comes from
  // memory each call (0.54 -> 0.73 ns at v3); MSVC keeps them (0.53 -> 0.46 ns, broadcasts from
  // memory 0.73).
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    __m128 x   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_fmadd_ps( x, m._r[0].s, _mm_mul_ps( y, m._r[1].s ) );
    sum        = _mm_fmadd_ps( z, m._r[2].s, sum );
    sum        = _mm_fmadd_ps( w, m._r[3].s, sum );
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ) as in the scalar
  // version: an FMA needs its factors in the transposed layout, so m is transposed (instead of the
  // products, as without FMA) and its columns are multiply-added with the elements of v broadcast
  // from memory.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    avx::mat4f_regs mm = avx::m4_load( m );
#if defined( VECMATH_HAS_AVX512 )
    avx::mat4f_regs t  = avx::m4_transpose( mm ); // column k in row k
    __m128          c0 = avx::m4_row<0>( t );     // [ m00 m10 m20 m30 ]
    __m128          c1 = avx::m4_row<1>( t );     // [ m01 m11 m21 m31 ]
    __m128          c2 = avx::m4_row<2>( t );     // [ m02 m12 m22 m32 ]
    __m128          c3 = avx::m4_row<3>( t );     // [ m03 m13 m23 m33 ]
#else
    // Lanes below: m is [ m0 | m1 ], [ m2 | m3 ], mi = [ mi0 mi1 mi2 mi3 ].
    __m256 t0 = _mm256_unpacklo_ps( mm.lo, mm.hi ); // m00 m20 m01 m21 | m10 m30 m11 m31
    __m256 t1 = _mm256_unpackhi_ps( mm.lo, mm.hi ); // m02 m22 m03 m23 | m12 m32 m13 m33
    __m128 u0 = _mm256_castps256_ps128( t0 );       // m00 m20 m01 m21
    __m128 u1 = _mm256_extractf128_ps( t0, 1 );     // m10 m30 m11 m31
    __m128 w0 = _mm256_castps256_ps128( t1 );       // m02 m22 m03 m23
    __m128 w1 = _mm256_extractf128_ps( t1, 1 );     // m12 m32 m13 m33
    __m128 c0 = _mm_unpacklo_ps( u0, u1 );          // m00 m10 m20 m30
    __m128 c1 = _mm_unpackhi_ps( u0, u1 );          // m01 m11 m21 m31
    __m128 c2 = _mm_unpacklo_ps( w0, w1 );          // m02 m12 m22 m32
    __m128 c3 = _mm_unpackhi_ps( w0, w1 );          // m03 m13 m23 m33
#endif
    __m128 x   = _mm_broadcast_ss( &v.a[0] ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_broadcast_ss( &v.a[1] ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_broadcast_ss( &v.a[2] ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_broadcast_ss( &v.a[3] ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_mul_ps( c1, y );
    sum        = _mm_fmadd_ps( c0, x, sum );
    sum        = _mm_fmadd_ps( c2, z, sum );
    sum        = _mm_fmadd_ps( c3, w, sum );
    vec4f r;
    r.s = sum;
    return r;
  }
#else
  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: row k of m times v.k, all rows in
  // one product, then the rows added in the same order as the scalar version.
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    avx::mat4f_regs p   = avx::m4_mul( avx::m4_load( m ), avx::m4_vec_spread( v.s ) );
    __m128          sum = _mm_add_ps( avx::m4_row<0>( p ), avx::m4_row<1>( p ) );
    sum                 = _mm_add_ps( sum, avx::m4_row<2>( p ) );
    sum                 = _mm_add_ps( sum, avx::m4_row<3>( p ) );
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): every row times v in one product, then each row's sum,
  // ( ( pix + piy ) + piz ) + piw as in the scalar version.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    avx::mat4f_regs p = avx::m4_mul( avx::m4_load( m ), avx::m4_vec_everywhere( v.s ) );
    vec4f           r;
    r.s = avx::m4_row_sums( p );
    return r;
  }
#endif

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( v ) ) );
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    return avx::m4_result( avx::m4_mul( avx::m4_set1( v ), avx::m4_load( m ) ) );
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( 1 / s ) ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    return avx::m4_result( avx::m4_transpose( avx::m4_load( m ) ) );
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // With FMA every minor and product pair fuses as in the scalar version. Accuracy measured
  // against the scalar version: explorations/mat4_determinant; plain against fused:
  // explorations/fma.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    __m128 r0 = _mm_loadu_ps( M._r[0].a ); // [ m00 m01 m02 m03 ]
    __m128 r1 = _mm_loadu_ps( M._r[1].a ); // [ m10 m11 m12 m13 ]
    __m128 r2 = _mm_loadu_ps( M._r[2].a ); // [ m20 m21 m22 m23 ]
    __m128 r3 = _mm_loadu_ps( M._r[3].a ); // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = helpers::mul_sub_ps( r0, r1_rot, _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = helpers::mul_sub_ps( r2, r3_rot, _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = helpers::mul_sub_ps( r02_lo, r13_hi, _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
#if defined( VECMATH_HAS_FMA )
    // |M| = fma( a23, b01, s0 ) + fma( a03, b12, s1 ), s0 = fmsub( a01, b23, a02 b13 ) and s1 the
    // same: lanes 2 and 3 of a and b_neg are multiply-added into lanes 0 and 1.
    __m128 s     = _mm_fmsub_ps( a, b_neg, cc );                      // [ s0 s1 .. .. ]
    __m128 a_hi  = _mm_movehl_ps( a, a );                             // [ a23 a30 .. .. ]
    __m128 b_hi  = _mm_movehl_ps( b_neg, b_neg );                     // [ b01 -b12 .. .. ]
    __m128 t     = _mm_fmadd_ps( a_hi, b_hi, s );                     // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
#else
    __m128 p    = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 low2 = helpers::mask_xy_ps();
    __m128 q    = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
#endif
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse. With FMA every a b - c d, a b + c d and block
  // element fuses as in the scalar version. |M| is formed where x and z already hold x2 x3 and
  // z2 z3, and the rows before 1 / |M| is ready, which keeps shuffles off the critical path
  // (explorations/mat4_inverse_path).
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
#if defined( VECMATH_HAS_AVX512 )
  // At v4 all four blocks sit in one zmm, one per 128-bit lane, so each step below works on four
  // blocks at once: 1.6-1.7x the throughput of the version after #else with the same bits
  // (explorations/mat4_inverse_zmm). It reads M whole, as the other operations do at v4. The
  // lane-crossing permutes (about 3 cycles) are kept off the critical path where they can be: the
  // shuffled inputs of D#C and A#B come from m, |M| takes x2 x3 and z2 z3 in the lanes they are
  // in, and the rows are formed while 1 / |M| is computed (explorations/mat4_inverse_path).
  inline mat4f inverse( const mat4f &M ) {
    __m512 m = avx::m4_load( M ).z; // [ r0 | r1 | r2 | r3 ]

    // The blocks in the orders the steps below need, each from m in one permute. In m, A is
    // elements 0 1 4 5, B 2 3 6 7, C 8 9 12 13 and D 10 11 14 15.
    // clang-format off
    __m512 abcd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  2, 3, 6, 7,  8, 9, 12, 13,  10, 11, 14, 15 ), m );
    __m512 cbcb = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 8, 9, 12, 13,  2, 3, 6, 7,  8, 9, 12, 13,  2, 3, 6, 7 ), m );
    __m512 bdac = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 2, 3, 6, 7,  10, 11, 14, 15,  0, 1, 4, 5,  8, 9, 12, 13 ), m );
    __m512 acbd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  8, 9, 12, 13,  2, 3, 6, 7,  10, 11, 14, 15 ), m );
    // [ D | A | D | A ] shuffled by 3 3 0 0 and 1 1 2 2, and cbcb by 2 3 0 1, for D#C and A#B
    __m512 a3300 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 15, 15, 10, 10,  5, 5, 0, 0,  15, 15, 10, 10,  5, 5, 0, 0 ), m );
    __m512 a1122 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 11, 11, 14, 14,  1, 1, 4, 4,  11, 11, 14, 14,  1, 1, 4, 4 ), m );
    __m512 b2301 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 12, 13, 8, 9,  6, 7, 2, 3,  12, 13, 8, 9,  6, 7, 2, 3 ), m );
    // clang-format on

    // The blocks' determinants x0 x3 - x1 x2: [ |A| x4 | |B| x4 | |C| x4 | |D| x4 ]
    __m512 x3210 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ x3 x2 x1 x0 ]
    __m512 x1032 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ x1 x0 x3 x2 ]
    __m512 x2301 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ x2 x3 x0 x1 ]
    __m512 dets  = _mm512_fmsub_ps( abcd, x3210, _mm512_mul_ps( x1032, x2301 ) );
    dets         = _mm512_permute_ps( dets, 0x00 );

    // [ D#C | A#B | D#C | A#B ], adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    __m512 adj = _mm512_fmsub_ps( a3300, cbcb, _mm512_mul_ps( a1122, b2301 ) );

    // The four products [ B(D#C) | D(A#B)# | A(D#C)# | C(A#B) ]. With b = adj's lane,
    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ] and
    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]: they differ only in the
    // first factor's b shuffle and in the sign, and a b - p = a b + ( -p ) to the bit, so the
    // middle lanes take [ b3 b0 b3 b0 ] where the others take [ b0 b3 b0 b3 ], and negate p.
    // clang-format off
    __m512i b_sel  = _mm512_setr_epi32( 0, 3, 0, 3,  3, 0, 3, 0,  3, 0, 3, 0,  0, 3, 0, 3 );
    __m512  neg    = _mm512_setr_ps(
      0.f, 0.f, 0.f, 0.f,  -0.f, -0.f, -0.f, -0.f,  -0.f, -0.f, -0.f, -0.f,  0.f, 0.f, 0.f, 0.f );
    // clang-format on
    __m512 a1032    = _mm512_permute_ps( bdac, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 b2121    = _mm512_permute_ps( adj, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    __m512 b_first  = _mm512_permutevar_ps( adj, b_sel );
    __m512 p        = _mm512_xor_ps( _mm512_mul_ps( a1032, b2121 ), neg );
    __m512 products = _mm512_fmadd_ps( bdac, b_first, p );

    // [ X | Y | Z | W ] = [ |D|A | |B|C | |C|B | |A|D ] - the products
    __m512 det_dbca = _mm512_shuffle_f32x4( dets, dets, _MM_SHUFFLE( 0, 2, 1, 3 ) );
    __m512 xyzw     = _mm512_fmsub_ps( det_dbca, acbd, products );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // fused as in the version after #else: the halves in lanes 3 and 11, with row 0 shuffled
    // beforehand to [ . . -m01 m00 ] in X's lane and [ . . -m03 m02 ] in Z's
    // clang-format off
    __m512 r0_xz = _mm512_mul_ps(
      _mm512_permutexvar_ps( _mm512_setr_epi32( 0, 0, 1, 0,  0, 0, 0, 0,  0, 0, 3, 2,  0, 0, 0, 0 ), m ),
      _mm512_setr_ps( 1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f,  1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f ) );
    // clang-format on
    __m512 t = _mm512_mul_ps( r0_xz, xyzw ); // lanes 2 and 10: -m01 x2, -m03 z2
    __m512 u = _mm512_fmadd_ps( r0_xz, xyzw, _mm512_permute_ps( t, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m512 det_m = _mm512_add_ps(
      _mm512_permutexvar_ps( _mm512_set1_epi32( 3 ), u ),
      _mm512_permutexvar_ps( _mm512_set1_epi32( 11 ), u )
    ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 | z3 z1 w3 w1 | z2 z0 w2 w0 ], which swap x0 and x3 and
    // so on, then each element times its adjugate sign / |M| (X's signs are [ 1 -1 -1 1 ])
    // clang-format off
    __m512i rows      = _mm512_setr_epi32( 3, 1, 7, 5,  2, 0, 6, 4,  11, 9, 15, 13,  10, 8, 14, 12 );
    __m512  adj_signs = _mm512_setr_ps(
      1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f,  1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f );
    // clang-format on
    avx::mat4f_regs r;
    r.z = _mm512_mul_ps( _mm512_permutexvar_ps( rows, xyzw ), _mm512_div_ps( adj_signs, det_m ) );
    return avx::m4_result( r );
  }
#else
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = _mm_loadu_ps( M._r[0].a ); // [ m00 m01 m02 m03 ]
    __m128 r1 = _mm_loadu_ps( M._r[1].a ); // [ m10 m11 m12 m13 ]
    __m128 r2 = _mm_loadu_ps( M._r[2].a ); // [ m20 m21 m22 m23 ]
    __m128 r3 = _mm_loadu_ps( M._r[3].a ); // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 );   // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 );   // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 );   // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 );   // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    // [ |A| |B| |C| |D| ]
    __m128 det_sub = helpers::mul_sub_ps( r02_even, r13_odd, _mm_mul_ps( r02_odd, r13_even ) );
    __m128 det_a   = _mm_shuffle_ps( det_sub, det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m128 det_b   = _mm_shuffle_ps( det_sub, det_sub, 0x55 ); // [ |B| |B| |B| |B| ]
    __m128 det_c   = _mm_shuffle_ps( det_sub, det_sub, 0xAA ); // [ |C| |C| |C| |C| ]
    __m128 det_d   = _mm_shuffle_ps( det_sub, det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = helpers::mat2_adj_mul( D, C );
    __m128 a_b = helpers::mat2_adj_mul( A, B );
    __m128 x   = helpers::mul_sub_ps( det_d, A, helpers::mat2_mul( B, d_c ) );
    __m128 y   = helpers::mul_sub_ps( det_b, C, helpers::mat2_mul_adj( D, a_b ) );
    __m128 z   = helpers::mul_sub_ps( det_c, B, helpers::mat2_mul_adj( A, d_c ) );
    __m128 w   = helpers::mul_sub_ps( det_a, D, helpers::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 )
    // (without FMA m00 x3 + -m01 x2 and so on), in lane 3, with row 0 shuffled beforehand to
    // [ . . -m01 m00 ] for x and [ . . -m03 m02 ] for z, then broadcast
    __m128 signs = _mm_setr_ps( 1.f, 1.f, -1.f, 1.f );
    __m128 r0_x  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 1, 0, 0 ) ), signs );
    __m128 r0_z  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 3, 0, 0 ) ), signs );
    __m128 t_x   = _mm_mul_ps( r0_x, x ); // lane 2: -m01 x2
    __m128 t_z   = _mm_mul_ps( r0_z, z ); // lane 2: -m03 z2
    __m128 u_x =
      helpers::mul_add_ps( r0_x, x, _mm_shuffle_ps( t_x, t_x, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 u_z =
      helpers::mul_add_ps( r0_z, z, _mm_shuffle_ps( t_z, t_z, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 s     = _mm_add_ps( u_x, u_z );
    __m128 det_m = _mm_shuffle_ps( s, s, 0xFF ); // [ |M| |M| |M| |M| ]

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m128 rdet_odd = _mm_div_ps( _mm_setr_ps( 1.f, -1.f, 1.f, -1.f ), det_m );
    __m128 rdet_evn = _mm_shuffle_ps( rdet_odd, rdet_odd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

} // namespace styx


// Dot products in lane 0, in the scalar formulas' order and fusion: the double types', and the
// float types' with FMA (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // The double types' dot products for the avx code, in lane 0, in the scalar formulas' order and
    // fusion: the first two products added as fmadd( a0, b0, a1 * b1 ) with VECMATH_HAS_FMA (plain
    // without it), the further products added plain. Fusing those too (a chain of FMAs) needs every
    // element of a and b in lane 0 and made dot 40-60% slower at v3 (explorations/fma).

    // a0 b0 + a1 b1, given the products p = [ p0 p1 ] of a = [ a0 a1 ] and b = [ b0 b1 ].
    inline __m128d sum2_sd( const __m128d &a, const __m128d &b, const __m128d &p ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_sd( a, b, _mm_unpackhi_pd( p, p ) ); // [ a0 b0 + p1 .. ]
#else
      (void)a; // the factors are only needed for the FMA
      (void)b;
      return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); // [ p0 + p1 .. ]
#endif
    }

    // a0 b0 + a1 b1.
    inline __m128d dot2_sd( const __m128d &a, const __m128d &b ) {
      __m128d x = a, y = b; // see dot3_sd
      return sum2_sd( x, y, _mm_mul_pd( x, y ) );
    }

    // ( a0 b0 + a1 b1 ) + a2 b2 of the first three lanes.
    // a and b are copied first: on the references MSVC loads them again for the FMA, two more loads
    // per dot, which made the bench's dot 40% slower.
    inline __m128d dot3_sd( const __m256d &a, const __m256d &b ) {
      __m256d x = a, y = b;
      __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 0 ]
      __m128d lo = _mm256_castpd256_pd128( p );
      __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
      return _mm_add_sd( s, _mm256_extractf128_pd( p, 1 ) ); // ( p0+p1 ) + p2
    }

    // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3, the order of sum4_sd.
    inline __m128d dot4_sd( const __m256d &a, const __m256d &b ) {
      __m256d x = a, y = b;               // see dot3_sd
      __m256d p  = _mm256_mul_pd( x, y ); // [ p0 p1 p2 p3 ]
      __m128d lo = _mm256_castpd256_pd128( p );
      __m128d hi = _mm256_extractf128_pd( p, 1 );
      __m128d s  = sum2_sd( _mm256_castpd256_pd128( x ), _mm256_castpd256_pd128( y ), lo );
      s          = _mm_add_sd( s, hi );                  // ( p0+p1 )+p2
      return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) ); // ( ( p0+p1 )+p2 )+p3
    }

#if defined( VECMATH_HAS_FMA )
    // The float types' dot products with FMA, in lane 0, fused as the scalar formulas are: each sum
    // of two products as fmadd( a, b, c * d ). Without FMA the float avx code computes the same
    // sums unfused. a and b are copied first, as in dot3_sd.

    // fmadd( a0, b0, a1 * b1 ).
    inline __m128 dot2_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                     // [ p0 p1 p2 p3 ]
      return _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
    }

    // fmadd( a0, b0, a1 * b1 ) + a2 * b2.
    inline __m128 dot3_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
      __m128 s = _mm_fmadd_ss( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. .. .. ]
      return _mm_add_ss( s, _mm_movehl_ps( p, p ) );         // [ .. + p2 .. .. .. ]
    }

    // fmadd( a0, b0, a1 * b1 ) + fmadd( a2, b2, a3 * b3 ): the sum ( p0 + p1 ) + ( p2 + p3 ) with
    // each pair fused.
    inline __m128 dot4_ss( const __m128 &a, const __m128 &b ) {
      __m128 x = a, y = b;
      __m128 p = _mm_mul_ps( x, y );                         // [ p0 p1 p2 p3 ]
      __m128 s = _mm_fmadd_ps( x, y, _mm_movehdup_ps( p ) ); // [ a0 b0 + p1 .. a2 b2 + p3 .. ]
      return _mm_add_ss( s, _mm_movehl_ps( s, s ) );         // [ sum .. .. .. ]
    }
#endif

  } // namespace avx
} // namespace styx

// Internal helpers of avx/quatf_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated product, which gives the same
    // bits.
    //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
    // With VECMATH_HAS_FMA each pair is fused on its first product, as in the scalar code:
    // fmadd( ar, b, io ) + fmadd( aj', b', ko ), the permutes on b and the signs on the broadcast a
    // elements (-x * y is -( x * y ) exactly), except io's (- in lanes 1 and 3), which fmsubadd
    // applies (ar b - io there is the same rounding as ar b + ( -io )).
    inline __m128 quatf_mul( const quatf &a, const quatf &b ) {
      const __m128 sign_j = _mm_setr_ps( 0.f, 0.f, -0.f, -0.f );
      const __m128 sign_k = _mm_setr_ps( -0.f, 0.f, 0.f, -0.f );
#if defined( VECMATH_HAS_FMA )
      __m128 b_i = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) );       // br bk bj bi
      __m128 b_j = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) );       // bk br bi bj
      __m128 b_k = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 2, 3, 0, 1 ) );       // bj bi br bk
      __m128 io  = _mm_mul_ps( _mm_set_ps1( a.i ), b_i );                       // ir ik ij ii
      __m128 ko  = _mm_mul_ps( _mm_xor_ps( _mm_set_ps1( a.k ), sign_k ), b_k ); // -kj ki kr -kk
      __m128 s0  = _mm_fmsubadd_ps( _mm_set_ps1( a.r ), b.s, io ); // ro + io, - in lanes 1, 3
      __m128 s1  = _mm_fmadd_ps( _mm_xor_ps( _mm_set_ps1( a.j ), sign_j ), b_j, ko ); // jo + ko
      return _mm_add_ps( s0, s1 );
#else
      const __m128 sign_i = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );

      __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );               // ii ij ik ir
      __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );               // ji jj jk jr
      __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );               // ki kj kk kr
      __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );               // ri rj rk rr
      io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // ir ik ij ii
      jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // jk jr ji jj
      ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // kj ki kr kk
      io        = _mm_xor_ps( io, sign_i );                            // ir -ik ij -ii
      jo        = _mm_xor_ps( jo, sign_j );                            // jk jr -ji -jj
      ko        = _mm_xor_ps( ko, sign_k );                            // -kj ki kr -kk
      return _mm_add_ps( _mm_add_ps( ro, io ), _mm_add_ps( jo, ko ) );
#endif
    }

  } // namespace avx
} // namespace styx

#include <math.h>

namespace styx {
  struct vec3;

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    // ( x, y, z, o ) by shuffles; writing r after s would stall the next load of s.
    __m128 oz = _mm_shuffle_ps( _mm_set_ss( o ), v.s, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ o o z z ]
    s         = _mm_shuffle_ps( v.s, oz, _MM_SHUFFLE( 0, 2, 1, 0 ) );              // [ x y z o ]
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    s = avx::quatf_mul( *this, o );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) {
    return quatf( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( avx::quatf_mul( a, b ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

  // operations functions
  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version; with VECMATH_HAS_FMA each pair fused, as the scalar version does.
  inline fp32 dot( const quatf &a, const quatf &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot4_ss( a.s, b.s ) );
#else
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
#endif
  }
  inline fp32 len( const quatf &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot4_ss( a.s, a.s ) ) );
#else
    // The sum of dot( a, a ); _mm_dp_ps adds in the same order, but its speed varies from loop
    // to loop (see norm).
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    return _mm_cvtss_f32( _mm_sqrt_ss( s ) );
#endif
  }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
#if defined( VECMATH_HAS_FMA )
    __m128 s = avx::dot4_ss( a.s, a.s ); // [ s .. .. .. ], as dot( a, a )
#else
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
#endif
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return quatf( _mm_div_ps( a.s, b ) );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    return quatf( _mm_xor_ps( a.s, helpers::signs_xyz_ps() ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk ), broadcast
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // With VECMATH_HAS_FMA every product of t and out but the first is fused into its sum, as the
  // scalar code does (all are lane by lane, so the chain costs no shuffles), and tr's sum is
  // dot3_fma_ss. tr sums the three used lanes only: the unused lane's rr * 0 is NaN for an
  // infinite rr, and could turn the sign of a zero. Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
#if defined( VECMATH_HAS_FMA )
    __m128 t  = _mm_fmadd_ps( rr, v.s, _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = _mm_fnmadd_ps( r_rot2, v_rot1, t );                // [ ti tj tk .. ]
    __m128 d  = avx::dot3_ss( r.s, v.s );                          // [ dot .. .. .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
#else
    __m128 t  = _mm_add_ps( _mm_mul_ps( rr, v.s ), _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = _mm_sub_ps( t, _mm_mul_ps( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m128 p  = _mm_mul_ps( r.s, v.s );                        // [ p0 p1 p2 .. ]
    __m128 d  = _mm_add_ss( p, _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ) ); // [ p0+p1 .. ]
    d         = _mm_add_ss( d, _mm_movehl_ps( p, p ) );                             // [ dot .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
#endif
    tr = _mm_xor_ps( tr, _mm_set1_ps( -0.f ) ); // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
#if defined( VECMATH_HAS_FMA )
    __m128 out = _mm_fmsub_ps( rr, t, _mm_mul_ps( tr, r.s ) );
    out        = _mm_fnmadd_ps( t_rot1, r_rot2, out );
    out        = _mm_fmadd_ps( t_rot2, r_rot1, out );
#else
    __m128 out = _mm_sub_ps( _mm_mul_ps( rr, t ), _mm_mul_ps( tr, r.s ) );
    out        = _mm_sub_ps( out, _mm_mul_ps( t_rot1, r_rot2 ) );
    out        = _mm_add_ps( out, _mm_mul_ps( t_rot2, r_rot1 ) );
#endif
    __m128 xyz = helpers::mask_xyz_ps();
    vec3f  res;
    res.s = _mm_and_ps( out, xyz ); // w = 0
    return res;
  }

  // The scalar version's operations in its order, with each cross as
  // rot1( a rot1( b ) - rot1( a ) b ), rot1( x ) = [ x1 x2 x0 ]: three shuffles, and the second
  // cross reuses rot1( r ), so five in all and the broadcast of rr (half the sandwich's).
  //   t'  = r rot1( v ) - rot1( r ) v      [ tz tx ty ] / 2, doubled
  //   c'  = r rot1( t ) - rot1( r ) t      [ cz cx cy ], t = rot1( t' ), rot1( t ) = rot2( t' )
  //   out = ( rr t + v ) + rot1( c' ), w = 0
  // Lane 3 is r's rr times v's or t's 0, minus the same: 0 unless rr is infinite or NaN, and
  // masked at the end.
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ rj rk ri rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ vj vk vi 0 ]
    __m128 t = helpers::mul_sub_ps( r.s, v_rot1, _mm_mul_ps( r_rot1, v.s ) ); // [ tz tx ty .. ] / 2
    t        = _mm_add_ps( t, t );
    __m128 t_xyz  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tx ty tz .. ]
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ ty tz tx .. ]
    __m128 c      = helpers::mul_sub_ps( r.s, t_rot1, _mm_mul_ps( r_rot1, t_xyz ) ); // [ cz cx cy ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) );           // [ rr .. ]
    __m128 out    = _mm_add_ps(
      helpers::mul_add_ps( rr, t_xyz, v.s ), _mm_shuffle_ps( c, c, _MM_SHUFFLE( 3, 0, 2, 1 ) )
    );
    vec3f res;
    res.s = _mm_and_ps( out, helpers::mask_xyz_ps() ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx


// vec2f and vec3f operations whose result keeps +0 in the lanes past the vector (z and w for N = 2,
// w for N = 3), for the avx code (namespace styx::avx, not part of the API).
//
// At v4 each is one operation under a zeroing write mask. Below v4 the padding is cleared with an
// and with the lane mask: on the scalar operand for sums and differences (bcast_keep), on the
// result for products, quotients and sgn. MSVC loads that mask constant inside the loops, so the
// and lands on the vector's chain; the write mask has no constant (explorations/avx_float, MSVC v4
// chained v * s 0.65 -> 0.27 ns, sgn 0.45 -> 0.19). An and after the op and then a masked move
// gains nothing: MSVC doesn't fold the move into the op. The bits are the same at every level.

namespace styx {
  namespace avx {

    template <int N> inline __m128 lanes_mask_ps() {
      static_assert( N == 2 || N == 3, "keep_ps: N is 2 (vec2f) or 3 (vec3f)" );
      if constexpr( N == 2 ) {
        return helpers::mask_xy_ps();
      } else {
        return helpers::mask_xyz_ps();
      }
    }

#if defined( VECMATH_HAS_AVX512 )
    template <int N> constexpr __mmask8 lanes_k = static_cast<__mmask8>( ( 1 << N ) - 1 );
#endif

    // o in the vector's lanes. Below v4 masked here, so the plain sum or difference keeps +0 in the
    // padding (0 + 0, 0 - 0); at v4 the masked op clears it.
    template <int N> inline __m128 bcast_keep( fp32 o ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_set1_ps( o );
#else
      return _mm_and_ps( _mm_set1_ps( o ), lanes_mask_ps<N>() );
#endif
    }

    // a + b and a - b, one of them from bcast_keep.
    template <int N> inline __m128 add_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_add_ps( lanes_k<N>, a, b );
#else
      return _mm_add_ps( a, b );
#endif
    }
    template <int N> inline __m128 sub_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_sub_ps( lanes_k<N>, a, b );
#else
      return _mm_sub_ps( a, b );
#endif
    }

    // a b and a / b: the padding would be 0 o (-0 or NaN), 0 / o or 0 / 0.
    template <int N> inline __m128 mul_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_mul_ps( lanes_k<N>, a, b );
#else
      return _mm_and_ps( _mm_mul_ps( a, b ), lanes_mask_ps<N>() );
#endif
    }
    template <int N> inline __m128 div_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_div_ps( lanes_k<N>, a, b );
#else
      return _mm_and_ps( _mm_div_ps( a, b ), lanes_mask_ps<N>() );
#endif
    }

    // ( a & signs ) | ones: 1 with a's sign in the vector's lanes, +0 past them. At v4 one ternary
    // logic op (imm 0xEA = ( A & B ) | C).
    template <int N> inline __m128 sgn_keep( const __m128 &a ) {
      __m128 signs;
      __m128 ones;
      if constexpr( N == 2 ) {
        signs = helpers::signs_xy_ps();
        ones  = helpers::ones_xy_ps();
      } else {
        signs = helpers::signs_xyz_ps();
        ones  = helpers::ones_xyz_ps();
      }
#if defined( VECMATH_HAS_AVX512 )
      return _mm_castsi128_ps( _mm_ternarylogic_epi32(
        _mm_castps_si128( a ), _mm_castps_si128( signs ), _mm_castps_si128( ones ), 0xEA
      ) );
#else
      return _mm_or_ps( _mm_and_ps( a, signs ), ones );
#endif
    }

  } // namespace avx
} // namespace styx

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec2f::vec2f( fp32 x, fp32 y ) { s = _mm_setr_ps( x, y, 0, 0 ); }
  inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ); }
  inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xy_ps() ); }

  inline vec2f::vec2f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xy_ps() );
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xy_ps() );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = avx::add_keep<2>( s, avx::bcast_keep<2>( o ) );
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = avx::sub_keep<2>( s, avx::bcast_keep<2>( o ) );
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = avx::mul_keep<2>( s, _mm_set_ps1( o ) ); // z, w: 0 o = -0 or
                                                 // NaN
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = avx::div_keep<2>( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = avx::div_keep<2>( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  namespace avx {
    // A vec2f from a register whose z and w lanes are already 0, for the ops that keep the padding
    // at 0 (as avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's
    // chains.
    inline vec2f vec2f_no_mask( const __m128 &d ) {
      vec2f r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec2f operator-( const vec2f &v ) {
    return avx::vec2f_no_mask( _mm_xor_ps( v.s, helpers::signs_xy_ps() ) ); // z, w stay +0
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  // Below v4, with a scalar, the scalar is masked instead of the result: its z and w lanes are +0,
  // so the padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A
  // product keeps its mask after the op: masking the scalar puts the mask on the scalar's chain,
  // and clang drops a mask after the op when the padding is never read (chains damped spring,
  // float: 7% slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  // At v4 each is one op under a write mask instead (avx/helpers/keep_ps.inl).
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return avx::vec2f_no_mask( avx::add_keep<2>( v.s, avx::bcast_keep<2>( o ) ) );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return avx::vec2f_no_mask( avx::add_keep<2>( avx::bcast_keep<2>( o ), v.s ) );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 s ) {
    return avx::vec2f_no_mask( avx::sub_keep<2>( v.s, avx::bcast_keep<2>( s ) ) );
  }
  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    return avx::vec2f_no_mask( avx::sub_keep<2>( avx::bcast_keep<2>( s ), v.s ) );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    return avx::vec2f_no_mask( avx::mul_keep<2>( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    return avx::vec2f_no_mask( avx::mul_keep<2>( _mm_set_ps1( s ), v.s ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( avx::div_keep<2>( a.s, b.s ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    return avx::vec2f_no_mask( avx::div_keep<2>( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    return avx::vec2f_no_mask( avx::div_keep<2>( _mm_set_ps1( s ), v.s ) );
  }

  // ax bx + ay by, fused with VECMATH_HAS_FMA as the scalar version is.
  inline fp32 dot( const vec2f &a, const vec2f &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot2_ss( a.s, b.s ) );
#else
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    return _mm_cvtss_f32( sums );
#endif
  }

  inline fp32 len( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot2_ss( a.s, a.s ) ) );
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(AB)
#endif
  }

  inline fp32 len_sqr( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    return dot( a, a );
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( sums );                                        // DCBA
#endif
  }

  inline vec2f norm( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    __m128 sums = avx::dot2_ss( a.s, a.s ); // [ dot( a, a ) .. .. .. ]
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
#endif
    // sqrt_ss before the broadcast, as in vec4f's norm: clang turns a broadcast of sqrt_ps into a
    // sqrt of all four lanes after the broadcast, which is slower.
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(AB) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return avx::vec2f_no_mask( avx::div_keep<2>( a.s, b ) );
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return avx::vec2f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec2f rot_90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) ); // 0   0   x
                                                                                        // -y
  }
  inline vec2f rot_n90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) ); // 0   0  -x
                                                                                        // y
  }
  inline vec2f sgn( const vec2f &a ) { return avx::vec2f_no_mask( avx::sgn_keep<2>( a.s ) ); }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) { s = _mm_setr_ps( x, y, z, 0 ); }
  inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xyz_ps() );
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xyz_ps() );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = avx::add_keep<3>( s, avx::bcast_keep<3>( o ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = avx::sub_keep<3>( s, avx::bcast_keep<3>( o ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s = avx::mul_keep<3>( s, _mm_set_ps1( o ) ); // w: 0 o = -0 or NaN
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = avx::div_keep<3>( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = avx::div_keep<3>( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f vec3f::to128() const { return *this; }
  inline vec_union   vec3f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  namespace avx {
    // A vec3f from a register whose w lane is already 0, for the ops that keep the padding at 0 (as
    // avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's chains.
    inline vec3f vec3f_no_mask( const __m128 &d ) {
      vec3f r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec3f operator-( const vec3f &v ) {
    return avx::vec3f_no_mask( _mm_xor_ps( v.s, helpers::signs_xyz_ps() ) ); // w stays +0
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  // Below v4, with a scalar, the scalar is masked instead of the result: its w lane is +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN). At v4
  // each is one op under a write mask instead (avx/helpers/keep_ps.inl).
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return avx::vec3f_no_mask( avx::add_keep<3>( v.s, avx::bcast_keep<3>( o ) ) );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return avx::vec3f_no_mask( avx::add_keep<3>( avx::bcast_keep<3>( o ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return avx::vec3f_no_mask( avx::sub_keep<3>( v.s, avx::bcast_keep<3>( o ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return avx::vec3f_no_mask( avx::sub_keep<3>( avx::bcast_keep<3>( o ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return avx::vec3f_no_mask( avx::mul_keep<3>( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return avx::vec3f_no_mask( avx::mul_keep<3>( _mm_set_ps1( o ), v.s ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( avx::div_keep<3>( a.s, b.s ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return avx::vec3f_no_mask( avx::div_keep<3>( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return avx::vec3f_no_mask( avx::div_keep<3>( _mm_set_ps1( o ), v.s ) );
  }

  // ( p0 + p1 ) + p2, the scalar version's order (with VECMATH_HAS_FMA its
  // fmadd( ax, bx, ay by ) + az bz). Not ( p0 + p1 ) + ( p2 + p3 ): p2 + p3 turns a -0 p2 into +0.
  inline fp32 dot( const vec3f &a, const vec3f &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot3_ss( a.s, b.s ) );
#else
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ss( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. .. .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( p, p ) ); // [ ( p0+p1 )+p2 .. .. .. ]
    return _mm_cvtss_f32( s );
#endif
  }

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    __m128 t1 = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m128 t2 = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
#if defined( VECMATH_HAS_FMA )
    // fmsub( a, t2, b t1 ): the scalar version's fmsub( ay, bz, az by ) and so on.
    __m128 result = _mm_fmsub_ps( a.s, t2, _mm_mul_ps( b.s, t1 ) );
#else
    __m128 result = _mm_sub_ps(
      _mm_mul_ps( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm_mul_ps( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
#endif
    return avx::vec3f_no_mask( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

  inline fp32 len( const vec3f &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot3_ss( a.s, a.s ) ) );
#else
    return _mm_cvtss_f32( _mm_sqrt_ss( _mm_set_ss( dot( a, a ) ) ) );
#endif
  }
  inline fp32  len_sqr( const vec3f &a ) { return dot( a, a ); }
  inline vec3f norm( const vec3f &a ) {
#if defined( VECMATH_HAS_FMA )
    __m128 s = avx::dot3_ss( a.s, a.s ); // [ s .. .. .. ], as dot( a, a )
    // sqrt_ss before the broadcast, as in vec4f's norm.
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return avx::vec3f_no_mask( avx::div_keep<3>( a.s, b ) );
#else
    // dpps puts the sum in every lane, so no broadcast; here it is faster than the sum above
    // (simd_paths v2 and avx, clang and MSVC: 1.25 against 1.32 ns).
    return avx::vec3f_no_mask(
      avx::div_keep<3>( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) )
    );
#endif
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return avx::vec3f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec3f sgn( const vec3f &a ) { return avx::vec3f_no_mask( avx::sgn_keep<3>( a.s ) ); }
  inline bool  all_at_most( const vec3f &a, const vec3f &b ) {
    return ( _mm_movemask_ps( _mm_cmple_ps( a.s, b.s ) ) & 7 ) == 7;
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) { s = _mm_setr_ps( x, y, z, w ); }
  // v's lanes and w in a register with one blend; built from the elements ( vec4f( v.x, v.y, v.z,
  // w ) ) it takes three inserts.
  inline vec4f::vec4f( const vec3f &v, fp32 w ) { s = _mm_blend_ps( v.s, _mm_set1_ps( w ), 8 ); }
  inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) {
    return vec4f( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec4f operator+( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_add_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator+( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_add_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec4f operator-( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator-( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_sub_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec4f operator*( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator*( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec4f operator/( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator/( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version; with VECMATH_HAS_FMA each pair fused, as the scalar version does.
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot4_ss( a.s, b.s ) );
#else
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
#endif
  }
  inline fp32 len( const vec4f &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot4_ss( a.s, a.s ) ) );
#else
    // The sum of dot( a, a ); _mm_dp_ps adds in the same order, but its speed varies from loop
    // to loop (see norm).
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    return _mm_cvtss_f32( _mm_sqrt_ss( s ) );
#endif
  }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
#if defined( VECMATH_HAS_FMA )
    __m128 s = avx::dot4_ss( a.s, a.s ); // [ s .. .. .. ], as dot( a, a )
#else
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
#endif
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec4f( _mm_div_ps( a.s, b ) );
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx
#elif defined( VECMATH_HAS_SSE2 )
// Each file is included once: the single header generator refuses a second include of a file
// outside the #if it was first inlined in, since that include would get nothing.

// mat2f at the sse levels: the whole matrix in one xmm, [ m00 m01 m10 m11 ]. There is no padding,
// so the element-wise operations need no mask.

namespace styx {

  inline mat2f::mat2f( fp32 v ) { _m.s = _mm_set1_ps( v ); }

  // clang-format off
  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    _m.s = _mm_setr_ps( m00, m01, m10, m11 );
  }
  // clang-format on

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) { _m.s = _mm_movelh_ps( r0.s, r1.s ); }

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) { _m.s = _mm_movelh_ps( r0, r1 ); }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.s = _mm_movelh_ps( helpers::cvt_m128( r0 ), helpers::cvt_m128( r1 ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _m.s = o._m.s;
    return *this;
  }

  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _m.s = _mm_add_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _m.s = _mm_sub_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    _m.s = helpers::m2f_product( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( fp32 o ) {
    _m.s = _mm_mul_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    _m.s = _mm_div_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const {
    vec2f r;
    r.s = helpers::m2f_row( _m.s, n );
    return r;
  }

  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }

  // NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpeq_ps( a._m.s, b._m.s ) ) == 0xF;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpneq_ps( a._m.s, b._m.s ) ) != 0;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0).
  inline mat2f operator-( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_xor_ps( m._m.s, _mm_set1_ps( -0.0f ) );
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_add_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_sub_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = helpers::m2f_product( a._m.s, b._m.s );
    return r;
  }

  // Element j of v * m is v0 m[0][j] + v1 m[1][j], as in the scalar version: v0 and v1
  // broadcast, times the rows [ m00 m01 0 0 ] and [ m10 m11 0 0 ], loaded as 8 bytes each (they
  // only need the matrix, so a chain through v waits for one shuffle, the products and the sum,
  // and the rows take no shuffle). z and w are v0 0 + v1 0, -0 or NaN for negative or infinite
  // elements, so they are cleared to +0.
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    __m128 m0  = helpers::m2f_row_load( m._m.a, 0 );                    // [ m00 m01 0 0 ]
    __m128 m1  = helpers::m2f_row_load( m._m.a, 1 );                    // [ m10 m11 0 0 ]
    __m128 x0  = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 x1  = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 sum = _mm_add_ps( _mm_mul_ps( x0, m0 ), _mm_mul_ps( x1, m1 ) );
    vec2f  r;
    r.s = helpers::keep_xy_ps( sum );
    return r;
  }

  // Element i of m * v is m[i][0] v0 + m[i][1] v1: the matrix times [ v0 v1 v0 v1 ], then the
  // even and odd products added, as in the scalar version; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 p    = _mm_mul_ps( m._m.s, vv );                             // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    mat2f r;
    r._m.s = _mm_mul_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &v ) {
    mat2f r;
    r._m.s = _mm_div_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 3, 1, 2, 0 ) ); // [ m00 m10 m01 m11 ]
    return r;
  }

  inline fp32 determinant( const mat2f &m ) { return _mm_cvtss_f32( helpers::m2f_det( m._m.s ) ); }

  // [ m11 -m01 ; -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2f inverse( const mat2f &m ) {
    __m128 det = helpers::m2f_det( m._m.s );
    det        = _mm_shuffle_ps( det, det, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 adj = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 0, 2, 1, 3 ) ); // [ m11 m01 m10 m00 ]
    adj        = _mm_xor_ps( adj, _mm_setr_ps( 0.0f, -0.0f, -0.0f, 0.0f ) );
    mat2f r;
    r._m.s = _mm_div_ps( adj, det );
    return r;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_mul_ps( a._m.s, b._m.s );
    return r;
  }

} // namespace styx


// Internal helpers of sse/mat3f_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version. w is x0 0 + .., -0 or NaN for negative or infinite elements, so it is cleared to +0.
    // Lanes below: x is [ x0 x1 x2 .. ], row k of b is b[k] = [ bk0 bk1 bk2 0 ].
    inline __m128 mat3f_row( const __m128 &x, const mat3f &b ) {
      __m128 x0   = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
      __m128 x1   = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
      __m128 x2   = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ x2 x2 x2 x2 ]
      __m128 sum  = _mm_mul_ps( x0, b._r[0].s );                       // x0 * b[0]
      sum         = _mm_add_ps( sum, _mm_mul_ps( x1, b._r[1].s ) );    // + x1 * b[1]
      sum         = _mm_add_ps( sum, _mm_mul_ps( x2, b._r[2].s ) );    // + x2 * b[2]
      __m128 mask = helpers::mask_xyz_ps();
      return _mm_and_ps( sum, mask ); // w = +0
    }

  } // namespace sse
} // namespace styx

namespace styx {

  // Every constructor builds its rows in registers: element stores followed by a row load stall
  // store forwarding.
  inline mat3f::mat3f( fp32 s ) {
    __m128 r = _mm_setr_ps( s, s, s, 0 );
    _r[0].s  = r;
    _r[1].s  = r;
    _r[2].s  = r;
  }

  // clang-format off
  inline mat3f::mat3f(
    fp32 m00, fp32 m01, fp32 m02,
    fp32 m10, fp32 m11, fp32 m12,
    fp32 m20, fp32 m21, fp32 m22
  ) {
    _r[0].s = _mm_setr_ps( m00, m01, m02, 0 );
    _r[1].s = _mm_setr_ps( m10, m11, m12, 0 );
    _r[2].s = _mm_setr_ps( m20, m21, m22, 0 );
  }
  // clang-format on

  inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
    _r[0].s = _mm_and_ps( r0.s, helpers::mask_xyz_ps() );
    _r[1].s = _mm_and_ps( r1.s, helpers::mask_xyz_ps() );
    _r[2].s = _mm_and_ps( r2.s, helpers::mask_xyz_ps() );
  }

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = _mm_and_ps( r0, helpers::mask_xyz_ps() );
    _r[1].s = _mm_and_ps( r1, helpers::mask_xyz_ps() );
    _r[2].s = _mm_and_ps( r2, helpers::mask_xyz_ps() );
  }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = _mm_and_ps( helpers::cvt_m128( r0 ), helpers::mask_xyz_ps() );
    _r[1].s = _mm_and_ps( helpers::cvt_m128( r1 ), helpers::mask_xyz_ps() );
    _r[2].s = _mm_and_ps( helpers::cvt_m128( r2 ), helpers::mask_xyz_ps() );
  }

  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f &mat3f::operator+=( const mat3f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_add_ps( _r[2].s, o._r[2].s );
    return *this;
  }

  inline mat3f &mat3f::operator-=( const mat3f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_sub_ps( _r[2].s, o._r[2].s );
    return *this;
  }

  // Row i of a * b is row i of a times b (sse::mat3f_row); every row is computed before any is
  // stored, so a *= a works.
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    __m128 r0 = sse::mat3f_row( _r[0].s, o );
    __m128 r1 = sse::mat3f_row( _r[1].s, o );
    __m128 r2 = sse::mat3f_row( _r[2].s, o );
    _r[0].s   = r0;
    _r[1].s   = r1;
    _r[2].s   = r2;
    return *this;
  }

  // Whole rows times or over s, w cleared to +0 (helpers::keep_xyz_ps).
  inline mat3f &mat3f::operator*=( fp32 o ) {
    __m128 s = _mm_set1_ps( o );
    _r[0].s  = helpers::keep_xyz_ps( _mm_mul_ps( _r[0].s, s ) );
    _r[1].s  = helpers::keep_xyz_ps( _mm_mul_ps( _r[1].s, s ) );
    _r[2].s  = helpers::keep_xyz_ps( _mm_mul_ps( _r[2].s, s ) );
    return *this;
  }

  inline mat3f &mat3f::operator/=( fp32 o ) {
    __m128 s = _mm_set1_ps( o );
    _r[0].s  = helpers::keep_xyz_ps( _mm_div_ps( _r[0].s, s ) );
    _r[1].s  = helpers::keep_xyz_ps( _mm_div_ps( _r[1].s, s ) );
    _r[2].s  = helpers::keep_xyz_ps( _mm_div_ps( _r[2].s, s ) );
    return *this;
  }

  inline vec3f mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }

  inline void mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r;
    r._r[0].s = _mm_setr_ps( 1, 0, 0, 0 );
    r._r[1].s = _mm_setr_ps( 0, 1, 0, 0 );
    r._r[2].s = _mm_setr_ps( 0, 0, 1, 0 );
    return r;
  }

  // All four lanes of every row, as the scalar version (w is +0 in both); NaN compares unequal.
  inline bool operator==( const mat3f &a, const mat3f &b ) {
    __m128 e0 = _mm_cmpeq_ps( a._r[0].s, b._r[0].s );
    __m128 e1 = _mm_cmpeq_ps( a._r[1].s, b._r[1].s );
    __m128 e2 = _mm_cmpeq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_and_ps( _mm_and_ps( e0, e1 ), e2 ) ) == 0xF;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    __m128 n0 = _mm_cmpneq_ps( a._r[0].s, b._r[0].s );
    __m128 n1 = _mm_cmpneq_ps( a._r[1].s, b._r[1].s );
    __m128 n2 = _mm_cmpneq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_or_ps( _mm_or_ps( n0, n1 ), n2 ) ) != 0;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x, y and z only: w stays +0.
  inline mat3f operator-( const mat3f &m ) {
    __m128 sign = helpers::signs_xyz_ps();
    mat3f  r;
    r._r[0].s = _mm_xor_ps( m._r[0].s, sign );
    r._r[1].s = _mm_xor_ps( m._r[1].s, sign );
    r._r[2].s = _mm_xor_ps( m._r[2].s, sign );
    return r;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_sub_ps( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = sse::mat3f_row( a._r[0].s, b );
    r._r[1].s = sse::mat3f_row( a._r[1].s, b );
    r._r[2].s = sse::mat3f_row( a._r[2].s, b );
    return r;
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.s = sse::mat3f_row( v.s, m );
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }

  // Whole rows times or over s, or over b (each element as in the scalar version), w cleared.
  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    __m128 s = _mm_set1_ps( v );
    mat3f  r;
    r._r[0].s = helpers::keep_xyz_ps( _mm_mul_ps( m._r[0].s, s ) );
    r._r[1].s = helpers::keep_xyz_ps( _mm_mul_ps( m._r[1].s, s ) );
    r._r[2].s = helpers::keep_xyz_ps( _mm_mul_ps( m._r[2].s, s ) );
    return r;
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    __m128 sv = _mm_set1_ps( s );
    mat3f  r;
    r._r[0].s = helpers::keep_xyz_ps( _mm_div_ps( m._r[0].s, sv ) );
    r._r[1].s = helpers::keep_xyz_ps( _mm_div_ps( m._r[1].s, sv ) );
    r._r[2].s = helpers::keep_xyz_ps( _mm_div_ps( m._r[2].s, sv ) );
    return r;
  }

  // The rows with a zero fourth row, transposed as a 4x4.
  inline mat3f transpose( const mat3f &m ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    mat3f  r;
    r._r[0].s = _mm_movelh_ps( m01l, m2l ); // [ m00 m10 m20 0 ]
    r._r[1].s = _mm_movehl_ps( m2l, m01l ); // [ m01 m11 m21 0 ]
    r._r[2].s = _mm_movelh_ps( m01h, m2h ); // [ m02 m12 m22 0 ]
    return r;
  }

  // The scalar version's chain, with rows [ a b c ] [ d e f ] [ g h i ]:
  //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
  // added in the same order.
  // The six products of two elements are made two at a time in lanes 0 and 1; the sum is serial,
  // in lane 0.
  inline fp32 determinant( const mat3f &m ) {
    __m128 r0  = m._r[0].s;                                           // [ a b .. ]
    __m128 r1  = m._r[1].s;                                           // [ d e .. ]
    __m128 r2  = m._r[2].s;                                           // [ g h .. ]
    __m128 ed  = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ e d .. ]
    __m128 ba  = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ b a .. ]
    __m128 hg  = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ h g .. ]
    __m128 cc  = _mm_set1_ps( m._r[0].z );                            // [ c c .. ]
    __m128 ff  = _mm_set1_ps( m._r[1].z );                            // [ f f .. ]
    __m128 ii  = _mm_set1_ps( m._r[2].z );                            // [ i i .. ]
    __m128 pa  = _mm_mul_ps( r0, ed );                                // [ ae bd .. ]
    __m128 pb  = _mm_mul_ps( cc, r1 );                                // [ cd ce .. ]
    __m128 pc  = _mm_mul_ps( ba, ff );                                // [ bf af .. ]
    __m128 qc  = _mm_mul_ps( pc, r2 );                                // [ bfg afh .. ]
    __m128 qa  = _mm_mul_ps( pa, ii );                                // [ aei bdi .. ]
    __m128 qb  = _mm_mul_ps( pb, hg );                                // [ cdh ceg .. ]
    __m128 qa1 = _mm_shuffle_ps( qa, qa, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ bdi .. ]
    __m128 qb1 = _mm_shuffle_ps( qb, qb, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ ceg .. ]
    __m128 qc1 = _mm_shuffle_ps( qc, qc, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ afh .. ]
    __m128 s   = _mm_add_ss( qa, qc );                                // aei + bfg
    s          = _mm_add_ss( qb, s );                                 // cdh + ..
    s          = _mm_sub_ss( s, qb1 );                                // - ceg
    s          = _mm_sub_ss( s, qa1 );                                // - bdi
    s          = _mm_sub_ss( s, qc1 );                                // - afh
    return _mm_cvtss_f32( s );
  }

#if defined( VECMATH_HAS_SSE4 )
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );           // [ det .. .. .. ]
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ det det det det ]
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );      // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }
#else
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

    __m128 q01  = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
    __m128 q    = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );              // [ det .. .. .. ]
    __m128 det1 = _mm_unpacklo_ps( q, _mm_set1_ps( 1.f ) );             // [ det 1 .. 1 ]
    __m128 det  = _mm_shuffle_ps( q, det1, _MM_SHUFFLE( 1, 0, 0, 0 ) ); // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }
#endif

  // Whole rows: w is +0 in both, and +0 +0 = +0.
  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_mul_ps( a._r[2].s, b._r[2].s );
    return r;
  }

} // namespace styx

namespace styx {

  inline mat4f::mat4f( fp32 s ) {
    __m128 ss = _mm_set_ps1( s );
    _r[0].s   = ss;
    _r[1].s   = ss;
    _r[2].s   = ss;
    _r[3].s   = ss;
  }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    _r[0].s = _mm_set_ps( m03, m02, m01, m00 );
    _r[1].s = _mm_set_ps( m13, m12, m11, m10 );
    _r[2].s = _mm_set_ps( m23, m22, m21, m20 );
    _r[3].s = _mm_set_ps( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // Each element rounded from double, as ( fp32 ) does; built in registers, as element stores
  // followed by a row load stall store forwarding.
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0].s = helpers::cvt_m128( r0 );
    _r[1].s = helpers::cvt_m128( r1 );
    _r[2].s = helpers::cvt_m128( r2 );
    _r[3].s = helpers::cvt_m128( r3 );
  }

  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
  }

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_add_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_add_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_sub_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_sub_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      __m128 os = _mm_set_ps1(o);
      _r[0].s = _mm_mul_ps(_r[0].s, os);
      _r[1].s = _mm_mul_ps(_r[1].s, os);
      _r[2].s = _mm_mul_ps(_r[2].s, os);
      _r[3].s = _mm_mul_ps(_r[3].s, os);
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      __m128 invo = _mm_set_ps1(1/o);
      _r[0].s = _mm_mul_ps(_r[0].s, invo);
      _r[1].s = _mm_mul_ps(_r[1].s, invo);
      _r[2].s = _mm_mul_ps(_r[2].s, invo);
      _r[3].s = _mm_mul_ps(_r[3].s, invo);
      return *this;
    }
  // clang-format on

  inline vec4f mat4f::operator()( uint32 n ) const { return *( (const vec4f *)&_r[n] ); }

  inline void mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = _mm_set_ps( 0, 0, 0, 1 );
    r._r[1].s = _mm_set_ps( 0, 0, 1, 0 );
    r._r[2].s = _mm_set_ps( 0, 1, 0, 0 );
    r._r[3].s = _mm_set_ps( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[0].s, b._r[0].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[1].s, b._r[1].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[2].s, b._r[2].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[3].s, b._r[3].s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[0].s, b._r[0].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[1].s, b._r[1].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[2].s, b._r[2].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[3].s, b._r[3].s ) ) ) != 0 );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f  r;
    __m128 sign = helpers::signs_ps();
    r._r[0].s   = _mm_xor_ps( m._r[0].s, sign );
    r._r[1].s   = _mm_xor_ps( m._r[1].s, sign );
    r._r[2].s   = _mm_xor_ps( m._r[2].s, sign );
    r._r[3].s   = _mm_xor_ps( m._r[3].s, sign );
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_add_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_sub_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_sub_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      __m128 row = a._r[i].s;                                             // [ a0 a1 a2 a3 ]
      __m128 x   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ a0 a0 a0 a0 ]
      __m128 y   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ a1 a1 a1 a1 ]
      __m128 z   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ a2 a2 a2 a2 ]
      __m128 w   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ a3 a3 a3 a3 ]
      __m128 sum = _mm_mul_ps( x, b._r[0].s );                            // a0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( y, b._r[1].s ) );         // + a1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( z, b._r[2].s ) );         // + a2 * b[2]
      sum        = _mm_add_ps( sum, _mm_mul_ps( w, b._r[3].s ) );         // + a3 * b[3]
      r._r[i].s  = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version.
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    __m128 x   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_mul_ps( x, m._r[0].s );                            // v0 * m[0]
    sum        = _mm_add_ps( sum, _mm_mul_ps( y, m._r[1].s ) );         // + v1 * m[1]
    sum        = _mm_add_ps( sum, _mm_mul_ps( z, m._r[2].s ) );         // + v2 * m[2]
    sum        = _mm_add_ps( sum, _mm_mul_ps( w, m._r[3].s ) );         // + v3 * m[3]
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
  // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
  // version. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z p0w ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z p1w ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z p2w ]
    __m128 p3   = _mm_mul_ps( m._r[3].s, v.s ); // [ p3x p3y p3z p3w ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z p0w p1w ]
    __m128 p23l = _mm_unpacklo_ps( p2, p3 );    // [ p2x p3x p2y p3y ]
    __m128 p23h = _mm_unpackhi_ps( p2, p3 );    // [ p2z p3z p2w p3w ]
    __m128 x    = _mm_movelh_ps( p01l, p23l );  // [ p0x p1x p2x p3x ]
    __m128 y    = _mm_movehl_ps( p23l, p01l );  // [ p0y p1y p2y p3y ]
    __m128 z    = _mm_movelh_ps( p01h, p23h );  // [ p0z p1z p2z p3z ]
    __m128 w    = _mm_movehl_ps( p23h, p01h );  // [ p0w p1w p2w p3w ]
    __m128 sum  = _mm_add_ps( x, y );           // x + y
    sum         = _mm_add_ps( sum, z );         // + z
    sum         = _mm_add_ps( sum, w );         // + w
    vec4f r;
    r.s = sum;
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( m._r[0].s, vs );
    r._r[1].s = _mm_mul_ps( m._r[1].s, vs );
    r._r[2].s = _mm_mul_ps( m._r[2].s, vs );
    r._r[3].s = _mm_mul_ps( m._r[3].s, vs );
    return r;
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( vs, m._r[0].s );
    r._r[1].s = _mm_mul_ps( vs, m._r[1].s );
    r._r[2].s = _mm_mul_ps( vs, m._r[2].s );
    r._r[3].s = _mm_mul_ps( vs, m._r[3].s );
    return r;
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    __m128 invs = _mm_set_ps1( 1 / s );
    // clang-format off
    return mat4f(
      _mm_mul_ps( m._r[0].s, invs ),
      _mm_mul_ps( m._r[1].s, invs ),
      _mm_mul_ps( m._r[2].s, invs ),
      _mm_mul_ps( m._r[3].s, invs )
    );
    // clang-format on
  }

  inline mat4f transpose( const mat4f &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    __m128 t0 = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // A E B F
    __m128 t1 = _mm_unpacklo_ps( m._r[2].s, m._r[3].s ); // I M J N
    __m128 t2 = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // C G D H
    __m128 t3 = _mm_unpackhi_ps( m._r[2].s, m._r[3].s ); // K O L P
    // clang-format off
    return mat4f(
      _mm_movelh_ps( t0, t1 ), // A E I M
      _mm_movehl_ps( t1, t0 ), // B F J N
      _mm_movelh_ps( t2, t3 ), // C G K O
      _mm_movehl_ps( t3, t2 )  // D H L P
    );
    // clang-format on
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    __m128 r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = _mm_sub_ps( _mm_mul_ps( r0, r1_rot ), _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = _mm_sub_ps( _mm_mul_ps( r2, r3_rot ), _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = _mm_sub_ps( _mm_mul_ps( r02_lo, r13_hi ), _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 p     = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
    __m128 low2  = helpers::mask_xy_ps();
    __m128 q     = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = M._r[0].s;               // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s;               // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s;               // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s;               // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 ); // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 ); // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 ); // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    // [ |A| |B| |C| |D| ]
    __m128 det_sub = _mm_sub_ps( _mm_mul_ps( r02_even, r13_odd ), _mm_mul_ps( r02_odd, r13_even ) );
    __m128 det_a   = _mm_shuffle_ps( det_sub, det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m128 det_b   = _mm_shuffle_ps( det_sub, det_sub, 0x55 ); // [ |B| |B| |B| |B| ]
    __m128 det_c   = _mm_shuffle_ps( det_sub, det_sub, 0xAA ); // [ |C| |C| |C| |C| ]
    __m128 det_d   = _mm_shuffle_ps( det_sub, det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = helpers::mat2_adj_mul( D, C );
    __m128 a_b = helpers::mat2_adj_mul( A, B );
    __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), helpers::mat2_mul( B, d_c ) );
    __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), helpers::mat2_mul_adj( D, a_b ) );
    __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), helpers::mat2_mul_adj( A, d_c ) );
    __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), helpers::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate = ( m00 x3 + -m01 x2 ) + ( m02 z3 + -m03 z2 ), in lane
    // 3, with row 0 shuffled beforehand to [ . . -m01 m00 ] for x and [ . . -m03 m02 ] for z, then
    // broadcast
    __m128 signs = _mm_setr_ps( 1.f, 1.f, -1.f, 1.f );
    __m128 r0_x  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 1, 0, 0 ) ), signs );
    __m128 r0_z  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 3, 0, 0 ) ), signs );
    __m128 t_x   = _mm_mul_ps( r0_x, x ); // lane 2: -m01 x2, lane 3: m00 x3
    __m128 t_z   = _mm_mul_ps( r0_z, z ); // lane 2: -m03 z2, lane 3: m02 z3
    __m128 u_x   = _mm_add_ps( t_x, _mm_shuffle_ps( t_x, t_x, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 u_z   = _mm_add_ps( t_z, _mm_shuffle_ps( t_z, t_z, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 s     = _mm_add_ps( u_x, u_z );
    __m128 det_m = _mm_shuffle_ps( s, s, 0xFF ); // [ |M| |M| |M| |M| ]

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3. Forming
    // the rows while 1 / |M| is computed keeps them off the critical path
    // (explorations/mat4_inverse_path).
    __m128 rdet_odd = _mm_div_ps( _mm_setr_ps( 1.f, -1.f, 1.f, -1.f ), det_m );
    __m128 rdet_evn = _mm_shuffle_ps( rdet_odd, rdet_odd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    mat4f  r;
    r._r[0].s = _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd );
    r._r[1].s = _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn );
    r._r[2].s = _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd );
    r._r[3].s = _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn );
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_mul_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_mul_ps( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx


// Internal helpers of sse/quatf_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated product, which gives the same
    // bits.
    //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
    inline __m128 quatf_mul( const quatf &a, const quatf &b ) {
      const __m128 sign_j = _mm_setr_ps( 0.f, 0.f, -0.f, -0.f );
      const __m128 sign_k = _mm_setr_ps( -0.f, 0.f, 0.f, -0.f );
      const __m128 sign_i = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );

      __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );               // ii ij ik ir
      __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );               // ji jj jk jr
      __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );               // ki kj kk kr
      __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );               // ri rj rk rr
      io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // ir ik ij ii
      jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // jk jr ji jj
      ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // kj ki kr kk
      io        = _mm_xor_ps( io, sign_i );                            // ir -ik ij -ii
      jo        = _mm_xor_ps( jo, sign_j );                            // jk jr -ji -jj
      ko        = _mm_xor_ps( ko, sign_k );                            // -kj ki kr -kk
      return _mm_add_ps( _mm_add_ps( ro, io ), _mm_add_ps( jo, ko ) );
    }

  } // namespace sse
} // namespace styx

// Sums in lane 0, in the scalar formulas' order, for the sse code of the double types (namespace
// styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Lane 0: p0 + p1 of p = [ p0 p1 ], the scalar version's sum.
    inline __m128d sum2_sd( const __m128d &p ) { return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); }

    // Lane 0: ( p0 + p1 ) + p2 of lo = [ p0 p1 ], hi = [ p2 .. ], the scalar version's order.
    inline __m128d sum3_sd( const __m128d &lo, const __m128d &hi ) {
      return _mm_add_sd( _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ), hi );
    }

    // Lane 0: ( ( p0 + p1 ) + p2 ) + p3 of lo = [ p0 p1 ], hi = [ p2 p3 ], the scalar version's
    // order, so dot, len and norm of vec4 and quat are bit for bit the scalar ones.
    inline __m128d sum4_sd( const __m128d &lo, const __m128d &hi ) {
      __m128d s = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
      s         = _mm_add_sd( s, hi );                         // [ ( p0+p1 )+p2 .. ]
      return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) );       // [ ( ( p0+p1 )+p2 )+p3 .. ]
    }

  } // namespace sse
} // namespace styx

#include <math.h>

namespace styx {
  struct vec3;

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    // ( x, y, z, o ) by shuffles; writing r after s would stall the next load of s.
    __m128 oz = _mm_shuffle_ps( _mm_set_ss( o ), v.s, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ o o z z ]
    s         = _mm_shuffle_ps( v.s, oz, _MM_SHUFFLE( 0, 2, 1, 0 ) );              // [ x y z o ]
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    s = sse::quatf_mul( *this, o );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) {
    return quatf( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( sse::quatf_mul( a, b ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

#if defined( VECMATH_HAS_SSE4 )
  // operations functions
  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version.
  inline fp32 dot( const quatf &a, const quatf &b ) {
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }
  inline fp32 len( const quatf &a ) {
    // The sum of dot( a, a ); _mm_dp_ps adds in the same order, but its speed varies from loop
    // to loop (see norm).
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    return _mm_cvtss_f32( _mm_sqrt_ss( s ) );
  }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
    __m128 p = _mm_mul_ps( a.s, a.s );                            // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );             // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) );            // [ s .. .. .. ], as dot( a, a )
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return quatf( _mm_div_ps( a.s, b ) );
  }
#else
  // operations functions
  inline fp32 dot( const quatf &a, const quatf &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }
  inline fp32 len( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline quatf norm( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    // sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it, slower
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(DCBA) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return quatf( _mm_div_ps( a.s, b ) );
  }
#endif
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    return quatf( _mm_xor_ps( a.s, helpers::signs_xyz_ps() ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk ), broadcast
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // tr sums the three used lanes only: the unused lane's rr * 0 is NaN for an
  // infinite rr, and could turn the sign of a zero. Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m128 t  = _mm_add_ps( _mm_mul_ps( rr, v.s ), _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = _mm_sub_ps( t, _mm_mul_ps( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m128 p  = _mm_mul_ps( r.s, v.s );                        // [ p0 p1 p2 .. ]
    __m128 d  = _mm_add_ss( p, _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ) ); // [ p0+p1 .. ]
    d         = _mm_add_ss( d, _mm_movehl_ps( p, p ) );                             // [ dot .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
    tr        = _mm_xor_ps( tr, _mm_set1_ps( -0.f ) );             // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m128 out    = _mm_sub_ps( _mm_mul_ps( rr, t ), _mm_mul_ps( tr, r.s ) );
    out           = _mm_sub_ps( out, _mm_mul_ps( t_rot1, r_rot2 ) );
    out           = _mm_add_ps( out, _mm_mul_ps( t_rot2, r_rot1 ) );
    __m128 xyz    = helpers::mask_xyz_ps();
    vec3f  res;
    res.s = _mm_and_ps( out, xyz ); // w = 0
    return res;
  }

  // The scalar version's operations in its order, with each cross as
  // rot1( a rot1( b ) - rot1( a ) b ), rot1( x ) = [ x1 x2 x0 ]: three shuffles, and the second
  // cross reuses rot1( r ), so five in all and the broadcast of rr (half the sandwich's).
  //   t'  = r rot1( v ) - rot1( r ) v      [ tz tx ty ] / 2, doubled
  //   c'  = r rot1( t ) - rot1( r ) t      [ cz cx cy ], t = rot1( t' ), rot1( t ) = rot2( t' )
  //   out = ( rr t + v ) + rot1( c' ), w = 0
  // Lane 3 is r's rr times v's or t's 0, minus the same: 0 unless rr is infinite or NaN, and
  // masked at the end.
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ rj rk ri rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ vj vk vi 0 ]
    __m128 t = helpers::mul_sub_ps( r.s, v_rot1, _mm_mul_ps( r_rot1, v.s ) ); // [ tz tx ty .. ] / 2
    t        = _mm_add_ps( t, t );
    __m128 t_xyz  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tx ty tz .. ]
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ ty tz tx .. ]
    __m128 c      = helpers::mul_sub_ps( r.s, t_rot1, _mm_mul_ps( r_rot1, t_xyz ) ); // [ cz cx cy ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) );           // [ rr .. ]
    __m128 out    = _mm_add_ps(
      helpers::mul_add_ps( rr, t_xyz, v.s ), _mm_shuffle_ps( c, c, _MM_SHUFFLE( 3, 0, 2, 1 ) )
    );
    vec3f res;
    res.s = _mm_and_ps( out, helpers::mask_xyz_ps() ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec2f::vec2f( fp32 x, fp32 y ) { s = _mm_setr_ps( x, y, 0, 0 ); }
  inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ); }
  inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xy_ps() ); }

  inline vec2f::vec2f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xy_ps() );
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xy_ps() );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) );
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) );
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = _mm_and_ps( _mm_mul_ps( s, _mm_set_ps1( o ) ), helpers::mask_xy_ps() ); // z, w: 0 o = -0 or
                                                                                // NaN
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), helpers::mask_xy_ps() );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), helpers::mask_xy_ps() );
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

#if defined( VECMATH_HAS_SSE4 )
  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }
#else
  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 3 ) == 3 ) != 0 );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 3 ) != 3 ) != 0 );
  }
#endif

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  namespace sse {
    // A vec2f from a register whose z and w lanes are already 0, for the ops that keep the padding
    // at 0 (as avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's
    // chains.
    inline vec2f vec2f_no_mask( const __m128 &d ) {
      vec2f r;
      r.s = d;
      return r;
    }
  } // namespace sse

  inline vec2f operator-( const vec2f &v ) {
    return sse::vec2f_no_mask( _mm_xor_ps( v.s, helpers::signs_xy_ps() ) ); // z, w stay +0
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return sse::vec2f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its z and w lanes are +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return sse::vec2f_no_mask(
      _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) )
    );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return sse::vec2f_no_mask(
      _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ), v.s )
    );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return sse::vec2f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 s ) {
    return sse::vec2f_no_mask(
      _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), helpers::mask_xy_ps() ) )
    );
  }
  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    return sse::vec2f_no_mask(
      _mm_sub_ps( _mm_and_ps( _mm_set_ps1( s ), helpers::mask_xy_ps() ), v.s )
    );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return sse::vec2f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

  // ax bx + ay by, as the scalar version.
  inline fp32 dot( const vec2f &a, const vec2f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    return _mm_cvtss_f32( sums );
  }

  inline fp32 len( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(AB)
  }

  inline fp32 len_sqr( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( sums );                                        // DCBA
  }

  inline vec2f norm( const vec2f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    // sqrt_ss before the broadcast, as in vec4f's norm: clang turns a broadcast of sqrt_ps into a
    // sqrt of all four lanes after the broadcast, which is slower.
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(AB) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec2f( _mm_div_ps( a.s, b ) );
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return sse::vec2f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return sse::vec2f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return sse::vec2f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec2f rot_90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return sse::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) ); // 0   0   x
                                                                                        // -y
  }
  inline vec2f rot_n90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return sse::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) ); // 0   0  -x
                                                                                        // y
  }
  inline vec2f sgn( const vec2f &a ) {
    return sse::vec2f_no_mask(
      _mm_or_ps( _mm_and_ps( a.s, helpers::signs_xy_ps() ), helpers::ones_xy_ps() )
    );
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) { s = _mm_setr_ps( x, y, z, 0 ); }
  inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xyz_ps() );
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xyz_ps() );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s =
      _mm_and_ps( _mm_mul_ps( s, _mm_set_ps1( o ) ), helpers::mask_xyz_ps() ); // w: 0 o = -0 or NaN
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), helpers::mask_xyz_ps() );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), helpers::mask_xyz_ps() );
    return *this;
  }

  inline vec_union_f vec3f::to128() const { return *this; }
  inline vec_union   vec3f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  namespace sse {
    // A vec3f from a register whose w lane is already 0, for the ops that keep the padding at 0 (as
    // avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's chains.
    inline vec3f vec3f_no_mask( const __m128 &d ) {
      vec3f r;
      r.s = d;
      return r;
    }
  } // namespace sse

  inline vec3f operator-( const vec3f &v ) {
    return sse::vec3f_no_mask( _mm_xor_ps( v.s, helpers::signs_xyz_ps() ) ); // w stays +0
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return sse::vec3f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its w lane is +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return sse::vec3f_no_mask(
      _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) )
    );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return sse::vec3f_no_mask(
      _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ), v.s )
    );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return sse::vec3f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return sse::vec3f_no_mask(
      _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) )
    );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return sse::vec3f_no_mask(
      _mm_sub_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ), v.s )
    );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return sse::vec3f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_div_ps( _mm_set_ps1( o ), v.s ) );
  }

#if defined( VECMATH_HAS_SSE4 )
  // ( p0 + p1 ) + p2, the scalar version's order. Not ( p0 + p1 ) + ( p2 + p3 ): p2 + p3 turns a
  // -0 p2 into +0.
  inline fp32 dot( const vec3f &a, const vec3f &b ) {
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ss( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. .. .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( p, p ) ); // [ ( p0+p1 )+p2 .. .. .. ]
    return _mm_cvtss_f32( s );
  }
#else
  // ( p0 + p1 ) + p2, the scalar version's order.
  inline fp32 dot( const vec3f &a, const vec3f &b ) {
    __m128 p = _mm_mul_ps( a.s, b.s ); // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ss( p, _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ) ); // [ p0+p1 .. ]
    return _mm_cvtss_f32( _mm_add_ss( s, _mm_movehl_ps( p, p ) ) );                // ( p0+p1 )+p2
  }
#endif

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    __m128 t1     = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m128 t2     = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
    __m128 result = _mm_sub_ps(
      _mm_mul_ps( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm_mul_ps( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
    return sse::vec3f_no_mask( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

#if defined( VECMATH_HAS_SSE4 )
  inline fp32 len( const vec3f &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ss( _mm_set_ss( dot( a, a ) ) ) );
  }
  inline fp32  len_sqr( const vec3f &a ) { return dot( a, a ); }
  inline vec3f norm( const vec3f &a ) {
    // dpps puts the sum in every lane, so no broadcast; here it is faster than summing with
    // shuffles and broadcasting
    // (simd_paths v2 and avx, clang and MSVC: 1.25 against 1.32 ns).
    return vec3f( _mm_div_ps( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) ) );
  }
#else
  inline fp32 len( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline vec3f norm( const vec3f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    // sqrt_ss before the broadcast, as in vec4f's norm.
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(DCBA) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec3f( _mm_div_ps( a.s, b ) );
  }
#endif
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return sse::vec3f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    return sse::vec3f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    return sse::vec3f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec3f sgn( const vec3f &a ) {
    return sse::vec3f_no_mask(
      _mm_or_ps( _mm_and_ps( a.s, helpers::signs_xyz_ps() ), helpers::ones_xyz_ps() )
    );
  }
  inline bool all_at_most( const vec3f &a, const vec3f &b ) {
    return ( _mm_movemask_ps( _mm_cmple_ps( a.s, b.s ) ) & 7 ) == 7;
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) { s = _mm_setr_ps( x, y, z, w ); }
  // v's lanes and w in a register: one blend, or two shuffles without SSE4. Built from the elements
  // ( vec4f( v.x, v.y, v.z, w ) ) it takes three inserts.
  inline vec4f::vec4f( const vec3f &v, fp32 w ) {
#if defined( VECMATH_HAS_SSE4 )
    s = _mm_blend_ps( v.s, _mm_set1_ps( w ), 8 );
#else
    __m128 wz = _mm_shuffle_ps( _mm_set_ss( w ), v.s, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ w w z z ]
    s         = _mm_shuffle_ps( v.s, wz, _MM_SHUFFLE( 0, 2, 1, 0 ) );              // [ x y z w ]
#endif
  }
  inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) {
    return vec4f( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec4f operator+( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_add_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator+( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_add_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec4f operator-( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator-( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_sub_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec4f operator*( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator*( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec4f operator/( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator/( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

#if defined( VECMATH_HAS_SSE4 )
  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version.
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }
  inline fp32 len( const vec4f &a ) {
    // The sum of dot( a, a ); _mm_dp_ps adds in the same order, but its speed varies from loop
    // to loop (see norm).
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    return _mm_cvtss_f32( _mm_sqrt_ss( s ) );
  }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
    __m128 p = _mm_mul_ps( a.s, a.s );                            // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );             // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) );            // [ s .. .. .. ], as dot( a, a )
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec4f( _mm_div_ps( a.s, b ) );
  }
#else
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }
  inline fp32 len( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // B   A   AB DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline vec4f norm( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    // sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it, slower
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(DCBA) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec4f( _mm_div_ps( a.s, b ) );
  }
#endif
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx
#elif defined( VECMATH_HAS_NEON )

// Shared NEON helpers for ARM64 (namespace styx::neon, not part of the API).
// ARM64 NEON always includes hardware FMA (vfmaq_f32 / vfmaq_f64): note that NEON's
// vfmaq_f32(c, a, b) computes c + a * b (accumulator first), and vfmsq_f32(c, a, b) computes
// c - a * b. Every helper preserves styx's exact scalar-FMA rounding order and +0 unused lanes.

namespace styx {
  namespace neon {

    // ---- Lane builders & masks (fp32x4) -----------------------------------------------------

    inline float32x4_t make_f32x4( fp32 x, fp32 y, fp32 z, fp32 w ) {
      const float32x4_t r = { x, y, z, w };
      return r;
    }

    inline float64x2_t make_f64x2( fp64 x, fp64 y ) {
      const float64x2_t r = { x, y };
      return r;
    }

    inline uint32x4_t mask_xy_u32() {
      const uint32x4_t m = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u };
      return m;
    }
    inline uint32x4_t mask_xyz_u32() {
      const uint32x4_t m = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u };
      return m;
    }

    // Clears unused lanes to +0.
    inline float32x4_t keep_xy_f32( float32x4_t x ) {
      return vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( x ), mask_xy_u32() ) );
    }
    inline float32x4_t keep_xyz_f32( float32x4_t x ) {
      return vsetq_lane_f32( 0.0f, x, 3 );
    }
    inline float64x2_t zero_hi_f64( float64x2_t x ) {
      return vsetq_lane_f64( 0.0, x, 1 );
    }

    // Sign-bit masks (-0.0 in the named lanes, +0.0 elsewhere).
    inline uint32x4_t signs_xy_u32() {
      const uint32x4_t s = { 0x80000000u, 0x80000000u, 0u, 0u };
      return s;
    }
    inline uint32x4_t signs_xyz_u32() {
      const uint32x4_t s = { 0x80000000u, 0x80000000u, 0x80000000u, 0u };
      return s;
    }
    inline uint32x4_t signs_u32() { return vdupq_n_u32( 0x80000000u ); }

    inline uint64x2_t signs_u64() { return vdupq_n_u64( 0x8000000000000000ull ); }
    inline uint64x2_t signs_lo_u64() {
      const uint64x2_t s = { 0x8000000000000000ull, 0ull };
      return s;
    }
    inline uint64x2_t signs_hi_u64() {
      const uint64x2_t s = { 0ull, 0x8000000000000000ull };
      return s;
    }

    inline float32x4_t xor_f32( float32x4_t x, uint32x4_t m ) {
      return vreinterpretq_f32_u32( veorq_u32( vreinterpretq_u32_f32( x ), m ) );
    }
    inline float64x2_t xor_f64( float64x2_t x, uint64x2_t m ) {
      return vreinterpretq_f64_u64( veorq_u64( vreinterpretq_u64_f64( x ), m ) );
    }

    inline float32x4_t ones_xy_f32() { return make_f32x4( 1.0f, 1.0f, 0.0f, 0.0f ); }
    inline float32x4_t ones_xyz_f32() { return make_f32x4( 1.0f, 1.0f, 1.0f, 0.0f ); }
    inline float32x4_t ones_f32() { return vdupq_n_f32( 1.0f ); }
    inline float64x2_t ones_f64() { return vdupq_n_f64( 1.0 ); }
    inline float64x2_t ones_lo_f64() { return make_f64x2( 1.0, 0.0 ); }

    // ---- FMA wrappers matching styx's exact scalar argument order ---------------------------
    // mul_add(a, b, c)  = fma(a, b, c)
    // mul_sub(a, b, c)  = fma(a, b, -c)
    // nmul_add(a, b, c) = fma(-a, b, c) = c - a * b

    inline float32x4_t mul_add_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmaq_f32( c, a, b );
    }
    inline float32x4_t mul_sub_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmaq_f32( vnegq_f32( c ), a, b );
    }
    inline float32x4_t nmul_add_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmsq_f32( c, a, b );
    }

    inline float64x2_t mul_add_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmaq_f64( c, a, b );
    }
    inline float64x2_t mul_sub_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmaq_f64( vnegq_f64( c ), a, b );
    }
    inline float64x2_t nmul_add_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmsq_f64( c, a, b );
    }

    // ---- Scalar-matching min/max: (a < b) ? a : b and (a > b) ? a : b -----------------------
    // Not vminq and vmaxq, which order -0 below +0 and let a NaN through from either side.
    inline float32x4_t emin_f32( float32x4_t a, float32x4_t b ) {
      return vbslq_f32( vcltq_f32( a, b ), a, b );
    }
    inline float32x4_t emax_f32( float32x4_t a, float32x4_t b ) {
      return vbslq_f32( vcgtq_f32( a, b ), a, b );
    }
    inline float64x2_t emin_f64( float64x2_t a, float64x2_t b ) {
      return vbslq_f64( vcltq_f64( a, b ), a, b );
    }
    inline float64x2_t emax_f64( float64x2_t a, float64x2_t b ) {
      return vbslq_f64( vcgtq_f64( a, b ), a, b );
    }

    // ---- Equality checks (exact IEEE: NaN != NaN) -------------------------------------------
    inline bool all_eq_f32( float32x4_t a, float32x4_t b ) {
      return vminvq_u32( vceqq_f32( a, b ) ) == 0xFFFFFFFFu;
    }
    inline bool all_eq_xy_f32( float32x4_t a, float32x4_t b ) {
      uint32x4_t eq = vceqq_f32( a, b );
      return vgetq_lane_u64( vreinterpretq_u64_u32( eq ), 0 ) == 0xFFFFFFFFFFFFFFFFull;
    }
    inline bool all_eq_xyz_f32( float32x4_t a, float32x4_t b ) {
      uint32x4_t eq = vsetq_lane_u32( 0xFFFFFFFFu, vceqq_f32( a, b ), 3 );
      return vminvq_u32( eq ) == 0xFFFFFFFFu;
    }
    inline bool all_eq_f64( float64x2_t a, float64x2_t b ) {
      uint64x2_t eq = vceqq_f64( a, b );
      return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
    }

    // ---- Shuffles / swizzles ----------------------------------------------------------------
    inline float64x2_t swap_f64( float64x2_t x ) { return vextq_f64( x, x, 1 ); }

    inline float32x4_t tbl1_f32( float32x4_t x, uint8x16_t idx ) {
      return vreinterpretq_f32_u8( vqtbl1q_u8( vreinterpretq_u8_f32( x ), idx ) );
    }
    inline float32x4_t tbl2_f32( float32x4_t a, float32x4_t b, uint8x16_t idx ) {
      uint8x16x2_t pair = { { vreinterpretq_u8_f32( a ), vreinterpretq_u8_f32( b ) } };
      return vreinterpretq_f32_u8( vqtbl2q_u8( pair, idx ) );
    }

    // [ x1 x2 x0 0 ] and [ x2 x0 x1 0 ] in a single tbl.16b (0xFF zeroes lane 3 for free).
    inline float32x4_t rot1_xyz_f32( float32x4_t x ) {
      const uint8x16_t idx = { 4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3, 255, 255, 255, 255 };
      return tbl1_f32( x, idx );
    }
    inline float32x4_t rot2_xyz_f32( float32x4_t x ) {
      const uint8x16_t idx = { 8, 9, 10, 11, 0, 1, 2, 3, 4, 5, 6, 7, 255, 255, 255, 255 };
      return tbl1_f32( x, idx );
    }

    // ---- Exact dot products matching styx's FMA formulas ------------------------------------
    // vec2f: fma(a0, b0, a1 * b1)
    inline fp32 dot2_f32( float32x4_t a, float32x4_t b ) {
      return helpers::fmadd( vgetq_lane_f32( a, 0 ), vgetq_lane_f32( b, 0 ),
                             vgetq_lane_f32( a, 1 ) * vgetq_lane_f32( b, 1 ) );
    }
    // vec3f: fma(a0, b0, a1 * b1) + a2 * b2
    inline fp32 dot3_f32( float32x4_t a, float32x4_t b ) {
      fp32 s = helpers::fmadd( vgetq_lane_f32( a, 0 ), vgetq_lane_f32( b, 0 ),
                               vgetq_lane_f32( a, 1 ) * vgetq_lane_f32( b, 1 ) );
      return s + vgetq_lane_f32( a, 2 ) * vgetq_lane_f32( b, 2 );
    }
    // vec4f / quatf: fma(a0, b0, a1 * b1) + fma(a2, b2, a3 * b3)
    inline fp32 dot4_f32( float32x4_t a, float32x4_t b ) {
      float32x4_t even  = vuzp1q_f32( a, b ); // [ a0 a2 b0 b2 ]
      float32x4_t odd   = vuzp2q_f32( a, b ); // [ a1 a3 b1 b3 ]
      float32x2_t pairs = vfma_f32(
        vmul_f32( vget_low_f32( odd ), vget_high_f32( odd ) ), vget_low_f32( even ),
        vget_high_f32( even )
      );
      return vget_lane_f32( pairs, 0 ) + vget_lane_f32( pairs, 1 );
    }

    // vec2: fma(a0, b0, a1 * b1)
    inline fp64 dot2_f64( float64x2_t a, float64x2_t b ) {
      return helpers::fmadd( vgetq_lane_f64( a, 0 ), vgetq_lane_f64( b, 0 ),
                             vgetq_lane_f64( a, 1 ) * vgetq_lane_f64( b, 1 ) );
    }
    // vec3: fma(a0, b0, a1 * b1) + a2 * b2
    inline fp64 dot3_f64( float64x2_t a0, float64x2_t a1, float64x2_t b0, float64x2_t b1 ) {
      fp64 s = helpers::fmadd( vgetq_lane_f64( a0, 0 ), vgetq_lane_f64( b0, 0 ),
                               vgetq_lane_f64( a0, 1 ) * vgetq_lane_f64( b0, 1 ) );
      return s + vgetq_lane_f64( a1, 0 ) * vgetq_lane_f64( b1, 0 );
    }
    // vec4 / quat: (fma(a0, b0, a1 * b1) + a2 * b2) + a3 * b3
    inline fp64 dot4_f64( float64x2_t a0, float64x2_t a1, float64x2_t b0, float64x2_t b1 ) {
      float64x2_t p1 = vmulq_f64( a1, b1 );
      fp64        s  = helpers::fmadd( vgetq_lane_f64( a0, 0 ), vgetq_lane_f64( b0, 0 ),
                                       vgetq_lane_f64( a0, 1 ) * vgetq_lane_f64( b0, 1 ) );
      return ( s + vgetq_lane_f64( p1, 0 ) ) + vgetq_lane_f64( p1, 1 );
    }

    // ---- 2x2 block products for mat4f inverse (matches helpers/mat2_blocks.inl) -------------
    // Uses single-instruction vrev64 / vext / vqtbl1q_u8 and pre-negates the subtracted factor
    // so vneg executes off the vmul -> vfma critical path.
    inline float32x4_t mat2_mul_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i0303 = { 0, 1, 2, 3, 12, 13, 14, 15, 0, 1, 2, 3, 12, 13, 14, 15 };
      const uint8x16_t i2121 = { 8, 9, 10, 11, 4, 5, 6, 7, 8, 9, 10, 11, 4, 5, 6, 7 };
      float32x4_t      b0303 = tbl1_f32( b, i0303 );
      float32x4_t      b2121 = tbl1_f32( b, i2121 );
      float32x4_t      a1032 = vrev64q_f32( a );
      return vfmaq_f32( vmulq_f32( a1032, b2121 ), a, b0303 );
    }
    inline float32x4_t mat2_adj_mul_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i3300 = { 12, 13, 14, 15, 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3 };
      const uint8x16_t i1122 = { 4, 5, 6, 7, 4, 5, 6, 7, 8, 9, 10, 11, 8, 9, 10, 11 };
      float32x4_t      a3300 = tbl1_f32( a, i3300 );
      float32x4_t      a1122 = vnegq_f32( tbl1_f32( a, i1122 ) );
      float32x4_t      b2301 = vextq_f32( b, b, 2 );
      return vfmaq_f32( vmulq_f32( a1122, b2301 ), a3300, b );
    }
    inline float32x4_t mat2_mul_adj_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i3030 = { 12, 13, 14, 15, 0, 1, 2, 3, 12, 13, 14, 15, 0, 1, 2, 3 };
      const uint8x16_t i2121 = { 8, 9, 10, 11, 4, 5, 6, 7, 8, 9, 10, 11, 4, 5, 6, 7 };
      float32x4_t      b3030 = tbl1_f32( b, i3030 );
      float32x4_t      b2121 = vnegq_f32( tbl1_f32( b, i2121 ) );
      float32x4_t      a1032 = vrev64q_f32( a );
      return vfmaq_f32( vmulq_f32( a1032, b2121 ), a, b3030 );
    }

  } // namespace neon
} // namespace styx

namespace styx {

  namespace neon {
    inline vec2f vec2f_raw( float32x4_t d ) {
      vec2f r;
      r.s = d;
      return r;
    }
  } // namespace neon

  inline vec2f::vec2f( fp32 x, fp32 y ) { s = neon::make_f32x4( x, y, 0.0f, 0.0f ); }
  inline vec2f::vec2f( fp32 o ) { s = neon::make_f32x4( o, o, 0.0f, 0.0f ); }
  inline vec2f::vec2f( const float32x4_t &d ) { s = neon::keep_xy_f32( d ); }
  inline vec2f::vec2f( const vec_union &d ) {
    s = vcombine_f32( vcvt_f32_f64( d.h[0] ), vdup_n_f32( 0.0f ) );
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const float32x4_t &o ) {
    s = neon::keep_xy_f32( o );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, neon::make_f32x4( o, o, 0.0f, 0.0f ) );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, neon::make_f32x4( o, o, 0.0f, 0.0f ) );
    return *this;
  }
  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = neon::keep_xy_f32( vmulq_n_f32( s, o ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = neon::keep_xy_f32( vdivq_f32( s, o.s ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = neon::keep_xy_f32( vdivq_f32( s, vdupq_n_f32( o ) ) );
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    return neon::all_eq_xy_f32( a.s, b.s );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    return !neon::all_eq_xy_f32( a.s, b.s );
  }
  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) {
    return neon::vec2f_raw( neon::xor_f32( v.s, neon::signs_xy_u32() ) );
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vaddq_f32( a.s, b.s ) );
  }
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( vaddq_f32( v.s, neon::make_f32x4( o, o, 0.0f, 0.0f ) ) );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( vaddq_f32( neon::make_f32x4( o, o, 0.0f, 0.0f ), v.s ) );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vsubq_f32( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( vsubq_f32( v.s, neon::make_f32x4( o, o, 0.0f, 0.0f ) ) );
  }
  inline vec2f operator-( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( vsubq_f32( neon::make_f32x4( o, o, 0.0f, 0.0f ), v.s ) );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vmulq_f32( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vmulq_n_f32( v.s, o ) ) );
  }
  inline vec2f operator*( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vmulq_n_f32( v.s, o ) ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( a.s, b.s ) ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( v.s, vdupq_n_f32( o ) ) ) );
  }
  inline vec2f operator/( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( vdupq_n_f32( o ), v.s ) ) );
  }

  inline fp32  dot( const vec2f &a, const vec2f &b ) { return neon::dot2_f32( a.s, b.s ); }
  inline fp32  len( const vec2f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec2f &a ) { return dot( a, a ); }
  inline vec2f norm( const vec2f &a ) {
    fp32 l = std::sqrt( dot( a, a ) );
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( a.s, vdupq_n_f32( l ) ) ) );
  }

  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return neon::vec2f_raw( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::emin_f32( a.s, b.s ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::emax_f32( a.s, b.s ) );
  }
  inline vec2f rot_90( const vec2f &a ) {
    float32x4_t yx = __builtin_shufflevector( a.s, a.s, 1, 0, 2, 3 );
    const uint32x4_t flip = { 0x80000000u, 0u, 0u, 0u };
    return neon::vec2f_raw( neon::xor_f32( yx, flip ) );
  }
  inline vec2f rot_n90( const vec2f &a ) {
    float32x4_t yx = __builtin_shufflevector( a.s, a.s, 1, 0, 2, 3 );
    const uint32x4_t flip = { 0u, 0x80000000u, 0u, 0u };
    return neon::vec2f_raw( neon::xor_f32( yx, flip ) );
  }
  inline vec2f sgn( const vec2f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_xy_u32() );
    return neon::vec2f_raw(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_xy_f32() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline vec3f vec3f_raw( float32x4_t d ) {
      vec3f r;
      r.s = d;
      return r;
    }
  } // namespace neon

  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) { s = neon::make_f32x4( x, y, z, 0.0f ); }
  inline vec3f::vec3f( fp32 o ) { s = neon::make_f32x4( o, o, o, 0.0f ); }
  inline vec3f::vec3f( const float32x4_t &d ) { s = neon::keep_xyz_f32( d ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = neon::keep_xyz_f32( helpers::cvt_f32x4( d ) );
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const float32x4_t &o ) {
    s = neon::keep_xyz_f32( o );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, neon::make_f32x4( o, o, o, 0.0f ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, neon::make_f32x4( o, o, o, 0.0f ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s = neon::keep_xyz_f32( vmulq_n_f32( s, o ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = neon::keep_xyz_f32( vdivq_f32( s, o.s ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = neon::keep_xyz_f32( vdivq_f32( s, vdupq_n_f32( o ) ) );
    return *this;
  }

  inline vec_union_f vec3f::to128() const { return *this; }
  inline vec_union   vec3f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    return neon::all_eq_xyz_f32( a.s, b.s );
  }
  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    return !neon::all_eq_xyz_f32( a.s, b.s );
  }
  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) {
    return neon::vec3f_raw( neon::xor_f32( v.s, neon::signs_xyz_u32() ) );
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vaddq_f32( a.s, b.s ) );
  }
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( vaddq_f32( v.s, neon::make_f32x4( o, o, o, 0.0f ) ) );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( vaddq_f32( neon::make_f32x4( o, o, o, 0.0f ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vsubq_f32( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( vsubq_f32( v.s, neon::make_f32x4( o, o, o, 0.0f ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( vsubq_f32( neon::make_f32x4( o, o, o, 0.0f ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vmulq_f32( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vmulq_n_f32( v.s, o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vmulq_n_f32( v.s, o ) ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( a.s, b.s ) ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( v.s, vdupq_n_f32( o ) ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( vdupq_n_f32( o ), v.s ) ) );
  }

  inline fp32 dot( const vec3f &a, const vec3f &b ) { return neon::dot3_f32( a.s, b.s ); }

  // fma( a_rot1, b_rot2, -(a_rot2 * b_rot1) ), matching scalar fmsub( ay, bz, az * by ) etc.
  // rot1/rot2 zero lane 3 via tbl, so lane 3 is 0*0 - 0*0 = +0 (except Inf/NaN -> keep_xyz).
  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    float32x4_t a1 = neon::rot1_xyz_f32( a.s ); // [ ay az ax 0 ]
    float32x4_t b1 = neon::rot1_xyz_f32( b.s ); // [ by bz bx 0 ]
    float32x4_t a2 = neon::rot2_xyz_f32( a.s ); // [ az ax ay 0 ]
    float32x4_t b2 = neon::rot2_xyz_f32( b.s ); // [ bz bx by 0 ]
    return neon::vec3f_raw( vfmaq_f32( vmulq_f32( vnegq_f32( a2 ), b1 ), a1, b2 ) );
  }

  inline fp32  len( const vec3f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec3f &a ) { return dot( a, a ); }
  inline vec3f norm( const vec3f &a ) {
    fp32 l = std::sqrt( dot( a, a ) );
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( a.s, vdupq_n_f32( l ) ) ) );
  }

  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return neon::vec3f_raw( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::emin_f32( a.s, b.s ) );
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::emax_f32( a.s, b.s ) );
  }
  inline vec3f sgn( const vec3f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_xyz_u32() );
    return neon::vec3f_raw(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_xyz_f32() ) ) )
    );
  }
  inline bool all_at_most( const vec3f &a, const vec3f &b ) {
    uint32x4_t in = vcleq_f32( a.s, b.s );
    return ( vgetq_lane_u32( in, 0 ) & vgetq_lane_u32( in, 1 ) & vgetq_lane_u32( in, 2 ) ) != 0;
  }

} // namespace styx

namespace styx {

  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) { s = neon::make_f32x4( x, y, z, w ); }
  inline vec4f::vec4f( const vec3f &v, fp32 w ) { s = vsetq_lane_f32( w, v.s, 3 ); }
  inline vec4f::vec4f( fp32 o ) { s = vdupq_n_f32( o ); }
  inline vec4f::vec4f( const float32x4_t &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = helpers::cvt_f32x4( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const float32x4_t &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = vmulq_n_f32( s, o );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = vdivq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = vdivq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return neon::all_eq_f32( a.s, b.s );
  }
  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return !neon::all_eq_f32( a.s, b.s );
  }
  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) { return vec4f( vnegq_f32( v.s ) ); }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) { return vec4f( vaddq_f32( a.s, b.s ) ); }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    return vec4f( vaddq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    return vec4f( vaddq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) { return vec4f( vsubq_f32( a.s, b.s ) ); }
  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    return vec4f( vsubq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    return vec4f( vsubq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) { return vec4f( vmulq_f32( a.s, b.s ) ); }
  inline vec4f operator*( const vec4f &v, const fp32 o ) { return vec4f( vmulq_n_f32( v.s, o ) ); }
  inline vec4f operator*( const fp32 o, const vec4f &v ) { return vec4f( vmulq_n_f32( v.s, o ) ); }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) { return vec4f( vdivq_f32( a.s, b.s ) ); }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    return vec4f( vdivq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    return vec4f( vdivq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline fp32  dot( const vec4f &a, const vec4f &b ) { return neon::dot4_f32( a.s, b.s ); }
  inline fp32  len( const vec4f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    return vec4f( vdivq_f32( a.s, vdupq_n_f32( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( neon::emin_f32( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( neon::emax_f32( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_u32() );
    return vec4f(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_f32() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    // Quaternion product matching scalar FMA pairs bit for bit:
    //   i = fma( ar, bi,  ai*br ) + fma(  aj, bk, -ak*bj )
    //   j = fma( ar, bj, -ai*bk ) + fma(  aj, br,  ak*bi )
    //   k = fma( ar, bk,  ai*bj ) + fma( -aj, bi,  ak*br )
    //   r = fma( ar, br, -ai*bi ) + fma( -aj, bj, -ak*bk )
    inline float32x4_t quatf_mul( float32x4_t a, float32x4_t b ) {
      const uint32x4_t s0101 = { 0u, 0x80000000u, 0u, 0x80000000u };
      const uint32x4_t s0011 = { 0u, 0u, 0x80000000u, 0x80000000u };
      const uint32x4_t s1001 = { 0x80000000u, 0u, 0u, 0x80000000u };
      float32x4_t      b_ext = vextq_f32( b, b, 2 );                  // [ bk br bi bj ]
      float32x4_t      b1    = xor_f32( vrev64q_f32( b_ext ), s0101 ); // [ br -bk bj -bi ]
      float32x4_t      b2    = xor_f32( b_ext, s0011 );                // [ bk br -bi -bj ]
      float32x4_t      b3    = xor_f32( vrev64q_f32( b ), s1001 );     // [ -bj bi br -bk ]
      float32x4_t      p0    = vfmaq_laneq_f32( vmulq_laneq_f32( b1, a, 0 ), b, a, 3 );
      float32x4_t      p1    = vfmaq_laneq_f32( vmulq_laneq_f32( b3, a, 2 ), b2, a, 1 );
      return vaddq_f32( p0, p1 );
    }
  } // namespace neon

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = neon::make_f32x4( i, j, k, r ); }
  inline quatf::quatf( fp32 o ) { s = vdupq_n_f32( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) { s = vsetq_lane_f32( o, v.s, 3 ); }
  inline quatf::quatf( const float32x4_t &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = helpers::cvt_f32x4( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const float32x4_t &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    s = neon::quatf_mul( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = vmulq_n_f32( s, o );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = vdivq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = vdivq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0.0f, 0.0f, 0.0f, 1.0f ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( vsetq_lane_f32( sc.cos, vmulq_n_f32( unit_axel.s, sc.sin ), 3 ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0.0f, 0.0f, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0.0f, sc.sin, 0.0f, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0.0f, 0.0f, sc.sin, sc.cos );
  }

  inline bool operator==( const quatf &a, const quatf &b ) {
    return neon::all_eq_f32( a.s, b.s );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return !neon::all_eq_f32( a.s, b.s );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  inline quatf operator-( const quatf &v ) { return quatf( vnegq_f32( v.s ) ); }
  inline quatf operator+( const quatf &a, const quatf &b ) { return quatf( vaddq_f32( a.s, b.s ) ); }
  inline quatf operator-( const quatf &a, const quatf &b ) { return quatf( vsubq_f32( a.s, b.s ) ); }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( neon::quatf_mul( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) { return quatf( vmulq_n_f32( a.s, b ) ); }
  inline quatf operator*( fp32 a, const quatf &b ) { return quatf( vmulq_n_f32( b.s, a ) ); }
  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( vdivq_f32( a.s, vdupq_n_f32( b ) ) );
  }

  inline fp32  dot( const quatf &a, const quatf &b ) { return neon::dot4_f32( a.s, b.s ); }
  inline fp32  len( const quatf &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    return quatf( vdivq_f32( a.s, vdupq_n_f32( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( neon::emin_f32( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( neon::emax_f32( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    return quatf( neon::xor_f32( a.s, neon::signs_xyz_u32() ) );
  }

  // Matches scalar FMA order bit for bit:
  //   t   = fnmadd( r_rot2, v_rot1, fmadd( rr, v, r_rot1 * v_rot2 ) )
  //   tr  = -dot3( r, v )
  //   out = fmadd( t_rot2, r_rot1, fnmadd( t_rot1, r_rot2, fmsub( t, rr, tr * r ) ) )
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    float32x4_t r1 = neon::rot1_xyz_f32( r.s ); // [ rj rk ri rr ]
    float32x4_t r2 = neon::rot2_xyz_f32( r.s ); // [ rk ri rj rr ]
    float32x4_t v1 = neon::rot1_xyz_f32( v.s ); // [ vj vk vi 0 ]
    float32x4_t v2 = neon::rot2_xyz_f32( v.s ); // [ vk vi vj 0 ]

    float32x4_t t  = vfmaq_laneq_f32( vmulq_f32( r1, v2 ), v.s, r.s, 3 );
    t              = vfmsq_f32( t, r2, v1 );
    fp32        tr = -neon::dot3_f32( r.s, v.s );

    float32x4_t t1  = neon::rot1_xyz_f32( t );
    float32x4_t t2  = neon::rot2_xyz_f32( t );
    float32x4_t out = vfmaq_laneq_f32( vnegq_f32( vmulq_n_f32( r.s, tr ) ), t, r.s, 3 );
    out             = vfmsq_f32( out, t1, r2 );
    out             = vfmaq_f32( out, t2, r1 );
    return neon::vec3f_raw( neon::keep_xyz_f32( out ) );
  }

  // Matches scalar FMA order bit for bit:
  //   t = 2 * cross( r.ijk, v ), out = fmadd( r.r, t, v ) + cross( r.ijk, t )
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    float32x4_t r1 = neon::rot1_xyz_f32( r.s ); // [ rj rk ri rr ]
    float32x4_t r2 = neon::rot2_xyz_f32( r.s ); // [ rk ri rj rr ]
    float32x4_t v1 = neon::rot1_xyz_f32( v.s ); // [ vj vk vi 0 ]
    float32x4_t v2 = neon::rot2_xyz_f32( v.s ); // [ vk vi vj 0 ]
    float32x4_t t  = vfmaq_f32( vmulq_f32( vnegq_f32( r2 ), v1 ), r1, v2 );
    t              = vaddq_f32( t, t );
    float32x4_t t1 = neon::rot1_xyz_f32( t );
    float32x4_t t2 = neon::rot2_xyz_f32( t );
    float32x4_t c  = vfmaq_f32( vmulq_f32( vnegq_f32( r2 ), t1 ), r1, t2 );
    float32x4_t o  = vaddq_f32( vfmaq_laneq_f32( v.s, t, r.s, 3 ), c );
    return neon::vec3f_raw( neon::keep_xyz_f32( o ) );
  }

  inline quatf sgn( const quatf &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_u32() );
    return quatf(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_f32() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline mat2f mat2f_raw( float32x4_t m ) {
      mat2f r;
      r._m.s = m;
      return r;
    }

    // a * b: element (i, j) = fma( a[i][0], b[0][j], a[i][1] * b[1][j] )
    inline float32x4_t m2f_product( float32x4_t a, float32x4_t b ) {
      float32x4_t a0 = __builtin_shufflevector( a, a, 0, 0, 2, 2 );
      float32x4_t a1 = __builtin_shufflevector( a, a, 1, 1, 3, 3 );
      float32x4_t b0 = __builtin_shufflevector( b, b, 0, 1, 0, 1 );
      float32x4_t b1 = __builtin_shufflevector( b, b, 2, 3, 2, 3 );
      return vfmaq_f32( vmulq_f32( a1, b1 ), a0, b0 );
    }
  } // namespace neon

  inline mat2f::mat2f( fp32 s ) { _m.s = vdupq_n_f32( s ); }
  inline mat2f::mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 ) {
    _m.s = neon::make_f32x4( m00, m01, m10, m11 );
  }
  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
    _m.s = vcombine_f32( vget_low_f32( r0.s ), vget_low_f32( r1.s ) );
  }
  inline mat2f::mat2f( const float32x4_t &r0, const float32x4_t &r1 ) {
    _m.s = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r1 ) );
  }
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.s = vcombine_f32( vcvt_f32_f64( r0.h[0] ), vcvt_f32_f64( r1.h[0] ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _m.s = o._m.s;
    return *this;
  }
  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _m.s = vaddq_f32( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _m.s = vsubq_f32( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    _m.s = neon::m2f_product( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator*=( fp32 o ) {
    _m.s = vmulq_n_f32( _m.s, o );
    return *this;
  }
  inline mat2f &mat2f::operator/=( fp32 o ) {
    _m.s = vdivq_f32( _m.s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const {
    return neon::vec2f_raw(
      vcombine_f32( n == 0 ? vget_low_f32( _m.s ) : vget_high_f32( _m.s ), vdup_n_f32( 0.0f ) )
    );
  }
  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1.0f, 0.0f, 0.0f, 1.0f ); }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return neon::all_eq_f32( a._m.s, b._m.s );
  }
  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return !neon::all_eq_f32( a._m.s, b._m.s );
  }
  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2f operator-( const mat2f &m ) { return neon::mat2f_raw( vnegq_f32( m._m.s ) ); }
  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vaddq_f32( a._m.s, b._m.s ) );
  }
  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vsubq_f32( a._m.s, b._m.s ) );
  }
  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( neon::m2f_product( a._m.s, b._m.s ) );
  }
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    float32x2_t r = vfma_laneq_f32(
      vmul_laneq_f32( vget_high_f32( m._m.s ), v.s, 1 ), vget_low_f32( m._m.s ), v.s, 0
    );
    return neon::vec2f_raw( vcombine_f32( r, vdup_n_f32( 0.0f ) ) );
  }
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    float32x2_t c0 = vuzp1_f32( vget_low_f32( m._m.s ), vget_high_f32( m._m.s ) );
    float32x2_t c1 = vuzp2_f32( vget_low_f32( m._m.s ), vget_high_f32( m._m.s ) );
    float32x2_t r  = vfma_laneq_f32( vmul_laneq_f32( c1, v.s, 1 ), c0, v.s, 0 );
    return neon::vec2f_raw( vcombine_f32( r, vdup_n_f32( 0.0f ) ) );
  }
  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return neon::mat2f_raw( vmulq_n_f32( m._m.s, v ) );
  }
  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return neon::mat2f_raw( vmulq_n_f32( m._m.s, v ) );
  }
  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return neon::mat2f_raw( vdivq_f32( m._m.s, vdupq_n_f32( s ) ) );
  }

  inline mat2f transpose( const mat2f &m ) {
    return neon::mat2f_raw( __builtin_shufflevector( m._m.s, m._m.s, 0, 2, 1, 3 ) );
  }
  inline fp32 determinant( const mat2f &m ) {
    return helpers::fmsub(
      vgetq_lane_f32( m._m.s, 0 ), vgetq_lane_f32( m._m.s, 3 ),
      vgetq_lane_f32( m._m.s, 1 ) * vgetq_lane_f32( m._m.s, 2 )
    );
  }
  inline mat2f inverse( const mat2f &m ) {
    fp32             det  = determinant( m );
    const uint32x4_t flip = { 0u, 0x80000000u, 0x80000000u, 0u };
    float32x4_t      adj  = neon::xor_f32( __builtin_shufflevector( m._m.s, m._m.s, 3, 1, 2, 0 ), flip );
    return neon::mat2f_raw( vdivq_f32( adj, vdupq_n_f32( det ) ) );
  }
  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vmulq_f32( a._m.s, b._m.s ) );
  }

} // namespace styx

namespace styx {

  namespace neon {
    // Row * mat3f: fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ), matching scalar FMA order.
    inline float32x4_t mat3f_row( float32x4_t row, const mat3f &b ) {
      float32x4_t s = vmulq_laneq_f32( b._r[1].s, row, 1 );
      s             = vfmaq_laneq_f32( s, b._r[0].s, row, 0 );
      s             = vfmaq_laneq_f32( s, b._r[2].s, row, 2 );
      return keep_xyz_f32( s );
    }

    inline void transpose3_f32(
      float32x4_t r0, float32x4_t r1, float32x4_t r2,
      float32x4_t &c0, float32x4_t &c1, float32x4_t &c2
    ) {
      float32x4_t z    = vdupq_n_f32( 0.0f );
      float32x4_t t01l = vzip1q_f32( r0, r1 ); // [ m00 m10 m01 m11 ]
      float32x4_t t01h = vzip2q_f32( r0, r1 ); // [ m02 m12 0   0   ]
      float32x4_t t2l  = vzip1q_f32( r2, z );  // [ m20 0   m21 0   ]
      float32x4_t t2h  = vzip2q_f32( r2, z );  // [ m22 0   0   0   ]
      c0 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t2l ) ) );
      c1 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t2l ) ) );
      c2 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t2h ) ) );
    }
  } // namespace neon

  inline mat3f::mat3f( fp32 s ) {
    float32x4_t r = neon::make_f32x4( s, s, s, 0.0f );
    _r[0].s       = r;
    _r[1].s       = r;
    _r[2].s       = r;
  }

  // clang-format off
  inline mat3f::mat3f(
    fp32 m00, fp32 m01, fp32 m02,
    fp32 m10, fp32 m11, fp32 m12,
    fp32 m20, fp32 m21, fp32 m22
  ) {
    _r[0].s = neon::make_f32x4( m00, m01, m02, 0.0f );
    _r[1].s = neon::make_f32x4( m10, m11, m12, 0.0f );
    _r[2].s = neon::make_f32x4( m20, m21, m22, 0.0f );
  }
  // clang-format on

  inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
    _r[0].s = neon::keep_xyz_f32( r0.s );
    _r[1].s = neon::keep_xyz_f32( r1.s );
    _r[2].s = neon::keep_xyz_f32( r2.s );
  }
  inline mat3f::mat3f( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 ) {
    _r[0].s = neon::keep_xyz_f32( r0 );
    _r[1].s = neon::keep_xyz_f32( r1 );
    _r[2].s = neon::keep_xyz_f32( r2 );
  }
  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r0 ) );
    _r[1].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r1 ) );
    _r[2].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r2 ) );
  }

  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
  }
  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    return *this;
  }

  inline mat3f &mat3f::operator+=( const mat3f &o ) {
    _r[0].s = vaddq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vaddq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vaddq_f32( _r[2].s, o._r[2].s );
    return *this;
  }
  inline mat3f &mat3f::operator-=( const mat3f &o ) {
    _r[0].s = vsubq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vsubq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vsubq_f32( _r[2].s, o._r[2].s );
    return *this;
  }
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    float32x4_t r0 = neon::mat3f_row( _r[0].s, o );
    float32x4_t r1 = neon::mat3f_row( _r[1].s, o );
    float32x4_t r2 = neon::mat3f_row( _r[2].s, o );
    _r[0].s        = r0;
    _r[1].s        = r1;
    _r[2].s        = r2;
    return *this;
  }
  inline mat3f &mat3f::operator*=( fp32 o ) {
    _r[0].s = neon::keep_xyz_f32( vmulq_n_f32( _r[0].s, o ) );
    _r[1].s = neon::keep_xyz_f32( vmulq_n_f32( _r[1].s, o ) );
    _r[2].s = neon::keep_xyz_f32( vmulq_n_f32( _r[2].s, o ) );
    return *this;
  }
  inline mat3f &mat3f::operator/=( fp32 o ) {
    float32x4_t s = vdupq_n_f32( o );
    _r[0].s       = neon::keep_xyz_f32( vdivq_f32( _r[0].s, s ) );
    _r[1].s       = neon::keep_xyz_f32( vdivq_f32( _r[1].s, s ) );
    _r[2].s       = neon::keep_xyz_f32( vdivq_f32( _r[2].s, s ) );
    return *this;
  }

  inline vec3f mat3f::operator()( uint32 n ) const { return neon::vec3f_raw( _r[n].s ); }
  inline void  mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r;
    r._r[0].s = neon::make_f32x4( 1.0f, 0.0f, 0.0f, 0.0f );
    r._r[1].s = neon::make_f32x4( 0.0f, 1.0f, 0.0f, 0.0f );
    r._r[2].s = neon::make_f32x4( 0.0f, 0.0f, 1.0f, 0.0f );
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    uint32x4_t e = vandq_u32(
      vandq_u32( vceqq_f32( a._r[0].s, b._r[0].s ), vceqq_f32( a._r[1].s, b._r[1].s ) ),
      vceqq_f32( a._r[2].s, b._r[2].s )
    );
    return vminvq_u32( e ) == 0xFFFFFFFFu;
  }
  inline bool operator!=( const mat3f &a, const mat3f &b ) { return !( a == b ); }
  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    uint32x4_t sign = neon::signs_xyz_u32();
    mat3f      r;
    r._r[0].s = neon::xor_f32( m._r[0].s, sign );
    r._r[1].s = neon::xor_f32( m._r[1].s, sign );
    r._r[2].s = neon::xor_f32( m._r[2].s, sign );
    return r;
  }
  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vaddq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vaddq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vaddq_f32( a._r[2].s, b._r[2].s );
    return r;
  }
  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vsubq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vsubq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vsubq_f32( a._r[2].s, b._r[2].s );
    return r;
  }
  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = neon::mat3f_row( a._r[0].s, b );
    r._r[1].s = neon::mat3f_row( a._r[1].s, b );
    r._r[2].s = neon::mat3f_row( a._r[2].s, b );
    return r;
  }
  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    return neon::vec3f_raw( neon::mat3f_row( v.s, m ) );
  }
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    float32x4_t c0, c1, c2;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, c0, c1, c2 );
    float32x4_t s = vmulq_laneq_f32( c1, v.s, 1 );
    s             = vfmaq_laneq_f32( s, c0, v.s, 0 );
    s             = vfmaq_laneq_f32( s, c2, v.s, 2 );
    return neon::vec3f_raw( neon::keep_xyz_f32( s ) );
  }
  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    mat3f r;
    r._r[0].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[0].s, v ) );
    r._r[1].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[1].s, v ) );
    r._r[2].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[2].s, v ) );
    return r;
  }
  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }
  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    float32x4_t sv = vdupq_n_f32( s );
    mat3f       r;
    r._r[0].s = neon::keep_xyz_f32( vdivq_f32( m._r[0].s, sv ) );
    r._r[1].s = neon::keep_xyz_f32( vdivq_f32( m._r[1].s, sv ) );
    r._r[2].s = neon::keep_xyz_f32( vdivq_f32( m._r[2].s, sv ) );
    return r;
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, r._r[0].s, r._r[1].s, r._r[2].s );
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
    fp32 a = m._r[0].x, b = m._r[0].y, c = m._r[0].z;
    fp32 d = m._r[1].x, e = m._r[1].y, f = m._r[1].z;
    fp32 g = m._r[2].x, h = m._r[2].y, i = m._r[2].z;
    fp32 s = helpers::fmadd( a * e, i, b * f * g );
    s      = helpers::fmadd( c * d, h, s );
    s      = helpers::fnmadd( c * e, g, s );
    s      = helpers::fnmadd( b * d, i, s );
    return helpers::fnmadd( a * f, h, s );
    // clang-format on
  }

  inline mat3f inverse( const mat3f &m ) {
    float32x4_t x0, x1, x2;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, x0, x1, x2 );
    float32x4_t x0_r1 = neon::rot1_xyz_f32( x0 ), x0_r2 = neon::rot2_xyz_f32( x0 );
    float32x4_t x1_r1 = neon::rot1_xyz_f32( x1 ), x1_r2 = neon::rot2_xyz_f32( x1 );
    float32x4_t x2_r1 = neon::rot1_xyz_f32( x2 ), x2_r2 = neon::rot2_xyz_f32( x2 );
    float32x4_t c0    = vfmaq_f32( vmulq_f32( vnegq_f32( x1_r2 ), x2_r1 ), x1_r1, x2_r2 );
    float32x4_t c1    = vfmaq_f32( vmulq_f32( vnegq_f32( x2_r2 ), x0_r1 ), x2_r1, x0_r2 );
    float32x4_t c2    = vfmaq_f32( vmulq_f32( vnegq_f32( x0_r2 ), x1_r1 ), x0_r1, x1_r2 );
    float32x4_t det   = vdupq_n_f32( neon::dot3_f32( x0, c0 ) );
    mat3f       r;
    r._r[0].s = neon::keep_xyz_f32( vdivq_f32( c0, det ) );
    r._r[1].s = neon::keep_xyz_f32( vdivq_f32( c1, det ) );
    r._r[2].s = neon::keep_xyz_f32( vdivq_f32( c2, det ) );
    return r;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vmulq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vmulq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vmulq_f32( a._r[2].s, b._r[2].s );
    return r;
  }

} // namespace styx

namespace styx {

  namespace neon {
    // Row * mat4f: fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ) )
    inline float32x4_t mat4f_row( float32x4_t row, const mat4f &b ) {
      float32x4_t s = vmulq_laneq_f32( b._r[1].s, row, 1 );
      s             = vfmaq_laneq_f32( s, b._r[0].s, row, 0 );
      s             = vfmaq_laneq_f32( s, b._r[2].s, row, 2 );
      s             = vfmaq_laneq_f32( s, b._r[3].s, row, 3 );
      return s;
    }

    inline void transpose4_f32(
      float32x4_t r0, float32x4_t r1, float32x4_t r2, float32x4_t r3,
      float32x4_t &c0, float32x4_t &c1, float32x4_t &c2, float32x4_t &c3
    ) {
      float32x4_t t01l = vzip1q_f32( r0, r1 ); // [ m00 m10 m01 m11 ]
      float32x4_t t01h = vzip2q_f32( r0, r1 ); // [ m02 m12 m03 m13 ]
      float32x4_t t23l = vzip1q_f32( r2, r3 ); // [ m20 m30 m21 m31 ]
      float32x4_t t23h = vzip2q_f32( r2, r3 ); // [ m22 m32 m23 m33 ]
      c0 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t23l ) ) );
      c1 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t23l ) ) );
      c2 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t23h ) ) );
      c3 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t23h ) ) );
    }
  } // namespace neon

  inline mat4f::mat4f( fp32 s ) {
    float32x4_t ss = vdupq_n_f32( s );
    _r[0].s        = ss;
    _r[1].s        = ss;
    _r[2].s        = ss;
    _r[3].s        = ss;
  }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    _r[0].s = neon::make_f32x4( m00, m01, m02, m03 );
    _r[1].s = neon::make_f32x4( m10, m11, m12, m13 );
    _r[2].s = neon::make_f32x4( m20, m21, m22, m23 );
    _r[3].s = neon::make_f32x4( m30, m31, m32, m33 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }
  inline mat4f::mat4f(
    const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
  ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0].s = helpers::cvt_f32x4( r0 );
    _r[1].s = helpers::cvt_f32x4( r1 );
    _r[2].s = helpers::cvt_f32x4( r2 );
    _r[3].s = helpers::cvt_f32x4( r3 );
  }

  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    _r[3].s = o._r[3].s;
  }
  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    _r[3].s = o._r[3].s;
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = vaddq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vaddq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vaddq_f32( _r[2].s, o._r[2].s );
    _r[3].s = vaddq_f32( _r[3].s, o._r[3].s );
    return *this;
  }
  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = vsubq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vsubq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vsubq_f32( _r[2].s, o._r[2].s );
    _r[3].s = vsubq_f32( _r[3].s, o._r[3].s );
    return *this;
  }
  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    float32x4_t r0 = neon::mat4f_row( _r[0].s, o );
    float32x4_t r1 = neon::mat4f_row( _r[1].s, o );
    float32x4_t r2 = neon::mat4f_row( _r[2].s, o );
    float32x4_t r3 = neon::mat4f_row( _r[3].s, o );
    _r[0].s        = r0;
    _r[1].s        = r1;
    _r[2].s        = r2;
    _r[3].s        = r3;
    return *this;
  }
  inline mat4f &mat4f::operator*=( fp32 o ) {
    _r[0].s = vmulq_n_f32( _r[0].s, o );
    _r[1].s = vmulq_n_f32( _r[1].s, o );
    _r[2].s = vmulq_n_f32( _r[2].s, o );
    _r[3].s = vmulq_n_f32( _r[3].s, o );
    return *this;
  }
  inline mat4f &mat4f::operator/=( fp32 o ) {
    fp32 inv = 1.0f / o;
    _r[0].s  = vmulq_n_f32( _r[0].s, inv );
    _r[1].s  = vmulq_n_f32( _r[1].s, inv );
    _r[2].s  = vmulq_n_f32( _r[2].s, inv );
    _r[3].s  = vmulq_n_f32( _r[3].s, inv );
    return *this;
  }

  inline vec4f mat4f::operator()( uint32 n ) const { return vec4f( _r[n].s ); }
  inline void  mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = neon::make_f32x4( 1.0f, 0.0f, 0.0f, 0.0f );
    r._r[1].s = neon::make_f32x4( 0.0f, 1.0f, 0.0f, 0.0f );
    r._r[2].s = neon::make_f32x4( 0.0f, 0.0f, 1.0f, 0.0f );
    r._r[3].s = neon::make_f32x4( 0.0f, 0.0f, 0.0f, 1.0f );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    uint32x4_t e01 = vandq_u32( vceqq_f32( a._r[0].s, b._r[0].s ), vceqq_f32( a._r[1].s, b._r[1].s ) );
    uint32x4_t e23 = vandq_u32( vceqq_f32( a._r[2].s, b._r[2].s ), vceqq_f32( a._r[3].s, b._r[3].s ) );
    return vminvq_u32( vandq_u32( e01, e23 ) ) == 0xFFFFFFFFu;
  }
  inline bool operator!=( const mat4f &a, const mat4f &b ) { return !( a == b ); }
  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }
  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    r._r[0].s = vnegq_f32( m._r[0].s );
    r._r[1].s = vnegq_f32( m._r[1].s );
    r._r[2].s = vnegq_f32( m._r[2].s );
    r._r[3].s = vnegq_f32( m._r[3].s );
    return r;
  }
  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vaddq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vaddq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vaddq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vaddq_f32( a._r[3].s, b._r[3].s );
    return r;
  }
  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vsubq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vsubq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vsubq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vsubq_f32( a._r[3].s, b._r[3].s );
    return r;
  }
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = neon::mat4f_row( a._r[0].s, b );
    r._r[1].s = neon::mat4f_row( a._r[1].s, b );
    r._r[2].s = neon::mat4f_row( a._r[2].s, b );
    r._r[3].s = neon::mat4f_row( a._r[3].s, b );
    return r;
  }
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    return vec4f( neon::mat4f_row( v.s, m ) );
  }
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    float32x4_t c0, c1, c2, c3;
    neon::transpose4_f32( m._r[0].s, m._r[1].s, m._r[2].s, m._r[3].s, c0, c1, c2, c3 );
    float32x4_t s = vmulq_laneq_f32( c1, v.s, 1 );
    s             = vfmaq_laneq_f32( s, c0, v.s, 0 );
    s             = vfmaq_laneq_f32( s, c2, v.s, 2 );
    s             = vfmaq_laneq_f32( s, c3, v.s, 3 );
    return vec4f( s );
  }
  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f r;
    r._r[0].s = vmulq_n_f32( m._r[0].s, v );
    r._r[1].s = vmulq_n_f32( m._r[1].s, v );
    r._r[2].s = vmulq_n_f32( m._r[2].s, v );
    r._r[3].s = vmulq_n_f32( m._r[3].s, v );
    return r;
  }
  inline mat4f operator*( const fp32 v, const mat4f &m ) { return m * v; }
  inline mat4f operator/( const mat4f &m, const fp32 &s ) { return m * ( 1.0f / s ); }

  inline mat4f transpose( const mat4f &m ) {
    mat4f r;
    neon::transpose4_f32(
      m._r[0].s, m._r[1].s, m._r[2].s, m._r[3].s, r._r[0].s, r._r[1].s, r._r[2].s, r._r[3].s
    );
    return r;
  }

  // Exact Laplace expansion along rows 0 and 1, matching scalar FMA order bit for bit.
  inline fp32 determinant( const mat4f &M ) {
    float32x4_t r0 = M._r[0].s;
    float32x4_t r1 = M._r[1].s;
    float32x4_t r2 = M._r[2].s;
    float32x4_t r3 = M._r[3].s;

    float32x4_t r0_rot = vextq_f32( r0, r0, 1 ); // [ m01 m02 m03 m00 ]
    float32x4_t r1_rot = vextq_f32( r1, r1, 1 );
    float32x4_t r2_rot = vextq_f32( r2, r2, 1 );
    float32x4_t r3_rot = vextq_f32( r3, r3, 1 );
    float32x4_t a      = neon::mul_sub_f32( r0, r1_rot, vmulq_f32( r0_rot, r1 ) ); // [ a01 a12 a23 a30 ]
    float32x4_t b      = neon::mul_sub_f32( r2, r3_rot, vmulq_f32( r2_rot, r3 ) ); // [ b01 b12 b23 b30 ]

    float32x4_t r02_lo = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r2 ) );
    float32x4_t r02_hi = vcombine_f32( vget_high_f32( r0 ), vget_high_f32( r2 ) );
    float32x4_t r13_lo = vcombine_f32( vget_low_f32( r1 ), vget_low_f32( r3 ) );
    float32x4_t r13_hi = vcombine_f32( vget_high_f32( r1 ), vget_high_f32( r3 ) );
    float32x4_t c      = neon::mul_sub_f32( r02_lo, r13_hi, vmulq_f32( r02_hi, r13_lo ) ); // [ a02 a13 b02 b13 ]

    const uint32x4_t signs = { 0u, 0x80000000u, 0u, 0x80000000u };
    float32x4_t      b_rot = vextq_f32( b, b, 2 ); // [ b23 b30 b01 b12 ]
    float32x4_t      b_neg = neon::xor_f32( b_rot, signs ); // [ b23 -b30 b01 -b12 ]
    float32x4_t c_rev = vrev64q_f32( vextq_f32( c, c, 2 ) );
    float32x4_t cc    = vmulq_f32( c, c_rev ); // [ a02*b13 a13*b02 .. .. ]

    float32x2_t s = vfma_f32( vneg_f32( vget_low_f32( cc ) ), vget_low_f32( a ), vget_low_f32( b_neg ) );
    float32x2_t t = vfma_f32( s, vget_high_f32( a ), vget_high_f32( b_neg ) );
    return vget_lane_f32( t, 0 ) + vget_lane_f32( t, 1 );
  }

  // Exact 2x2 block inverse matching scalar FMA order bit for bit.
  inline mat4f inverse( const mat4f &M ) {
    float32x4_t r0 = M._r[0].s;
    float32x4_t r1 = M._r[1].s;
    float32x4_t r2 = M._r[2].s;
    float32x4_t r3 = M._r[3].s;

    // 2x2 blocks: A = [ r0.xy r1.xy ], B = [ r0.zw r1.zw ], C = [ r2.xy r3.xy ], D = [ r2.zw r3.zw ]
    float32x4_t A = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r1 ) );
    float32x4_t B = vcombine_f32( vget_high_f32( r0 ), vget_high_f32( r1 ) );
    float32x4_t C = vcombine_f32( vget_low_f32( r2 ), vget_low_f32( r3 ) );
    float32x4_t D = vcombine_f32( vget_high_f32( r2 ), vget_high_f32( r3 ) );

    // Block determinants [ det_a det_b det_c det_d ] using single-instruction vuzp1/vuzp2.
    float32x4_t x0   = vuzp1q_f32( r0, r2 ); // [ a0 b0 c0 d0 ]
    float32x4_t x1   = vuzp2q_f32( r0, r2 ); // [ a1 b1 c1 d1 ]
    float32x4_t x2   = vuzp1q_f32( r1, r3 ); // [ a2 b2 c2 d2 ]
    float32x4_t x3   = vuzp2q_f32( r1, r3 ); // [ a3 b3 c3 d3 ]
    float32x4_t dets = vfmaq_f32( vmulq_f32( vnegq_f32( x1 ), x2 ), x0, x3 );

    float32x4_t DC = neon::mat2_adj_mul_f32( D, C );
    float32x4_t AB = neon::mat2_adj_mul_f32( A, B );

    float32x4_t X = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_f32( B, DC ) ), A, dets, 3 );
    float32x4_t Y = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_adj_f32( D, AB ) ), C, dets, 1 );
    float32x4_t Z = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_adj_f32( A, DC ) ), B, dets, 2 );
    float32x4_t W = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_f32( C, AB ) ), D, dets, 0 );

    // |M| = fmsub( a0, x3, a1 * x2 ) + fmsub( b0, z3, b1 * z2 )
    float32x2_t a0b0 = vuzp1_f32( vget_low_f32( r0 ), vget_high_f32( r0 ) ); // [ a0 b0 ]
    float32x2_t a1b1 = vuzp2_f32( vget_low_f32( r0 ), vget_high_f32( r0 ) ); // [ a1 b1 ]
    float32x2_t x2z2 = vuzp1_f32( vget_high_f32( X ), vget_high_f32( Z ) );  // [ x2 z2 ]
    float32x2_t x3z3 = vuzp2_f32( vget_high_f32( X ), vget_high_f32( Z ) );  // [ x3 z3 ]
    float32x2_t dm   = vfma_f32( vmul_f32( vneg_f32( a1b1 ), x2z2 ), a0b0, x3z3 );
    fp32        inv  = 1.0f / ( vget_lane_f32( dm, 0 ) + vget_lane_f32( dm, 1 ) );

    const uint32x4_t sign_odd  = { 0u, 0x80000000u, 0u, 0x80000000u };
    const uint32x4_t sign_even = { 0x80000000u, 0u, 0x80000000u, 0u };
    const uint8x16_t idx3175   = { 12, 13, 14, 15, 4, 5, 6, 7, 28, 29, 30, 31, 20, 21, 22, 23 };
    const uint8x16_t idx2064   = { 8, 9, 10, 11, 0, 1, 2, 3, 24, 25, 26, 27, 16, 17, 18, 19 };
    float32x4_t      out0      = neon::xor_f32( neon::tbl2_f32( X, Y, idx3175 ), sign_odd );
    float32x4_t      out1      = neon::xor_f32( neon::tbl2_f32( X, Y, idx2064 ), sign_even );
    float32x4_t      out2      = neon::xor_f32( neon::tbl2_f32( Z, W, idx3175 ), sign_odd );
    float32x4_t      out3      = neon::xor_f32( neon::tbl2_f32( Z, W, idx2064 ), sign_even );

    mat4f r;
    r._r[0].s = vmulq_n_f32( out0, inv );
    r._r[1].s = vmulq_n_f32( out1, inv );
    r._r[2].s = vmulq_n_f32( out2, inv );
    r._r[3].s = vmulq_n_f32( out3, inv );
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vmulq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vmulq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vmulq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vmulq_f32( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx
#else

// mat2f in the scalar build: the four elements a[2 * row + col], one at a time.

namespace styx {

  // clang-format off
  inline mat2f::mat2f( fp32 s ) {
    _m.a[0] = s; _m.a[1] = s;
    _m.a[2] = s; _m.a[3] = s;
  }

  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    _m.a[0] = m00; _m.a[1] = m01;
    _m.a[2] = m10; _m.a[3] = m11;
  }

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
    _m.a[0] = r0.x; _m.a[1] = r0.y;
    _m.a[2] = r1.x; _m.a[3] = r1.y;
  }


  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.a[0] = fp32( r0.a[0] ); _m.a[1] = fp32( r0.a[1] );
    _m.a[2] = fp32( r1.a[0] ); _m.a[3] = fp32( r1.a[1] );
  }
  // clang-format on

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] = o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] += o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] -= o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat2f &mat2f::operator*=( fp32 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] *= o;
    }
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] /= o;
    }
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const { return vec2f( _m.a[2 * n], _m.a[2 * n + 1] ); }

  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._m.a[0] == b._m.a[0] && a._m.a[1] == b._m.a[1] && a._m.a[2] == b._m.a[2] &&
           a._m.a[3] == b._m.a[3];
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._m.a[0] != b._m.a[0] || a._m.a[1] != b._m.a[1] || a._m.a[2] != b._m.a[2] ||
           a._m.a[3] != b._m.a[3];
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2f operator-( const mat2f &m ) {
    return mat2f( -m._m.a[0], -m._m.a[1], -m._m.a[2], -m._m.a[3] );
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] + b._m.a[0], a._m.a[1] + b._m.a[1], a._m.a[2] + b._m.a[2], a._m.a[3] + b._m.a[3]
    );
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] - b._m.a[0], a._m.a[1] - b._m.a[1], a._m.a[2] - b._m.a[2], a._m.a[3] - b._m.a[3]
    );
  }

  // Element ( i, j ) is fmadd( a[i][0], b[0][j], a[i][1] b[1][j] ).
  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    // clang-format off
    return mat2f(
      helpers::fmadd( a._m.a[0], b._m.a[0], a._m.a[1] * b._m.a[2] ), helpers::fmadd( a._m.a[0], b._m.a[1], a._m.a[1] * b._m.a[3] ),
      helpers::fmadd( a._m.a[2], b._m.a[0], a._m.a[3] * b._m.a[2] ), helpers::fmadd( a._m.a[2], b._m.a[1], a._m.a[3] * b._m.a[3] )
    );
    // clang-format on
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    return vec2f(
      helpers::fmadd( v.x, m._m.a[0], v.y * m._m.a[2] ),
      helpers::fmadd( v.x, m._m.a[1], v.y * m._m.a[3] )
    );
  }

  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    return vec2f(
      helpers::fmadd( m._m.a[0], v.x, m._m.a[1] * v.y ),
      helpers::fmadd( m._m.a[2], v.x, m._m.a[3] * v.y )
    );
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._m.a[0] * v, m._m.a[1] * v, m._m.a[2] * v, m._m.a[3] * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._m.a[0] / s, m._m.a[1] / s, m._m.a[2] / s, m._m.a[3] / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    return mat2f( m._m.a[0], m._m.a[2], m._m.a[1], m._m.a[3] );
  }

  inline fp32 determinant( const mat2f &m ) {
    return helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
    return mat2f( m._m.a[3], -m._m.a[1], -m._m.a[2], m._m.a[0] ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] * b._m.a[0], a._m.a[1] * b._m.a[1], a._m.a[2] * b._m.a[2], a._m.a[3] * b._m.a[3]
    );
  }

} // namespace styx

namespace styx {


  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on


  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    mat3f r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          _r[i].a[2], o._r[2].a[j],
          helpers::fmadd( _r[i].a[0], o._r[0].a[j], _r[i].a[1] * o._r[1].a[j] )
        );
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }

  inline void mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          a._r[i].a[2], b._r[2].a[j],
          helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] )
        );
      }
    }
    return r;
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.x = helpers::fmadd( v.z, m._r[2].x, helpers::fmadd( v.x, m._r[0].x, v.y * m._r[1].x ) );
    r.y = helpers::fmadd( v.z, m._r[2].y, helpers::fmadd( v.x, m._r[0].y, v.y * m._r[1].y ) );
    r.z = helpers::fmadd( v.z, m._r[2].z, helpers::fmadd( v.x, m._r[0].z, v.y * m._r[1].z ) );
    r.w = 0;
    return r;
  }

  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    vec3f r;
    r.x = helpers::fmadd( m._r[0].z, v.z, helpers::fmadd( m._r[0].x, v.x, m._r[0].y * v.y ) );
    r.y = helpers::fmadd( m._r[1].z, v.z, helpers::fmadd( m._r[1].x, v.x, m._r[1].y * v.y ) );
    r.z = helpers::fmadd( m._r[2].z, v.z, helpers::fmadd( m._r[2].x, v.x, m._r[2].y * v.y ) );
    r.w = 0;
    return r;
  }

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      fp32 s = helpers::fmadd( a*e, i, b*f*g );
      s = helpers::fmadd( c*d, h, s );
      s = helpers::fnmadd( c*e, g, s );
      s = helpers::fnmadd( b*d, i, s );
      return helpers::fnmadd( a*f, h, s );
    // clang-format on
  }

  inline mat3f inverse( const mat3f &m ) {
    vec3f x0  = vec3f( m._r[0].x, m._r[1].x, m._r[2].x );
    vec3f x1  = vec3f( m._r[0].y, m._r[1].y, m._r[2].y );
    vec3f x2  = vec3f( m._r[0].z, m._r[1].z, m._r[2].z );
    fp32  det = dot( x0, cross( x1, x2 ) );
    return mat3f( cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) ) / det;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {


  // clang-format off
    inline mat4f::mat4f(fp32 s) {
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4f::mat4f(
      fp32 m00, fp32 m01, fp32 m02, fp32 m03,
      fp32 m10, fp32 m11, fp32 m12, fp32 m13,
      fp32 m20, fp32 m21, fp32 m22, fp32 m23,
      fp32 m30, fp32 m31, fp32 m32, fp32 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4f::mat4f(const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
    }
  // clang-format on

  // clang-format off
    inline mat4f::mat4f(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
      _r[0].x = (fp32)r0.a[0]; _r[0].y = (fp32)r0.a[1]; _r[0].z = (fp32)r0.a[2]; _r[0].w = (fp32)r0.a[3];
      _r[1].x = (fp32)r1.a[0]; _r[1].y = (fp32)r1.a[1]; _r[1].z = (fp32)r1.a[2]; _r[1].w = (fp32)r1.a[3];
      _r[2].x = (fp32)r2.a[0]; _r[2].y = (fp32)r2.a[1]; _r[2].z = (fp32)r2.a[2]; _r[2].w = (fp32)r2.a[3];
      _r[3].x = (fp32)r3.a[0]; _r[3].y = (fp32)r3.a[1]; _r[3].z = (fp32)r3.a[2]; _r[3].w = (fp32)r3.a[3];
    }
  // clang-format on

  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
  }

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator+=(const mat4f &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4f & mat4f::operator-=(const mat4f &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      fp32 n = 1/o;
      _r[0].x *= n; _r[0].y *= n; _r[0].z *= n; _r[0].w *= n;
      _r[1].x *= n; _r[1].y *= n; _r[1].z *= n; _r[1].w *= n;
      _r[2].x *= n; _r[2].y *= n; _r[2].z *= n; _r[2].w *= n;
      _r[3].x *= n; _r[3].y *= n; _r[3].z *= n; _r[3].w *= n;
      return *this;
    }
  // clang-format on

  inline vec4f mat4f::operator()( uint32 n ) const { return *( (const vec4f *)&_r[n] ); }

  inline void mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    r._r[3].w = 1;
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
           a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
           a._r[3].w == b._r[3].w;
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
           a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
           a._r[3].w != b._r[3].w;
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  // Element ( i, j ) is fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ) with ak = a( i, k ) and
  // bk = b( k, j ), the form the SIMD code fuses in (explorations/mat4f_avx). Without FMA it is
  // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3.
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        fp32 s       = helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] );
        s            = helpers::fmadd( a._r[i].a[2], b._r[2].a[j], s );
        r._r[i].a[j] = helpers::fmadd( a._r[i].a[3], b._r[3].a[j], s );
      }
    }
    return r;
  }

  // Element j of v * m is fma( v3, m3j, fma( v2, m2j, fma( v0, m0j, v1 m1j ) ) ), the form of
  // a * b; without FMA ( ( v0 m0j + v1 m1j ) + v2 m2j ) + v3 m3j.
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    vec4f r;
    for( uint32 j = 0; j < 4; ++j ) {
      fp32 s = helpers::fmadd( v.x, m._r[0].a[j], v.y * m._r[1].a[j] );
      s      = helpers::fmadd( v.z, m._r[2].a[j], s );
      r.a[j] = helpers::fmadd( v.w, m._r[3].a[j], s );
    }
    return r;
  }

  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ), the same form.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    vec4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      fp32 s = helpers::fmadd( m._r[i].x, v.x, m._r[i].y * v.y );
      s      = helpers::fmadd( m._r[i].z, v.z, s );
      r.a[i] = helpers::fmadd( m._r[i].w, v.w, s );
    }
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    // clang-format off
      return mat4f(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    // clang-format off
      return mat4f(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    // clang-format off
      fp32 n = 1/s;
      return mat4f(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
    // clang-format on
  }

  inline mat4f transpose( const mat4f &m ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  // Laplace expansion along rows 0 and 1: with aij the 2x2 minor of rows 0, 1 in columns i, j and
  // bij the same for rows 2, 3,
  //   |M| = ( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 )
  // in the order the SIMD code adds them. With FMA each minor is fmsub( m0i, m1j, m0j m1i ), and
  // the two halves are fma( a23, b01, fmsub( a01, b23, a02 b13 ) ) and the same for the second
  // (more accurate than fusing less, explorations/fma).
  // a03 and b03 are written as -a30 and -b30, as the SIMD code gets them from the rows rotated by
  // one: the same value, but a minor that is exactly 0 is +0 both ways, so the sign of a zero
  // determinant would differ.
  inline fp32 determinant( const mat4f &m ) {
    // clang-format off
    fp32 m00 = m._r[0].x, m01 = m._r[0].y, m02 = m._r[0].z, m03 = m._r[0].w;
    fp32 m10 = m._r[1].x, m11 = m._r[1].y, m12 = m._r[1].z, m13 = m._r[1].w;
    fp32 m20 = m._r[2].x, m21 = m._r[2].y, m22 = m._r[2].z, m23 = m._r[2].w;
    fp32 m30 = m._r[3].x, m31 = m._r[3].y, m32 = m._r[3].z, m33 = m._r[3].w;
    // clang-format on
    fp32 a01 = helpers::fmsub( m00, m11, m01 * m10 );
    fp32 a12 = helpers::fmsub( m01, m12, m02 * m11 );
    fp32 a23 = helpers::fmsub( m02, m13, m03 * m12 );
    fp32 a30 = helpers::fmsub( m03, m10, m00 * m13 );
    fp32 a02 = helpers::fmsub( m00, m12, m02 * m10 );
    fp32 a13 = helpers::fmsub( m01, m13, m03 * m11 );
    fp32 b01 = helpers::fmsub( m20, m31, m21 * m30 );
    fp32 b12 = helpers::fmsub( m21, m32, m22 * m31 );
    fp32 b23 = helpers::fmsub( m22, m33, m23 * m32 );
    fp32 b30 = helpers::fmsub( m23, m30, m20 * m33 );
    fp32 b02 = helpers::fmsub( m20, m32, m22 * m30 );
    fp32 b13 = helpers::fmsub( m21, m33, m23 * m31 );
    fp32 s0  = helpers::fmsub( a01, b23, a02 * b13 );
    fp32 s1  = helpers::fmsub( a12, -b30, a13 * b02 );
    return helpers::fmadd( a23, b01, s0 ) + helpers::fmadd( a30, -b12, s1 );
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019), the formula every level computes: with M = [ A B ; C D ] in 2x2 blocks,
  // # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // A 2x2 block X is [ x0 x1 ; x2 x3 ] and X# = [ x3 -x1 ; -x2 x0 ]. |M| is the expansion along
  // row 0 with the adjugate's first column: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) )
  // rounds to exactly 0 far more often for nearly singular float matrices
  // (explorations/mat4_inverse).
  // With FMA every a b - c d and a b + c d fuses its first product, in the order of the SIMD
  // lanes (x1 = |D| a1 - ( b1 dc3 + b0 dc1 ), so b1 dc3 is fused), and each block element
  // |D| a0 - ( .. ) is fmsub( |D|, a0, .. ).
  inline mat4f inverse( const mat4f &m ) {
    // clang-format off
    fp32 a0 = m._r[0].x, a1 = m._r[0].y, b0 = m._r[0].z, b1 = m._r[0].w;
    fp32 a2 = m._r[1].x, a3 = m._r[1].y, b2 = m._r[1].z, b3 = m._r[1].w;
    fp32 c0 = m._r[2].x, c1 = m._r[2].y, d0 = m._r[2].z, d1 = m._r[2].w;
    fp32 c2 = m._r[3].x, c3 = m._r[3].y, d2 = m._r[3].z, d3 = m._r[3].w;
    // clang-format on
    fp32 det_a = helpers::fmsub( a0, a3, a1 * a2 );
    fp32 det_b = helpers::fmsub( b0, b3, b1 * b2 );
    fp32 det_c = helpers::fmsub( c0, c3, c1 * c2 );
    fp32 det_d = helpers::fmsub( d0, d3, d1 * d2 );
    // D#C and A#B
    fp32 dc0 = helpers::fmsub( d3, c0, d1 * c2 );
    fp32 dc1 = helpers::fmsub( d3, c1, d1 * c3 );
    fp32 dc2 = helpers::fmsub( d0, c2, d2 * c0 );
    fp32 dc3 = helpers::fmsub( d0, c3, d2 * c1 );
    fp32 ab0 = helpers::fmsub( a3, b0, a1 * b2 );
    fp32 ab1 = helpers::fmsub( a3, b1, a1 * b3 );
    fp32 ab2 = helpers::fmsub( a0, b2, a2 * b0 );
    fp32 ab3 = helpers::fmsub( a0, b3, a2 * b1 );
    // X = |D|A - B(D#C), Y = |B|C - D(A#B)#, Z = |C|B - A(D#C)#, W = |A|D - C(A#B)
    fp32 x0 = helpers::fmsub( det_d, a0, helpers::fmadd( b0, dc0, b1 * dc2 ) );
    fp32 x1 = helpers::fmsub( det_d, a1, helpers::fmadd( b1, dc3, b0 * dc1 ) );
    fp32 x2 = helpers::fmsub( det_d, a2, helpers::fmadd( b2, dc0, b3 * dc2 ) );
    fp32 x3 = helpers::fmsub( det_d, a3, helpers::fmadd( b3, dc3, b2 * dc1 ) );
    fp32 y0 = helpers::fmsub( det_b, c0, helpers::fmsub( d0, ab3, d1 * ab2 ) );
    fp32 y1 = helpers::fmsub( det_b, c1, helpers::fmsub( d1, ab0, d0 * ab1 ) );
    fp32 y2 = helpers::fmsub( det_b, c2, helpers::fmsub( d2, ab3, d3 * ab2 ) );
    fp32 y3 = helpers::fmsub( det_b, c3, helpers::fmsub( d3, ab0, d2 * ab1 ) );
    fp32 z0 = helpers::fmsub( det_c, b0, helpers::fmsub( a0, dc3, a1 * dc2 ) );
    fp32 z1 = helpers::fmsub( det_c, b1, helpers::fmsub( a1, dc0, a0 * dc1 ) );
    fp32 z2 = helpers::fmsub( det_c, b2, helpers::fmsub( a2, dc3, a3 * dc2 ) );
    fp32 z3 = helpers::fmsub( det_c, b3, helpers::fmsub( a3, dc0, a2 * dc1 ) );
    fp32 w0 = helpers::fmsub( det_a, d0, helpers::fmadd( c0, ab0, c1 * ab2 ) );
    fp32 w1 = helpers::fmsub( det_a, d1, helpers::fmadd( c1, ab3, c0 * ab1 ) );
    fp32 w2 = helpers::fmsub( det_a, d2, helpers::fmadd( c2, ab0, c3 * ab2 ) );
    fp32 w3 = helpers::fmsub( det_a, d3, helpers::fmadd( c3, ab3, c2 * ab1 ) );
    // |M| = row 0 . the adjugate's column 0, which is [ x3 -x2 z3 -z2 ]
    fp32 r = 1.0f / ( helpers::fmsub( a0, x3, a1 * x2 ) + helpers::fmsub( b0, z3, b1 * z2 ) );
    // clang-format off
    return mat4f(
       x3 * r, -x1 * r,  y3 * r, -y1 * r,
      -x2 * r,  x0 * r, -y2 * r,  y0 * r,
       z3 * r, -z1 * r,  w3 * r, -w1 * r,
      -z2 * r,  z0 * r, -w2 * r,  w0 * r
    );
    // clang-format on
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
      }
    }
    return r;
  }

} // namespace styx

#include <math.h>

namespace styx {


  struct vec3f;

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) {
    this->i = i;
    this->j = j;
    this->k = k;
    this->r = r;
  }
  inline quatf::quatf( fp32 o ) {
    i = o;
    j = o;
    k = o;
    r = o;
  }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    i = v.i;
    j = v.j;
    k = v.k;
    r = o;
  }
  inline quatf::quatf( const vec_union &d ) {
    i = (fp32)d.a[0];
    j = (fp32)d.a[1];
    k = (fp32)d.a[2];
    r = (fp32)d.a[3];
  }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
    i = o.i;
    j = o.j;
    k = o.k;
    r = o.r;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    i += o.i;
    j += o.j;
    k += o.k;
    r += o.r;
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    i -= o.i;
    j -= o.j;
    k -= o.k;
    r -= o.r;
    return *this;
  }
  // The sums of operator*( quatf, quatf ) below, in the same order.
  inline quatf &quatf::operator*=( const quatf &o ) {
    fp32 ai = i, aj = j, ak = k, ar = r;
    fp32 bi = o.i, bj = o.j, bk = o.k, br = o.r;
    i = helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj );
    j = helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi );
    k = helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br );
    r = helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    i *= o;
    j *= o;
    k *= o;
    r *= o;
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    i /= o.i;
    j /= o.j;
    k /= o.k;
    r /= o.r;
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    i /= o;
    j /= o;
    k /= o;
    r /= o;
    return *this;
  }

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::make_vec_union( i, j, k, r ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) { return quatf( -v.i, -v.j, -v.k, -v.r ); }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
  }
  // Each lane is ( ro + io ) + ( jo + ko ): ro = ar times an element of b, io, jo, ko = ai, aj, ak
  // times one, the formula's minus signs on the a factor (-x * y is -( x * y ) exactly, and adding
  // it gives the bits of subtracting x * y). With VECMATH_HAS_FMA each pair is fused on its first
  // product, fmadd( ar, b., io ) + fmadd( aj, b., ko ). The SIMD code adds the same terms in the
  // same order; pairs instead of a chain of sums make it slightly more accurate.
  inline quatf operator*( const quatf &a, const quatf &b ) {
    fp32 ai = a.i, aj = a.j, ak = a.k, ar = a.r;
    fp32 bi = b.i, bj = b.j, bk = b.k, br = b.r;
    return quatf(
      helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj ),
      helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi ),
      helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br ),
      helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk )
    );
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( a.i * b, a.j * b, a.k * b, a.r * b );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( a * b.i, a * b.j, a * b.k, a * b.r );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( a.i / b, a.j / b, a.k / b, a.r / b );
  }

  // operations functions
  // ( ai bi + aj bj ) + ( ak bk + ar br ), each pair fused with VECMATH_HAS_FMA: the order of the
  // sse code's sum, so every level of a family gives the same bits.
  inline fp32 dot( const quatf &a, const quatf &b ) {
    return helpers::fmadd( a.i, b.i, a.j * b.j ) + helpers::fmadd( a.k, b.k, a.r * b.r );
  }
  inline fp32  len( const quatf &a ) { return sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    fp32 l = sqrt( dot( a, a ) );
    return quatf( a.i / l, a.j / l, a.k / l, a.r / l );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    quatf r;
    r.i = clampf( a.i, min.i, max.i );
    r.j = clampf( a.j, min.j, max.j );
    r.k = clampf( a.k, min.k, max.k );
    r.r = clampf( a.r, min.r, max.r );
    return r;
  }
  inline quatf emin( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = min_define( a.i, b.i );
    r.j = min_define( a.j, b.j );
    r.k = min_define( a.k, b.k );
    r.r = min_define( a.r, b.r );
    return r;
  }
  inline quatf emax( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = max_define( a.i, b.i );
    r.j = max_define( a.j, b.j );
    r.k = max_define( a.k, b.k );
    r.r = max_define( a.r, b.r );
    return r;
  }
  inline quatf conj( const quatf &a ) { return quatf( -a.i, -a.j, -a.k, a.r ); }
  // r * quat( v, 0 ) * conj( r ). With VECMATH_HAS_FMA every product of t and of the result but
  // the first of each sum is fused into it (a chain: in the SIMD code the sums are lane by lane, so
  // it costs no shuffles), and tr = -dot( r.ijk, v ) as vec3's dot: fmadd( ri, vi, rj vj ) + rk vk.
  // The SIMD code computes the same operations in the same order.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    fp32 ti = helpers::fnmadd( r.k, v.j, helpers::fmadd( r.r, v.i, r.j * v.k ) );
    fp32 tj = helpers::fnmadd( r.i, v.k, helpers::fmadd( r.r, v.j, r.k * v.i ) );
    fp32 tk = helpers::fnmadd( r.j, v.i, helpers::fmadd( r.r, v.k, r.i * v.j ) );
    fp32 rk = r.k * v.k; // its own statement, so clang doesn't fuse it into the sum
    fp32 tr = -( helpers::fmadd( r.i, v.i, r.j * v.j ) + rk );

    return vec3f(
      helpers::fmadd( tk, r.j, helpers::fnmadd( tj, r.k, helpers::fmsub( ti, r.r, tr * r.i ) ) ),
      helpers::fmadd( ti, r.k, helpers::fnmadd( tk, r.i, helpers::fmsub( tj, r.r, tr * r.j ) ) ),
      helpers::fmadd( tj, r.i, helpers::fnmadd( ti, r.j, helpers::fmsub( tk, r.r, tr * r.k ) ) )
    );
  }
  // t = 2 cross( u, v ) with u = r.ijk (cross's fmsub( a, b, c d ), then doubled: exact), result
  // fmadd( r.r, t, v ) + cross( u, t ). The SIMD code computes the same operations in the same
  // order.
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    fp32 tx = helpers::fmsub( r.j, v.z, r.k * v.y );
    fp32 ty = helpers::fmsub( r.k, v.x, r.i * v.z );
    fp32 tz = helpers::fmsub( r.i, v.y, r.j * v.x );
    tx      = tx + tx;
    ty      = ty + ty;
    tz      = tz + tz;
    fp32 cx = helpers::fmsub( r.j, tz, r.k * ty );
    fp32 cy = helpers::fmsub( r.k, tx, r.i * tz );
    fp32 cz = helpers::fmsub( r.i, ty, r.j * tx );
    return vec3f(
      helpers::fmadd( r.r, tx, v.x ) + cx, helpers::fmadd( r.r, ty, v.y ) + cy,
      helpers::fmadd( r.r, tz, v.z ) + cz
    );
  }
  inline quatf sgn( const quatf &a ) {
    using std::copysign;
    return quatf(
      copysign( 1.f, a.i ), copysign( 1.f, a.j ), copysign( 1.f, a.k ), copysign( 1.f, a.r )
    );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec2f::vec2f( fp32 x, fp32 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2f::vec2f( fp32 s ) {
    x = s;
    y = s;
    z = 0;
    w = 0;
  }
  inline vec2f::vec2f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = 0;
    w = 0;
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    vec_union_f::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }

  inline vec2f &vec2f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::make_vec_union( x, y, 0, 0 ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2f &a, const vec2f &b ) { return a.x != b.x || a.y != b.y; }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) {
    vec2f ret;
    ret.x = -v.x;
    ret.y = -v.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    vec2f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    vec2f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    vec2f ret;
    ret.x = a.x - b.x;
    ret.y = a.y - b.y;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const vec2f &v, const fp32 o ) {
    vec2f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = 0;
    ret.w = 0;
    return ret;
  }

  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    vec2f r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    vec2f r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    vec2f r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  // ax bx + ay by, as fmadd( ax, bx, ay by ): fused with VECMATH_HAS_FMA, so every level of a
  // family gives the same bits (see fmadd in vecmath.h).
  inline fp32 dot( const vec2f &a, const vec2f &b ) {
    return helpers::fmadd( a.x, b.x, a.y * b.y );
  }

  inline fp32 len( const vec2f &a ) { return sqrtf( dot( a, a ) ); }

  inline fp32 len_sqr( const vec2f &a ) { return dot( a, a ); }

  inline vec2f norm( const vec2f &a ) {
    vec2f r;
    fp32  b = sqrtf( dot( a, a ) );
    r.x     = a.x / b;
    r.y     = a.y / b;
    r.z     = 0;
    r.w     = 0;
    return r;
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    vec2f r;
    r.x = clampf( a.x, min.x, max.x );
    r.y = clampf( a.y, min.y, max.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    vec2f r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2f rot_90( const vec2f &a ) { return vec2f( -a.y, a.x ); }
  inline vec2f rot_n90( const vec2f &a ) { return vec2f( a.y, -a.x ); }

  inline vec2f sgn( const vec2f &a ) {
    using std::copysign;
    return vec2f( copysign( 1.f, a.x ), copysign( 1.f, a.y ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3f::vec3f( fp32 s ) {
    x = s;
    y = s;
    z = s;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = (fp32)d.a[2];
    w = 0;
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    vec_union_f::operator=( o ); // all four lanes: w is 0 in o
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    z += o;
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    z -= o;
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    z *= o;
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    z /= o;
    return *this;
  }

  inline vec_union_f vec3f::to128() const { return *this; }
  inline vec_union   vec3f::to256d() const { return helpers::make_vec_union( x, y, z, 0 ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z;
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) {
    vec3f r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = v.z + o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    vec3f r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = a.z / b.z;
    r.w = 0;
    return r;
  }

  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    vec3f ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = 0;
    return ret;
  }

  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    vec3f ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = 0;
    return ret;
  }

  // ( ax bx + ay by ) + az bz, as fmadd( ax, bx, ay by ) + az bz: the first pair fused with
  // VECMATH_HAS_FMA, so every level of a family gives the same bits (see fmadd in vecmath.h). The
  // last product is its own statement, so clang doesn't fuse it into the sum.
  inline fp32 dot( const vec3f &a, const vec3f &b ) {
    fp32 z = a.z * b.z;
    return helpers::fmadd( a.x, b.x, a.y * b.y ) + z;
  }

  // Each element a * b - c * d as fmsub( a, b, c d ), fused with VECMATH_HAS_FMA.
  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = helpers::fmsub( a.y, b.z, a.z * b.y );
    ret.y = helpers::fmsub( a.z, b.x, a.x * b.z );
    ret.z = helpers::fmsub( a.x, b.y, a.y * b.x );
    ret.w = 0;
    return ret;
  }

  inline fp32 len( const vec3f &a ) { return sqrtf( dot( a, a ) ); }

  inline fp32 len_sqr( const vec3f &a ) { return dot( a, a ); }

  inline vec3f norm( const vec3f &a ) {
    vec3f ret;
    fp32  b = sqrtf( dot( a, a ) );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = 0;
    return ret;
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    vec3f r;
    r.x = clampf( a.x, min.x, max.x );
    r.y = clampf( a.y, min.y, max.y );
    r.z = clampf( a.z, min.z, max.z );
    r.w = 0;
    return r;
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    vec3f ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3f sgn( const vec3f &a ) {
    using std::copysign;
    return vec3f( copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ) );
  }
  inline bool all_at_most( const vec3f &a, const vec3f &b ) {
    return a.x <= b.x && a.y <= b.y && a.z <= b.z;
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4f::vec4f( const vec3f &v, fp32 w ) {
    this->x = v.x;
    this->y = v.y;
    this->z = v.z;
    this->w = w;
  }
  inline vec4f::vec4f( fp32 o ) {
    x = o;
    y = o;
    z = o;
    w = o;
  }
  inline vec4f::vec4f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = (fp32)d.a[2];
    w = (fp32)d.a[3];
  }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    z += o;
    w += o;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    z -= o;
    w -= o;
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::make_vec_union( x, y, z, w ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) {
    vec4f ret;
    ret.x = -v.x;
    ret.y = -v.y;
    ret.z = -v.z;
    ret.w = -v.w;
    return ret;
  }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    vec4f r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = a.w + b.w;
    return r;
  }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x + o;
    ret.y = v.y + o;
    ret.z = v.z + o;
    ret.w = v.w + o;
    return ret;
  }

  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = o + v.w;
    return ret;
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    vec4f r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = a.w - b.w;
    return r;
  }

  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = v.w - o;
    return ret;
  }

  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = o - v.w;
    return ret;
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = a.w * b.w;
    return ret;
  }
  inline vec4f operator*( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = v.w * o;
    return ret;
  }

  inline vec4f operator*( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = o * v.w;
    return ret;
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = a.x / b.x;
    ret.y = a.y / b.y;
    ret.z = a.z / b.z;
    ret.w = a.w / b.w;
    return ret;
  }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    vec4f ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = v.w / o;
    return ret;
  }

  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    vec4f ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = o / v.w;
    return ret;
  }

  // ( ax bx + ay by ) + ( az bz + aw bw ), each pair fused with VECMATH_HAS_FMA: the order of the
  // sse code's sum, so every level of a family gives the same bits.
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    return helpers::fmadd( a.x, b.x, a.y * b.y ) + helpers::fmadd( a.z, b.z, a.w * b.w );
  }

  inline fp32 len( const vec4f &a ) { return sqrtf( dot( a, a ) ); }

  inline fp32 len_sqr( const vec4f &a ) { return dot( a, a ); }

  inline vec4f norm( const vec4f &a ) {
    vec4f ret;
    fp32  b = sqrtf( dot( a, a ) );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = a.w / b;
    return ret;
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    vec4f ret;
    ret.x = clampf( a.x, min.x, max.x );
    ret.y = clampf( a.y, min.y, max.y );
    ret.z = clampf( a.z, min.z, max.z );
    ret.w = clampf( a.w, min.w, max.w );
    return ret;
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = min_define( a.w, b.w );
    return ret;
  }
  inline vec4f emax( const vec4f &a, const vec4f &b ) {
    vec4f ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = max_define( a.w, b.w );
    return ret;
  }

  inline vec4f sgn( const vec4f &a ) {
    using std::copysign;
    return vec4f(
      copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ), copysign( 1.f, a.w )
    );
  }

} // namespace styx
#endif

// Double types: the avx code (with AVX2 branches from v3) from the avx level; the sse code at v1
// and v2; the neon code on ARM64; else the scalar code.
#if defined( VECMATH_HAS_AVX )

// mat2 (double) from the avx level up: the whole matrix in one ymm, [ m00 m01 m10 m11 ]. The
// element-wise operations work on it whole; the products, determinant and inverse read the rows
// as its 128-bit halves. Every operation that writes a matrix builds it in a register and stores
// it whole, so a later 32-byte load takes it straight from the store.


// Lane masks and constants of the four-double registers [ x y z w ] (namespace styx::avx, not
// part of the API).

namespace styx {
  namespace avx {

    // All bits set in the named lanes, zero elsewhere.
    inline __m256d mask_xy_pd() {
      return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, 0, 0 ) );
    }
    inline __m256d mask_xyz_pd() {
      return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, -1, 0 ) );
    }

    // x with w cleared to +0: after an operation that turns the zero lane into -0 or NaN (0 s for
    // negative or infinite s, 0 / s, 0 / 0).
    inline __m256d keep_xyz_pd( const __m256d &x ) {
      return _mm256_blend_pd( x, _mm256_setzero_pd(), 0x8 );
    }

    // [ y z x w ]: x, y and z rotated one lane down, w kept. With AVX2 one lane permute; with AVX
    // only, the halves swapped ( [ z w x y ] ), blended with x ( [ z y x w ] ) and the low half's
    // two lanes swapped, all in registers.
    inline __m256d yzx_pd( const __m256d &x ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( x, _MM_SHUFFLE( 3, 0, 2, 1 ) );
#else
      __m256d sw = _mm256_permute2f128_pd( x, x, 0x01 );              // [ z w x y ]
      return _mm256_permute_pd( _mm256_blend_pd( x, sw, 0x5 ), 0x9 ); // [ z y x w ] -> [ y z x w ]
#endif
    }

    // [ z x y w ]: x, y and z rotated one lane up, w kept. With AVX2 one lane permute; with AVX
    // only, the halves swapped ( [ z w x y ], the same swap as yzx_pd, so the two share it ) and
    // one in-half shuffle with x.
    inline __m256d zxy_pd( const __m256d &x ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( x, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#else
      __m256d sw = _mm256_permute2f128_pd( x, x, 0x01 ); // [ z w x y ]
      return _mm256_shuffle_pd( sw, x, 0xC );            // [ z x y w ]
#endif
    }

    // [ x y ], the low half.
    inline __m128d low_pd( const __m256d &x ) { return _mm256_castpd256_pd128( x ); }

    // -0 in the named lanes (sign flips with xor), +0 elsewhere.
    inline __m256d signs_xy_pd() { return _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 ); }
    inline __m256d signs_xyz_pd() { return _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 ); }
    inline __m256d signs_pd() { return _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 ); }

    // 1 in the named lanes, +0 elsewhere.
    inline __m256d ones_xy_pd() { return _mm256_setr_pd( 1.0, 1.0, 0.0, 0.0 ); }
    inline __m256d ones_xyz_pd() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 0.0 ); }
    inline __m256d ones_pd() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 ); }

    // Lane-wise x == y (ordered: false for NaN) and x != y (unordered: true for NaN), as the scalar
    // == and !=.
    inline __m256d cmp_eq_pd( const __m256d &x, const __m256d &y ) {
      return _mm256_cmp_pd( x, y, _CMP_EQ_OQ );
    }
    inline __m256d cmp_neq_pd( const __m256d &x, const __m256d &y ) {
      return _mm256_cmp_pd( x, y, _CMP_NEQ_UQ );
    }

  } // namespace avx
} // namespace styx


// Internal helpers of avx/mat2_avx.inl (namespace styx::avx, not part of the API). A mat2 is one
// ymm, [ m00 m01 m10 m11 ]; its rows are the 128-bit halves h[0] and h[1].

namespace styx {
  namespace avx {

    // [ r0 | r1 ].
    inline __m256d mat2_from_rows( const __m128d &r0, const __m128d &r1 ) {
      return _mm256_insertf128_pd( _mm256_castpd128_pd256( r0 ), r1, 1 );
    }

    // m00 m11 - m01 m10 in lane 0, as the scalar version: fmsub( m00, m11, m01 m10 ).
    inline __m128d mat2_det( const mat2 &m ) {
      __m128d x0  = m._m.h[0];                   // [ m00 m01 ]
      __m128d x1  = m._m.h[1];                   // [ m10 m11 ]
      __m128d x1s = _mm_shuffle_pd( x1, x1, 1 ); // [ m11 m10 ]
      __m128d p   = _mm_mul_pd( x0, x1s );       // [ m00 m11  m01 m10 ]
      __m128d p1  = _mm_unpackhi_pd( p, p );     // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_sd( x0, x1s, p1 );
#else
      return _mm_sub_sd( p, p1 );
#endif
    }

    // [ x0 x0 x0 x0 ] for lane k of m ( m00, m01, m10 or m11 ).
    template <int K> inline __m256d mat2_lane4( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( K, K, K, K ) );
#else
      __m256d half = _mm256_permute2f128_pd( m, m, K < 2 ? 0x00 : 0x11 ); // that row in both
      return _mm256_permute_pd( half, ( K & 1 ) ? 0xF : 0x0 );
#endif
    }

    // [ m11 m10 m01 m00 ], the lanes reversed: with AVX2 one lane permute; with AVX only, the
    // halves swapped ( [ m10 m11 m00 m01 ] ) and each half's two lanes swapped.
    inline __m256d mat2_rev( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( 0, 1, 2, 3 ) );
#else
      return _mm256_permute_pd( _mm256_permute2f128_pd( m, m, 0x01 ), 0x5 );
#endif
    }

    // The determinant in all four lanes, each lane computed as the scalar version does. With FMA
    // that is fmsub( m00, m11, m01 m10 ): each factor broadcast first, so the chain is one lane
    // move, the product and the subtraction, with no lane extract after it. Without FMA it is
    // m00 m11 - m01 m10: p = m * rev( m ) = [ m00 m11  m01 m10  m10 m01  m11 m00 ] and
    // [ p0 p0 p3 p3 ] - [ p1 p1 p2 p2 ] subtract the same two rounded products in every lane
    // (p3 = p0 and p2 = p1, the products commute), so a zero determinant is +0 everywhere.
    inline __m256d mat2_det4( const __m256d &m ) {
#if defined( VECMATH_HAS_FMA )
      __m256d bc = _mm256_mul_pd( mat2_lane4<1>( m ), mat2_lane4<2>( m ) );
      return _mm256_fmsub_pd( mat2_lane4<0>( m ), mat2_lane4<3>( m ), bc );
#else
      __m256d p = _mm256_mul_pd( m, mat2_rev( m ) );
      return _mm256_sub_pd( _mm256_permute_pd( p, 0xC ), _mm256_permute_pd( p, 0x3 ) );
#endif
    }

    // [ m11 m01 m10 m00 ], the adjugate before its signs: the reversed lanes with m01 and m10
    // kept in place (with AVX only the same reversal as mat2_det4's, so the two share it).
    inline __m256d mat2_adj_unsigned( const __m256d &m ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( m, _MM_SHUFFLE( 0, 2, 1, 3 ) );
#else
      return _mm256_blend_pd( mat2_rev( m ), m, 0x6 );
#endif
    }

    // x times b for x = [ x0 x1 ] (v * m): x0 b[0] + x1 b[1], added as in the scalar version,
    // with FMA fmadd( x0, b[0], x1 b[1] ).
    inline __m128d mat2_row_mul( const __m128d &x, const mat2 &b ) {
      __m128d x0 = _mm_unpacklo_pd( x, x ); // [ x0 x0 ]
      __m128d x1 = _mm_unpackhi_pd( x, x ); // [ x1 x1 ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_pd( x0, b._m.h[0], _mm_mul_pd( x1, b._m.h[1] ) );
#else
      return _mm_add_pd( _mm_mul_pd( x0, b._m.h[0] ), _mm_mul_pd( x1, b._m.h[1] ) );
#endif
    }

    // a * b, both rows at once: element ( i, j ) is a[i][0] b[0][j] + a[i][1] b[1][j], as in the
    // scalar version (with FMA fmadd( a[i][0], b[0][j], a[i][1] b[1][j] )).
    inline __m256d mat2_product( const mat2 &a, const mat2 &b ) {
      __m256d x0 = _mm256_permute_pd( a._m.s, 0x0 );  // [ a00 a00 a10 a10 ]
      __m256d x1 = _mm256_permute_pd( a._m.s, 0xF );  // [ a01 a01 a11 a11 ]
      __m256d b0 = _mm256_broadcast_pd( &b._m.h[0] ); // [ b00 b01 b00 b01 ]
      __m256d b1 = _mm256_broadcast_pd( &b._m.h[1] ); // [ b10 b11 b10 b11 ]
#if defined( VECMATH_HAS_FMA )
      return _mm256_fmadd_pd( x0, b0, _mm256_mul_pd( x1, b1 ) );
#else
      return _mm256_add_pd( _mm256_mul_pd( x0, b0 ), _mm256_mul_pd( x1, b1 ) );
#endif
    }

  } // namespace avx
} // namespace styx

namespace styx {

  inline mat2::mat2( fp64 v ) { _m.s = _mm256_set1_pd( v ); }

  // clang-format off
  inline mat2::mat2(
    fp64 m00, fp64 m01,
    fp64 m10, fp64 m11
  ) {
    _m.s = _mm256_setr_pd( m00, m01, m10, m11 );
  }
  // clang-format on

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.s = avx::mat2_from_rows( avx::low_pd( r0.s ), avx::low_pd( r1.s ) );
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _m.s = _mm256_cvtps_pd( _mm_movelh_ps( r0, r1 ) );
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.s = avx::mat2_from_rows( avx::low_pd( r0.s ), avx::low_pd( r1.s ) );
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _m.s = o._m.s;
    return *this;
  }

  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _m.s = _mm256_add_pd( _m.s, o._m.s );
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _m.s = _mm256_sub_pd( _m.s, o._m.s );
    return *this;
  }

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    _m.s = avx::mat2_product( *this, o );
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    _m.s = _mm256_mul_pd( _m.s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    _m.s = _mm256_div_pd( _m.s, _mm256_set1_pd( o ) );
    return *this;
  }

  // Row n as a vec2, [ mn0 mn1 0 0 ].
  inline vec2 mat2::operator()( uint32 n ) const {
    vec2 r;
    r.s = _mm256_zextpd128_pd256( _m.h[n] );
    return r;
  }

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }

  // NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return _mm256_movemask_pd( _mm256_cmp_pd( a._m.s, b._m.s, _CMP_EQ_OQ ) ) == 0xF;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return _mm256_movemask_pd( _mm256_cmp_pd( a._m.s, b._m.s, _CMP_NEQ_UQ ) ) != 0;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0).
  inline mat2 operator-( const mat2 &m ) {
    mat2 r;
    r._m.s = _mm256_xor_pd( m._m.s, _mm256_set1_pd( -0.0 ) );
    return r;
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_add_pd( a._m.s, b._m.s );
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_sub_pd( a._m.s, b._m.s );
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = avx::mat2_product( a, b );
    return r;
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.s = _mm256_zextpd128_pd256( avx::mat2_row_mul( avx::low_pd( v.s ), m ) );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].x, v.x, m[i].y v.y ), as in the scalar version: column 0 of
  // m (unpacked) times the broadcast v.x, plus the products m[i].y v.y taken from the rows times
  // v (an FMA needs its factors in the transposed layout, the plain product can be transposed
  // after the multiply); z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = avx::low_pd( v.s );          // [ v0 v1 ]
    __m128d r0  = m._m.h[0];                   // [ m00 m01 ]
    __m128d r1  = m._m.h[1];                   // [ m10 m11 ]
    __m128d p0  = _mm_mul_pd( r0, v01 );       // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( r1, v01 );       // [ p10 p11 ]
    __m128d c0  = _mm_unpacklo_pd( r0, r1 );   // [ m00 m10 ]
    __m128d x   = _mm_unpacklo_pd( v01, v01 ); // [ v0 v0 ]
    __m128d sum = _mm_fmadd_pd( c0, x, _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = avx::low_pd( v.s );           // [ v0 v1 ]
    __m128d p0  = _mm_mul_pd( m._m.h[0], v01 ); // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( m._m.h[1], v01 ); // [ p10 p11 ]
    __m128d sum = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ p00+p01 p10+p11 0 0 ]
    return r;
  }
#endif

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    mat2 r;
    r._m.s = _mm256_mul_pd( m._m.s, _mm256_set1_pd( v ) );
    return r;
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &v ) {
    mat2 r;
    r._m.s = _mm256_div_pd( m._m.s, _mm256_set1_pd( v ) );
    return r;
  }

#if defined( VECMATH_HAS_AVX2 )
  inline mat2 transpose( const mat2 &m ) {
    mat2 r;
    r._m.s = _mm256_permute4x64_pd( m._m.s, _MM_SHUFFLE( 3, 1, 2, 0 ) ); // [ m00 m10 m01 m11 ]
    return r;
  }
#else
  // The halves swapped, then [ m00 m10 | . . ] and [ . . | m01 m11 ] unpacked and blended, all in
  // registers.
  inline mat2 transpose( const mat2 &m ) {
    __m256d sw = _mm256_permute2f128_pd( m._m.s, m._m.s, 0x01 ); // [ m10 m11 m00 m01 ]
    __m256d lo = _mm256_unpacklo_pd( m._m.s, sw );               // [ m00 m10 m10 m00 ]
    __m256d hi = _mm256_unpackhi_pd( sw, m._m.s );               // [ m11 m01 m01 m11 ]
    mat2    r;
    r._m.s = _mm256_blend_pd( lo, hi, 0xC ); // [ m00 m10 m01 m11 ]
    return r;
  }
#endif

  inline fp64 determinant( const mat2 &m ) { return _mm_cvtsd_f64( avx::mat2_det( m ) ); }

  // [ m11 -m01 ; -m10 m00 ] / det, each element divided as in the scalar version; the determinant
  // is computed in every lane (avx::mat2_det4), so it needs no broadcast.
  inline mat2 inverse( const mat2 &m ) {
    __m256d adj = _mm256_xor_pd(
      avx::mat2_adj_unsigned( m._m.s ), _mm256_setr_pd( 0.0, -0.0, -0.0, 0.0 )
    ); // [ m11 -m01 -m10 m00 ]
    mat2 r;
    r._m.s = _mm256_div_pd( adj, avx::mat2_det4( m._m.s ) );
    return r;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_mul_pd( a._m.s, b._m.s );
    return r;
  }

} // namespace styx



// Internal helpers of avx/mat3_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN
    // for negative or infinite elements, so it is cleared to +0. Lanes below: row k of b is
    // b[k] = [ bk0 bk1 bk2 0 ]. X is a vec3 or a matrix row (it has s and a).
    //
    // x0 is broadcast from memory: one broadcast load when x is in memory, one register broadcast
    // when it is in a register. With AVX2, x1 and x2 are one lane permute each from the register
    // (from memory, MSVC extracts and then broadcasts a row it already holds, two instructions);
    // with AVX only, a register broadcast of them takes two, so they come from memory too.
    template <class X> inline __m256d mat3_avx_row( const X &x, const mat3 &b ) {
      __m256d x0 = _mm256_broadcast_sd( &x.a[0] ); // [ x0 x0 x0 x0 ]
#if defined( VECMATH_HAS_AVX2 )
      __m256d x1 = _mm256_permute4x64_pd( x.s, 0x55 ); // [ x1 x1 x1 x1 ]
      __m256d x2 = _mm256_permute4x64_pd( x.s, 0xAA ); // [ x2 x2 x2 x2 ]
#else
      __m256d x1 = _mm256_broadcast_sd( &x.a[1] ); // [ x1 x1 x1 x1 ]
      __m256d x2 = _mm256_broadcast_sd( &x.a[2] ); // [ x2 x2 x2 x2 ]
#endif
#if defined( VECMATH_HAS_FMA )
      __m256d sum = _mm256_fmadd_pd( x0, b._r[0].s, _mm256_mul_pd( x1, b._r[1].s ) );
      sum         = _mm256_fmadd_pd( x2, b._r[2].s, sum );
#else
      __m256d sum = _mm256_mul_pd( x0, b._r[0].s );                       // x0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( x1, b._r[1].s ) ); // + x1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
      return avx::keep_xyz_pd( sum ); // w = +0
    }

  } // namespace avx
} // namespace styx

namespace styx {

  // Every constructor builds its rows in registers: element stores followed by a row load stall
  // store forwarding.
  inline mat3::mat3( fp64 s ) {
    __m256d r = _mm256_setr_pd( s, s, s, 0 );
    _r[0].s   = r;
    _r[1].s   = r;
    _r[2].s   = r;
  }

  // clang-format off
  inline mat3::mat3(
    fp64 m00, fp64 m01, fp64 m02,
    fp64 m10, fp64 m11, fp64 m12,
    fp64 m20, fp64 m21, fp64 m22
  ) {
    _r[0].s = _mm256_setr_pd( m00, m01, m02, 0 );
    _r[1].s = _mm256_setr_pd( m10, m11, m12, 0 );
    _r[2].s = _mm256_setr_pd( m20, m21, m22, 0 );
  }
  // clang-format on

  inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
    _r[0].s = _mm256_and_pd( r0.s, avx::mask_xyz_pd() );
    _r[1].s = _mm256_and_pd( r1.s, avx::mask_xyz_pd() );
    _r[2].s = _mm256_and_pd( r2.s, avx::mask_xyz_pd() );
  }

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = _mm256_and_pd( _mm256_cvtps_pd( r0 ), avx::mask_xyz_pd() );
    _r[1].s = _mm256_and_pd( _mm256_cvtps_pd( r1 ), avx::mask_xyz_pd() );
    _r[2].s = _mm256_and_pd( _mm256_cvtps_pd( r2 ), avx::mask_xyz_pd() );
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = _mm256_and_pd( r0.s, avx::mask_xyz_pd() );
    _r[1].s = _mm256_and_pd( r1.s, avx::mask_xyz_pd() );
    _r[2].s = _mm256_and_pd( r2.s, avx::mask_xyz_pd() );
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    VECMATH_CHECK_ALIGN( mat3 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    return *this;
  }

  inline mat3 &mat3::operator-=( const mat3 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    return *this;
  }

  // Row i of a * b is row i of a times b (avx::mat3_avx_row); every row is computed before any is
  // stored, so a *= a works.
  inline mat3 &mat3::operator*=( const mat3 &o ) {
    __m256d r0 = avx::mat3_avx_row( _r[0], o );
    __m256d r1 = avx::mat3_avx_row( _r[1], o );
    __m256d r2 = avx::mat3_avx_row( _r[2], o );
    _r[0].s    = r0;
    _r[1].s    = r1;
    _r[2].s    = r2;
    return *this;
  }

  // Whole rows times or over s, w cleared to +0 (avx::keep_xyz_pd).
  inline mat3 &mat3::operator*=( fp64 o ) {
    __m256d s = _mm256_set1_pd( o );
    _r[0].s   = avx::keep_xyz_pd( _mm256_mul_pd( _r[0].s, s ) );
    _r[1].s   = avx::keep_xyz_pd( _mm256_mul_pd( _r[1].s, s ) );
    _r[2].s   = avx::keep_xyz_pd( _mm256_mul_pd( _r[2].s, s ) );
    return *this;
  }

  inline mat3 &mat3::operator/=( fp64 o ) {
    __m256d s = _mm256_set1_pd( o );
    _r[0].s   = avx::keep_xyz_pd( _mm256_div_pd( _r[0].s, s ) );
    _r[1].s   = avx::keep_xyz_pd( _mm256_div_pd( _r[1].s, s ) );
    _r[2].s   = avx::keep_xyz_pd( _mm256_div_pd( _r[2].s, s ) );
    return *this;
  }

  inline vec3 mat3::operator()( uint32 n ) const { return *( (const vec3 *)&_r[n] ); }

  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r;
    r._r[0].s = _mm256_setr_pd( 1, 0, 0, 0 );
    r._r[1].s = _mm256_setr_pd( 0, 1, 0, 0 );
    r._r[2].s = _mm256_setr_pd( 0, 0, 1, 0 );
    return r;
  }

  // All four lanes of every row, as the scalar version (w is +0 in both); NaN compares unequal.
  inline bool operator==( const mat3 &a, const mat3 &b ) {
    __m256d e0 = avx::cmp_eq_pd( a._r[0].s, b._r[0].s );
    __m256d e1 = avx::cmp_eq_pd( a._r[1].s, b._r[1].s );
    __m256d e2 = avx::cmp_eq_pd( a._r[2].s, b._r[2].s );
    return _mm256_movemask_pd( _mm256_and_pd( _mm256_and_pd( e0, e1 ), e2 ) ) == 0xF;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    __m256d n0 = avx::cmp_neq_pd( a._r[0].s, b._r[0].s );
    __m256d n1 = avx::cmp_neq_pd( a._r[1].s, b._r[1].s );
    __m256d n2 = avx::cmp_neq_pd( a._r[2].s, b._r[2].s );
    return _mm256_movemask_pd( _mm256_or_pd( _mm256_or_pd( n0, n1 ), n2 ) ) != 0;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x, y and z only: w stays +0.
  inline mat3 operator-( const mat3 &m ) {
    __m256d sign = avx::signs_xyz_pd();
    mat3    r;
    r._r[0].s = _mm256_xor_pd( m._r[0].s, sign );
    r._r[1].s = _mm256_xor_pd( m._r[1].s, sign );
    r._r[2].s = _mm256_xor_pd( m._r[2].s, sign );
    return r;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = avx::mat3_avx_row( a._r[0], b );
    r._r[1].s = avx::mat3_avx_row( a._r[1], b );
    r._r[2].s = avx::mat3_avx_row( a._r[2], b );
    return r;
  }

  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec3 r;
    r.s = avx::mat3_avx_row( v, m );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].z, v.z, fmadd( m[i].x, v.x, m[i].y v.y ) ), as in the scalar
  // version. An FMA needs its factors in the transposed layout, a plain product can be transposed
  // after the multiply: columns 0 and 2 of m (one unpack pair gives both) are multiply-added with
  // the broadcast v.x and v.z into the products m[i].y v.y, taken from the rows times v. 7
  // shuffles, as transposing all three products. w is 0 v.x + .., -0 or NaN for negative or
  // infinite elements, so it is cleared to +0.
  // Slower than the plain version before FMA with clang (2026-12-05, simd_paths single mode:
  // 0.60 -> 0.84 ns; MSVC 0.65 -> 0.68 ns): clang reloads the rows for the column shuffles and the
  // loads limit it. The bench takes a new matrix per call; with one matrix for many vectors the
  // transpose can be hoisted. The vec3 dot form, fmadd( x, vx, y vy ) + z vz, was 0.72 ns on clang
  // and 0.77 ns on MSVC. To be replaced or improved.
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z 0 ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y 0 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );             // [ p2y 0 0 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 );  // [ p0y p1y p2y 0 ]
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m2l  = _mm256_unpacklo_pd( m._r[2].s, zero );      // [ m20 0 m22 0 ]
    __m256d c0   = _mm256_permute2f128_pd( m01l, m2l, 0x20 );  // [ m00 m10 m20 0 ]
    __m256d c2   = _mm256_permute2f128_pd( m01l, m2l, 0x31 );  // [ m02 m12 m22 0 ]
    __m256d vx   = _mm256_broadcast_sd( &v.a[0] );             // [ v0 v0 v0 v0 ]
    __m256d vz   = _mm256_broadcast_sd( &v.a[2] );             // [ v2 v2 v2 v2 ]
    __m256d sum  = _mm256_fmadd_pd( c2, vz, _mm256_fmadd_pd( c0, vx, y ) );
    vec3    r;
    r.s = _mm256_blend_pd( sum, zero, 0x8 ); // w = +0
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );           // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );           // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );           // [ p2x p2y p2z 0 ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );              // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );              // [ p0y p1y 0 0 ]
    __m256d p2l  = _mm256_unpacklo_pd( p2, zero );            // [ p2x 0 p2z 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );            // [ p2y 0 0 0 ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p2l, 0x20 ); // [ p0x p1x p2x 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 ); // [ p0y p1y p2y 0 ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p2l, 0x31 ); // [ p0z p1z p2z 0 ]
    vec3    r;
    r.s = _mm256_add_pd( _mm256_add_pd( x, y ), z ); // ( x + y ) + z
    return r;
  }
#endif

  // Whole rows times or over s, or over b (each element as in the scalar version), w cleared.
  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    __m256d s = _mm256_set1_pd( v );
    mat3    r;
    r._r[0].s = avx::keep_xyz_pd( _mm256_mul_pd( m._r[0].s, s ) );
    r._r[1].s = avx::keep_xyz_pd( _mm256_mul_pd( m._r[1].s, s ) );
    r._r[2].s = avx::keep_xyz_pd( _mm256_mul_pd( m._r[2].s, s ) );
    return r;
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) { return m * v; }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    __m256d sv = _mm256_set1_pd( s );
    mat3    r;
    r._r[0].s = avx::keep_xyz_pd( _mm256_div_pd( m._r[0].s, sv ) );
    r._r[1].s = avx::keep_xyz_pd( _mm256_div_pd( m._r[1].s, sv ) );
    r._r[2].s = avx::keep_xyz_pd( _mm256_div_pd( m._r[2].s, sv ) );
    return r;
  }

  // The rows with a zero fourth row, transposed as a 4x4.
  inline mat3 transpose( const mat3 &m ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m01h = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s ); // [ m01 m11 0 0 ]
    __m256d m2l  = _mm256_unpacklo_pd( m._r[2].s, zero );      // [ m20 0 m22 0 ]
    __m256d m2h  = _mm256_unpackhi_pd( m._r[2].s, zero );      // [ m21 0 0 0 ]
    mat3    r;
    r._r[0].s = _mm256_permute2f128_pd( m01l, m2l, 0x20 ); // [ m00 m10 m20 0 ]
    r._r[1].s = _mm256_permute2f128_pd( m01h, m2h, 0x20 ); // [ m01 m11 m21 0 ]
    r._r[2].s = _mm256_permute2f128_pd( m01l, m2l, 0x31 ); // [ m02 m12 m22 0 ]
    return r;
  }

  // The scalar version's chain, with rows [ a b c ] [ d e f ] [ g h i ]:
  //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
  // added in the same order (with FMA each product fused into the sum, the first into ( b f ) g).
  // The six products of two elements are made two at a time on the low halves of the rows; the sum
  // is serial, in lane 0.
  inline fp64 determinant( const mat3 &m ) {
    __m128d r0 = _mm256_castpd256_pd128( m._r[0].s ); // [ a b ]
    __m128d r1 = _mm256_castpd256_pd128( m._r[1].s ); // [ d e ]
    __m128d r2 = _mm256_castpd256_pd128( m._r[2].s ); // [ g h ]
    __m128d ed = _mm_shuffle_pd( r1, r1, 1 );         // [ e d ]
    __m128d ba = _mm_shuffle_pd( r0, r0, 1 );         // [ b a ]
    __m128d hg = _mm_shuffle_pd( r2, r2, 1 );         // [ h g ]
    __m128d cc = _mm_loaddup_pd( &m._r[0].z );        // [ c c ]
    __m128d ff = _mm_loaddup_pd( &m._r[1].z );        // [ f f ]
    __m128d ii = _mm_loaddup_pd( &m._r[2].z );        // [ i i ]
    __m128d pa = _mm_mul_pd( r0, ed );                // [ ae bd ]
    __m128d pb = _mm_mul_pd( cc, r1 );                // [ cd ce ]
    __m128d pc = _mm_mul_pd( ba, ff );                // [ bf af ]
    __m128d qc = _mm_mul_pd( pc, r2 );                // [ bfg afh ]
#if defined( VECMATH_HAS_FMA )
    __m128d s = _mm_fmadd_sd( pa, ii, qc );                        // ae i + bfg
    s         = _mm_fmadd_sd( pb, hg, s );                         // + cd h
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pb, pb ), r2, s ); // - ce g
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pa, pa ), ii, s ); // - bd i
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pc, pc ), hg, s ); // - af h
#else
    __m128d qa = _mm_mul_pd( pa, ii );                       // [ aei bdi ]
    __m128d qb = _mm_mul_pd( pb, hg );                       // [ cdh ceg ]
    __m128d s  = _mm_add_sd( qa, qc );                       // aei + bfg
    s          = _mm_add_sd( qb, s );                        // cdh + ..
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qb, qb ) ); // - ceg
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qa, qa ) ); // - bdi
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qc, qc ) ); // - afh
#endif
    return _mm_cvtsd_f64( s );
  }

#if defined( VECMATH_HAS_AVX2 )
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = fmadd( c0x, m00, c1x m10 ) + c2x m20. Same products, sums and divisions in the same order
  // as the scalar version, fused as its dot and cross (AVX2 always comes with FMA). With
  // rot2( x ) = [ x2 x0 x1 ], di = fmsub( rot2( a ), b, a rot2( b ) ) is cross( a, b ) rotated by
  // one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    __m256d r0      = m._r[0].s;                                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                                              // [ m20 m21 m22 0 ]
    __m256d r0_rot2 = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 .. ]
    __m256d r1_rot2 = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 .. ]
    __m256d r2_rot2 = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_fmsub_pd( r1_rot2, r2, _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_fmsub_pd( r2_rot2, r0, _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_fmsub_pd( r0_rot2, r1, _mm256_mul_pd( r0, r1_rot2 ) );

    // det from the x of each cross (lane 2 of di) and the first column, in scalar (sd) operations.
    // Not as a 4-lane product with only lane 2 used: clang (x86-64-v4) then filled the unused lanes
    // of the m20 broadcast with a constant whose bits are denormal doubles, and the multiply took a
    // microcode assist on Zen 5 (programs with a double mat3 inverse ran up to 2.5x as long).
    __m128d c0x = _mm256_extractf128_pd( d0, 1 ); // [ c0x .. ]
    __m128d c1x = _mm256_extractf128_pd( d1, 1 ); // [ c1x .. ]
    __m128d c2x = _mm256_extractf128_pd( d2, 1 ); // [ c2x .. ]
    __m128d q01 =
      _mm_fmadd_sd( c0x, _mm_load_sd( &m._r[0].x ), _mm_mul_sd( c1x, _mm_load_sd( &m._r[1].x ) ) );
    __m128d q   = _mm_add_sd( q01, _mm_mul_sd( c2x, _mm_load_sd( &m._r[2].x ) ) ); // [ det .. ]
    __m256d det = _mm256_broadcastsd_pd( q );                         // [ det det det det ]
    det         = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 ); // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }
#else
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ], di = rot2( a ) b - a rot2( b ) is
  // cross( a, b ) rotated by one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    // rot2 from the row and its halves swapped (no 4-lane permute in avx)
    __m256d r0      = m._r[0].s;                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                              // [ m20 m21 m22 0 ]
    __m256d r0_sw   = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 0 m00 m01 ]
    __m256d r0_rot2 = _mm256_shuffle_pd( r0_sw, r0, 0x4 );    // [ m02 m00 m01 .. ]
    __m256d r1_sw   = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 0 m10 m11 ]
    __m256d r1_rot2 = _mm256_shuffle_pd( r1_sw, r1, 0x4 );    // [ m12 m10 m11 .. ]
    __m256d r2_sw   = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 0 m20 m21 ]
    __m256d r2_rot2 = _mm256_shuffle_pd( r2_sw, r2, 0x4 );    // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_sub_pd( _mm256_mul_pd( r1_rot2, r2 ), _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_sub_pd( _mm256_mul_pd( r2_rot2, r0 ), _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_sub_pd( _mm256_mul_pd( r0_rot2, r1 ), _mm256_mul_pd( r0, r1_rot2 ) );

    // det in lane 2, from the first column broadcast from memory (a load, no shuffle)
    __m256d m00  = _mm256_broadcast_sd( &m._r[0].x ); // [ m00 m00 m00 m00 ]
    __m256d m10  = _mm256_broadcast_sd( &m._r[1].x ); // [ m10 m10 m10 m10 ]
    __m256d m20  = _mm256_broadcast_sd( &m._r[2].x ); // [ m20 m20 m20 m20 ]
    __m256d q01  = _mm256_add_pd( _mm256_mul_pd( d0, m00 ), _mm256_mul_pd( d1, m10 ) );
    __m256d q    = _mm256_add_pd( q01, _mm256_mul_pd( d2, m20 ) );     // [ .. .. det .. ]
    __m256d q_hi = _mm256_permute2f128_pd( q, q, 0x11 );               // [ det .. det .. ]
    __m256d det  = _mm256_permute_pd( q_hi, 0x0 );                     // [ det det det det ]
    det          = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 ); // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }
#endif

  // Whole rows: w is +0 in both, and +0 +0 = +0.
  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    return r;
  }

} // namespace styx


// The 2x2 block products of the mat4 (double) inverse, avx/mat4_avx.inl (not part of the API).
// With AVX2 they use its lane permutes (namespace styx::avx2). With AVX only (styx::avx), the
// inverse makes adjugate( a ) * b straight in the shuffles its products take, and forms those
// products itself. At v4
// the inverse keeps two blocks per zmm, and namespace styx::avx512 has the same products on both
// 256-bit halves at once; adjugate( a ) * b is made in the inverse itself, from M's rows.

namespace styx {
#if defined( VECMATH_HAS_AVX512 )
  namespace avx512 {
    // Two 2x2 row-major matrices per register, one per 256-bit half, each [ a0 a1 a2 a3 ] =
    // [ a0 a1 ; a2 a3 ]. The products are the avx2 ones below, shuffled within each half, so they
    // give the same bits.

    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ], per half
    inline __m512d mat2_mul( __m512d a, __m512d b ) {
      __m512d b0303 = _mm512_permutex_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm512_fmadd_pd( a, b0303, _mm512_mul_pd( a1032, b2121 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ], per half
    inline __m512d mat2_mul_adj( __m512d a, __m512d b ) {
      __m512d b3030 = _mm512_permutex_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm512_fmsub_pd( a, b3030, _mm512_mul_pd( a1032, b2121 ) );
    }

    // Each half's determinant fmsub( a0, a3, a1 a2 ), in all four of its lanes.
    inline __m512d mat2_dets( __m512d a ) {
      __m512d a3210 = _mm512_permutex_pd( a, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ a3 a2 a1 a0 ]
      __m512d a1032 = _mm512_permute_pd( a, 0x55 );                       // [ a1 a0 a3 a2 ]
      __m512d a2301 = _mm512_permutex_pd( a, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ a2 a3 a0 a1 ]
      __m512d d     = _mm512_fmsub_pd( a, a3210, _mm512_mul_pd( a1032, a2301 ) );
      return _mm512_permutex_pd( d, 0x00 );
    }
  } // namespace avx512
#endif
#if defined( VECMATH_HAS_AVX2 )
  namespace avx2 {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ]. Each lane fuses its first product.

    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b0303 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmadd_pd( a, b0303, _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a3300 = _mm256_permute4x64_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );                           // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b2 b3 b0 b1 ]
      return _mm256_fmsub_pd( a3300, b, _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b3030 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmsub_pd( a, b3030, _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace avx2
#else
  namespace avx {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ].

    // adjugate( a ) * b = [ p0 p1 p2 p3 ] = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ], made
    // straight in the two shuffles a * p and a * adjugate( p ) take of it: p0303 =
    // [ p0 p3 p0 p3 ] and p2121 = [ p2 p1 p2 p1 ]. at and ab hold a's rows [ a0 a1 ] and
    // [ a2 a3 ] in both halves, bt and bb b's, so every shuffle stays in its half.
    struct mat2_adj_mul_forms {
      __m256d p0303, p2121;
    };
    inline mat2_adj_mul_forms mat2_adj_mul_shuffled(
      __m256d at, __m256d ab, __m256d bt, __m256d bb
    ) {
      __m256d a3a0 = _mm256_shuffle_pd( ab, at, 0x5 ); // [ a3 a0 a3 a0 ]
      __m256d a1a2 = _mm256_shuffle_pd( at, ab, 0x5 ); // [ a1 a2 a1 a2 ]
      __m256d a0a3 = _mm256_shuffle_pd( at, ab, 0xA ); // [ a0 a3 a0 a3 ]
      __m256d a2a1 = _mm256_shuffle_pd( ab, at, 0xA ); // [ a2 a1 a2 a1 ]
      __m256d b0b3 = _mm256_shuffle_pd( bt, bb, 0xA ); // [ b0 b3 b0 b3 ]
      __m256d b2b1 = _mm256_shuffle_pd( bb, bt, 0xA ); // [ b2 b1 b2 b1 ]
      return {
        _mm256_sub_pd( _mm256_mul_pd( a3a0, b0b3 ), _mm256_mul_pd( a1a2, b2b1 ) ),
        _mm256_sub_pd( _mm256_mul_pd( a0a3, b2b1 ), _mm256_mul_pd( a2a1, b0b3 ) )
      };
    }
  } // namespace avx
#endif
} // namespace styx

// The helpers of avx/mat4_avx.inl: a mat4 (double) in the registers the level reads and writes it
// with (four ymm below v4, two zmm at v4) and the operations on it, so the mat4 operations are
// written once for every level. All the level branches are here. Namespace styx::avx, not part of
// the API: every avx level has them (the bodies differ by level).
//
// At v4 a matrix is written whole by two 64-byte stores, so a later 64-byte load of it takes the
// data straight from the store; one written by four 32-byte stores would make that load wait
// (explorations/mat4f_avx, the same rule as mat4f). Smaller loads inside one 64-byte store, such
// as a row or an element, don't wait: mat4 is 64-byte aligned, so the store never crosses a cache
// line.
namespace styx {

  namespace avx {
#if defined( VECMATH_HAS_AVX512 )
    struct mat4_regs {
      __m512d z0; // [ r0 | r1 ]
      __m512d z1; // [ r2 | r3 ]
    };
#else
    struct mat4_regs {
      __m256d r0, r1, r2, r3;
    };
#endif

    // Loads m whole.
    inline mat4_regs m4_load( const mat4 &m ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      VECMATH_CHECK_ALIGN_OF( &m, mat4 );
      r.z0 = _mm512_load_pd( m._r[0].a );
      r.z1 = _mm512_load_pd( m._r[2].a );
#else
      r.r0 = m._r[0].s;
      r.r1 = m._r[1].s;
      r.r2 = m._r[2].s;
      r.r3 = m._r[3].s;
#endif
      return r;
    }

    // Stores r into m whole. The aligned intrinsics here and in m4_load, unlike mat4f's unaligned
    // ones on helpers::assume_aligned pointers: MSVC splits an unaligned 512-bit double store into
    // two 32-byte halves where it can't see the destination (a caller's return slot, an array
    // element), and a later zmm load of it then waits on store forwarding (inverse, quat_matrix).
    inline void m4_store( mat4 &m, const mat4_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      VECMATH_CHECK_ALIGN_OF( &m, mat4 );
      _mm512_store_pd( m._r[0].a, r.z0 );
      _mm512_store_pd( m._r[2].a, r.z1 );
#else
      m._r[0].s = r.r0;
      m._r[1].s = r.r1;
      m._r[2].s = r.r2;
      m._r[3].s = r.r3;
#endif
    }

    // A new matrix stored from r.
    inline mat4 m4_result( const mat4_regs &r ) {
      mat4 m;
      m4_store( m, r );
      return m;
    }

    // s in every element.
    inline mat4_regs m4_set1( fp64 s ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_set1_pd( s );
      r.z1 = r.z0;
#else
      r.r0 = _mm256_set1_pd( s );
      r.r1 = r.r0;
      r.r2 = r.r0;
      r.r3 = r.r0;
#endif
      return r;
    }

    // The four rows put together.
    inline mat4_regs m4_from_rows( __m256d r0, __m256d r1, __m256d r2, __m256d r3 ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_insertf64x4( _mm512_castpd256_pd512( r0 ), r1, 1 );
      r.z1 = _mm512_insertf64x4( _mm512_castpd256_pd512( r2 ), r3, 1 );
#else
      r.r0 = r0;
      r.r1 = r1;
      r.r2 = r2;
      r.r3 = r3;
#endif
      return r;
    }

    // Element-wise a + b, a - b, a * b and 0 - a.
    inline mat4_regs m4_add( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_add_pd( a.z0, b.z0 );
      r.z1 = _mm512_add_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_add_pd( a.r0, b.r0 );
      r.r1 = _mm256_add_pd( a.r1, b.r1 );
      r.r2 = _mm256_add_pd( a.r2, b.r2 );
      r.r3 = _mm256_add_pd( a.r3, b.r3 );
#endif
      return r;
    }

    inline mat4_regs m4_sub( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_sub_pd( a.z0, b.z0 );
      r.z1 = _mm512_sub_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_sub_pd( a.r0, b.r0 );
      r.r1 = _mm256_sub_pd( a.r1, b.r1 );
      r.r2 = _mm256_sub_pd( a.r2, b.r2 );
      r.r3 = _mm256_sub_pd( a.r3, b.r3 );
#endif
      return r;
    }

    inline mat4_regs m4_mul( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_mul_pd( a.z0, b.z0 );
      r.z1 = _mm512_mul_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_mul_pd( a.r0, b.r0 );
      r.r1 = _mm256_mul_pd( a.r1, b.r1 );
      r.r2 = _mm256_mul_pd( a.r2, b.r2 );
      r.r3 = _mm256_mul_pd( a.r3, b.r3 );
#endif
      return r;
    }

    // -a element-wise: the sign flipped, so -( +0 ) = -0 as in the scalar version.
    inline mat4_regs m4_neg( const mat4_regs &a ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_xor_pd( a.z0, _mm512_set1_pd( -0.0 ) );
      r.z1 = _mm512_xor_pd( a.z1, _mm512_set1_pd( -0.0 ) );
#else
      __m256d sign = _mm256_set1_pd( -0.0 );
      r.r0         = _mm256_xor_pd( a.r0, sign );
      r.r1         = _mm256_xor_pd( a.r1, sign );
      r.r2         = _mm256_xor_pd( a.r2, sign );
      r.r3         = _mm256_xor_pd( a.r3, sign );
#endif
      return r;
    }

    // Whether any element of a differs from the one in b (true where either is NaN).
    inline bool m4_any_not_equal( const mat4_regs &a, const mat4_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      __mmask8 ne0 = _mm512_cmp_pd_mask( a.z0, b.z0, _CMP_NEQ_UQ );
      __mmask8 ne1 = _mm512_cmp_pd_mask( a.z1, b.z1, _CMP_NEQ_UQ );
      return ( ne0 | ne1 ) != 0;
#else
      __m256d t0 = _mm256_cmp_pd( a.r0, b.r0, _CMP_NEQ_UQ );
      __m256d t1 = _mm256_cmp_pd( a.r1, b.r1, _CMP_NEQ_UQ );
      __m256d t2 = _mm256_cmp_pd( a.r2, b.r2, _CMP_NEQ_UQ );
      __m256d t3 = _mm256_cmp_pd( a.r3, b.r3, _CMP_NEQ_UQ );
      __m256d t  = _mm256_or_pd( _mm256_or_pd( t0, t1 ), _mm256_or_pd( t2, t3 ) );
      return _mm256_movemask_pd( t ) != 0;
#endif
    }

    // The transpose: row i becomes column i.
    inline mat4_regs m4_transpose( const mat4_regs &m ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      // Element j of row i is element 4 i + j of [ z0 | z1 ] (indices 8-15 pick from z1).
      __m512i c01 = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
      __m512i c23 = _mm512_setr_epi64( 2, 6, 10, 14, 3, 7, 11, 15 );
      r.z0        = _mm512_permutex2var_pd( m.z0, c01, m.z1 );
      r.z1        = _mm512_permutex2var_pd( m.z0, c23, m.z1 );
#else
      // m =
      // A B C D
      // E F G H
      // I J K L
      // M N O P
      __m256d t0 = _mm256_unpacklo_pd( m.r0, m.r1 );       // A E B F
      __m256d t1 = _mm256_unpacklo_pd( m.r2, m.r3 );       // I M J N
      __m256d t2 = _mm256_unpackhi_pd( m.r0, m.r1 );       // C G D H
      __m256d t3 = _mm256_unpackhi_pd( m.r2, m.r3 );       // K O L P
      r.r0       = _mm256_permute2f128_pd( t0, t1, 0x20 ); // A E I M
      r.r1       = _mm256_permute2f128_pd( t2, t3, 0x20 ); // B F J N
      r.r2       = _mm256_permute2f128_pd( t0, t1, 0x31 ); // C G K O
      r.r3       = _mm256_permute2f128_pd( t2, t3, 0x31 ); // D H L P
#endif
      return r;
    }

#if defined( VECMATH_HAS_AVX512 )
    // The matrix product a * b at v4, in operator*'s order: two rows of the result per zmm, element
    // k of rows 0 and 1 (2 and 3) of a in all of their half, times row k of b in both halves.
    inline mat4_regs m4_product( const mat4 &a, const mat4 &b ) {
      mat4_regs r;
      VECMATH_CHECK_ALIGN_OF( &a, mat4 );
      __m512d a01 = _mm512_load_pd( a._r[0].a ); // [ a0 | a1 ]
      __m512d a23 = _mm512_load_pd( a._r[2].a ); // [ a2 | a3 ]
      __m512d b0  = _mm512_broadcast_f64x4( b._r[0].s );
      __m512d b1  = _mm512_broadcast_f64x4( b._r[1].s );
      __m512d b2  = _mm512_broadcast_f64x4( b._r[2].s );
      __m512d b3  = _mm512_broadcast_f64x4( b._r[3].s );
      __m512d s01 = _mm512_mul_pd( _mm512_permutex_pd( a01, 0x55 ), b1 );
      __m512d s23 = _mm512_mul_pd( _mm512_permutex_pd( a23, 0x55 ), b1 );
      s01         = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0x00 ), b0, s01 );
      s23         = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0x00 ), b0, s23 );
      s01         = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0xAA ), b2, s01 );
      s23         = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0xAA ), b2, s23 );
      r.z0        = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0xFF ), b3, s01 );
      r.z1        = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0xFF ), b3, s23 );
      return r;
    }
#endif

  } // namespace avx

} // namespace styx

namespace styx {
  inline mat4::mat4( fp64 s ) { avx::m4_store( *this, avx::m4_set1( s ) ); }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    avx::m4_store( *this, avx::m4_from_rows(
      _mm256_setr_pd( m00, m01, m02, m03 ),
      _mm256_setr_pd( m10, m11, m12, m13 ),
      _mm256_setr_pd( m20, m21, m22, m23 ),
      _mm256_setr_pd( m30, m31, m32, m33 )
    ) );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    avx::m4_store(
      *this,
      avx::m4_from_rows(
        _mm256_cvtps_pd( r0 ), _mm256_cvtps_pd( r1 ), _mm256_cvtps_pd( r2 ), _mm256_cvtps_pd( r3 )
      )
    );
  }

  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  // Copies are written as every other mat4: the implicit copy constructor copies row by row
  // (MSVC: 32-byte moves even at v4), and the next whole-matrix load waits on the pieces.
  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    avx::m4_store( *this, avx::m4_load( o ) );
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    avx::m4_store( *this, avx::m4_load( o ) );
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    avx::m4_store( *this, avx::m4_add( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    avx::m4_store( *this, avx::m4_sub( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( 1 / o ) ) );
    return *this;
  }

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }

  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_setr_pd( 1, 0, 0, 0 ),
      _mm256_setr_pd( 0, 1, 0, 0 ),
      _mm256_setr_pd( 0, 0, 1, 0 ),
      _mm256_setr_pd( 0, 0, 0, 1 )
    ) );
    // clang-format on
  }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat4 &a, const mat4 &b ) {
    return !avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    return avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    return avx::m4_result( avx::m4_neg( avx::m4_load( m ) ) );
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_add( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_sub( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version, with FMA
  // fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 b[1] ) ) ).
  // At v4 two rows per zmm (avx::m4_product). Below v4 one row at a time, written straight into the
  // result: through the helpers' four-register struct, MSVC's avx level took 3.0 ns instead of 2.0.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
#if defined( VECMATH_HAS_AVX512 )
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_product( a, b ) );
  }
#else
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
#if defined( __clang__ )
      // clang: broadcast from the row in a register. From memory, in a chain of products clang
      // spills the previous product and reloads it with loads that span two stores, which stalls
      // store forwarding (benchmarks/chains bone chain, v3 double: 26.8 -> 17.1 ns). MSVC keeps
      // the matrices in memory, where a broadcast is one load and the shuffles cost more
      // (simd_paths a*b, avx double: 2.0 ns from memory, 2.7 from registers).
      __m256d row = a._r[i].s;
#if defined( VECMATH_HAS_AVX2 )
      __m256d x = _mm256_permute4x64_pd( row, 0x00 ); // [ a0 a0 a0 a0 ]
      __m256d y = _mm256_permute4x64_pd( row, 0x55 ); // [ a1 a1 a1 a1 ]
      __m256d z = _mm256_permute4x64_pd( row, 0xAA ); // [ a2 a2 a2 a2 ]
      __m256d w = _mm256_permute4x64_pd( row, 0xFF ); // [ a3 a3 a3 a3 ]
#else
      __m256d lo = _mm256_permute2f128_pd( row, row, 0x00 ); // [ a0 a1 a0 a1 ]
      __m256d hi = _mm256_permute2f128_pd( row, row, 0x11 ); // [ a2 a3 a2 a3 ]
      __m256d x  = _mm256_permute_pd( lo, 0x0 );             // [ a0 a0 a0 a0 ]
      __m256d y  = _mm256_permute_pd( lo, 0xF );             // [ a1 a1 a1 a1 ]
      __m256d z  = _mm256_permute_pd( hi, 0x0 );             // [ a2 a2 a2 a2 ]
      __m256d w  = _mm256_permute_pd( hi, 0xF );             // [ a3 a3 a3 a3 ]
#endif
#else
      __m256d x = _mm256_broadcast_sd( &a._r[i].a[0] ); // [ a0 a0 a0 a0 ]
      __m256d y = _mm256_broadcast_sd( &a._r[i].a[1] ); // [ a1 a1 a1 a1 ]
      __m256d z = _mm256_broadcast_sd( &a._r[i].a[2] ); // [ a2 a2 a2 a2 ]
      __m256d w = _mm256_broadcast_sd( &a._r[i].a[3] ); // [ a3 a3 a3 a3 ]
#endif
#if defined( VECMATH_HAS_FMA )
      __m256d sum = _mm256_fmadd_pd( x, b._r[0].s, _mm256_mul_pd( y, b._r[1].s ) );
      sum         = _mm256_fmadd_pd( z, b._r[2].s, sum );
      sum         = _mm256_fmadd_pd( w, b._r[3].s, sum );
#else
      __m256d sum = _mm256_mul_pd( x, b._r[0].s );                       // a0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, b._r[1].s ) ); // + a1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, b._r[2].s ) ); // + a2 * b[2]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, b._r[3].s ) ); // + a3 * b[3]
#endif
      r._r[i].s = sum;
    }
    return r;
  }
#endif

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version, with FMA
  // fma( v3, m[3], fma( v2, m[2], fma( v0, m[0], v1 m[1] ) ) ).
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    __m256d x = _mm256_broadcast_sd( &v.a[0] ); // [ v0 v0 v0 v0 ]
    __m256d y = _mm256_broadcast_sd( &v.a[1] ); // [ v1 v1 v1 v1 ]
    __m256d z = _mm256_broadcast_sd( &v.a[2] ); // [ v2 v2 v2 v2 ]
    __m256d w = _mm256_broadcast_sd( &v.a[3] ); // [ v3 v3 v3 v3 ]
#if defined( VECMATH_HAS_FMA )
    __m256d sum = _mm256_fmadd_pd( x, m._r[0].s, _mm256_mul_pd( y, m._r[1].s ) );
    sum         = _mm256_fmadd_pd( z, m._r[2].s, sum );
    sum         = _mm256_fmadd_pd( w, m._r[3].s, sum );
#else
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, m._r[3].s ) ); // + v3 * m[3]
#endif
    vec4 r;
    r.s = sum;
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ) as in the scalar
  // version: an FMA needs its factors in the transposed layout, so m is transposed (instead of the
  // products, as without FMA, with the same shuffles) and its columns are multiply-added with the
  // broadcast elements of v.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m01h = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s ); // [ m01 m11 m03 m13 ]
    __m256d m23l = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s ); // [ m20 m30 m22 m32 ]
    __m256d m23h = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s ); // [ m21 m31 m23 m33 ]
    __m256d c0   = _mm256_permute2f128_pd( m01l, m23l, 0x20 ); // [ m00 m10 m20 m30 ]
    __m256d c1   = _mm256_permute2f128_pd( m01h, m23h, 0x20 ); // [ m01 m11 m21 m31 ]
    __m256d c2   = _mm256_permute2f128_pd( m01l, m23l, 0x31 ); // [ m02 m12 m22 m32 ]
    __m256d c3   = _mm256_permute2f128_pd( m01h, m23h, 0x31 ); // [ m03 m13 m23 m33 ]
    __m256d sum  = _mm256_mul_pd( c1, _mm256_broadcast_sd( &v.a[1] ) );
    sum          = _mm256_fmadd_pd( c0, _mm256_broadcast_sd( &v.a[0] ), sum );
    sum          = _mm256_fmadd_pd( c2, _mm256_broadcast_sd( &v.a[2] ), sum );
    sum          = _mm256_fmadd_pd( c3, _mm256_broadcast_sd( &v.a[3] ), sum );
    vec4 r;
    r.s = sum;
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
  // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
  // version. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z p0w ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z p1w ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z p2w ]
    __m256d p3   = _mm256_mul_pd( m._r[3].s, v.s );            // [ p3x p3y p3z p3w ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );               // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y p0w p1w ]
    __m256d p23l = _mm256_unpacklo_pd( p2, p3 );               // [ p2x p3x p2z p3z ]
    __m256d p23h = _mm256_unpackhi_pd( p2, p3 );               // [ p2y p3y p2w p3w ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p23l, 0x20 ); // [ p0x p1x p2x p3x ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p23h, 0x20 ); // [ p0y p1y p2y p3y ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p23l, 0x31 ); // [ p0z p1z p2z p3z ]
    __m256d w    = _mm256_permute2f128_pd( p01h, p23h, 0x31 ); // [ p0w p1w p2w p3w ]
    __m256d sum  = _mm256_add_pd( x, y );                      // x + y
    sum          = _mm256_add_pd( sum, z );                    // + z
    sum          = _mm256_add_pd( sum, w );                    // + w
    vec4 r;
    r.s = sum;
    return r;
  }
#endif

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( v ) ) );
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    return avx::m4_result( avx::m4_mul( avx::m4_set1( v ), avx::m4_load( m ) ) );
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( 1 / s ) ) );
  }

  inline mat4 transpose( const mat4 &m ) {
    return avx::m4_result( avx::m4_transpose( avx::m4_load( m ) ) );
  }

#if defined( VECMATH_HAS_AVX2 )
  // The AVX2 levels (v3, v4) always have FMA: the determinant and the inverse below fuse as the
  // scalar version does with FMA, the AVX versions after #else don't.

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Every minor fuses, fmsub( m0i, m1j, m0j m1i ), and the two halves are
  // fma( a23, b01, fmsub( a01, b23, a02 b13 ) ) and the same for the second, as in the scalar
  // version. Accuracy measured against the scalar version: explorations/mat4_determinant; plain
  // against fused: explorations/fma.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m256d r0_rot = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_permute4x64_pd( r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_fmsub_pd( r0, r1_rot, _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_fmsub_pd( r2, r3_rot, _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c      = _mm256_fmsub_pd( r02_lo, r13_hi, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );                         // [ b23 b03 b01 -b12 ]
    __m256d c_rev = _mm256_permute4x64_pd( c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]

    // |M| = fma( a23, b01, s0 ) + fma( a03, b12, s1 ), s0 = fmsub( a01, b23, a02 b13 ) and s1 the
    // same: lanes 2 and 3 of a and b_neg are multiply-added into lanes 0 and 1.
    __m256d s     = _mm256_fmsub_pd( a, b_neg, cc );                         // [ s0 s1 .. .. ]
    __m128d a_hi  = _mm256_extractf128_pd( a, 1 );                           // [ a23 a30 ]
    __m128d b_hi  = _mm256_extractf128_pd( b_neg, 1 );                       // [ b01 -b12 ]
    __m128d t     = _mm_fmadd_pd( a_hi, b_hi, _mm256_castpd256_pd128( s ) ); // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );                                 // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) );                          // s02 + s13
  }
  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse. Every a b - c d, a b + c d and block element fuses
  // as in the scalar version.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
#if defined( VECMATH_HAS_AVX512 )
  // At v4 two blocks sit in each zmm, one per 256-bit half, paired so that one instruction makes
  // two of the four products: X with W and Z with Y. Lane-crossing permutes take about 3 cycles,
  // so they are kept off the critical path: the shuffled inputs of D#C and A#B come straight from
  // M's rows, Z and Y are made as [ Z | Y ] so D#C and A#B need no swap of halves, |M| takes x2
  // x3 and z2 z3 in the lanes they are in, and the rows are formed while 1 / |M| is computed.
  // The same bits as the version after #else, with 1.3x its throughput and about its latency
  // (explorations/mat4_inverse_zmm, the "short" form, and explorations/mat4_inverse_path).
  // In a two-register permute of M's zmm pair [ r0 | r1 ], [ r2 | r3 ], A is lanes 0 1 4 5, B
  // 2 3 6 7, C 8 9 12 13 and D 10 11 14 15.
  inline mat4 inverse( const mat4 &M ) {
    avx::mat4_regs m = avx::m4_load( M );
    // clang-format off
    __m512d AD = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 0, 1, 4, 5,  10, 11, 14, 15 ), m.z1 );
    __m512d BC = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 2, 3, 6, 7,  8, 9, 12, 13 ), m.z1 );
    __m512d CB = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 8, 9, 12, 13,  2, 3, 6, 7 ), m.z1 );
    __m512d DA = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 10, 11, 14, 15,  0, 1, 4, 5 ), m.z1 );
    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ] per half, as the avx2
    // version: its shuffles of DA and CB, [ a3 a3 a0 a0 ], [ a1 a1 a2 a2 ] and [ b2 b3 b0 b1 ]
    __m512d da_3300 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 15, 15, 10, 10,  5, 5, 0, 0 ), m.z1 );
    __m512d da_1122 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 11, 11, 14, 14,  1, 1, 4, 4 ), m.z1 );
    __m512d cb_2301 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 12, 13, 8, 9,  6, 7, 2, 3 ), m.z1 );
    // clang-format on

    // The blocks' determinants
    __m512d det_da = avx512::mat2_dets( DA ); // [ |D| x4 | |A| x4 ]
    __m512d det_cb = avx512::mat2_dets( CB ); // [ |C| x4 | |B| x4 ]

    // [ X | W ] = [ |D|A - B(D#C) | |A|D - C(A#B) ]
    // [ Z | Y ] = [ |C|B - A(D#C)# | |B|C - D(A#B)# ]
    __m512d dc_ab =
      _mm512_fmsub_pd( da_3300, CB, _mm512_mul_pd( da_1122, cb_2301 ) ); // [ D#C | A#B ]
    __m512d xw = _mm512_fmsub_pd( det_da, AD, avx512::mat2_mul( BC, dc_ab ) );
    __m512d zy = _mm512_fmsub_pd( det_cb, BC, avx512::mat2_mul_adj( AD, dc_ab ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // fused as in the version after #else: in lane 3, with row 0 shuffled beforehand to
    // [ . . -m01 m00 ] for xw and [ . . -m03 m02 ] for zy, then broadcast
    // clang-format off
    __m512d signs = _mm512_setr_pd( 1.0, 1.0, -1.0, 1.0,  1.0, 1.0, 1.0, 1.0 );
    __m512d r0_x  = _mm512_mul_pd( _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 1, 0,  0, 0, 0, 0 ), m.z0 ), signs );
    __m512d r0_z  = _mm512_mul_pd( _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 3, 2,  0, 0, 0, 0 ), m.z0 ), signs );
    // clang-format on
    __m512d t_x   = _mm512_mul_pd( r0_x, xw );                                   // lane 2: -m01 x2
    __m512d t_z   = _mm512_mul_pd( r0_z, zy );                                   // lane 2: -m03 z2
    __m512d u_x   = _mm512_fmadd_pd( r0_x, xw, _mm512_permute_pd( t_x, 0x55 ) ); // lane 3
    __m512d u_z   = _mm512_fmadd_pd( r0_z, zy, _mm512_permute_pd( t_z, 0x55 ) ); // lane 3
    __m512d det_m = _mm512_permutexvar_pd( _mm512_set1_epi64( 3 ), _mm512_add_pd( u_x, u_z ) );

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 ] and [ z3 z1 w3 w1 | z2 z0 w2 w0 ], which swap x0 and
    // x3 and so on, then each element times its adjugate sign / |M|
    // clang-format off
    __m512d row01     = _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 3, 1, 15, 13,  2, 0, 14, 12 ), zy );
    __m512d row23     = _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 11, 9, 7, 5,  10, 8, 6, 4 ), zy );
    __m512d adj_signs = _mm512_setr_pd( 1.0, -1.0, 1.0, -1.0,  -1.0, 1.0, -1.0, 1.0 );
    // clang-format on
    __m512d        rdet = _mm512_div_pd( adj_signs, det_m );
    avx::mat4_regs r;
    r.z0 = _mm512_mul_pd( row01, rdet );
    r.z1 = _mm512_mul_pd( row23, rdet );
    return avx::m4_result( r );
  }
#else
  // Lane-crossing shuffles take about 3 cycles, so the critical path avoids them where it can: the
  // shuffled inputs of D#C and A#B come from the rows' halves, |M| takes x2 x3 and z2 z3 in the
  // lanes they are in, and the rows are formed while 1 / |M| is computed. The same bits as the
  // straightforward order, 0.83x its latency (explorations/mat4_inverse_path).
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    // [ |A| |C| |B| |D| ]
    __m256d det_sub = _mm256_fmsub_pd( r02_even, r13_odd, _mm256_mul_pd( r02_odd, r13_even ) );
    __m256d det_a   = _mm256_permute4x64_pd( det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m256d det_c   = _mm256_permute4x64_pd( det_sub, 0x55 ); // [ |C| |C| |C| |C| ]
    __m256d det_b   = _mm256_permute4x64_pd( det_sub, 0xAA ); // [ |B| |B| |B| |B| ]
    __m256d det_d   = _mm256_permute4x64_pd( det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // D#C and A#B as avx2::mat2_adj_mul( D, C ) and ( A, B ), fmsub( a3300, b, a1122 b2301 ), with
    // a3300 and b2301 from the rows' halves
    // clang-format off
    __m256d d3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r2, r3, 0x13 ), 0x3 ); // [ m33 m33 m22 m22 ]
    __m256d c2301 = _mm256_permute2f128_pd( r2, r3, 0x02 );                           // [ m30 m31 m20 m21 ]
    __m256d a3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r0, r1, 0x02 ), 0x3 ); // [ m11 m11 m00 m00 ]
    __m256d b2301 = _mm256_permute2f128_pd( r0, r1, 0x13 );                           // [ m12 m13 m02 m03 ]
    // clang-format on
    __m256d d_c = _mm256_fmsub_pd( d3300, C, _mm256_mul_pd( _mm256_permute_pd( D, 0x3 ), c2301 ) );
    __m256d a_b = _mm256_fmsub_pd( a3300, B, _mm256_mul_pd( _mm256_permute_pd( A, 0x3 ), b2301 ) );

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d x = _mm256_fmsub_pd( det_d, A, avx2::mat2_mul( B, d_c ) );
    __m256d y = _mm256_fmsub_pd( det_b, C, avx2::mat2_mul_adj( D, a_b ) );
    __m256d z = _mm256_fmsub_pd( det_c, B, avx2::mat2_mul_adj( A, d_c ) );
    __m256d w = _mm256_fmsub_pd( det_a, D, avx2::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // in lane 3, with row 0 shuffled beforehand to [ . . -m01 m00 ] for x and [ . . -m03 m02 ]
    // for z, then broadcast
    __m256d signs = _mm256_setr_pd( 1.0, 1.0, -1.0, 1.0 );
    __m256d r0_lo = _mm256_permute2f128_pd( r0, r0, 0x00 );                  // [ m00 m01 m00 m01 ]
    __m256d r0_x  = _mm256_mul_pd( _mm256_permute_pd( r0_lo, 0x4 ), signs ); // [ . . -m01 m00 ]
    __m256d r0_z  = _mm256_mul_pd( _mm256_permute_pd( r0, 0x4 ), signs );    // [ . . -m03 m02 ]
    __m256d t_x   = _mm256_mul_pd( r0_x, x );                                // lane 2: -m01 x2
    __m256d t_z   = _mm256_mul_pd( r0_z, z );                                // lane 2: -m03 z2
    __m256d u_x   = _mm256_fmadd_pd( r0_x, x, _mm256_permute_pd( t_x, 0x5 ) );
    __m256d u_z   = _mm256_fmadd_pd( r0_z, z, _mm256_permute_pd( t_z, 0x5 ) );
    __m256d det_m = _mm256_permute4x64_pd( _mm256_add_pd( u_x, u_z ), 0xFF ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    __m256d rdet_odd = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ), det_m );
    __m256d rdet_evn = _mm256_permute_pd( rdet_odd, 0x5 ); // [ -1 1 -1 1 ] / |M|
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif
#else
  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    // [ x1 x2 x3 x0 ]: swap the halves, then take x1 x3 from x and x2 x0 from the swap
    __m256d r0_sw  = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 m03 m00 m01 ]
    __m256d r1_sw  = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 m13 m10 m11 ]
    __m256d r2_sw  = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 m23 m20 m21 ]
    __m256d r3_sw  = _mm256_permute2f128_pd( r3, r3, 0x01 ); // [ m32 m33 m30 m31 ]
    __m256d r0_rot = _mm256_shuffle_pd( r0, r0_sw, 0x5 );    // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_shuffle_pd( r1, r1_sw, 0x5 );    // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_shuffle_pd( r2, r2_sw, 0x5 );    // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_shuffle_pd( r3, r3_sw, 0x5 );    // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_sub_pd( _mm256_mul_pd( r0, r1_rot ), _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_sub_pd( _mm256_mul_pd( r2, r3_rot ), _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c_lr   = _mm256_mul_pd( r02_lo, r13_hi );
    __m256d c      = _mm256_sub_pd( c_lr, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );        // [ b23 b03 b01 -b12 ]
    __m256d p     = _mm256_mul_pd( a, b_neg );            // [ a01b23 a12b03 a23b01 a03b12 ]
    __m256d c_sw  = _mm256_permute2f128_pd( c, c, 0x01 ); // [ b02 b13 a02 a13 ]
    __m256d c_rev = _mm256_permute_pd( c_sw, 0x5 );       // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev );            // [ a02b13 a13b02 b02a13 b13a02 ]
    __m256d q     = _mm256_blend_pd( cc, _mm256_setzero_pd(), 0xC ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m256d s     = _mm256_sub_pd( p, q );          // [ s0 s1 s2 s3 ]
    __m128d s_lo  = _mm256_castpd256_pd128( s );    // [ s0 s1 ]
    __m128d s_hi  = _mm256_extractf128_pd( s, 1 );  // [ s2 s3 ]
    __m128d t     = _mm_add_pd( s_lo, s_hi );       // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );        // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) ); // s02 + s13
  }
  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lane-crossing shuffles take about 3 cycles, so the critical path avoids them where it can:
  // D#C and A#B are made straight in the two shuffles the block products take, from the rows'
  // halves in both halves of a register (twice their arithmetic, but no crossing between them
  // and the blocks), |M| takes x2 x3 and z2 z3 in the lanes they are in, and the rows are formed
  // while 1 / |M| is computed. The same bits as the straightforward order, 0.8x its latency and
  // 1.05x its throughput (explorations/mat4_inverse_path).
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // Each row's halves in both halves: rk_lo = [ mk0 mk1 mk0 mk1 ], rk_hi = [ mk2 mk3 mk2 mk3 ]
    __m256d r0_lo = _mm256_permute2f128_pd( r0, r0, 0x00 );
    __m256d r0_hi = _mm256_permute2f128_pd( r0, r0, 0x11 );
    __m256d r1_lo = _mm256_permute2f128_pd( r1, r1, 0x00 );
    __m256d r1_hi = _mm256_permute2f128_pd( r1, r1, 0x11 );
    __m256d r2_lo = _mm256_permute2f128_pd( r2, r2, 0x00 );
    __m256d r2_hi = _mm256_permute2f128_pd( r2, r2, 0x11 );
    __m256d r3_lo = _mm256_permute2f128_pd( r3, r3, 0x00 );
    __m256d r3_hi = _mm256_permute2f128_pd( r3, r3, 0x11 );

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    // [ |A| |C| |B| |D| ]
    __m256d det_sub =
      _mm256_sub_pd( _mm256_mul_pd( r02_even, r13_odd ), _mm256_mul_pd( r02_odd, r13_even ) );
    __m256d det_lo = _mm256_permute2f128_pd( det_sub, det_sub, 0x00 ); // [ |A| |C| |A| |C| ]
    __m256d det_hi = _mm256_permute2f128_pd( det_sub, det_sub, 0x11 ); // [ |B| |D| |B| |D| ]
    __m256d det_a  = _mm256_permute_pd( det_lo, 0x0 );                 // [ |A| |A| |A| |A| ]
    __m256d det_c  = _mm256_permute_pd( det_lo, 0xF );                 // [ |C| |C| |C| |C| ]
    __m256d det_b  = _mm256_permute_pd( det_hi, 0x0 );                 // [ |B| |B| |B| |B| ]
    __m256d det_d  = _mm256_permute_pd( det_hi, 0xF );                 // [ |D| |D| |D| |D| ]

    // D#C (D's rows are the high halves of rows 2 and 3, C's the low ones) and A#B, each as
    // [ p0 p3 p0 p3 ] and [ p2 p1 p2 p1 ]; [ p3 p0 p3 p0 ] is one in-lane swap of the first
    avx::mat2_adj_mul_forms dc     = avx::mat2_adj_mul_shuffled( r2_hi, r3_hi, r2_lo, r3_lo );
    avx::mat2_adj_mul_forms ab     = avx::mat2_adj_mul_shuffled( r0_lo, r1_lo, r0_hi, r1_hi );
    __m256d                 dc3030 = _mm256_permute_pd( dc.p0303, 0x5 );
    __m256d                 ab3030 = _mm256_permute_pd( ab.p0303, 0x5 );

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B), with
    // a * p = a p0303 + a1032 p2121 and a * adjugate( p ) = a p3030 - a1032 p2121
    __m256d A1032 = _mm256_permute_pd( A, 0x5 ); // [ m01 m00 m11 m10 ]
    __m256d B1032 = _mm256_permute_pd( B, 0x5 ); // [ m03 m02 m13 m12 ]
    __m256d C1032 = _mm256_permute_pd( C, 0x5 ); // [ m21 m20 m31 m30 ]
    __m256d D1032 = _mm256_permute_pd( D, 0x5 ); // [ m23 m22 m33 m32 ]
    __m256d x     = _mm256_sub_pd(
      _mm256_mul_pd( det_d, A ),
      _mm256_add_pd( _mm256_mul_pd( B, dc.p0303 ), _mm256_mul_pd( B1032, dc.p2121 ) )
    );
    __m256d y = _mm256_sub_pd(
      _mm256_mul_pd( det_b, C ),
      _mm256_sub_pd( _mm256_mul_pd( D, ab3030 ), _mm256_mul_pd( D1032, ab.p2121 ) )
    );
    __m256d z = _mm256_sub_pd(
      _mm256_mul_pd( det_c, B ),
      _mm256_sub_pd( _mm256_mul_pd( A, dc3030 ), _mm256_mul_pd( A1032, dc.p2121 ) )
    );
    __m256d w = _mm256_sub_pd(
      _mm256_mul_pd( det_a, D ),
      _mm256_add_pd( _mm256_mul_pd( C, ab.p0303 ), _mm256_mul_pd( C1032, ab.p2121 ) )
    );

    // |M| = row 0 . column 0 of the adjugate = ( m00 x3 - m01 x2 ) + ( m02 z3 - m03 z2 ), with
    // row 0 shuffled beforehand to [ . . -m01 m00 ] for x and [ . . -m03 m02 ] for z: each pair's
    // sum lands in lanes 2 and 3, and one swap of halves broadcasts |M|
    __m256d signs = _mm256_setr_pd( 1.0, 1.0, -1.0, 1.0 );
    __m256d r0_x  = _mm256_mul_pd( _mm256_permute_pd( r0_lo, 0x4 ), signs ); // [ . . -m01 m00 ]
    __m256d r0_z  = _mm256_mul_pd( _mm256_permute_pd( r0, 0x4 ), signs );    // [ . . -m03 m02 ]
    __m256d t_x   = _mm256_mul_pd( r0_x, x );                                // lane 2: -m01 x2
    __m256d t_z   = _mm256_mul_pd( r0_z, z );                                // lane 2: -m03 z2
    __m256d u_x   = _mm256_add_pd( t_x, _mm256_permute_pd( t_x, 0x5 ) );
    __m256d u_z   = _mm256_add_pd( t_z, _mm256_permute_pd( t_z, 0x5 ) );
    __m256d s     = _mm256_add_pd( u_x, u_z );            // [ . . |M| |M| ]
    __m256d det_m = _mm256_permute2f128_pd( s, s, 0x11 ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    __m256d rdet_odd = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ), det_m );
    __m256d rdet_evn = _mm256_permute_pd( rdet_odd, 0x5 ); // [ -1 1 -1 1 ] / |M|
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( a ), avx::m4_load( b ) ) );
  }
} // namespace styx


// Internal helpers of avx/quat_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated product, which gives the same
    // bits.
    //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
    //
    // With VECMATH_HAS_FMA each pair is fused on its first product, as in the scalar code:
    // fmadd( ar, b, io ) + fmadd( aj', b', ko ). The permutes move from the products to b and the
    // signs to the broadcast a elements (-x * y is -( x * y ) exactly), so jo is a product of two
    // registers and can be fused: 2 multiplies, 2 FMAs and 1 add instead of 4 multiplies and 3
    // adds. io's signs (- in lanes 1 and 3) come from fmsubadd instead (ar b - io there is the
    // same rounding as ar b + ( -io )). VECMATH_HAS_FMA comes with AVX2 here (v3, v4); the plain
    // code is the avx level's.
    inline __m256d quat_mul( const quat &a, const quat &b ) {
#if defined( VECMATH_HAS_FMA )
      __m256d b_i = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // br bk bj bi
      __m256d b_j = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // bk br bi bj
      __m256d b_k = _mm256_permute_pd( b.s, 0b0101 );                        // bj bi br bk
      __m256d a_j = _mm256_xor_pd( _mm256_set1_pd( a.j ), _mm256_setr_pd( 0.0, 0.0, -0.0, -0.0 ) );
      __m256d a_k = _mm256_xor_pd( _mm256_set1_pd( a.k ), _mm256_setr_pd( -0.0, 0.0, 0.0, -0.0 ) );
      __m256d io  = _mm256_mul_pd( _mm256_set1_pd( a.i ), b_i );          // ir ik ij ii
      __m256d ko  = _mm256_mul_pd( a_k, b_k );                            // -kj ki kr -kk
      __m256d s0  = _mm256_fmsubadd_pd( _mm256_set1_pd( a.r ), b.s, io ); // ro + io, - in 1, 3
      __m256d s1  = _mm256_fmadd_pd( a_j, b_j, ko );                      // jo + ko
      return _mm256_add_pd( s0, s1 );
#else
      __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                 // ii ij ik ir
      __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                 // ji jj jk jr
      __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                 // ki kj kk kr
      __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                 // ri rj rk rr
      io         = _mm256_permute_pd( io, 0b0101 );                             // ij ii ir ik
      io         = _mm256_permute2f128_pd( io, io, 0b00000001 );                // ir ik ij ii
      jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );                // jk jr ji jj
      ko         = _mm256_permute_pd( ko, 0b0101 );                             // kj ki kr kk
      io         = _mm256_xor_pd( io, _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 ) ); // ir -ik ij -ii
      jo         = _mm256_xor_pd( jo, _mm256_setr_pd( 0.0, 0.0, -0.0, -0.0 ) ); // jk jr -ji -jj
      ko         = _mm256_xor_pd( ko, _mm256_setr_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
      return _mm256_add_pd( _mm256_add_pd( ro, io ), _mm256_add_pd( jo, ko ) );
#endif
    }

  } // namespace avx
} // namespace styx

namespace styx {
  struct vec3;
  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) { s = _mm256_set_pd( r, k, j, i ); }
  inline quat::quat( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline quat::quat( const vec3 &v, fp64 o ) {
    // r from a register; writing r after s would stall the next load of s.
    s = _mm256_blend_pd( v.s, _mm256_set1_pd( o ), 8 );
  }
  inline quat::quat( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline quat::quat( const __m256d &d ) { s = d; }
  inline quat::quat( const vec_union &d ) : quat( d.s ) {}

  inline quat &quat::operator=( const quat &o ) {
    VECMATH_CHECK_ALIGN( quat );
    s = o.s;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline quat &quat::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    s = avx::quat_mul( *this, o );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline vec_union_f quat::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union quat::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) { return quat( _mm256_xor_pd( v.s, avx::signs_pd() ) ); }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( _mm256_add_pd( a.s, b.s ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( _mm256_sub_pd( a.s, b.s ) );
  }
  inline quat operator*( const quat &a, const quat &b ) { return quat( avx::quat_mul( a, b ) ); }
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( _mm256_mul_pd( a.s, _mm256_set1_pd( b ) ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( _mm256_mul_pd( _mm256_set1_pd( a ), b.s ) );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( _mm256_div_pd( a.s, _mm256_set1_pd( b ) ) );
  }

  // operations functions
  // The sum of the products in the scalar version's order and fusion (dot4_sd), so the results
  // are bit for bit the scalar ones.
  inline fp64 dot( const quat &a, const quat &b ) {
    return _mm_cvtsd_f64( avx::dot4_sd( a.s, b.s ) );
  }
  inline fp64 len( const quat &a ) {
    __m128d s = avx::dot4_sd( a.s, a.s );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
#if defined( VECMATH_HAS_AVX2 )
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m256d ll = _mm256_broadcastsd_pd( _mm_sqrt_sd( s, s ) ); // [ l l l l ]
    return quat( _mm256_div_pd( a.s, ll ) );
  }
#else
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m128d l  = _mm_movedup_pd( _mm_sqrt_sd( s, s ) );                     // [ l l ]
    __m256d ll = _mm256_insertf128_pd( _mm256_castpd128_pd256( l ), l, 1 ); // [ l l l l ]
    return quat( _mm256_div_pd( a.s, ll ) );
  }
#endif
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return quat( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline quat emin( const quat &a, const quat &b ) { return quat( _mm256_min_pd( a.s, b.s ) ); }
  inline quat emax( const quat &a, const quat &b ) { return quat( _mm256_max_pd( a.s, b.s ) ); }
  inline quat conj( const quat &a ) { return quat( _mm256_xor_pd( a.s, avx::signs_xyz_pd() ) ); }
#if defined( VECMATH_HAS_AVX2 )
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order, fused as it
  // is with VECMATH_HAS_FMA (which comes with AVX2). With rot1( x ) = [ x1 x2 x0 ],
  // rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = fnmadd( rot2( r ), rot1( v ), fmadd( rr, v, rot1( r ) rot2( v ) ) )
  //   tr  = -dot3_sd( r, v ) = -( fmadd( ri, vi, rj vj ) + rk vk ), broadcast
  //   out = fmadd( rot2( t ), rot1( r ), fnmadd( rot1( t ), rot2( r ), fmsub( rr, t, tr r ) ) )
  // and w = 0. Every product but the first of each sum is fused: all are lane by lane, so the chain
  // costs no shuffles. Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    __m256d r_rot1 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m256d r_rot2 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m256d rr     = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m256d v_rot1 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m256d v_rot2 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t  = _mm256_fmadd_pd( rr, v.s, _mm256_mul_pd( r_rot1, v_rot2 ) );
    t          = _mm256_fnmadd_pd( r_rot2, v_rot1, t ); // [ ti tj tk .. ]
    __m256d tr = _mm256_broadcastsd_pd( avx::dot3_sd( r.s, v.s ) );
    tr         = _mm256_xor_pd( tr, avx::signs_pd() ); // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m256d t_rot1 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m256d out    = _mm256_fmsub_pd( rr, t, _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_fnmadd_pd( t_rot1, r_rot2, out );
    out            = _mm256_fmadd_pd( t_rot2, r_rot1, out );
    vec3 res;
    res.s = avx::keep_xyz_pd( out ); // w = 0
    return res;
  }
#else
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    // rot1 / rot2 from x, its halves swapped and its low half twice (no 4-lane permute in avx)
    __m256d r_sw   = _mm256_permute2f128_pd( r.s, r.s, 0x01 ); // [ rk rr ri rj ]
    __m256d r_lo   = _mm256_permute2f128_pd( r.s, r.s, 0x00 ); // [ ri rj ri rj ]
    __m256d r_hi   = _mm256_permute2f128_pd( r.s, r.s, 0x11 ); // [ rk rr rk rr ]
    __m256d r_rot1 = _mm256_shuffle_pd( r_lo, r_sw, 0x1 );     // [ rj rk ri .. ]
    __m256d r_rot2 = _mm256_shuffle_pd( r_sw, r.s, 0x4 );      // [ rk ri rj .. ]
    __m256d rr     = _mm256_permute_pd( r_hi, 0xF );           // [ rr rr rr rr ]
    __m256d v_sw   = _mm256_permute2f128_pd( v.s, v.s, 0x01 ); // [ vk 0 vi vj ]
    __m256d v_lo   = _mm256_permute2f128_pd( v.s, v.s, 0x00 ); // [ vi vj vi vj ]
    __m256d v_rot1 = _mm256_shuffle_pd( v_lo, v_sw, 0x1 );     // [ vj vk vi .. ]
    __m256d v_rot2 = _mm256_shuffle_pd( v_sw, v.s, 0x4 );      // [ vk vi vj .. ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t = _mm256_add_pd( _mm256_mul_pd( rr, v.s ), _mm256_mul_pd( r_rot1, v_rot2 ) );
    t         = _mm256_sub_pd( t, _mm256_mul_pd( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    // tr from the three used lanes only, as the scalar code: summing all four added rr * 0, NaN for
    // an infinite rr, and could turn the sign of a zero.
    __m128d d  = _mm_movedup_pd( avx::dot3_sd( r.s, v.s ) );                // [ s s ]
    __m256d tr = _mm256_insertf128_pd( _mm256_castpd128_pd256( d ), d, 1 ); // [ s s s s ]
    tr         = _mm256_xor_pd( tr, avx::signs_pd() );                      // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m256d t_sw   = _mm256_permute2f128_pd( t, t, 0x01 ); // [ tk .. ti tj ]
    __m256d t_lo   = _mm256_permute2f128_pd( t, t, 0x00 ); // [ ti tj ti tj ]
    __m256d t_rot1 = _mm256_shuffle_pd( t_lo, t_sw, 0x1 ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_shuffle_pd( t_sw, t, 0x4 );    // [ tk ti tj .. ]
    __m256d out    = _mm256_sub_pd( _mm256_mul_pd( rr, t ), _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_sub_pd( out, _mm256_mul_pd( t_rot1, r_rot2 ) );
    out            = _mm256_add_pd( out, _mm256_mul_pd( t_rot2, r_rot1 ) );
    vec3 res;
    res.s = avx::keep_xyz_pd( out ); // w = 0
    return res;
  }
#endif
  // The scalar version's operations in its order, with each cross as
  // rot1( a rot1( b ) - rot1( a ) b ), rot1 = yzx_pd: five lane rotations (the second cross reuses
  // rot1( r ); rot2 of t shares rot1's half swap on avx) and the broadcast of rr.
  //   t'  = r rot1( v ) - rot1( r ) v      [ tz tx ty ] / 2, doubled
  //   c'  = r rot1( t ) - rot1( r ) t      [ cz cx cy ], t = rot1( t' ), rot1( t ) = rot2( t' )
  //   out = ( rr t + v ) + rot1( c' ), w = 0
  // Lane 3 is 0 unless rr is infinite or NaN, and masked at the end.
  inline vec3 rotate_fast( const vec3 &v, const quat &r ) {
    __m256d r_rot1 = avx::yzx_pd( r.s ); // [ rj rk ri rr ]
    __m256d v_rot1 = avx::yzx_pd( v.s ); // [ vj vk vi 0 ]
#if defined( VECMATH_HAS_FMA )
    __m256d t = _mm256_fmsub_pd( r.s, v_rot1, _mm256_mul_pd( r_rot1, v.s ) );
#else
    __m256d t = _mm256_sub_pd( _mm256_mul_pd( r.s, v_rot1 ), _mm256_mul_pd( r_rot1, v.s ) );
#endif
    t              = _mm256_add_pd( t, t ); // [ tz tx ty .. ]
    __m256d t_xyz  = avx::yzx_pd( t );      // [ tx ty tz .. ]
    __m256d t_rot1 = avx::zxy_pd( t );      // [ ty tz tx .. ]
#if defined( VECMATH_HAS_AVX2 )
    __m256d rr = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) );
#else
    __m256d rr = _mm256_permute_pd( _mm256_permute2f128_pd( r.s, r.s, 0x11 ), 0xF );
#endif
#if defined( VECMATH_HAS_FMA )
    __m256d c   = _mm256_fmsub_pd( r.s, t_rot1, _mm256_mul_pd( r_rot1, t_xyz ) ); // [ cz cx cy ]
    __m256d out = _mm256_add_pd( _mm256_fmadd_pd( rr, t_xyz, v.s ), avx::yzx_pd( c ) );
#else
    __m256d c = _mm256_sub_pd( _mm256_mul_pd( r.s, t_rot1 ), _mm256_mul_pd( r_rot1, t_xyz ) );
    __m256d out =
      _mm256_add_pd( _mm256_add_pd( _mm256_mul_pd( rr, t_xyz ), v.s ), avx::yzx_pd( c ) );
#endif
    vec3 res;
    res.s = avx::keep_xyz_pd( out ); // w = 0
    return res;
  }
  inline quat sgn( const quat &a ) {
    return quat( _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_pd() ), avx::ones_pd() ) );
  }
} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec2::vec2( fp64 x, fp64 y ) { s = _mm256_setr_pd( x, y, 0, 0 ); }
  inline vec2::vec2( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ); }
  inline vec2::vec2( const __m128 &d ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( d ), avx::mask_xy_pd() );
  }
  inline vec2::vec2( const __m256d &d ) { s = _mm256_and_pd( d, avx::mask_xy_pd() ); }
  inline vec2::vec2( const vec_union &d ) : vec2( d.s ) {}

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    s = o.s;
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    // z, w: 0 o = -0 or NaN
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), avx::mask_xy_pd() );
    return *this;
  }

  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union vec2::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  namespace avx {
    // A vec2 from a register whose z and w lanes are already 0, for the ops that keep the padding
    // at 0 (as avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's
    // chains.
    inline vec2 vec2_no_mask( const __m256d &d ) {
      vec2 r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec2 operator-( const vec2 &v ) {
    return avx::vec2_no_mask( _mm256_xor_pd( v.s, avx::signs_xy_pd() ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_add_pd( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its z and w lanes are +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return avx::vec2_no_mask(
      _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ) )
    );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return avx::vec2_no_mask(
      _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ), v.s )
    );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return avx::vec2_no_mask(
      _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ) )
    );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return avx::vec2_no_mask(
      _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ), v.s )
    );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  // The scalar formula's sum on the low halves (dot2_sd), fused with VECMATH_HAS_FMA.
  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    return _mm_cvtsd_f64(
      avx::dot2_sd( _mm256_castpd256_pd128( a.s ), _mm256_castpd256_pd128( b.s ) )
    );
  }

  inline fp64 len( const vec2 &a ) {
    __m128d lo = _mm256_castpd256_pd128( a.s );
    __m128d s  = avx::dot2_sd( lo, lo );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec2 norm( const vec2 &a ) {
    __m128d lo = _mm256_castpd256_pd128( a.s );
    __m128d s  = avx::dot2_sd( lo, lo );
    return vec2( _mm256_div_pd( a.s, _mm256_set1_pd( _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) ) ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return avx::vec2_no_mask( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_min_pd( a.s, b.s ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_max_pd( a.s, b.s ) );
  }
#if defined( VECMATH_HAS_AVX2 )
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#else
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#endif
  inline vec2 sgn( const vec2 &a ) {
    return avx::vec2_no_mask(
      _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_xy_pd() ), avx::ones_xy_pd() )
    );
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) { s = _mm256_setr_pd( x, y, z, 0 ); }
  inline vec3::vec3( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ); }
  inline vec3::vec3( const __m128 &d ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( d ), avx::mask_xyz_pd() );
  }
  inline vec3::vec3( const __m256d &d ) { s = _mm256_and_pd( d, avx::mask_xyz_pd() ); }
  inline vec3::vec3( const vec_union &d ) : vec3( d.s ) {}

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    s = o.s;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), avx::mask_xyz_pd() ); // w: 0 o = -0
                                                                                      // or NaN
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), avx::mask_xyz_pd() );
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union vec3::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 7 ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 7 ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  namespace avx {
    // A vec3 from a register whose w lane is already 0: the result of an op that keeps a zero w
    // (0 + 0, 0 * 0, the cross product's 0 * 0 - 0 * 0, min and max of zeros, a sign flip of
    // x, y and z only). The register constructor masks w after every op, and MSVC can't see that
    // the mask changes nothing, so it lands on every chain of vec3 ops (dual quaternion skinning
    // 17 ns against clang's 11).
    inline vec3 vec3_no_mask( const __m256d &d ) {
      vec3 r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec3 operator-( const vec3 &v ) {
    return avx::vec3_no_mask( _mm256_xor_pd( v.s, avx::signs_xyz_pd() ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_add_pd( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its w lane is +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec3 operator+( const vec3 &v, const fp64 o ) {
    return avx::vec3_no_mask(
      _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ) )
    );
  }
  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    return avx::vec3_no_mask(
      _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ), v.s )
    );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    return avx::vec3_no_mask(
      _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ) )
    );
  }
  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    return avx::vec3_no_mask(
      _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ), v.s )
    );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  // ( p0 + p1 ) + p2 on the 128-bit halves (dot3_sd), the scalar version's order and fusion. Two
  // 256-bit hadds after a cross-lane permute (as in vec4's dot) took 0.73 ns, the scalar code 0.56.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return _mm_cvtsd_f64( avx::dot3_sd( a.s, b.s ) );
  }

  // a.yzx b.zxy - a.zxy b.yzx: lane x is ay bz - az by and so on, as in the scalar version (with
  // FMA fmsub( ay, bz, az by )); w is 0 0 - 0 0 = +0. Only the inputs are shuffled, in parallel,
  // so nothing follows the subtraction.
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d a1 = avx::yzx_pd( a.s ); // [ ay az ax 0 ]
    __m256d a2 = avx::zxy_pd( a.s ); // [ az ax ay 0 ]
    __m256d b1 = avx::yzx_pd( b.s ); // [ by bz bx 0 ]
    __m256d b2 = avx::zxy_pd( b.s ); // [ bz bx by 0 ]
#if defined( VECMATH_HAS_FMA )
    __m256d result = _mm256_fmsub_pd( a1, b2, _mm256_mul_pd( a2, b1 ) );
#else
    __m256d result = _mm256_sub_pd( _mm256_mul_pd( a1, b2 ), _mm256_mul_pd( a2, b1 ) );
#endif
    return avx::vec3_no_mask( result );
  }

  inline fp64 len( const vec3 &a ) {
    __m128d s = avx::dot3_sd( a.s, a.s );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec3 norm( const vec3 &a ) {
    __m128d s = avx::dot3_sd( a.s, a.s );
    return vec3( _mm256_div_pd( a.s, _mm256_set1_pd( _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) ) ) ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return avx::vec3_no_mask( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_min_pd( a.s, b.s ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_max_pd( a.s, b.s ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    return avx::vec3_no_mask(
      _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_xyz_pd() ), avx::ones_xyz_pd() )
    );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    return ( _mm256_movemask_pd( _mm256_cmp_pd( a.s, b.s, _CMP_LE_OQ ) ) & 7 ) == 7;
  }
  inline vec3f float_below( const vec3 &x ) {
    const __m128  r     = _mm256_cvtpd_ps( x.s );
    const __m256d above = _mm256_cmp_pd( _mm256_cvtps_pd( r ), x.s, _CMP_GT_OQ );
    const __m128  which = _mm_shuffle_ps(
      _mm_castpd_ps( _mm256_castpd256_pd128( above ) ),
      _mm_castpd_ps( _mm256_extractf128_pd( above, 1 ) ), _MM_SHUFFLE( 2, 0, 2, 0 )
    );
    const __m128 size = _mm_andnot_ps( _mm_set1_ps( -0.0f ), r );
    const __m128 step = _mm_add_ps(
      _mm_mul_ps( size, _mm_set1_ps( helpers::float_step_ratio ) ),
      _mm_set1_ps( helpers::float_step_least )
    );
    return vec3f( _mm_sub_ps( r, _mm_and_ps( which, step ) ) );
  }

} // namespace styx


namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) { s = _mm256_setr_pd( x, y, z, w ); }
  // v's lanes and w in a register with one blend; built from the elements ( vec4( v.x, v.y, v.z,
  // w ) ) it takes a shuffle per element.
  inline vec4::vec4( const vec3 &v, fp64 w ) { s = _mm256_blend_pd( v.s, _mm256_set1_pd( w ), 8 ); }
  inline vec4::vec4( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline vec4::vec4( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline vec4::vec4( const __m256d &d ) { s = d; }
  inline vec4::vec4( const vec_union &d ) : vec4( d.s ) {}

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    s = o.s;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline vec4 &vec4::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union vec4::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) { return vec4( _mm256_xor_pd( v.s, avx::signs_pd() ) ); }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_add_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_add_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_sub_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  // The sum of the products in the scalar version's order and fusion (dot4_sd), so the results
  // are bit for bit the scalar ones.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return _mm_cvtsd_f64( avx::dot4_sd( a.s, b.s ) );
  }
  inline fp64 len( const vec4 &a ) {
    __m128d s = avx::dot4_sd( a.s, a.s );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
#if defined( VECMATH_HAS_AVX2 )
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m256d ll = _mm256_broadcastsd_pd( _mm_sqrt_sd( s, s ) ); // [ l l l l ]
    return vec4( _mm256_div_pd( a.s, ll ) );
  }
#else
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m128d l  = _mm_movedup_pd( _mm_sqrt_sd( s, s ) );                     // [ l l ]
    __m256d ll = _mm256_insertf128_pd( _mm256_castpd128_pd256( l ), l, 1 ); // [ l l l l ]
    return vec4( _mm256_div_pd( a.s, ll ) );
  }
#endif
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return vec4( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) { return vec4( _mm256_min_pd( a.s, b.s ) ); }
  inline vec4 emax( const vec4 &a, const vec4 &b ) { return vec4( _mm256_max_pd( a.s, b.s ) ); }
  inline vec4 sgn( const vec4 &a ) {
    return vec4( _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_pd() ), avx::ones_pd() ) );
  }
} // namespace styx
#elif defined( VECMATH_HAS_SSE2 )

// mat2 (double) for the levels with SSE2 but without AVX: row k is the 128-bit half h[k], so each
// operation works on the two halves. There is no padding, so nothing needs a mask. Every operation
// gives the scalar formula's bits.


// Internal helpers of sse/mat2_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    inline mat2 mat2_rows( const __m128d &r0, const __m128d &r1 ) {
      mat2 r;
      r._m.h[0] = r0;
      r._m.h[1] = r1;
      return r;
    }

    // Row r of a * b: r0 b[0] + r1 b[1], as in the scalar version.
    inline __m128d mat2_row_mul( const __m128d &r, const mat2 &b ) {
      __m128d x = _mm_unpacklo_pd( r, r ); // [ r0 r0 ]
      __m128d y = _mm_unpackhi_pd( r, r ); // [ r1 r1 ]
      return _mm_add_pd( _mm_mul_pd( x, b._m.h[0] ), _mm_mul_pd( y, b._m.h[1] ) );
    }

  } // namespace sse
} // namespace styx

namespace styx {

  inline mat2::mat2( fp64 v ) {
    _m.h[0] = _mm_set1_pd( v );
    _m.h[1] = _m.h[0];
  }

  inline mat2::mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 ) {
    _m.h[0] = _mm_setr_pd( m00, m01 );
    _m.h[1] = _mm_setr_pd( m10, m11 );
  }

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _m.h[0] = _mm_cvtps_pd( r0 );
    _m.h[1] = _mm_cvtps_pd( r1 );
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _m.h[0] = o._m.h[0];
    _m.h[1] = o._m.h[1];
    return *this;
  }

  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _m.h[0] = _mm_add_pd( _m.h[0], o._m.h[0] );
    _m.h[1] = _mm_add_pd( _m.h[1], o._m.h[1] );
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _m.h[0] = _mm_sub_pd( _m.h[0], o._m.h[0] );
    _m.h[1] = _mm_sub_pd( _m.h[1], o._m.h[1] );
    return *this;
  }

  // Both rows are computed before either is stored, so a *= a works.
  inline mat2 &mat2::operator*=( const mat2 &o ) {
    __m128d r0 = sse::mat2_row_mul( _m.h[0], o );
    __m128d r1 = sse::mat2_row_mul( _m.h[1], o );
    _m.h[0]    = r0;
    _m.h[1]    = r1;
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    _m.h[0]    = _mm_mul_pd( _m.h[0], oo );
    _m.h[1]    = _mm_mul_pd( _m.h[1], oo );
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    _m.h[0]    = _mm_div_pd( _m.h[0], oo );
    _m.h[1]    = _mm_div_pd( _m.h[1], oo );
    return *this;
  }

  inline vec2 mat2::operator()( uint32 n ) const {
    vec2 r;
    r.h[0] = _m.h[n];
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat2 &a, const mat2 &b ) {
    __m128d t =
      _mm_or_pd( _mm_cmpneq_pd( a._m.h[0], b._m.h[0] ), _mm_cmpneq_pd( a._m.h[1], b._m.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    __m128d t =
      _mm_or_pd( _mm_cmpneq_pd( a._m.h[0], b._m.h[0] ), _mm_cmpneq_pd( a._m.h[1], b._m.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2 operator-( const mat2 &m ) {
    __m128d sign = helpers::signs_pd();
    return sse::mat2_rows( _mm_xor_pd( m._m.h[0], sign ), _mm_xor_pd( m._m.h[1], sign ) );
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    return sse::mat2_rows( _mm_add_pd( a._m.h[0], b._m.h[0] ), _mm_add_pd( a._m.h[1], b._m.h[1] ) );
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    return sse::mat2_rows( _mm_sub_pd( a._m.h[0], b._m.h[0] ), _mm_sub_pd( a._m.h[1], b._m.h[1] ) );
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    return sse::mat2_rows( sse::mat2_row_mul( a._m.h[0], b ), sse::mat2_row_mul( a._m.h[1], b ) );
  }

  // v * m = v.x * m[0] + v.y * m[1], added as in the scalar version; z and w are +0.
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.h[0] = sse::mat2_row_mul( v.h[0], m );
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d p0 = _mm_mul_pd( m._m.h[0], v.h[0] ); // [ p00 p01 ]
    __m128d p1 = _mm_mul_pd( m._m.h[1], v.h[0] ); // [ p10 p11 ]
    vec2    r;
    r.h[0] = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    return sse::mat2_rows( _mm_mul_pd( m._m.h[0], vv ), _mm_mul_pd( m._m.h[1], vv ) );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::mat2_rows( _mm_div_pd( m._m.h[0], ss ), _mm_div_pd( m._m.h[1], ss ) );
  }

  inline mat2 transpose( const mat2 &m ) {
    return sse::mat2_rows(
      _mm_unpacklo_pd( m._m.h[0], m._m.h[1] ), _mm_unpackhi_pd( m._m.h[0], m._m.h[1] )
    );
  }

  // The scalar formula, as on every level: two products and a subtraction gain nothing in SSE.
  inline fp64 determinant( const mat2 &m ) {
    return helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
  }

  // [ m11 -m01 ] and [ -m10 m00 ] divided by det = m00 m11 - m01 m10, as in the scalar version.
  inline mat2 inverse( const mat2 &m ) {
    __m128d r0  = m._m.h[0];                                   // [ m00 m01 ]
    __m128d r1  = m._m.h[1];                                   // [ m10 m11 ]
    __m128d p   = _mm_mul_sd( r0, _mm_unpackhi_pd( r1, r1 ) ); // m00 m11
    __m128d q   = _mm_mul_sd( _mm_unpackhi_pd( r0, r0 ), r1 ); // m01 m10
    __m128d d   = _mm_sub_sd( p, q );                          // det
    __m128d det = _mm_unpacklo_pd( d, d );                     // [ det det ]
    __m128d a0  = _mm_shuffle_pd( r1, r0, 0x3 );               // [ m11 m01 ]
    __m128d a1  = _mm_shuffle_pd( r1, r0, 0x0 );               // [ m10 m00 ]
    a0          = _mm_xor_pd( a0, helpers::signs_hi_pd() );    // [ m11 -m01 ]
    a1          = _mm_xor_pd( a1, helpers::signs_lo_pd() );    // [ -m10 m00 ]
    return sse::mat2_rows( _mm_div_pd( a0, det ), _mm_div_pd( a1, det ) );
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return sse::mat2_rows( _mm_mul_pd( a._m.h[0], b._m.h[0] ), _mm_mul_pd( a._m.h[1], b._m.h[1] ) );
  }

} // namespace styx

// mat3 (double) for the levels with SSE2 but without AVX: a row is h[0] = [ mk0 mk1 ] and
// h[1] = [ mk2 0 ]. The high halves use the _sd forms (which keep the +0 in lane 1) wherever a
// lane-1 result could be anything else (-0, NaN). Every operation gives the scalar formula's bits.


// Internal helpers of sse/mat3_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Row r of a * b: ( r0 b[0] + r1 b[1] ) + r2 b[2], as in the scalar version. lo and hi are the
    // halves of r; the high half uses the _sd forms, which keep its +0.
    inline vec_union mat3_row_mul( const __m128d &lo, const __m128d &hi, const mat3 &b ) {
      __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
      __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
      __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
      vec_union r;
      r.h[0] = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[0] ), _mm_mul_pd( y, b._r[1].h[0] ) );
      r.h[0] = _mm_add_pd( r.h[0], _mm_mul_pd( z, b._r[2].h[0] ) );
      r.h[1] = _mm_add_sd( _mm_mul_sd( b._r[0].h[1], x ), _mm_mul_sd( b._r[1].h[1], y ) );
      r.h[1] = _mm_add_sd( r.h[1], _mm_mul_sd( b._r[2].h[1], z ) ); // [ .. 0 ]
      return r;
    }

    // m with every element multiplied (OP _mm_mul) or divided (_mm_div) by s; w stays +0.
    inline mat3 mat3_mul_s( const mat3 &m, fp64 s ) {
      __m128d ss = _mm_set1_pd( s );
      mat3    r;
      VECMATH_UNROLL
      for( uint32 i = 0; i < 3; ++i ) {
        r._r[i].h[0] = _mm_mul_pd( m._r[i].h[0], ss );
        r._r[i].h[1] = _mm_mul_sd( m._r[i].h[1], ss );
      }
      return r;
    }

    inline mat3 mat3_div_s( const mat3 &m, fp64 s ) {
      __m128d ss = _mm_set1_pd( s );
      mat3    r;
      VECMATH_UNROLL
      for( uint32 i = 0; i < 3; ++i ) {
        r._r[i].h[0] = _mm_div_pd( m._r[i].h[0], ss );
        r._r[i].h[1] = _mm_div_sd( m._r[i].h[1], ss );
      }
      return r;
    }

  } // namespace sse
} // namespace styx

namespace styx {

  inline mat3::mat3( fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    __m128d s0 = _mm_set_sd( s ); // [ s 0 ]
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = s0;
    }
  }

  // clang-format off
    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].h[0] = _mm_setr_pd( m00, m01 ); _r[0].h[1] = _mm_set_sd( m02 );
      _r[1].h[0] = _mm_setr_pd( m10, m11 ); _r[1].h[1] = _mm_set_sd( m12 );
      _r[2].h[0] = _mm_setr_pd( m20, m21 ); _r[2].h[1] = _mm_set_sd( m22 );
    }
  // clang-format on

  inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
    _r[0] = r0; // a vec3's w is +0
    _r[1] = r1;
    _r[2] = r2;
  }

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].h[0] = _mm_cvtps_pd( r0 );
    _r[0].h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( r0, r0 ) ) );
    _r[1].h[0] = _mm_cvtps_pd( r1 );
    _r[1].h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( r1, r1 ) ) );
    _r[2].h[0] = _mm_cvtps_pd( r2 );
    _r[2].h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( r2, r2 ) ) );
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = helpers::zero_hi_pd( r0.h[1] );
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = helpers::zero_hi_pd( r1.h[1] );
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = helpers::zero_hi_pd( r2.h[1] );
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    VECMATH_CHECK_ALIGN( mat3 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = _mm_add_pd( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = _mm_add_pd( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }

  inline mat3 &mat3::operator-=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = _mm_sub_pd( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = _mm_sub_pd( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    vec_union r0 = sse::mat3_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = sse::mat3_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = sse::mat3_row_mul( _r[2].h[0], _r[2].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    return *this;
  }

  inline mat3 &mat3::operator*=( fp64 o ) {
    *this = sse::mat3_mul_s( *this, o );
    return *this;
  }

  inline mat3 &mat3::operator/=( fp64 o ) {
    *this = sse::mat3_div_s( *this, o );
    return *this;
  }

  inline vec3 mat3::operator()( uint32 n ) const { return *( (const vec3 *)&_r[n] ); }

  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  // clang-format off
  inline mat3 mat3::identity() {
    return mat3(
      1, 0, 0,
      0, 1, 0,
      0, 0, 1
    );
  }
  // clang-format on

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat3 &a, const mat3 &b ) {
    __m128d t = _mm_setzero_pd();
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[0], b._r[i].h[0] ) );
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) { return !( a == b ); }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    __m128d sign    = helpers::signs_pd();
    __m128d sign_z0 = _mm_set_sd( -0.0 ); // [ -0 +0 ]: w stays +0
    mat3    r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_xor_pd( m._r[i].h[0], sign );
      r._r[i].h[1] = _mm_xor_pd( m._r[i].h[1], sign_z0 );
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r = a;
    r += b;
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r = a;
    r -= b;
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0] = sse::mat3_row_mul( a._r[0].h[0], a._r[0].h[1], b );
    r._r[1] = sse::mat3_row_mul( a._r[1].h[0], a._r[1].h[1], b );
    r._r[2] = sse::mat3_row_mul( a._r[2].h[0], a._r[2].h[1], b );
    return r;
  }

  // v * m = ( v.x * m[0] + v.y * m[1] ) + v.z * m[2], added as in the scalar version. Unlike
  // a * b, the high half takes the same broadcasts at full width (its lane 1 could be -0 or NaN)
  // and then gets its +0 back: with the _sd forms clang reloaded the elements of v at v2 (1.07
  // against 0.90 ns), while for a * b the _sd forms are faster (MSVC 2.52 against 2.79 ns).
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    __m128d x = _mm_unpacklo_pd( v.h[0], v.h[0] ); // [ v0 v0 ]
    __m128d y = _mm_unpackhi_pd( v.h[0], v.h[0] ); // [ v1 v1 ]
    __m128d z = _mm_unpacklo_pd( v.h[1], v.h[1] ); // [ v2 v2 ]
    vec3    r;
    r.h[0] = _mm_add_pd( _mm_mul_pd( x, m._r[0].h[0] ), _mm_mul_pd( y, m._r[1].h[0] ) );
    r.h[0] = _mm_add_pd( r.h[0], _mm_mul_pd( z, m._r[2].h[0] ) );
    r.h[1] = _mm_add_pd( _mm_mul_pd( x, m._r[0].h[1] ), _mm_mul_pd( y, m._r[1].h[1] ) );
    r.h[1] = helpers::zero_hi_pd( _mm_add_pd( r.h[1], _mm_mul_pd( z, m._r[2].h[1] ) ) );
    return r;
  }

  // Element i of m * v is ( m[i].x v.x + m[i].y v.y ) + m[i].z v.z: multiply every row by v, then
  // add the products of rows 0 and 1 transposed ( [ p0x p1x ] + [ p0y p1y ] + [ p0z p1z ] ), and
  // those of row 2 on the high half, as in the scalar version; w is +0.
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m128d zero = _mm_setzero_pd();
    __m128d p0   = _mm_mul_pd( m._r[0].h[0], v.h[0] ); // [ p0x p0y ]
    __m128d p1   = _mm_mul_pd( m._r[1].h[0], v.h[0] ); // [ p1x p1y ]
    __m128d p2   = _mm_mul_pd( m._r[2].h[0], v.h[0] ); // [ p2x p2y ]
    __m128d q0   = _mm_mul_pd( m._r[0].h[1], v.h[1] ); // [ p0z 0 ]
    __m128d q1   = _mm_mul_pd( m._r[1].h[1], v.h[1] ); // [ p1z 0 ]
    __m128d q2   = _mm_mul_pd( m._r[2].h[1], v.h[1] ); // [ p2z 0 ]
    vec3    r;
    r.h[0] = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    r.h[0] = _mm_add_pd( r.h[0], _mm_unpacklo_pd( q0, q1 ) );
    r.h[1] = _mm_add_pd( _mm_unpacklo_pd( p2, zero ), _mm_unpackhi_pd( p2, zero ) );
    r.h[1] = _mm_add_pd( r.h[1], q2 ); // [ .. +0 ]
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) { return sse::mat3_mul_s( m, v ); }

  inline mat3 operator*( const fp64 v, const mat3 &m ) { return sse::mat3_mul_s( m, v ); }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) { return sse::mat3_div_s( m, s ); }

  inline mat3 transpose( const mat3 &m ) {
    __m128d zero = _mm_setzero_pd();
    mat3    r;
    r._r[0].h[0] = _mm_unpacklo_pd( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    r._r[0].h[1] = helpers::zero_hi_pd( m._r[2].h[0] );           // [ m20 0 ]
    r._r[1].h[0] = _mm_unpackhi_pd( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    r._r[1].h[1] = _mm_unpackhi_pd( m._r[2].h[0], zero );         // [ m21 0 ]
    r._r[2].h[0] = _mm_unpacklo_pd( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    r._r[2].h[1] = m._r[2].h[1];                                  // [ m22 0 ]
    return r;
  }

  // The scalar formula, as on every level: a chain of products and sums gains nothing in SSE.
  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      fp64 s = helpers::fmadd( a*e, i, b*f*g );
      s = helpers::fmadd( c*d, h, s );
      s = helpers::fnmadd( c*e, g, s );
      s = helpers::fnmadd( b*d, i, s );
      return helpers::fnmadd( a*f, h, s );
    // clang-format on
  }

  // Column j of the inverse times det is the cross of the two other rows: d0 = cross( r1, r2 ),
  // d1 = cross( r2, r0 ), d2 = cross( r0, r1 ), with cross( a, b ) = [ ay bz - az by,
  // az bx - ax bz, ax by - ay bx ]. det = ( m00 d0x + m10 d1x ) + m20 d2x. The rows of the
  // inverse are the transposed crosses divided by det: the scalar version's products, sums and
  // divisions in its order.
  inline mat3 inverse( const mat3 &m ) {
    __m128d zero = _mm_setzero_pd();
    __m128d yz0  = _mm_shuffle_pd( m._r[0].h[0], m._r[0].h[1], 0x1 ); // [ m01 m02 ]
    __m128d zx0  = _mm_shuffle_pd( m._r[0].h[1], m._r[0].h[0], 0x0 ); // [ m02 m00 ]
    __m128d yz1  = _mm_shuffle_pd( m._r[1].h[0], m._r[1].h[1], 0x1 ); // [ m11 m12 ]
    __m128d zx1  = _mm_shuffle_pd( m._r[1].h[1], m._r[1].h[0], 0x0 ); // [ m12 m10 ]
    __m128d yz2  = _mm_shuffle_pd( m._r[2].h[0], m._r[2].h[1], 0x1 ); // [ m21 m22 ]
    __m128d zx2  = _mm_shuffle_pd( m._r[2].h[1], m._r[2].h[0], 0x0 ); // [ m22 m20 ]

    // [ x y ] of each cross, and z with the _sd forms ( ax by - ay bx )
    __m128d d0 = _mm_sub_pd( _mm_mul_pd( yz1, zx2 ), _mm_mul_pd( zx1, yz2 ) );
    __m128d d1 = _mm_sub_pd( _mm_mul_pd( yz2, zx0 ), _mm_mul_pd( zx2, yz0 ) );
    __m128d d2 = _mm_sub_pd( _mm_mul_pd( yz0, zx1 ), _mm_mul_pd( zx0, yz1 ) );
    __m128d e0 = _mm_sub_sd( _mm_mul_sd( m._r[1].h[0], yz2 ), _mm_mul_sd( yz1, m._r[2].h[0] ) );
    __m128d e1 = _mm_sub_sd( _mm_mul_sd( m._r[2].h[0], yz0 ), _mm_mul_sd( yz2, m._r[0].h[0] ) );
    __m128d e2 = _mm_sub_sd( _mm_mul_sd( m._r[0].h[0], yz1 ), _mm_mul_sd( yz0, m._r[1].h[0] ) );

    // the transpose: a0 = [ d0x d1x | d2x 0 ], a1 = [ d0y d1y | d2y 0 ], a2 = [ e0 e1 | e2 0 ]
    __m128d a0l = _mm_unpacklo_pd( d0, d1 );
    __m128d a0h = helpers::zero_hi_pd( d2 );
    __m128d a1l = _mm_unpackhi_pd( d0, d1 );
    __m128d a1h = _mm_unpackhi_pd( d2, zero );
    __m128d a2l = _mm_unpacklo_pd( e0, e1 );
    __m128d a2h = helpers::zero_hi_pd( e2 );

    __m128d q   = _mm_add_sd( _mm_mul_sd( m._r[0].h[0], a0l ), _mm_mul_sd( m._r[1].h[0], d1 ) );
    q           = _mm_add_sd( q, _mm_mul_sd( m._r[2].h[0], d2 ) );
    __m128d det = _mm_unpacklo_pd( q, q ); // [ det det ]
    mat3    r;
    r._r[0].h[0] = _mm_div_pd( a0l, det );
    r._r[0].h[1] = _mm_div_sd( a0h, det );
    r._r[1].h[0] = _mm_div_pd( a1l, det );
    r._r[1].h[1] = _mm_div_sd( a1h, det );
    r._r[2].h[0] = _mm_div_pd( a2l, det );
    r._r[2].h[1] = _mm_div_sd( a2h, det );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_mul_pd( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = _mm_mul_pd( a._r[i].h[1], b._r[i].h[1] ); // +0 * +0 = +0
    }
    return r;
  }

} // namespace styx

// mat4 (double) for the levels with SSE2 but without AVX: each row on its two 128-bit halves,
// h[0] = [ mk0 mk1 ] and h[1] = [ mk2 mk3 ]. Every operation gives the scalar formula's bits.


// Internal helpers of sse/mat4_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Row r of a * b (or the vector r times b): ( ( r0 b[0] + r1 b[1] ) + r2 b[2] ) + r3 b[3], as
    // in the scalar version. lo and hi are the halves of r.
    inline vec_union mat4_row_mul( const __m128d &lo, const __m128d &hi, const mat4 &b ) {
      __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
      __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
      __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
      __m128d   w = _mm_unpackhi_pd( hi, hi ); // [ r3 r3 ]
      vec_union r;
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        __m128d s = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[k] ), _mm_mul_pd( y, b._r[1].h[k] ) );
        s         = _mm_add_pd( s, _mm_mul_pd( z, b._r[2].h[k] ) );
        r.h[k]    = _mm_add_pd( s, _mm_mul_pd( w, b._r[3].h[k] ) );
      }
      return r;
    }

#if defined( VECMATH_FAST_SIMD_ON )
    // The cofactor terms, two per register. With the rows [ a e | i m ], [ b f | j n ],
    // [ c g | k o ], [ d h | l p ] (h[0] | h[1]):
    //   [ t0 t1 ] = [ k o ][ d h ] - [ c g ][ l p ]
    //   [ t2 t3 ] = [ b f ][ k o ] - [ j n ][ c g ]
    //   [ t4 t5 ] = [ j n ][ d h ] - [ b f ][ l p ]
    //   [ dx dy ] = ( [ j n ][ t1 t0 ] - [ l p ][ t3 t2 ] ) - [ k o ][ t5 t4 ]
    //   [ dz dw ] = ( [ d h ][ t3 t2 ] + [ c g ][ t5 t4 ] ) - [ b f ][ t1 t0 ]
    //   det       = ( ( a dx + e dy ) + i dz ) + m dw
    struct mat4_cofactors {
      __m128d t01_sw, t23_sw, t45_sw; // [ t1 t0 ], [ t3 t2 ], [ t5 t4 ]
      __m128d dxy, dzw;               // [ dx dy ], [ dz dw ]
    };
    inline mat4_cofactors mat4_first_cofactors( const mat4 &m ) {
      const __m128d &bf = m._r[1].h[0], &jn = m._r[1].h[1];
      const __m128d &cg = m._r[2].h[0], &ko = m._r[2].h[1];
      const __m128d &dh = m._r[3].h[0], &lp = m._r[3].h[1];
      __m128d        t01 = _mm_sub_pd( _mm_mul_pd( ko, dh ), _mm_mul_pd( cg, lp ) );
      __m128d        t23 = _mm_sub_pd( _mm_mul_pd( bf, ko ), _mm_mul_pd( jn, cg ) );
      __m128d        t45 = _mm_sub_pd( _mm_mul_pd( jn, dh ), _mm_mul_pd( bf, lp ) );
      mat4_cofactors c;
      c.t01_sw = helpers::swap_pd( t01 );
      c.t23_sw = helpers::swap_pd( t23 );
      c.t45_sw = helpers::swap_pd( t45 );
      c.dxy    = _mm_sub_pd( _mm_mul_pd( jn, c.t01_sw ), _mm_mul_pd( lp, c.t23_sw ) );
      c.dxy    = _mm_sub_pd( c.dxy, _mm_mul_pd( ko, c.t45_sw ) );
      c.dzw    = _mm_add_pd( _mm_mul_pd( dh, c.t23_sw ), _mm_mul_pd( cg, c.t45_sw ) );
      c.dzw    = _mm_sub_pd( c.dzw, _mm_mul_pd( bf, c.t01_sw ) );
      return c;
    }
#endif

  } // namespace sse
} // namespace styx

namespace styx {

  inline mat4::mat4( fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = ss;
    }
  }

  // clang-format off
  inline mat4::mat4(
    fp64 m00, fp64 m01, fp64 m02, fp64 m03,
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23,
    fp64 m30, fp64 m31, fp64 m32, fp64 m33
  ) {
    _r[0].h[0] = _mm_setr_pd( m00, m01 ); _r[0].h[1] = _mm_setr_pd( m02, m03 );
    _r[1].h[0] = _mm_setr_pd( m10, m11 ); _r[1].h[1] = _mm_setr_pd( m12, m13 );
    _r[2].h[0] = _mm_setr_pd( m20, m21 ); _r[2].h[1] = _mm_setr_pd( m22, m23 );
    _r[3].h[0] = _mm_setr_pd( m30, m31 ); _r[3].h[1] = _mm_setr_pd( m32, m33 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].h[0] = _mm_cvtps_pd( r0 );
    _r[0].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r0, r0 ) );
    _r[1].h[0] = _mm_cvtps_pd( r1 );
    _r[1].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r1, r1 ) );
    _r[2].h[0] = _mm_cvtps_pd( r2 );
    _r[2].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r2, r2 ) );
    _r[3].h[0] = _mm_cvtps_pd( r3 );
    _r[3].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r3, r3 ) );
  }

  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }

  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // The element-wise operations keep the scalar formulas: clang's scalar build ran the same
  // instructions faster (a + b 1.46 against 1.75 ns, a * s 0.93 against 1.12; the avx code shows
  // the same at v3 and v4), and MSVC gained 1.01-1.06x.
  // clang-format off
    inline mat4 & mat4::operator += (const mat4 &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4 & mat4::operator -= (const mat4 &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4 & mat4::operator/=(fp64 o) {
      fp64 s = 1/o;
      _r[0].x *= s; _r[0].y *= s; _r[0].z *= s; _r[0].w *= s;
      _r[1].x *= s; _r[1].y *= s; _r[1].z *= s; _r[1].w *= s;
      _r[2].x *= s; _r[2].y *= s; _r[2].z *= s; _r[2].w *= s;
      _r[3].x *= s; _r[3].y *= s; _r[3].z *= s; _r[3].w *= s;
      return *this;
    }
  // clang-format on

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }

  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  // clang-format off
  inline mat4 mat4::identity() {
    return mat4(
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1
    );
  }
  // clang-format on

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m128d t = _mm_setzero_pd();
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[0], b._r[i].h[0] ) );
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) { return !( a == b ); }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        r._r[i].h[k] = _mm_xor_pd( m._r[i].h[k], _mm_set1_pd( -0.0 ) );
      }
    }
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        r._r[i].h[k] = _mm_add_pd( a._r[i].h[k], b._r[i].h[k] );
      }
    }
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        r._r[i].h[k] = _mm_sub_pd( a._r[i].h[k], b._r[i].h[k] );
      }
    }
    return r;
  }

  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i] = sse::mat4_row_mul( a._r[i].h[0], a._r[i].h[1], b );
    }
    return r;
  }

  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec4 r;
    r.vec_union::operator=( sse::mat4_row_mul( v.h[0], v.h[1], m ) );
    return r;
  }

  // Element i of m * v is ( ( pix + piy ) + piz ) + piw: multiply every row by v and add the
  // products transposed, rows 0 and 1 on the low half, rows 2 and 3 on the high half, as in the
  // scalar version.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4 r;
    VECMATH_UNROLL
    for( uint32 k = 0; k < 2; ++k ) {
      const vec_union &ra = m._r[2 * k], &rb = m._r[2 * k + 1];
      __m128d          pa_lo = _mm_mul_pd( ra.h[0], v.h[0] ); // [ pax pay ]
      __m128d          pa_hi = _mm_mul_pd( ra.h[1], v.h[1] ); // [ paz paw ]
      __m128d          pb_lo = _mm_mul_pd( rb.h[0], v.h[0] ); // [ pbx pby ]
      __m128d          pb_hi = _mm_mul_pd( rb.h[1], v.h[1] ); // [ pbz pbw ]
      __m128d s = _mm_add_pd( _mm_unpacklo_pd( pa_lo, pb_lo ), _mm_unpackhi_pd( pa_lo, pb_lo ) );
      s         = _mm_add_pd( s, _mm_unpacklo_pd( pa_hi, pb_hi ) );
      r.h[k]    = _mm_add_pd( s, _mm_unpackhi_pd( pa_hi, pb_hi ) );
    }
    return r;
  }

  // Two lanes at a time on the rows' halves. Not through the 16-value constructor (setr pairs:
  // MSVC 1.82 ns against 1.15 scalar), and not element by element: MSVC wrote that result with
  // 8-byte stores that the next op read back 16 bytes at a time, a store-forwarding stall in
  // every kernel (skinning, 4 bones 24 ns against 7). The same holds for +, -, -a and per_elem_mul.
  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        r._r[i].h[k] = _mm_mul_pd( m._r[i].h[k], _mm_set1_pd( v ) );
      }
    }
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) { return m * v; }

  // Multiplies by 1 / s, as the scalar version does.
  inline mat4 operator/( const mat4 &m, const fp64 &s ) { return m * ( 1 / s ); }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 k = 0; k < 2; ++k ) {
      r._r[2 * k].h[0]     = _mm_unpacklo_pd( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k].h[1]     = _mm_unpacklo_pd( m._r[2].h[k], m._r[3].h[k] );
      r._r[2 * k + 1].h[0] = _mm_unpackhi_pd( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k + 1].h[1] = _mm_unpackhi_pd( m._r[2].h[k], m._r[3].h[k] );
    }
    return r;
  }

#if defined( VECMATH_FAST_SIMD_ON )
  // VECMATH_FAST_SIMD: the cofactor formulas (expansion along row 0 with shared 2x2 subfactors)
  // paired in registers, faster at v1 and v2 than the block method the other levels use (inverse
  // 5.7-6.0 against 6.5-6.7 ns, determinant 1.70 against 1.78-1.93), but with other bits in the
  // last places. Same accuracy (explorations/mat4_avx_paired).

  inline fp64 determinant( const mat4 &m ) {
    sse::mat4_cofactors c = sse::mat4_first_cofactors( m );
    return _mm_cvtsd_f64(
      sse::sum4_sd( _mm_mul_pd( m._r[0].h[0], c.dxy ), _mm_mul_pd( m._r[0].h[1], c.dzw ) )
    );
  }

  // The cofactors, two per register (names as in determinant; c0 = d):
  //   [ c1x c1y ] = [ i m ][ t1 t0 ], [ c1z c1w ] = [ a e ][ t1 t0 ], c2 with [ t5 t4 ],
  //   c3 with [ t3 t2 ]; then with
  //   [ u0 u1 ] = [ i m ][ b f ] - [ a e ][ j n ]
  //   [ u2 u3 ] = [ i m ][ d h ] - [ a e ][ l p ]
  //   [ u4 u5 ] = [ i m ][ c g ] - [ a e ][ k o ]
  //   c2xy = ( [ l p ][ u1 u0 ] - [ j n ][ u3 u2 ] ) + c2xy,
  //   c2zw = ( [ b f ][ u3 u2 ] - [ d h ][ u1 u0 ] ) - c2zw, and so on for c3 and c1.
  // Row k of the inverse is [ c0k c1k c2k c3k ] times 1 / det.
  inline mat4 inverse( const mat4 &m ) {
    const __m128d      &ae = m._r[0].h[0], &im = m._r[0].h[1];
    const __m128d      &bf = m._r[1].h[0], &jn = m._r[1].h[1];
    const __m128d      &cg = m._r[2].h[0], &ko = m._r[2].h[1];
    const __m128d      &dh = m._r[3].h[0], &lp = m._r[3].h[1];
    sse::mat4_cofactors c = sse::mat4_first_cofactors( m );
    __m128d             d = sse::sum4_sd( _mm_mul_pd( ae, c.dxy ), _mm_mul_pd( im, c.dzw ) );
    d                     = _mm_div_sd( _mm_set_sd( 1.0 ), d );
    __m128d di            = _mm_unpacklo_pd( d, d ); // [ 1/det 1/det ]

    __m128d u01_sw = helpers::swap_pd( _mm_sub_pd( _mm_mul_pd( im, bf ), _mm_mul_pd( ae, jn ) ) );
    __m128d u23_sw = helpers::swap_pd( _mm_sub_pd( _mm_mul_pd( im, dh ), _mm_mul_pd( ae, lp ) ) );
    __m128d u45_sw = helpers::swap_pd( _mm_sub_pd( _mm_mul_pd( im, cg ), _mm_mul_pd( ae, ko ) ) );

    __m128d c2xy = _mm_sub_pd( _mm_mul_pd( lp, u01_sw ), _mm_mul_pd( jn, u23_sw ) );
    c2xy         = _mm_add_pd( c2xy, _mm_mul_pd( im, c.t45_sw ) );
    __m128d c2zw = _mm_sub_pd( _mm_mul_pd( bf, u23_sw ), _mm_mul_pd( dh, u01_sw ) );
    c2zw         = _mm_sub_pd( c2zw, _mm_mul_pd( ae, c.t45_sw ) );
    __m128d c3xy = _mm_sub_pd( _mm_mul_pd( jn, u45_sw ), _mm_mul_pd( ko, u01_sw ) );
    c3xy         = _mm_add_pd( c3xy, _mm_mul_pd( im, c.t23_sw ) );
    __m128d c3zw = _mm_sub_pd( _mm_mul_pd( cg, u01_sw ), _mm_mul_pd( bf, u45_sw ) );
    c3zw         = _mm_sub_pd( c3zw, _mm_mul_pd( ae, c.t23_sw ) );
    __m128d c1xy = _mm_sub_pd( _mm_mul_pd( ko, u23_sw ), _mm_mul_pd( lp, u45_sw ) );
    c1xy         = _mm_sub_pd( c1xy, _mm_mul_pd( im, c.t01_sw ) );
    __m128d c1zw = _mm_sub_pd( _mm_mul_pd( dh, u45_sw ), _mm_mul_pd( cg, u23_sw ) );
    c1zw         = _mm_add_pd( c1zw, _mm_mul_pd( ae, c.t01_sw ) );

    mat4 r;
    r._r[0].h[0] = _mm_mul_pd( _mm_unpacklo_pd( c.dxy, c1xy ), di ); // [ c0x c1x ]
    r._r[0].h[1] = _mm_mul_pd( _mm_unpacklo_pd( c2xy, c3xy ), di );  // [ c2x c3x ]
    r._r[1].h[0] = _mm_mul_pd( _mm_unpackhi_pd( c.dxy, c1xy ), di ); // [ c0y c1y ]
    r._r[1].h[1] = _mm_mul_pd( _mm_unpackhi_pd( c2xy, c3xy ), di );  // [ c2y c3y ]
    r._r[2].h[0] = _mm_mul_pd( _mm_unpacklo_pd( c.dzw, c1zw ), di ); // [ c0z c1z ]
    r._r[2].h[1] = _mm_mul_pd( _mm_unpacklo_pd( c2zw, c3zw ), di );  // [ c2z c3z ]
    r._r[3].h[0] = _mm_mul_pd( _mm_unpackhi_pd( c.dzw, c1zw ), di ); // [ c0w c1w ]
    r._r[3].h[1] = _mm_mul_pd( _mm_unpackhi_pd( c2zw, c3zw ), di );  // [ c2w c3w ]
    return r;
  }
#else
  // Laplace expansion along rows 0 and 1, as the scalar version: with aij the 2x2 minor of rows
  // 0, 1 in columns i, j and bij the same for rows 2, 3,
  //   |M| = ( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 ).
  // a = [ a01 a12 | a23 a30 ] comes from each row and the row rotated by one (a03 = -a30 and
  // b03 = -b30, as the scalar version writes them); c = [ a02 a13 | b02 b13 ] from the halves.
  inline fp64 determinant( const mat4 &m ) {
    const __m128d &r0l = m._r[0].h[0], &r0h = m._r[0].h[1];
    const __m128d &r1l = m._r[1].h[0], &r1h = m._r[1].h[1];
    const __m128d &r2l = m._r[2].h[0], &r2h = m._r[2].h[1];
    const __m128d &r3l = m._r[3].h[0], &r3h = m._r[3].h[1];
    // [ x1 x2 | x3 x0 ] of a row [ x0 x1 | x2 x3 ]
    __m128d r0rl = _mm_shuffle_pd( r0l, r0h, 0x1 ), r0rh = _mm_shuffle_pd( r0h, r0l, 0x1 );
    __m128d r1rl = _mm_shuffle_pd( r1l, r1h, 0x1 ), r1rh = _mm_shuffle_pd( r1h, r1l, 0x1 );
    __m128d r2rl = _mm_shuffle_pd( r2l, r2h, 0x1 ), r2rh = _mm_shuffle_pd( r2h, r2l, 0x1 );
    __m128d r3rl = _mm_shuffle_pd( r3l, r3h, 0x1 ), r3rh = _mm_shuffle_pd( r3h, r3l, 0x1 );
    __m128d al     = _mm_sub_pd( _mm_mul_pd( r0l, r1rl ), _mm_mul_pd( r0rl, r1l ) ); // [ a01 a12 ]
    __m128d ah     = _mm_sub_pd( _mm_mul_pd( r0h, r1rh ), _mm_mul_pd( r0rh, r1h ) ); // [ a23 a30 ]
    __m128d bl     = _mm_sub_pd( _mm_mul_pd( r2l, r3rl ), _mm_mul_pd( r2rl, r3l ) ); // [ b01 b12 ]
    __m128d bh     = _mm_sub_pd( _mm_mul_pd( r2h, r3rh ), _mm_mul_pd( r2rh, r3h ) ); // [ b23 b30 ]
    __m128d ca     = _mm_sub_pd( _mm_mul_pd( r0l, r1h ), _mm_mul_pd( r0h, r1l ) );   // [ a02 a13 ]
    __m128d cb     = _mm_sub_pd( _mm_mul_pd( r2l, r3h ), _mm_mul_pd( r2h, r3l ) );   // [ b02 b13 ]
    __m128d neg_hi = _mm_set_pd( -0.0, 0.0 );
    __m128d pl     = _mm_mul_pd( al, _mm_xor_pd( bh, neg_hi ) ); // [ a01 b23, a12 b03 ]
    __m128d ph     = _mm_mul_pd( ah, _mm_xor_pd( bl, neg_hi ) ); // [ a23 b01, a03 b12 ]
    __m128d q      = _mm_mul_pd( ca, helpers::swap_pd( cb ) );   // [ a02 b13, a13 b02 ]
    __m128d t      = _mm_add_pd( _mm_sub_pd( pl, q ), ph );      // [ s0 + s2, s1 + s3 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, _mm_unpackhi_pd( t, t ) ) );
  }

  // Inverse by the 2x2 block method, as the scalar version (see there): with M = [ A B ; C D ],
  //   M^-1 = 1/|M| [ X# Y# ; Z# W# ] / |M|,  X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,
  //                                           Z = |C|B - A(D#C)#,  W = |A|D - C(A#B).
  // Swapping A with D and B with C turns X into W, Y into Z and D#C into A#B, so each register
  // holds an element of two blocks, [ x_k w_k ] or [ z_k y_k ], computed by the same formula in
  // both lanes: no broadcasts. A block X = [ x0 x1 ; x2 x3 ].
  // [ dc_k ab_k ] and the blocks' determinants come straight from [ d_k a_k ] and [ c_k b_k ],
  // and the signed 1 / |M| from the division itself: the same bits as swapping them afterwards,
  // 0.94x its latency (explorations/mat4_inverse_path).
  inline mat4 inverse( const mat4 &m ) {
    const __m128d &At = m._r[0].h[0], &Ab = m._r[1].h[0];
    const __m128d &Bt = m._r[0].h[1], &Bb = m._r[1].h[1];
    const __m128d &Ct = m._r[2].h[0], &Cb = m._r[3].h[0];
    const __m128d &Dt = m._r[2].h[1], &Db = m._r[3].h[1];
    // [ a_k d_k ], [ b_k c_k ], [ d_k a_k ] and [ c_k b_k ]
    __m128d ad0 = _mm_unpacklo_pd( At, Dt ), ad1 = _mm_unpackhi_pd( At, Dt );
    __m128d ad2 = _mm_unpacklo_pd( Ab, Db ), ad3 = _mm_unpackhi_pd( Ab, Db );
    __m128d bc0 = _mm_unpacklo_pd( Bt, Ct ), bc1 = _mm_unpackhi_pd( Bt, Ct );
    __m128d bc2 = _mm_unpacklo_pd( Bb, Cb ), bc3 = _mm_unpackhi_pd( Bb, Cb );
    __m128d da0 = _mm_unpacklo_pd( Dt, At ), da1 = _mm_unpackhi_pd( Dt, At );
    __m128d da2 = _mm_unpacklo_pd( Db, Ab ), da3 = _mm_unpackhi_pd( Db, Ab );
    __m128d cb0 = _mm_unpacklo_pd( Ct, Bt ), cb1 = _mm_unpackhi_pd( Ct, Bt );
    __m128d cb2 = _mm_unpacklo_pd( Cb, Bb ), cb3 = _mm_unpackhi_pd( Cb, Bb );

    // [ |D| |A| ] and [ |C| |B| ]
    __m128d det_da = _mm_sub_pd( _mm_mul_pd( da0, da3 ), _mm_mul_pd( da1, da2 ) );
    __m128d det_cb = _mm_sub_pd( _mm_mul_pd( cb0, cb3 ), _mm_mul_pd( cb1, cb2 ) );

    // [ dc_k ab_k ] of D#C = [ d3c0-d1c2  d3c1-d1c3 ; d0c2-d2c0  d0c3-d2c1 ] and A#B likewise
    __m128d f0 = _mm_sub_pd( _mm_mul_pd( da3, cb0 ), _mm_mul_pd( da1, cb2 ) );
    __m128d f1 = _mm_sub_pd( _mm_mul_pd( da3, cb1 ), _mm_mul_pd( da1, cb3 ) );
    __m128d f2 = _mm_sub_pd( _mm_mul_pd( da0, cb2 ), _mm_mul_pd( da2, cb0 ) );
    __m128d f3 = _mm_sub_pd( _mm_mul_pd( da0, cb3 ), _mm_mul_pd( da2, cb1 ) );

    // [ x_k w_k ]: x0 = |D|a0 - ( b0 dc0 + b1 dc2 ), x1 = |D|a1 - ( b0 dc1 + b1 dc3 ),
    // x2 = |D|a2 - ( b2 dc0 + b3 dc2 ), x3 = |D|a3 - ( b2 dc1 + b3 dc3 )
    __m128d xw0 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad0 ), _mm_add_pd( _mm_mul_pd( bc0, f0 ), _mm_mul_pd( bc1, f2 ) )
    );
    __m128d xw1 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad1 ), _mm_add_pd( _mm_mul_pd( bc0, f1 ), _mm_mul_pd( bc1, f3 ) )
    );
    __m128d xw2 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad2 ), _mm_add_pd( _mm_mul_pd( bc2, f0 ), _mm_mul_pd( bc3, f2 ) )
    );
    __m128d xw3 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad3 ), _mm_add_pd( _mm_mul_pd( bc2, f1 ), _mm_mul_pd( bc3, f3 ) )
    );

    // [ z_k y_k ]: z0 = |C|b0 - ( a0 dc3 - a1 dc2 ), z1 = |C|b1 - ( a1 dc0 - a0 dc1 ),
    // z2 = |C|b2 - ( a2 dc3 - a3 dc2 ), z3 = |C|b3 - ( a3 dc0 - a2 dc1 ); this lane order needs
    // only the registers X and W use
    __m128d zy0 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc0 ), _mm_sub_pd( _mm_mul_pd( ad0, f3 ), _mm_mul_pd( ad1, f2 ) )
    );
    __m128d zy1 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc1 ), _mm_sub_pd( _mm_mul_pd( ad1, f0 ), _mm_mul_pd( ad0, f1 ) )
    );
    __m128d zy2 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc2 ), _mm_sub_pd( _mm_mul_pd( ad2, f3 ), _mm_mul_pd( ad3, f2 ) )
    );
    __m128d zy3 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc3 ), _mm_sub_pd( _mm_mul_pd( ad3, f0 ), _mm_mul_pd( ad2, f1 ) )
    );

    // |M| = ( a0 x3 - a1 x2 ) + ( b0 z3 - b1 z2 ), row 0 . the adjugate's column 0
    __m128d ux  = _mm_sub_pd( _mm_mul_pd( ad0, xw3 ), _mm_mul_pd( ad1, xw2 ) );
    __m128d uz  = _mm_sub_pd( _mm_mul_pd( bc0, zy3 ), _mm_mul_pd( bc1, zy2 ) );
    __m128d det = _mm_add_sd( ux, uz );
    det         = _mm_unpacklo_pd( det, det ); // [ |M| |M| ]

    // The adjugates' signs with 1 / |M| ( -1 / |M| is -( 1 / |M| ) exactly).
    __m128d rt = _mm_div_pd( _mm_setr_pd( 1.0, -1.0 ), det ); // [ 1 -1 ] / |M|
    __m128d rb = helpers::swap_pd( rt );                      // [ -1 1 ] / |M|
    mat4    o;
    o._r[0].h[0] = _mm_mul_pd( _mm_unpacklo_pd( xw3, xw1 ), rt ); // [ x3 -x1 ]
    o._r[0].h[1] = _mm_mul_pd( _mm_unpackhi_pd( zy3, zy1 ), rt ); // [ y3 -y1 ]
    o._r[1].h[0] = _mm_mul_pd( _mm_unpacklo_pd( xw2, xw0 ), rb ); // [ -x2 x0 ]
    o._r[1].h[1] = _mm_mul_pd( _mm_unpackhi_pd( zy2, zy0 ), rb ); // [ -y2 y0 ]
    o._r[2].h[0] = _mm_mul_pd( _mm_unpacklo_pd( zy3, zy1 ), rt ); // [ z3 -z1 ]
    o._r[2].h[1] = _mm_mul_pd( _mm_unpackhi_pd( xw3, xw1 ), rt ); // [ w3 -w1 ]
    o._r[3].h[0] = _mm_mul_pd( _mm_unpacklo_pd( zy2, zy0 ), rb ); // [ -z2 z0 ]
    o._r[3].h[1] = _mm_mul_pd( _mm_unpackhi_pd( xw2, xw0 ), rb ); // [ -w2 w0 ]
    return o;
  }
#endif // VECMATH_FAST_SIMD

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        r._r[i].h[k] = _mm_mul_pd( a._r[i].h[k], b._r[i].h[k] );
      }
    }
    return r;
  }

} // namespace styx

// quat (double) for the levels with SSE2 but without AVX: each operation on the two 128-bit
// halves, h[0] = [ i j ] and h[1] = [ k r ]. Every operation gives the scalar formula's bits.


// Internal helpers of sse/quat_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated
    // product, which gives the same bits.
    //   io = ai [ br -bk | bj -bi ], jo = aj [ bk br | -bi -bj ], ko = ak [ -bj bi | br -bk ]
    inline quat quat_mul( const quat &a, const quat &b ) {
      __m128d ai  = _mm_set1_pd( a.i );
      __m128d aj  = _mm_set1_pd( a.j );
      __m128d ak  = _mm_set1_pd( a.k );
      __m128d ar  = _mm_set1_pd( a.r );
      __m128d bs0 = _mm_shuffle_pd( b.h[0], b.h[0], 0x1 );   // [ bj bi ]
      __m128d bs1 = _mm_shuffle_pd( b.h[1], b.h[1], 0x1 );   // [ br bk ]
      __m128d hi  = helpers::signs_hi_pd();                  // [ 0 -0 ]
      __m128d io0 = _mm_xor_pd( _mm_mul_pd( ai, bs1 ), hi ); // [ ai br, -ai bk ]
      __m128d io1 = _mm_xor_pd( _mm_mul_pd( ai, bs0 ), hi ); // [ ai bj, -ai bi ]
      __m128d jo0 = _mm_mul_pd( aj, b.h[1] );                // [ aj bk, aj br ]
      __m128d jo1 = _mm_mul_pd( aj, b.h[0] );                // [ aj bi, aj bj ], negated
      __m128d ko0 =
        _mm_xor_pd( _mm_mul_pd( ak, bs0 ), helpers::signs_lo_pd() ); // [ -ak bj, ak bi ]
      __m128d ko1 = _mm_xor_pd( _mm_mul_pd( ak, bs1 ), hi );         // [ ak br, -ak bk ]
      __m128d ro0 = _mm_mul_pd( ar, b.h[0] );
      __m128d ro1 = _mm_mul_pd( ar, b.h[1] );
      quat    q;
      // ( ro + io ) + ( jo + ko ); jo + ko in the high half is ko - jo1.
      q.h[0] = _mm_add_pd( _mm_add_pd( ro0, io0 ), _mm_add_pd( jo0, ko0 ) );
      q.h[1] = _mm_add_pd( _mm_add_pd( ro1, io1 ), _mm_sub_pd( ko1, jo1 ) );
      return q;
    }

  } // namespace sse
} // namespace styx

namespace styx {
  struct vec3;
  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    h[0] = _mm_setr_pd( i, j );
    h[1] = _mm_setr_pd( k, r );
  }
  inline quat::quat( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = h[0];
  }
  inline quat::quat( const vec3 &v, fp64 o ) {
    h[0] = v.h[0];
    h[1] = _mm_move_sd( _mm_set1_pd( o ), v.h[1] ); // [ k o ]
  }
  inline quat::quat( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( d, d ) );
  }
  inline quat::quat( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline quat &quat::operator=( const quat &o ) {
    VECMATH_CHECK_ALIGN( quat );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( o, o ) );
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_pd( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_pd( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    *this = sse::quat_mul( *this, o );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_pd( h[1], oo );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_pd( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_pd( h[1], oo );
    return *this;
  }

  inline vec_union_f quat::to128() const {
    return helpers::make_vec_union_f( _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) ) );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators: unordered, so a NaN lane makes == false and != true, as in the scalar
  // code.
  inline bool operator==( const quat &a, const quat &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) {
    quat q;
    q.h[0] = _mm_xor_pd( v.h[0], helpers::signs_pd() );
    q.h[1] = _mm_xor_pd( v.h[1], helpers::signs_pd() );
    return q;
  }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_add_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_add_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat operator-( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_sub_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_sub_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat operator*( const quat &a, const quat &b ) { return sse::quat_mul( a, b ); }
  inline quat operator*( const quat &a, fp64 b ) {
    __m128d bb = _mm_set1_pd( b );
    quat    q;
    q.h[0] = _mm_mul_pd( a.h[0], bb );
    q.h[1] = _mm_mul_pd( a.h[1], bb );
    return q;
  }
  inline quat operator*( fp64 a, const quat &b ) {
    __m128d aa = _mm_set1_pd( a );
    quat    q;
    q.h[0] = _mm_mul_pd( aa, b.h[0] );
    q.h[1] = _mm_mul_pd( aa, b.h[1] );
    return q;
  }

  inline quat operator/( const quat &a, fp64 b ) {
    __m128d bb = _mm_set1_pd( b );
    quat    q;
    q.h[0] = _mm_div_pd( a.h[0], bb );
    q.h[1] = _mm_div_pd( a.h[1], bb );
    return q;
  }

  // operations functions
  // The sum of the products in the scalar version's order (sum4_sd), so the results are bit for
  // bit the scalar ones.
  inline fp64 dot( const quat &a, const quat &b ) {
    return _mm_cvtsd_f64(
      sse::sum4_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_pd( a.h[1], b.h[1] ) )
    );
  }
  inline fp64 len( const quat &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    __m128d l = _mm_unpacklo_pd( s, s ); // [ l l ]
    quat    q;
    q.h[0] = _mm_div_pd( a.h[0], l );
    q.h[1] = _mm_div_pd( a.h[1], l );
    return q;
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    quat q;
    q.h[0] = _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] );
    q.h[1] = _mm_min_pd( _mm_max_pd( min.h[1], a.h[1] ), max.h[1] );
    return q;
  }
  inline quat emin( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_min_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_min_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat emax( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_max_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_max_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat conj( const quat &a ) {
    quat q;
    q.h[0] = _mm_xor_pd( a.h[0], helpers::signs_pd() );
    q.h[1] = _mm_xor_pd( a.h[1], helpers::signs_lo_pd() ); // r keeps its sign
    return q;
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order; [ x y ] on
  // the low half, z with the _sd forms:
  //   t   = ( rr v + [ rj rk ri ] [ vk vi vj ] ) - [ rk ri rj ] [ vj vk vi ]
  //   s   = -tr = ( ri vi + rj vj ) + rk vk, in both lanes
  //   out = ( ( rr t + s r ) - [ tj tk ti ] [ rk ri rj ] ) + [ tk ti tj ] [ rj rk ri ], w = +0
  // Adding s r gives the bits of the scalar code's subtraction of tr r. Faster than a version that
  // sums s with _sd adds and negates it (clang v1 2.41 against 2.17 ns, MSVC 2.26 against 2.10).
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    __m128d rr    = _mm_unpackhi_pd( r.h[1], r.h[1] );     // [ rr rr ]
    __m128d rj_rk = _mm_shuffle_pd( r.h[0], r.h[1], 0x1 ); // [ rj rk ]
    __m128d rk_ri = _mm_shuffle_pd( r.h[1], r.h[0], 0x0 ); // [ rk ri ]
    __m128d vk_vi = _mm_shuffle_pd( v.h[1], v.h[0], 0x0 ); // [ vk vi ]
    __m128d vj_vk = _mm_shuffle_pd( v.h[0], v.h[1], 0x1 ); // [ vj vk ]

    // t = r * quat( v, 0 ): [ ti tj ], tk, and s = -tr in both lanes
    __m128d t_lo = _mm_add_pd( _mm_mul_pd( rr, v.h[0] ), _mm_mul_pd( rj_rk, vk_vi ) );
    t_lo         = _mm_sub_pd( t_lo, _mm_mul_pd( rk_ri, vj_vk ) );
    __m128d t_hi = _mm_add_sd( _mm_mul_sd( rr, v.h[1] ), _mm_mul_sd( r.h[0], vj_vk ) );
    t_hi         = _mm_sub_sd( t_hi, _mm_mul_sd( rj_rk, v.h[0] ) );
    __m128d p    = _mm_mul_pd( r.h[0], v.h[0] );                 // [ rivi rjvj ]
    __m128d s    = _mm_add_pd( p, _mm_shuffle_pd( p, p, 0x1 ) ); // [ p01 p01 ]
    __m128d rkvk =
      _mm_mul_pd( _mm_unpacklo_pd( r.h[1], r.h[1] ), _mm_unpacklo_pd( v.h[1], v.h[1] ) );
    s = _mm_add_pd( s, rkvk );

    // out = t * conj( r ), vector part
    __m128d tj_tk = _mm_shuffle_pd( t_lo, t_hi, 0x1 ); // [ tj tk ]
    __m128d tk_ti = _mm_shuffle_pd( t_hi, t_lo, 0x0 ); // [ tk ti ]
    __m128d lo    = _mm_add_pd( _mm_mul_pd( t_lo, rr ), _mm_mul_pd( s, r.h[0] ) );
    lo            = _mm_sub_pd( lo, _mm_mul_pd( tj_tk, rk_ri ) );
    lo            = _mm_add_pd( lo, _mm_mul_pd( tk_ti, rj_rk ) );
    __m128d hi    = _mm_add_sd( _mm_mul_sd( t_hi, rr ), _mm_mul_sd( s, r.h[1] ) );
    hi            = _mm_sub_sd( hi, _mm_mul_sd( t_lo, rj_rk ) );
    hi            = _mm_add_sd( hi, _mm_mul_sd( tj_tk, r.h[0] ) );
    vec3 res;
    res.h[0] = lo;
    res.h[1] = helpers::zero_hi_pd( hi ); // [ z +0 ]
    return res;
  }
  // The scalar formula: clang builds it with few shuffles, as vec3's cross (this code has no FMA:
  // v1 and v2).
  inline vec3 rotate_fast( const vec3 &v, const quat &r ) {
    fp64 tx = r.j * v.z - r.k * v.y;
    fp64 ty = r.k * v.x - r.i * v.z;
    fp64 tz = r.i * v.y - r.j * v.x;
    tx      = tx + tx;
    ty      = ty + ty;
    tz      = tz + tz;
    fp64 cx = r.j * tz - r.k * ty;
    fp64 cy = r.k * tx - r.i * tz;
    fp64 cz = r.i * ty - r.j * tx;
    return vec3( ( r.r * tx + v.x ) + cx, ( r.r * ty + v.y ) + cy, ( r.r * tz + v.z ) + cz );
  }
  inline quat sgn( const quat &a ) {
    quat q;
    q.h[0] = _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() );
    q.h[1] = _mm_or_pd( _mm_and_pd( a.h[1], helpers::signs_pd() ), helpers::ones_pd() );
    return q;
  }
} // namespace styx

// vec2 (double) for the levels with SSE2 but without AVX: x and y in the low half,
// h[0] = [ x y ]; the high half h[1] = [ z w ] stays +0.


// Internal helpers of sse/vec2_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // A vec2 with h[0] = xy and z = w = +0.
    inline vec2 vec2_xy( const __m128d &xy ) {
      vec2 r;
      r.h[0] = xy;
      r.h[1] = _mm_setzero_pd();
      return r;
    }

  } // namespace sse
} // namespace styx

namespace styx {

  inline vec2::vec2( fp64 x, fp64 y ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = _mm_setzero_pd();
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_setzero_pd();
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    h[0] = _mm_add_pd( h[0], _mm_set1_pd( v ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    h[0] = _mm_sub_pd( h[0], _mm_set1_pd( v ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    h[0] = _mm_mul_pd( h[0], _mm_set1_pd( o ) );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    h[0] = _mm_div_pd( h[0], _mm_set1_pd( o ) );
    return *this;
  }

  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( _mm_cvtpd_ps( h[0] ) );
  }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    return _mm_movemask_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ) ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    return _mm_movemask_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ) ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    return sse::vec2_xy( _mm_xor_pd( v.h[0], helpers::signs_pd() ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_add_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return sse::vec2_xy( _mm_add_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return sse::vec2_xy( _mm_add_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_sub_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return sse::vec2_xy( _mm_sub_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return sse::vec2_xy( _mm_sub_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_mul_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return sse::vec2_xy( _mm_mul_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return sse::vec2_xy( _mm_mul_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_div_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return sse::vec2_xy( _mm_div_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return sse::vec2_xy( _mm_div_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    return _mm_cvtsd_f64( sse::sum2_sd( _mm_mul_pd( a.h[0], b.h[0] ) ) );
  }

  inline fp64 len( const vec2 &a ) {
    __m128d s = sse::sum2_sd( _mm_mul_pd( a.h[0], a.h[0] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec2 norm( const vec2 &a ) {
    __m128d s = sse::sum2_sd( _mm_mul_pd( a.h[0], a.h[0] ) );
    s         = _mm_sqrt_sd( s, s );
    return sse::vec2_xy( _mm_div_pd( a.h[0], _mm_unpacklo_pd( s, s ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return sse::vec2_xy( _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_min_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return sse::vec2_xy( _mm_max_pd( a.h[0], b.h[0] ) );
  }
  // ( -y, x ) and ( y, -x ): swap the lanes, then flip the sign of one.
  inline vec2 rot_90( const vec2 &a ) {
    __m128d yx = _mm_shuffle_pd( a.h[0], a.h[0], 1 );
    return sse::vec2_xy( _mm_xor_pd( yx, helpers::signs_lo_pd() ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m128d yx = _mm_shuffle_pd( a.h[0], a.h[0], 1 );
    return sse::vec2_xy( _mm_xor_pd( yx, helpers::signs_hi_pd() ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    return sse::vec2_xy(
      _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() )
    );
  }

} // namespace styx

// vec3 (double) for the levels with SSE2 but without AVX: h[0] = [ x y ], h[1] = [ z w ] with w
// +0. Operations whose w lane could become something else (-0, NaN) put +0 back with
// helpers::zero_hi_pd.


// Internal helpers of sse/vec3_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    inline vec3 vec3_halves( const __m128d &xy, const __m128d &zw ) {
      vec3 r;
      r.h[0] = xy;
      r.h[1] = zw;
      return r;
    }

  } // namespace sse
} // namespace styx

namespace styx {

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setr_pd( z, 0 );
  }
  inline vec3::vec3( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = helpers::zero_hi_pd( h[0] );
  }
  inline vec3::vec3( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( d, d ) ) );
  }
  inline vec3::vec3( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = helpers::zero_hi_pd( d.h[1] );
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( o, o ) ) );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_add_pd( h[0], vv );
    h[1]       = _mm_add_sd( h[1], vv );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_sub_pd( h[0], vv );
    h[1]       = _mm_sub_sd( h[1], vv );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    h[1] = _mm_mul_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_sd( h[1], oo );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_sd( h[1], oo );
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) ) );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  // The compares of one lane keep a's w above it, which must not count.
  inline bool operator==( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    const __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), z );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    const __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), z );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return sse::vec3_halves(
      _mm_xor_pd( v.h[0], helpers::signs_pd() ),
      helpers::zero_hi_pd( _mm_xor_pd( v.h[1], helpers::signs_pd() ) )
    );
  }

  // The _sd forms on the high half leave w as it is (+0) in the first operand; where the scalar
  // comes first, helpers::zero_hi_pd puts +0 in w.
  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_add_pd( a.h[0], b.h[0] ), _mm_add_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_add_pd( v.h[0], ss ), _mm_add_sd( v.h[1], ss ) );
  }
  // s op v: the scalar half starts from [ s 0 ], so op_sd leaves w at +0 without zeroing it after
  // the op, on the vector's chain.
  inline vec3 operator+( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_add_pd( _mm_set1_pd( s ), v.h[0] ), _mm_add_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_sub_pd( a.h[0], b.h[0] ), _mm_sub_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_sub_pd( v.h[0], ss ), _mm_sub_sd( v.h[1], ss ) );
  }
  inline vec3 operator-( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_sub_pd( _mm_set1_pd( s ), v.h[0] ), _mm_sub_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_mul_pd( v.h[0], ss ), _mm_mul_sd( v.h[1], ss ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_mul_pd( _mm_set1_pd( s ), v.h[0] ), _mm_mul_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_div_pd( a.h[0], b.h[0] ), _mm_div_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_div_pd( v.h[0], ss ), _mm_div_sd( v.h[1], ss ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_div_pd( _mm_set1_pd( s ), v.h[0] ), _mm_div_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return _mm_cvtsd_f64(
      sse::sum3_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) )
    );
  }

  // a.yzx b.zxy - a.zxy b.yzx on the halves: [ x y ] from [ ay az ] [ az ax ] and b's, z from
  // [ ax ay ] times [ by bx ]. The same products and differences as the scalar formula, so the same
  // bits; w is +0. The scalar formula left the loads to the compiler: gcc read [ y z ] with one
  // 16-byte load at offset 8, which straddles the two stores that wrote the vector, so store
  // forwarding failed (gcc v1 op throughput 2.92 ns against clang's 0.33).
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m128d a_yz = _mm_shuffle_pd( a.h[0], a.h[1], 0x1 );            // [ ay az ]
    __m128d a_zx = _mm_shuffle_pd( a.h[1], a.h[0], 0x0 );            // [ az ax ]
    __m128d b_yz = _mm_shuffle_pd( b.h[0], b.h[1], 0x1 );            // [ by bz ]
    __m128d b_zx = _mm_shuffle_pd( b.h[1], b.h[0], 0x0 );            // [ bz bx ]
    __m128d t    = _mm_mul_pd( a.h[0], helpers::swap_pd( b.h[0] ) ); // [ ax by, ay bx ]
    vec3    r;
    r.h[0] = _mm_sub_pd( _mm_mul_pd( a_yz, b_zx ), _mm_mul_pd( a_zx, b_yz ) );
    r.h[1] = helpers::zero_hi_pd( _mm_sub_sd( t, _mm_unpackhi_pd( t, t ) ) );
    return r;
  }

  inline fp64 len( const vec3 &a ) {
    __m128d s = sse::sum3_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec3 norm( const vec3 &a ) {
    __m128d s = sse::sum3_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    return sse::vec3_halves(
      _mm_div_pd( a.h[0], _mm_unpacklo_pd( s, s ) ), _mm_div_sd( a.h[1], s )
    );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return sse::vec3_halves(
      _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] ),
      _mm_min_sd( _mm_max_sd( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_min_pd( a.h[0], b.h[0] ), _mm_min_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_max_pd( a.h[0], b.h[0] ), _mm_max_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    return sse::vec3_halves(
      _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() ),
      helpers::zero_hi_pd(
        _mm_or_pd( _mm_and_pd( a.h[1], helpers::signs_pd() ), helpers::ones_pd() )
      )
    );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpnle_sd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( _mm_or_pd( _mm_cmpnle_pd( a.h[0], b.h[0] ), z ) ) == 0;
  }
  inline vec3f float_below( const vec3 &x ) {
    const __m128  r0 = _mm_cvtpd_ps( x.h[0] ), r1 = _mm_cvtpd_ps( x.h[1] );
    const __m128  r      = _mm_movelh_ps( r0, r1 );
    const __m128d above0 = _mm_cmpgt_pd( _mm_cvtps_pd( r0 ), x.h[0] );
    const __m128d above1 = _mm_cmpgt_pd( _mm_cvtps_pd( r1 ), x.h[1] );
    const __m128  which =
      _mm_shuffle_ps( _mm_castpd_ps( above0 ), _mm_castpd_ps( above1 ), _MM_SHUFFLE( 2, 0, 2, 0 ) );
    const __m128 size = _mm_andnot_ps( _mm_set1_ps( -0.0f ), r );
    const __m128 step = _mm_add_ps(
      _mm_mul_ps( size, _mm_set1_ps( helpers::float_step_ratio ) ),
      _mm_set1_ps( helpers::float_step_least )
    );
    return vec3f( _mm_sub_ps( r, _mm_and_ps( which, step ) ) );
  }

} // namespace styx

// vec4 (double) for the levels with SSE2 but without AVX: each operation on the two 128-bit
// halves, h[0] = [ x y ] and h[1] = [ z w ].


namespace styx {

  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setr_pd( z, w );
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    h[0] = v.h[0];
    h[1] = _mm_move_sd( _mm_set1_pd( w ), v.h[1] ); // [ z w ]
  }
  inline vec4::vec4( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = h[0];
  }
  inline vec4::vec4( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( d, d ) );
  }
  inline vec4::vec4( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( o, o ) );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_add_pd( h[0], vv );
    h[1]       = _mm_add_pd( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_sub_pd( h[0], vv );
    h[1]       = _mm_sub_pd( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    h[1] = _mm_mul_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_pd( h[1], oo );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_pd( h[1], oo );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) ) );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    vec4 r;
    r.h[0] = _mm_xor_pd( v.h[0], helpers::signs_pd() );
    r.h[1] = _mm_xor_pd( v.h[1], helpers::signs_pd() );
    return r;
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_add_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_add_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_add_pd( v.h[0], ss );
    r.h[1] = _mm_add_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_add_pd( ss, v.h[0] );
    r.h[1] = _mm_add_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_sub_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_sub_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_sub_pd( v.h[0], ss );
    r.h[1] = _mm_sub_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_sub_pd( ss, v.h[0] );
    r.h[1] = _mm_sub_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_mul_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_mul_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_mul_pd( v.h[0], ss );
    r.h[1] = _mm_mul_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_mul_pd( ss, v.h[0] );
    r.h[1] = _mm_mul_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_div_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_div_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_div_pd( v.h[0], ss );
    r.h[1] = _mm_div_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_div_pd( ss, v.h[0] );
    r.h[1] = _mm_div_pd( ss, v.h[1] );
    return r;
  }

  // The sum of the products in the scalar version's order (sum4_sd), so the results are bit for
  // bit the scalar ones.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return _mm_cvtsd_f64(
      sse::sum4_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_pd( a.h[1], b.h[1] ) )
    );
  }
  inline fp64 len( const vec4 &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    __m128d l = _mm_unpacklo_pd( s, s ); // [ l l ]
    vec4    r;
    r.h[0] = _mm_div_pd( a.h[0], l );
    r.h[1] = _mm_div_pd( a.h[1], l );
    return r;
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    vec4 r;
    r.h[0] = _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] );
    r.h[1] = _mm_min_pd( _mm_max_pd( min.h[1], a.h[1] ), max.h[1] );
    return r;
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_min_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_min_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_max_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_max_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 sgn( const vec4 &a ) {
    vec4 r;
    r.h[0] = _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() );
    r.h[1] = _mm_or_pd( _mm_and_pd( a.h[1], helpers::signs_pd() ), helpers::ones_pd() );
    return r;
  }
} // namespace styx
#elif defined( VECMATH_HAS_NEON )

namespace styx {

  namespace neon {
    inline vec2 vec2_xy( float64x2_t xy ) {
      vec2 r;
      r.h[0] = xy;
      r.h[1] = vdupq_n_f64( 0.0 );
      return r;
    }
  } // namespace neon

  inline vec2::vec2( fp64 x, fp64 y ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = vdupq_n_f64( 0.0 );
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec2 &vec2::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vdupq_n_f64( 0.0 );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    h[0] = vaddq_f64( h[0], vdupq_n_f64( v ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    h[0] = vsubq_f64( h[0], vdupq_n_f64( v ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    h[0] = vdivq_f64( h[0], vdupq_n_f64( o ) );
    return *this;
  }

  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( vcombine_f32( vcvt_f32_f64( h[0] ), vdup_n_f32( 0.0f ) ) );
  }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    return neon::all_eq_f64( a.h[0], b.h[0] );
  }
  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    return !neon::all_eq_f64( a.h[0], b.h[0] );
  }
  inline bool close( const vec2 &a, const vec2 &b ) { return close( a.x, b.x ) && close( a.y, b.y ); }

  inline vec2 operator-( const vec2 &v ) { return neon::vec2_xy( vnegq_f64( v.h[0] ) ); }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vaddq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vaddq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vaddq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vsubq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vsubq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vsubq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vmulq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vmulq_n_f64( v.h[0], s ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vmulq_n_f64( v.h[0], s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vdivq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vdivq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vdivq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) { return neon::dot2_f64( a.h[0], b.h[0] ); }
  inline fp64 len( const vec2 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }
  inline vec2 norm( const vec2 &a ) {
    return neon::vec2_xy( vdivq_f64( a.h[0], vdupq_n_f64( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return neon::vec2_xy( neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( neon::emin_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( neon::emax_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 rot_90( const vec2 &a ) {
    return neon::vec2_xy( neon::xor_f64( neon::swap_f64( a.h[0] ), neon::signs_lo_u64() ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    return neon::vec2_xy( neon::xor_f64( neon::swap_f64( a.h[0] ), neon::signs_hi_u64() ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    uint64x2_t sign_bits = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    return neon::vec2_xy(
      vreinterpretq_f64_u64( vorrq_u64( sign_bits, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline vec3 vec3_raw( float64x2_t lo, float64x2_t hi ) {
      vec3 r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }
  } // namespace neon

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = neon::make_f64x2( z, 0.0 );
  }
  inline vec3::vec3( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = neon::make_f64x2( v, 0.0 );
  }
  inline vec3::vec3( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( d ) );
  }
  inline vec3::vec3( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = neon::zero_hi_f64( d.h[1] );
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec3 &vec3::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( o ) );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    h[0] = vaddq_f64( h[0], vdupq_n_f64( v ) );
    h[1] = vaddq_f64( h[1], neon::make_f64x2( v, 0.0 ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    h[0] = vsubq_f64( h[0], vdupq_n_f64( v ) );
    h[1] = vsubq_f64( h[1], neon::make_f64x2( v, 0.0 ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    h[1] = vmulq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) * o, 0.0 );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) / vgetq_lane_f64( o.h[1], 0 ), 0.0 );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    h[0] = vdivq_f64( h[0], vdupq_n_f64( o ) );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) / o, 0.0 );
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    uint64x2_t eq0 = vceqq_f64( a.h[0], b.h[0] );
    uint64x2_t eq1 = vceqq_f64( a.h[1], b.h[1] );
    return ( vgetq_lane_u64( eq0, 0 ) & vgetq_lane_u64( eq0, 1 ) & vgetq_lane_u64( eq1, 0 ) ) ==
           0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const vec3 &a, const vec3 &b ) { return !( a == b ); }
  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return neon::vec3_raw( vnegq_f64( v.h[0] ), neon::xor_f64( v.h[1], neon::signs_lo_u64() ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vaddq_f64( v.h[0], vdupq_n_f64( s ) ), vaddq_f64( v.h[1], neon::make_f64x2( s, 0.0 ) )
    );
  }
  inline vec3 operator+( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vaddq_f64( vdupq_n_f64( s ), v.h[0] ), vaddq_f64( neon::make_f64x2( s, 0.0 ), v.h[1] )
    );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vsubq_f64( v.h[0], vdupq_n_f64( s ) ), vsubq_f64( v.h[1], neon::make_f64x2( s, 0.0 ) )
    );
  }
  inline vec3 operator-( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vsubq_f64( vdupq_n_f64( s ), v.h[0] ), vsubq_f64( neon::make_f64x2( s, 0.0 ), v.h[1] )
    );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vmulq_f64( a.h[0], b.h[0] ), vmulq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vmulq_n_f64( v.h[0], s ), neon::make_f64x2( vgetq_lane_f64( v.h[1], 0 ) * s, 0.0 )
    );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vmulq_n_f64( v.h[0], s ), neon::make_f64x2( s * vgetq_lane_f64( v.h[1], 0 ), 0.0 )
    );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw(
      vdivq_f64( a.h[0], b.h[0] ),
      neon::make_f64x2( vgetq_lane_f64( a.h[1], 0 ) / vgetq_lane_f64( b.h[1], 0 ), 0.0 )
    );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vdivq_f64( v.h[0], vdupq_n_f64( s ) ),
      neon::make_f64x2( vgetq_lane_f64( v.h[1], 0 ) / s, 0.0 )
    );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vdivq_f64( vdupq_n_f64( s ), v.h[0] ),
      neon::make_f64x2( s / vgetq_lane_f64( v.h[1], 0 ), 0.0 )
    );
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return neon::dot3_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }

  // 3 independent scalar FMAs run in parallel across Apple Silicon's 4 FP pipes with zero shuffles.
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    fp64 ax = vgetq_lane_f64( a.h[0], 0 ), ay = vgetq_lane_f64( a.h[0], 1 ),
         az = vgetq_lane_f64( a.h[1], 0 );
    fp64 bx = vgetq_lane_f64( b.h[0], 0 ), by = vgetq_lane_f64( b.h[0], 1 ),
         bz = vgetq_lane_f64( b.h[1], 0 );
    return neon::vec3_raw(
      neon::make_f64x2(
        helpers::fmsub( ay, bz, az * by ), helpers::fmsub( az, bx, ax * bz )
      ),
      neon::make_f64x2( helpers::fmsub( ax, by, ay * bx ), 0.0 )
    );
  }

  inline fp64 len( const vec3 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }
  inline vec3 norm( const vec3 &a ) {
    fp64 l = std::sqrt( dot( a, a ) );
    return neon::vec3_raw(
      vdivq_f64( a.h[0], vdupq_n_f64( l ) ),
      neon::make_f64x2( vgetq_lane_f64( a.h[1], 0 ) / l, 0.0 )
    );
  }

  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return neon::vec3_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_lo_u64() );
    return neon::vec3_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_lo_f64() ) ) )
    );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    const uint64x2_t in0 = vcleq_f64( a.h[0], b.h[0] ), in1 = vcleq_f64( a.h[1], b.h[1] );
    return ( vgetq_lane_u64( in0, 0 ) & vgetq_lane_u64( in0, 1 ) & vgetq_lane_u64( in1, 0 ) ) != 0;
  }
  inline vec3f float_below( const vec3 &x ) {
    const float32x2_t r0 = vcvt_f32_f64( x.h[0] ), r1 = vcvt_f32_f64( x.h[1] );
    const float32x4_t r     = vcombine_f32( r0, r1 );
    const uint32x4_t  which = vcombine_u32(
      vmovn_u64( vcgtq_f64( vcvt_f64_f32( r0 ), x.h[0] ) ),
      vmovn_u64( vcgtq_f64( vcvt_f64_f32( r1 ), x.h[1] ) )
    );
    const float32x4_t step = vaddq_f32(
      vmulq_f32( vabsq_f32( r ), vdupq_n_f32( helpers::float_step_ratio ) ),
      vdupq_n_f32( helpers::float_step_least )
    );
    return vec3f(
      vsubq_f32( r, vreinterpretq_f32_u32( vandq_u32( which, vreinterpretq_u32_f32( step ) ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline vec4 vec4_raw( float64x2_t lo, float64x2_t hi ) {
      vec4 r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }
  } // namespace neon

  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = neon::make_f64x2( z, w );
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    h[0] = v.h[0];
    h[1] = vsetq_lane_f64( w, v.h[1], 1 );
  }
  inline vec4::vec4( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = h[0];
  }
  inline vec4::vec4( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vcvt_high_f64_f32( d );
  }
  inline vec4::vec4( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec4 &vec4::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vcvt_high_f64_f32( o );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    float64x2_t vv = vdupq_n_f64( v );
    h[0]           = vaddq_f64( h[0], vv );
    h[1]           = vaddq_f64( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    float64x2_t vv = vdupq_n_f64( v );
    h[0]           = vsubq_f64( h[0], vv );
    h[1]           = vsubq_f64( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    h[1] = vmulq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = vmulq_n_f64( h[1], o );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = vdivq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    h[0]           = vdivq_f64( h[0], oo );
    h[1]           = vdivq_f64( h[1], oo );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a.h[0], b.h[0] ), vceqq_f64( a.h[1], b.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const vec4 &a, const vec4 &b ) { return !( a == b ); }
  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    return neon::vec4_raw( vnegq_f64( v.h[0] ), vnegq_f64( v.h[1] ) );
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vaddq_f64( v.h[0], ss ), vaddq_f64( v.h[1], ss ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vaddq_f64( ss, v.h[0] ), vaddq_f64( ss, v.h[1] ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vsubq_f64( v.h[0], ss ), vsubq_f64( v.h[1], ss ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vsubq_f64( ss, v.h[0] ), vsubq_f64( ss, v.h[1] ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vmulq_f64( a.h[0], b.h[0] ), vmulq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return neon::vec4_raw( vmulq_n_f64( v.h[0], s ), vmulq_n_f64( v.h[1], s ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return neon::vec4_raw( vmulq_n_f64( v.h[0], s ), vmulq_n_f64( v.h[1], s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vdivq_f64( a.h[0], b.h[0] ), vdivq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vdivq_f64( v.h[0], ss ), vdivq_f64( v.h[1], ss ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vdivq_f64( ss, v.h[0] ), vdivq_f64( ss, v.h[1] ) );
  }

  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return neon::dot4_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }
  inline fp64 len( const vec4 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
  inline vec4 norm( const vec4 &a ) {
    float64x2_t l = vdupq_n_f64( std::sqrt( dot( a, a ) ) );
    return neon::vec4_raw( vdivq_f64( a.h[0], l ), vdivq_f64( a.h[1], l ) );
  }

  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return neon::vec4_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 sgn( const vec4 &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_u64() );
    return neon::vec4_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline quat quat_raw( float64x2_t lo, float64x2_t hi ) {
      quat r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }

    // Quaternion product matching scalar FMA pairs bit for bit:
    //   i = fma( ar, bi,  ai*br ) + fma(  aj, bk, -ak*bj )
    //   j = fma( ar, bj, -ai*bk ) + fma(  aj, br,  ak*bi )
    //   k = fma( ar, bk,  ai*bj ) + fma( -aj, bi,  ak*br )
    //   r = fma( ar, br, -ai*bi ) + fma( -aj, bj, -ak*bk )
    inline quat quat_mul( const quat &a, const quat &b ) {
      float64x2_t b_lo = b.h[0]; // [ bi bj ]
      float64x2_t b_hi = b.h[1]; // [ bk br ]

      // Low half [ i j ]:
      float64x2_t b1_lo = xor_f64( swap_f64( b_hi ), signs_hi_u64() ); // [ br -bk ]
      float64x2_t b3_lo = xor_f64( swap_f64( b_lo ), signs_lo_u64() ); // [ -bj bi ]
      float64x2_t p0_lo = vfmaq_laneq_f64( vmulq_laneq_f64( b1_lo, a.h[0], 0 ), b_lo, a.h[1], 1 );
      float64x2_t p1_lo = vfmaq_laneq_f64( vmulq_laneq_f64( b3_lo, a.h[1], 0 ), b_hi, a.h[0], 1 );

      // High half [ k r ]:
      float64x2_t b1_hi = xor_f64( swap_f64( b_lo ), signs_hi_u64() ); // [ bj -bi ]
      float64x2_t b2_hi = vnegq_f64( b_lo );                           // [ -bi -bj ]
      float64x2_t b3_hi = xor_f64( swap_f64( b_hi ), signs_hi_u64() ); // [ br -bk ]
      float64x2_t p0_hi = vfmaq_laneq_f64( vmulq_laneq_f64( b1_hi, a.h[0], 0 ), b_hi, a.h[1], 1 );
      float64x2_t p1_hi = vfmaq_laneq_f64( vmulq_laneq_f64( b3_hi, a.h[1], 0 ), b2_hi, a.h[0], 1 );

      return quat_raw( vaddq_f64( p0_lo, p1_lo ), vaddq_f64( p0_hi, p1_hi ) );
    }
  } // namespace neon

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    h[0] = neon::make_f64x2( i, j );
    h[1] = neon::make_f64x2( k, r );
  }
  inline quat::quat( const vec3 &v, fp64 s ) {
    h[0] = v.h[0];
    h[1] = vsetq_lane_f64( s, v.h[1], 1 );
  }
  inline quat::quat( fp64 s ) {
    h[0] = vdupq_n_f64( s );
    h[1] = h[0];
  }
  inline quat::quat( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vcvt_high_f64_f32( d );
  }
  inline quat::quat( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline quat &quat::operator=( const quat &o ) {
    VECMATH_CHECK_ALIGN( quat );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline quat &quat::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vcvt_high_f64_f32( o );
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    *this = neon::quat_mul( *this, o );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = vmulq_n_f64( h[1], o );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = vdivq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    h[0]           = vdivq_f64( h[0], oo );
    h[1]           = vdivq_f64( h[1], oo );
    return *this;
  }

  inline vec_union_f quat::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }

  inline quat quat::identity() { return quat( 0.0, 0.0, 0.0, 1.0 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return neon::quat_raw(
      vmulq_n_f64( unit_axel.h[0], sc.sin ),
      neon::make_f64x2( vgetq_lane_f64( unit_axel.h[1], 0 ) * sc.sin, sc.cos )
    );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0.0, 0.0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0.0, sc.sin, 0.0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0.0, 0.0, sc.sin, sc.cos );
  }

  inline bool operator==( const quat &a, const quat &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a.h[0], b.h[0] ), vceqq_f64( a.h[1], b.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const quat &a, const quat &b ) { return !( a == b ); }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  inline quat operator-( const quat &v ) {
    return neon::quat_raw( vnegq_f64( v.h[0] ), vnegq_f64( v.h[1] ) );
  }
  inline quat operator+( const quat &a, const quat &b ) {
    return neon::quat_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return neon::quat_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline quat operator*( const quat &a, const quat &b ) { return neon::quat_mul( a, b ); }
  inline quat operator*( const quat &a, fp64 b ) {
    return neon::quat_raw( vmulq_n_f64( a.h[0], b ), vmulq_n_f64( a.h[1], b ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return neon::quat_raw( vmulq_n_f64( b.h[0], a ), vmulq_n_f64( b.h[1], a ) );
  }
  inline quat operator/( const quat &a, fp64 b ) {
    float64x2_t bb = vdupq_n_f64( b );
    return neon::quat_raw( vdivq_f64( a.h[0], bb ), vdivq_f64( a.h[1], bb ) );
  }

  inline fp64 dot( const quat &a, const quat &b ) {
    return neon::dot4_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }
  inline fp64 len( const quat &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  inline quat norm( const quat &a ) {
    float64x2_t l = vdupq_n_f64( std::sqrt( dot( a, a ) ) );
    return neon::quat_raw( vdivq_f64( a.h[0], l ), vdivq_f64( a.h[1], l ) );
  }

  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return neon::quat_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline quat emin( const quat &a, const quat &b ) {
    return neon::quat_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline quat emax( const quat &a, const quat &b ) {
    return neon::quat_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline quat conj( const quat &a ) {
    return neon::quat_raw( vnegq_f64( a.h[0] ), neon::xor_f64( a.h[1], neon::signs_lo_u64() ) );
  }

  // 3-lane scalar FMA chains avoid 2-wide float64x2 shuffle overhead and run in parallel on M-series.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    fp64 ri = vgetq_lane_f64( r.h[0], 0 ), rj = vgetq_lane_f64( r.h[0], 1 );
    fp64 rk = vgetq_lane_f64( r.h[1], 0 ), rr = vgetq_lane_f64( r.h[1], 1 );
    fp64 vi = vgetq_lane_f64( v.h[0], 0 ), vj = vgetq_lane_f64( v.h[0], 1 );
    fp64 vk = vgetq_lane_f64( v.h[1], 0 );

    fp64 ti = helpers::fnmadd( rk, vj, helpers::fmadd( rr, vi, rj * vk ) );
    fp64 tj = helpers::fnmadd( ri, vk, helpers::fmadd( rr, vj, rk * vi ) );
    fp64 tk = helpers::fnmadd( rj, vi, helpers::fmadd( rr, vk, ri * vj ) );
    fp64 tr = -( helpers::fmadd( ri, vi, rj * vj ) + rk * vk );

    fp64 oi = helpers::fmadd( tk, rj, helpers::fnmadd( tj, rk, helpers::fmsub( ti, rr, tr * ri ) ) );
    fp64 oj = helpers::fmadd( ti, rk, helpers::fnmadd( tk, ri, helpers::fmsub( tj, rr, tr * rj ) ) );
    fp64 ok = helpers::fmadd( tj, ri, helpers::fnmadd( ti, rj, helpers::fmsub( tk, rr, tr * rk ) ) );
    return neon::vec3_raw( neon::make_f64x2( oi, oj ), neon::make_f64x2( ok, 0.0 ) );
  }

  inline vec3 rotate_fast( const vec3 &v, const quat &r ) {
    fp64 ri = vgetq_lane_f64( r.h[0], 0 ), rj = vgetq_lane_f64( r.h[0], 1 );
    fp64 rk = vgetq_lane_f64( r.h[1], 0 ), rr = vgetq_lane_f64( r.h[1], 1 );
    fp64 vi = vgetq_lane_f64( v.h[0], 0 ), vj = vgetq_lane_f64( v.h[0], 1 );
    fp64 vk = vgetq_lane_f64( v.h[1], 0 );
    fp64 tx = helpers::fmsub( rj, vk, rk * vj );
    fp64 ty = helpers::fmsub( rk, vi, ri * vk );
    fp64 tz = helpers::fmsub( ri, vj, rj * vi );
    tx += tx;
    ty += ty;
    tz += tz;
    fp64 cx = helpers::fmsub( rj, tz, rk * ty );
    fp64 cy = helpers::fmsub( rk, tx, ri * tz );
    fp64 cz = helpers::fmsub( ri, ty, rj * tx );
    return neon::vec3_raw(
      neon::make_f64x2( helpers::fmadd( rr, tx, vi ) + cx, helpers::fmadd( rr, ty, vj ) + cy ),
      neon::make_f64x2( helpers::fmadd( rr, tz, vk ) + cz, 0.0 )
    );
  }

  inline quat sgn( const quat &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_u64() );
    return neon::quat_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx

namespace styx {

  namespace neon {
    inline mat2 mat2_rows( float64x2_t r0, float64x2_t r1 ) {
      mat2 r;
      r._m.h[0] = r0;
      r._m.h[1] = r1;
      return r;
    }

    // row * mat2: fma( r[0], m[0], r[1] * m[1] )
    inline float64x2_t mat2_row_mul( float64x2_t row, const mat2 &m ) {
      return vfmaq_laneq_f64( vmulq_laneq_f64( m._m.h[1], row, 1 ), m._m.h[0], row, 0 );
    }
  } // namespace neon

  inline mat2::mat2( fp64 v ) {
    _m.h[0] = vdupq_n_f64( v );
    _m.h[1] = _m.h[0];
  }
  inline mat2::mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 ) {
    _m.h[0] = neon::make_f64x2( m00, m01 );
    _m.h[1] = neon::make_f64x2( m10, m11 );
  }
  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }
  inline mat2::mat2( const float32x4_t &r0, const float32x4_t &r1 ) {
    _m.h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _m.h[1] = vcvt_f64_f32( vget_low_f32( r1 ) );
  }
  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _m.h[0] = o._m.h[0];
    _m.h[1] = o._m.h[1];
    return *this;
  }
  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _m.h[0] = vaddq_f64( _m.h[0], o._m.h[0] );
    _m.h[1] = vaddq_f64( _m.h[1], o._m.h[1] );
    return *this;
  }
  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _m.h[0] = vsubq_f64( _m.h[0], o._m.h[0] );
    _m.h[1] = vsubq_f64( _m.h[1], o._m.h[1] );
    return *this;
  }
  inline mat2 &mat2::operator*=( const mat2 &o ) {
    float64x2_t r0 = neon::mat2_row_mul( _m.h[0], o );
    float64x2_t r1 = neon::mat2_row_mul( _m.h[1], o );
    _m.h[0]        = r0;
    _m.h[1]        = r1;
    return *this;
  }
  inline mat2 &mat2::operator*=( fp64 o ) {
    _m.h[0] = vmulq_n_f64( _m.h[0], o );
    _m.h[1] = vmulq_n_f64( _m.h[1], o );
    return *this;
  }
  inline mat2 &mat2::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    _m.h[0]        = vdivq_f64( _m.h[0], oo );
    _m.h[1]        = vdivq_f64( _m.h[1], oo );
    return *this;
  }

  inline vec2 mat2::operator()( uint32 n ) const { return neon::vec2_xy( _m.h[n] ); }
  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1.0, 0.0, 0.0, 1.0 ); }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a._m.h[0], b._m.h[0] ), vceqq_f64( a._m.h[1], b._m.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat2 &a, const mat2 &b ) { return !( a == b ); }
  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2 operator-( const mat2 &m ) {
    return neon::mat2_rows( vnegq_f64( m._m.h[0] ), vnegq_f64( m._m.h[1] ) );
  }
  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vaddq_f64( a._m.h[0], b._m.h[0] ), vaddq_f64( a._m.h[1], b._m.h[1] ) );
  }
  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vsubq_f64( a._m.h[0], b._m.h[0] ), vsubq_f64( a._m.h[1], b._m.h[1] ) );
  }
  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( neon::mat2_row_mul( a._m.h[0], b ), neon::mat2_row_mul( a._m.h[1], b ) );
  }
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    return neon::vec2_xy( neon::mat2_row_mul( v.h[0], m ) );
  }
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    float64x2_t c0 = vzip1q_f64( m._m.h[0], m._m.h[1] );
    float64x2_t c1 = vzip2q_f64( m._m.h[0], m._m.h[1] );
    return neon::vec2_xy( vfmaq_laneq_f64( vmulq_laneq_f64( c1, v.h[0], 1 ), c0, v.h[0], 0 ) );
  }
  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return neon::mat2_rows( vmulq_n_f64( m._m.h[0], v ), vmulq_n_f64( m._m.h[1], v ) );
  }
  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }
  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::mat2_rows( vdivq_f64( m._m.h[0], ss ), vdivq_f64( m._m.h[1], ss ) );
  }

  inline mat2 transpose( const mat2 &m ) {
    return neon::mat2_rows(
      vzip1q_f64( m._m.h[0], m._m.h[1] ), vzip2q_f64( m._m.h[0], m._m.h[1] )
    );
  }
  inline fp64 determinant( const mat2 &m ) {
    return helpers::fmsub(
      vgetq_lane_f64( m._m.h[0], 0 ), vgetq_lane_f64( m._m.h[1], 1 ),
      vgetq_lane_f64( m._m.h[0], 1 ) * vgetq_lane_f64( m._m.h[1], 0 )
    );
  }
  inline mat2 inverse( const mat2 &m ) {
    float64x2_t det = vdupq_n_f64( determinant( m ) );
    float64x2_t a0  = neon::xor_f64( vzip2q_f64( m._m.h[1], m._m.h[0] ), neon::signs_hi_u64() ); // [ m11 -m01 ]
    float64x2_t a1  = neon::xor_f64( vzip1q_f64( m._m.h[1], m._m.h[0] ), neon::signs_lo_u64() ); // [ -m10 m00 ]
    return neon::mat2_rows( vdivq_f64( a0, det ), vdivq_f64( a1, det ) );
  }
  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vmulq_f64( a._m.h[0], b._m.h[0] ), vmulq_f64( a._m.h[1], b._m.h[1] ) );
  }

} // namespace styx

namespace styx {

  namespace neon {
    // Row * mat3: fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) )
    inline vec_union mat3_row_mul( float64x2_t r0, float64x2_t r1, const mat3 &b ) {
      vec_union out;
      float64x2_t s0 = vmulq_laneq_f64( b._r[1].h[0], r0, 1 );
      s0             = vfmaq_laneq_f64( s0, b._r[0].h[0], r0, 0 );
      out.h[0]       = vfmaq_laneq_f64( s0, b._r[2].h[0], r1, 0 );

      fp64 z = helpers::fmadd(
        vgetq_lane_f64( r1, 0 ), vgetq_lane_f64( b._r[2].h[1], 0 ),
        helpers::fmadd(
          vgetq_lane_f64( r0, 0 ), vgetq_lane_f64( b._r[0].h[1], 0 ),
          vgetq_lane_f64( r0, 1 ) * vgetq_lane_f64( b._r[1].h[1], 0 )
        )
      );
      out.h[1] = make_f64x2( z, 0.0 );
      return out;
    }
  } // namespace neon

  inline mat3::mat3( fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    float64x2_t s0 = neon::make_f64x2( s, 0.0 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = s0;
    }
  }

  // clang-format off
  inline mat3::mat3(
    fp64 m00, fp64 m01, fp64 m02,
    fp64 m10, fp64 m11, fp64 m12,
    fp64 m20, fp64 m21, fp64 m22
  ) {
    _r[0].h[0] = neon::make_f64x2( m00, m01 ); _r[0].h[1] = neon::make_f64x2( m02, 0.0 );
    _r[1].h[0] = neon::make_f64x2( m10, m11 ); _r[1].h[1] = neon::make_f64x2( m12, 0.0 );
    _r[2].h[0] = neon::make_f64x2( m20, m21 ); _r[2].h[1] = neon::make_f64x2( m22, 0.0 );
  }
  // clang-format on

  inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = r0.h[1];
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = r1.h[1];
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = r2.h[1];
  }
  inline mat3::mat3( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 ) {
    _r[0].h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _r[0].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r0 ) );
    _r[1].h[0] = vcvt_f64_f32( vget_low_f32( r1 ) );
    _r[1].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r1 ) );
    _r[2].h[0] = vcvt_f64_f32( vget_low_f32( r2 ) );
    _r[2].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r2 ) );
  }
  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = neon::zero_hi_f64( r0.h[1] );
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = neon::zero_hi_f64( r1.h[1] );
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = neon::zero_hi_f64( r2.h[1] );
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    VECMATH_CHECK_ALIGN( mat3 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
    return *this;
  }
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vaddq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vaddq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat3 &mat3::operator-=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vsubq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vsubq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat3 &mat3::operator*=( const mat3 &o ) {
    vec_union r0 = neon::mat3_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = neon::mat3_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = neon::mat3_row_mul( _r[2].h[0], _r[2].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    return *this;
  }
  inline mat3 &mat3::operator*=( fp64 o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], o );
      _r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( _r[i].h[1], 0 ) * o, 0.0 );
    }
    return *this;
  }
  inline mat3 &mat3::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vdivq_f64( _r[i].h[0], oo );
      _r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( _r[i].h[1], 0 ) / o, 0.0 );
    }
    return *this;
  }

  inline vec3 mat3::operator()( uint32 n ) const { return neon::vec3_raw( _r[n].h[0], _r[n].h[1] ); }
  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3 mat3::identity() { return mat3( 1, 0, 0, 0, 1, 0, 0, 0, 1 ); }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    uint64x2_t eq = vdupq_n_u64( 0xFFFFFFFFFFFFFFFFull );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[0], b._r[i].h[0] ) );
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat3 &a, const mat3 &b ) { return !( a == b ); }
  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vnegq_f64( m._r[i].h[0] );
      r._r[i].h[1] = neon::xor_f64( m._r[i].h[1], neon::signs_lo_u64() );
    }
    return r;
  }
  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vaddq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vaddq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vsubq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vsubq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0] = neon::mat3_row_mul( a._r[0].h[0], a._r[0].h[1], b );
    r._r[1] = neon::mat3_row_mul( a._r[1].h[0], a._r[1].h[1], b );
    r._r[2] = neon::mat3_row_mul( a._r[2].h[0], a._r[2].h[1], b );
    return r;
  }
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec_union u = neon::mat3_row_mul( v.h[0], v.h[1], m );
    return neon::vec3_raw( u.h[0], u.h[1] );
  }
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    float64x2_t c0_01 = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    float64x2_t c1_01 = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    float64x2_t c2_01 = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    float64x2_t xy    = vmulq_laneq_f64( c1_01, v.h[0], 1 );
    xy                = vfmaq_laneq_f64( xy, c0_01, v.h[0], 0 );
    xy                = vfmaq_laneq_f64( xy, c2_01, v.h[1], 0 );
    fp64 z            = helpers::fmadd(
      vgetq_lane_f64( m._r[2].h[1], 0 ), vgetq_lane_f64( v.h[1], 0 ),
      helpers::fmadd(
        vgetq_lane_f64( m._r[2].h[0], 0 ), vgetq_lane_f64( v.h[0], 0 ),
        vgetq_lane_f64( m._r[2].h[0], 1 ) * vgetq_lane_f64( v.h[0], 1 )
      )
    );
    return neon::vec3_raw( xy, neon::make_f64x2( z, 0.0 ) );
  }
  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vmulq_n_f64( m._r[i].h[0], v );
      r._r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( m._r[i].h[1], 0 ) * v, 0.0 );
    }
    return r;
  }
  inline mat3 operator*( const fp64 v, const mat3 &m ) { return m * v; }
  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    float64x2_t ss = vdupq_n_f64( s );
    mat3        r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vdivq_f64( m._r[i].h[0], ss );
      r._r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( m._r[i].h[1], 0 ) / s, 0.0 );
    }
    return r;
  }

  inline mat3 transpose( const mat3 &m ) {
    float64x2_t z = vdupq_n_f64( 0.0 );
    mat3        r;
    r._r[0].h[0] = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    r._r[0].h[1] = neon::zero_hi_f64( m._r[2].h[0] );        // [ m20 0   ]
    r._r[1].h[0] = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    r._r[1].h[1] = vzip2q_f64( m._r[2].h[0], z );            // [ m21 0   ]
    r._r[2].h[0] = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    r._r[2].h[1] = m._r[2].h[1];                             // [ m22 0   ]
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
    fp64 a = m._r[0].x, b = m._r[0].y, c = m._r[0].z;
    fp64 d = m._r[1].x, e = m._r[1].y, f = m._r[1].z;
    fp64 g = m._r[2].x, h = m._r[2].y, i = m._r[2].z;
    fp64 s = helpers::fmadd( a * e, i, b * f * g );
    s      = helpers::fmadd( c * d, h, s );
    s      = helpers::fnmadd( c * e, g, s );
    s      = helpers::fnmadd( b * d, i, s );
    return helpers::fnmadd( a * f, h, s );
    // clang-format on
  }

  inline mat3 inverse( const mat3 &m ) {
    float64x2_t z    = vdupq_n_f64( 0.0 );
    vec3        x0   = neon::vec3_raw( vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ), neon::zero_hi_f64( m._r[2].h[0] ) );
    vec3        x1   = neon::vec3_raw( vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ), vzip2q_f64( m._r[2].h[0], z ) );
    vec3        x2   = neon::vec3_raw( vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ), m._r[2].h[1] );
    vec3        c0   = cross( x1, x2 );
    vec3        c1   = cross( x2, x0 );
    vec3        c2   = cross( x0, x1 );
    fp64        d    = dot( x0, c0 );
    float64x2_t det  = vdupq_n_f64( d );
    mat3        r;
    r._r[0].h[0] = vdivq_f64( c0.h[0], det );
    r._r[0].h[1] = neon::make_f64x2( vgetq_lane_f64( c0.h[1], 0 ) / d, 0.0 );
    r._r[1].h[0] = vdivq_f64( c1.h[0], det );
    r._r[1].h[1] = neon::make_f64x2( vgetq_lane_f64( c1.h[1], 0 ) / d, 0.0 );
    r._r[2].h[0] = vdivq_f64( c2.h[0], det );
    r._r[2].h[1] = neon::make_f64x2( vgetq_lane_f64( c2.h[1], 0 ) / d, 0.0 );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vmulq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vmulq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }

} // namespace styx

namespace styx {

  namespace neon {
    // Row * mat4: fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ) )
    inline vec_union mat4_row_mul( float64x2_t r0, float64x2_t r1, const mat4 &b ) {
      vec_union out;
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        float64x2_t s = vmulq_laneq_f64( b._r[1].h[k], r0, 1 );
        s             = vfmaq_laneq_f64( s, b._r[0].h[k], r0, 0 );
        s             = vfmaq_laneq_f64( s, b._r[2].h[k], r1, 0 );
        out.h[k]      = vfmaq_laneq_f64( s, b._r[3].h[k], r1, 1 );
      }
      return out;
    }

    // 2x2 double block stored as two rows [ x0 x1 ], [ x2 x3 ].
    struct m2d {
      float64x2_t r0, r1;
    };

    // adjugate(a) * b = [ fmsub(a3, b0, a1*b2)  fmsub(a3, b1, a1*b3) ;
    //                     fmsub(a0, b2, a2*b0)  fmsub(a0, b3, a2*b1) ]
    inline m2d m2d_adj_mul( m2d a, m2d b ) {
      m2d o;
      o.r0 = vfmaq_laneq_f64( vmulq_laneq_f64( vnegq_f64( b.r1 ), a.r0, 1 ), b.r0, a.r1, 1 );
      o.r1 = vfmaq_laneq_f64( vmulq_laneq_f64( vnegq_f64( b.r0 ), a.r1, 0 ), b.r1, a.r0, 0 );
      return o;
    }

    // a * b = [ fma(a0, b0, a1*b2)  fma(a1, b3, a0*b1) ;
    //           fma(a2, b0, a3*b2)  fma(a3, b3, a2*b1) ]
    inline m2d m2d_mul( m2d a, m2d b ) {
      float64x2_t b03 = vzip1q_f64( b.r0, swap_f64( b.r1 ) ); // [ b0 b3 ]
      float64x2_t b21 = vzip1q_f64( b.r1, swap_f64( b.r0 ) ); // [ b2 b1 ]
      m2d         o;
      o.r0 = vfmaq_f64( vmulq_f64( swap_f64( a.r0 ), b21 ), a.r0, b03 );
      o.r1 = vfmaq_f64( vmulq_f64( swap_f64( a.r1 ), b21 ), a.r1, b03 );
      return o;
    }

    // a * adjugate(b) = [ fmsub(a0, b3, a1*b2)  fmsub(a1, b0, a0*b1) ;
    //                     fmsub(a2, b3, a3*b2)  fmsub(a3, b0, a2*b1) ]
    inline m2d m2d_mul_adj( m2d a, m2d b ) {
      float64x2_t b30 = vzip2q_f64( b.r1, swap_f64( b.r0 ) );             // [ b3 b0 ]
      float64x2_t b21 = vnegq_f64( vzip1q_f64( b.r1, swap_f64( b.r0 ) ) ); // [ -b2 -b1 ]
      m2d         o;
      o.r0 = vfmaq_f64( vmulq_f64( swap_f64( a.r0 ), b21 ), a.r0, b30 );
      o.r1 = vfmaq_f64( vmulq_f64( swap_f64( a.r1 ), b21 ), a.r1, b30 );
      return o;
    }
  } // namespace neon

  inline mat4::mat4( fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = ss;
    }
  }

  // clang-format off
  inline mat4::mat4(
    fp64 m00, fp64 m01, fp64 m02, fp64 m03,
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23,
    fp64 m30, fp64 m31, fp64 m32, fp64 m33
  ) {
    _r[0].h[0] = neon::make_f64x2( m00, m01 ); _r[0].h[1] = neon::make_f64x2( m02, m03 );
    _r[1].h[0] = neon::make_f64x2( m10, m11 ); _r[1].h[1] = neon::make_f64x2( m12, m13 );
    _r[2].h[0] = neon::make_f64x2( m20, m21 ); _r[2].h[1] = neon::make_f64x2( m22, m23 );
    _r[3].h[0] = neon::make_f64x2( m30, m31 ); _r[3].h[1] = neon::make_f64x2( m32, m33 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  inline mat4::mat4(
    const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
  ) {
    _r[0].h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _r[0].h[1] = vcvt_high_f64_f32( r0 );
    _r[1].h[0] = vcvt_f64_f32( vget_low_f32( r1 ) );
    _r[1].h[1] = vcvt_high_f64_f32( r1 );
    _r[2].h[0] = vcvt_f64_f32( vget_low_f32( r2 ) );
    _r[2].h[1] = vcvt_high_f64_f32( r2 );
    _r[3].h[0] = vcvt_f64_f32( vget_low_f32( r3 ) );
    _r[3].h[1] = vcvt_high_f64_f32( r3 );
  }
  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
    return *this;
  }
  inline mat4 &mat4::operator+=( const mat4 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vaddq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vaddq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat4 &mat4::operator-=( const mat4 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vsubq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vsubq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat4 &mat4::operator*=( const mat4 &o ) {
    vec_union r0 = neon::mat4_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = neon::mat4_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = neon::mat4_row_mul( _r[2].h[0], _r[2].h[1], o );
    vec_union r3 = neon::mat4_row_mul( _r[3].h[0], _r[3].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    _r[3]        = r3;
    return *this;
  }
  inline mat4 &mat4::operator*=( fp64 o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], o );
      _r[i].h[1] = vmulq_n_f64( _r[i].h[1], o );
    }
    return *this;
  }
  inline mat4 &mat4::operator/=( fp64 o ) {
    fp64 inv = 1.0 / o;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], inv );
      _r[i].h[1] = vmulq_n_f64( _r[i].h[1], inv );
    }
    return *this;
  }

  inline vec4 mat4::operator()( uint32 n ) const { return neon::vec4_raw( _r[n].h[0], _r[n].h[1] ); }
  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    // clang-format off
    return mat4(
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1
    );
    // clang-format on
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    uint64x2_t eq = vdupq_n_u64( 0xFFFFFFFFFFFFFFFFull );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[0], b._r[i].h[0] ) );
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat4 &a, const mat4 &b ) { return !( a == b ); }
  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }
  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vnegq_f64( m._r[i].h[0] );
      r._r[i].h[1] = vnegq_f64( m._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vaddq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vaddq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vsubq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vsubq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i] = neon::mat4_row_mul( a._r[i].h[0], a._r[i].h[1], b );
    }
    return r;
  }
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec_union u = neon::mat4_row_mul( v.h[0], v.h[1], m );
    return neon::vec4_raw( u.h[0], u.h[1] );
  }
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    float64x2_t c0_01 = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    float64x2_t c1_01 = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    float64x2_t c2_01 = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    float64x2_t c3_01 = vzip2q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m03 m13 ]
    float64x2_t lo    = vmulq_laneq_f64( c1_01, v.h[0], 1 );
    lo                = vfmaq_laneq_f64( lo, c0_01, v.h[0], 0 );
    lo                = vfmaq_laneq_f64( lo, c2_01, v.h[1], 0 );
    lo                = vfmaq_laneq_f64( lo, c3_01, v.h[1], 1 );

    float64x2_t c0_23 = vzip1q_f64( m._r[2].h[0], m._r[3].h[0] ); // [ m20 m30 ]
    float64x2_t c1_23 = vzip2q_f64( m._r[2].h[0], m._r[3].h[0] ); // [ m21 m31 ]
    float64x2_t c2_23 = vzip1q_f64( m._r[2].h[1], m._r[3].h[1] ); // [ m22 m32 ]
    float64x2_t c3_23 = vzip2q_f64( m._r[2].h[1], m._r[3].h[1] ); // [ m23 m33 ]
    float64x2_t hi    = vmulq_laneq_f64( c1_23, v.h[0], 1 );
    hi                = vfmaq_laneq_f64( hi, c0_23, v.h[0], 0 );
    hi                = vfmaq_laneq_f64( hi, c2_23, v.h[1], 0 );
    hi                = vfmaq_laneq_f64( hi, c3_23, v.h[1], 1 );
    return neon::vec4_raw( lo, hi );
  }
  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vmulq_n_f64( m._r[i].h[0], v );
      r._r[i].h[1] = vmulq_n_f64( m._r[i].h[1], v );
    }
    return r;
  }
  inline mat4 operator*( const fp64 v, const mat4 &m ) { return m * v; }
  inline mat4 operator/( const mat4 &m, const fp64 &s ) { return m * ( 1.0 / s ); }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 k = 0; k < 2; ++k ) {
      r._r[2 * k].h[0]     = vzip1q_f64( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k].h[1]     = vzip1q_f64( m._r[2].h[k], m._r[3].h[k] );
      r._r[2 * k + 1].h[0] = vzip2q_f64( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k + 1].h[1] = vzip2q_f64( m._r[2].h[k], m._r[3].h[k] );
    }
    return r;
  }

  // Exact Laplace expansion along rows 0 and 1, matching scalar FMA order bit for bit.
  inline fp64 determinant( const mat4 &m ) {
    const float64x2_t r0l = m._r[0].h[0], r0h = m._r[0].h[1];
    const float64x2_t r1l = m._r[1].h[0], r1h = m._r[1].h[1];
    const float64x2_t r2l = m._r[2].h[0], r2h = m._r[2].h[1];
    const float64x2_t r3l = m._r[3].h[0], r3h = m._r[3].h[1];

    float64x2_t r0rl = vextq_f64( r0l, r0h, 1 ), r0rh = vextq_f64( r0h, r0l, 1 );
    float64x2_t r1rl = vextq_f64( r1l, r1h, 1 ), r1rh = vextq_f64( r1h, r1l, 1 );
    float64x2_t r2rl = vextq_f64( r2l, r2h, 1 ), r2rh = vextq_f64( r2h, r2l, 1 );
    float64x2_t r3rl = vextq_f64( r3l, r3h, 1 ), r3rh = vextq_f64( r3h, r3l, 1 );

    float64x2_t al = neon::mul_sub_f64( r0l, r1rl, vmulq_f64( r0rl, r1l ) ); // [ a01 a12 ]
    float64x2_t ah = neon::mul_sub_f64( r0h, r1rh, vmulq_f64( r0rh, r1h ) ); // [ a23 a30 ]
    float64x2_t bl = neon::mul_sub_f64( r2l, r3rl, vmulq_f64( r2rl, r3l ) ); // [ b01 b12 ]
    float64x2_t bh = neon::mul_sub_f64( r2h, r3rh, vmulq_f64( r2rh, r3h ) ); // [ b23 b30 ]
    float64x2_t ca = neon::mul_sub_f64( r0l, r1h, vmulq_f64( r0h, r1l ) );   // [ a02 a13 ]
    float64x2_t cb = neon::mul_sub_f64( r2l, r3h, vmulq_f64( r2h, r3l ) );   // [ b02 b13 ]

    float64x2_t bh_neg = neon::xor_f64( bh, neon::signs_hi_u64() ); // [ b23 -b30 ]
    float64x2_t bl_neg = neon::xor_f64( bl, neon::signs_hi_u64() ); // [ b01 -b12 ]
    float64x2_t cc     = vmulq_f64( ca, neon::swap_f64( cb ) );     // [ a02*b13 a13*b02 ]
    float64x2_t s      = neon::mul_sub_f64( al, bh_neg, cc );       // [ s0 s1 ]
    float64x2_t t      = vfmaq_f64( s, ah, bl_neg );                // [ s02 s13 ]
    return vgetq_lane_f64( t, 0 ) + vgetq_lane_f64( t, 1 );
  }

  // Exact 2x2 block inverse matching scalar FMA order bit for bit.
  inline mat4 inverse( const mat4 &m ) {
    const neon::m2d A = { m._r[0].h[0], m._r[1].h[0] };
    const neon::m2d B = { m._r[0].h[1], m._r[1].h[1] };
    const neon::m2d C = { m._r[2].h[0], m._r[3].h[0] };
    const neon::m2d D = { m._r[2].h[1], m._r[3].h[1] };

    float64x2_t det_ab = neon::mul_sub_f64(
      vzip1q_f64( A.r0, B.r0 ), vzip2q_f64( A.r1, B.r1 ),
      vmulq_f64( vzip2q_f64( A.r0, B.r0 ), vzip1q_f64( A.r1, B.r1 ) )
    ); // [ |A| |B| ]
    float64x2_t det_cd = neon::mul_sub_f64(
      vzip1q_f64( C.r0, D.r0 ), vzip2q_f64( C.r1, D.r1 ),
      vmulq_f64( vzip2q_f64( C.r0, D.r0 ), vzip1q_f64( C.r1, D.r1 ) )
    ); // [ |C| |D| ]

    neon::m2d DC  = neon::m2d_adj_mul( D, C );
    neon::m2d AB  = neon::m2d_adj_mul( A, B );
    neon::m2d BDC = neon::m2d_mul( B, DC );
    neon::m2d DAB = neon::m2d_mul_adj( D, AB );
    neon::m2d ADC = neon::m2d_mul_adj( A, DC );
    neon::m2d CAB = neon::m2d_mul( C, AB );

    neon::m2d X = {
      vfmaq_laneq_f64( vnegq_f64( BDC.r0 ), A.r0, det_cd, 1 ),
      vfmaq_laneq_f64( vnegq_f64( BDC.r1 ), A.r1, det_cd, 1 )
    };
    neon::m2d Y = {
      vfmaq_laneq_f64( vnegq_f64( DAB.r0 ), C.r0, det_ab, 1 ),
      vfmaq_laneq_f64( vnegq_f64( DAB.r1 ), C.r1, det_ab, 1 )
    };
    neon::m2d Z = {
      vfmaq_laneq_f64( vnegq_f64( ADC.r0 ), B.r0, det_cd, 0 ),
      vfmaq_laneq_f64( vnegq_f64( ADC.r1 ), B.r1, det_cd, 0 )
    };
    neon::m2d W = {
      vfmaq_laneq_f64( vnegq_f64( CAB.r0 ), D.r0, det_ab, 0 ),
      vfmaq_laneq_f64( vnegq_f64( CAB.r1 ), D.r1, det_ab, 0 )
    };

    // |M| = fmsub( a0, x3, a1 * x2 ) + fmsub( b0, z3, b1 * z2 )
    float64x2_t a0b0 = vzip1q_f64( A.r0, B.r0 );
    float64x2_t a1b1 = vzip2q_f64( A.r0, B.r0 );
    float64x2_t x2z2 = vzip1q_f64( X.r1, Z.r1 );
    float64x2_t x3z3 = vzip2q_f64( X.r1, Z.r1 );
    float64x2_t dm   = neon::mul_sub_f64( a0b0, x3z3, vmulq_f64( a1b1, x2z2 ) );
    fp64        inv  = 1.0 / ( vgetq_lane_f64( dm, 0 ) + vgetq_lane_f64( dm, 1 ) );

    mat4 r;
    r._r[0].h[0] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( X.r1, X.r0 ), neon::signs_hi_u64() ), inv );
    r._r[0].h[1] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( Y.r1, Y.r0 ), neon::signs_hi_u64() ), inv );
    r._r[1].h[0] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( X.r1, X.r0 ), neon::signs_lo_u64() ), inv );
    r._r[1].h[1] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( Y.r1, Y.r0 ), neon::signs_lo_u64() ), inv );
    r._r[2].h[0] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( Z.r1, Z.r0 ), neon::signs_hi_u64() ), inv );
    r._r[2].h[1] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( W.r1, W.r0 ), neon::signs_hi_u64() ), inv );
    r._r[3].h[0] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( Z.r1, Z.r0 ), neon::signs_lo_u64() ), inv );
    r._r[3].h[1] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( W.r1, W.r0 ), neon::signs_lo_u64() ), inv );
    return r;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vmulq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vmulq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }

} // namespace styx
#else

// mat2 (double) in the scalar build: the four elements a[2 * row + col], one at a time.

namespace styx {

  // clang-format off
  inline mat2::mat2( fp64 s ) {
    _m.a[0] = s; _m.a[1] = s;
    _m.a[2] = s; _m.a[3] = s;
  }

  inline mat2::mat2(
    fp64 m00, fp64 m01,
    fp64 m10, fp64 m11
  ) {
    _m.a[0] = m00; _m.a[1] = m01;
    _m.a[2] = m10; _m.a[3] = m11;
  }

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.a[0] = r0.x; _m.a[1] = r0.y;
    _m.a[2] = r1.x; _m.a[3] = r1.y;
  }


  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.a[0] = r0.a[0]; _m.a[1] = r0.a[1];
    _m.a[2] = r1.a[0]; _m.a[3] = r1.a[1];
  }
  // clang-format on

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] = o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator+=( const mat2 &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] += o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] -= o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] *= o;
    }
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] /= o;
    }
    return *this;
  }

  inline vec2 mat2::operator()( uint32 n ) const { return vec2( _m.a[2 * n], _m.a[2 * n + 1] ); }

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._m.a[0] == b._m.a[0] && a._m.a[1] == b._m.a[1] && a._m.a[2] == b._m.a[2] &&
           a._m.a[3] == b._m.a[3];
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._m.a[0] != b._m.a[0] || a._m.a[1] != b._m.a[1] || a._m.a[2] != b._m.a[2] ||
           a._m.a[3] != b._m.a[3];
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2 operator-( const mat2 &m ) {
    return mat2( -m._m.a[0], -m._m.a[1], -m._m.a[2], -m._m.a[3] );
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] + b._m.a[0], a._m.a[1] + b._m.a[1], a._m.a[2] + b._m.a[2], a._m.a[3] + b._m.a[3]
    );
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] - b._m.a[0], a._m.a[1] - b._m.a[1], a._m.a[2] - b._m.a[2], a._m.a[3] - b._m.a[3]
    );
  }

  // Element ( i, j ) is fmadd( a[i][0], b[0][j], a[i][1] b[1][j] ).
  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    // clang-format off
    return mat2(
      helpers::fmadd( a._m.a[0], b._m.a[0], a._m.a[1] * b._m.a[2] ), helpers::fmadd( a._m.a[0], b._m.a[1], a._m.a[1] * b._m.a[3] ),
      helpers::fmadd( a._m.a[2], b._m.a[0], a._m.a[3] * b._m.a[2] ), helpers::fmadd( a._m.a[2], b._m.a[1], a._m.a[3] * b._m.a[3] )
    );
    // clang-format on
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    return vec2(
      helpers::fmadd( v.x, m._m.a[0], v.y * m._m.a[2] ),
      helpers::fmadd( v.x, m._m.a[1], v.y * m._m.a[3] )
    );
  }

  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    return vec2(
      helpers::fmadd( m._m.a[0], v.x, m._m.a[1] * v.y ),
      helpers::fmadd( m._m.a[2], v.x, m._m.a[3] * v.y )
    );
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._m.a[0] * v, m._m.a[1] * v, m._m.a[2] * v, m._m.a[3] * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._m.a[0] / s, m._m.a[1] / s, m._m.a[2] / s, m._m.a[3] / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    return mat2( m._m.a[0], m._m.a[2], m._m.a[1], m._m.a[3] );
  }

  inline fp64 determinant( const mat2 &m ) {
    return helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
  }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
    return mat2( m._m.a[3], -m._m.a[1], -m._m.a[2], m._m.a[0] ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] * b._m.a[0], a._m.a[1] * b._m.a[1], a._m.a[2] * b._m.a[2], a._m.a[3] * b._m.a[3]
    );
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat3::mat3( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on


  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0]   = r0;
    _r[0].w = 0;
    _r[1]   = r1;
    _r[1].w = 0;
    _r[2]   = r2;
    _r[2].w = 0;
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    VECMATH_CHECK_ALIGN( mat3 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3 &mat3::operator+=( const mat3 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3 &mat3::operator-=( const mat3 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    mat3 r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          _r[i].a[2], o._r[2].a[j],
          helpers::fmadd( _r[i].a[0], o._r[0].a[j], _r[i].a[1] * o._r[1].a[j] )
        );
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3 & mat3::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3 & mat3::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3 mat3::operator()( uint32 n ) const { return *( (const vec3 *)&_r[n] ); }

  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {

    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          a._r[i].a[2], b._r[2].a[j],
          helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] )
        );
      }
    }
    return r;
  }

  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec3 r;
    r.x = helpers::fmadd( v.z, m._r[2].x, helpers::fmadd( v.x, m._r[0].x, v.y * m._r[1].x ) );
    r.y = helpers::fmadd( v.z, m._r[2].y, helpers::fmadd( v.x, m._r[0].y, v.y * m._r[1].y ) );
    r.z = helpers::fmadd( v.z, m._r[2].z, helpers::fmadd( v.x, m._r[0].z, v.y * m._r[1].z ) );
    r.w = 0;
    return r;
  }

  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    vec3 r;
    r.x = helpers::fmadd( m._r[0].z, v.z, helpers::fmadd( m._r[0].x, v.x, m._r[0].y * v.y ) );
    r.y = helpers::fmadd( m._r[1].z, v.z, helpers::fmadd( m._r[1].x, v.x, m._r[1].y * v.y ) );
    r.z = helpers::fmadd( m._r[2].z, v.z, helpers::fmadd( m._r[2].x, v.x, m._r[2].y * v.y ) );
    r.w = 0;
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    return mat3(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) {
    return mat3(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    // clang-format off
      return mat3(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3 transpose( const mat3 &m ) {
    mat3 r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // return dot( vec3( m._r[0].s ), cross( vec3( m._r[1].s ), vec3( m._r[2].s ) ) );
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      fp64 s = helpers::fmadd( a*e, i, b*f*g );
      s = helpers::fmadd( c*d, h, s );
      s = helpers::fnmadd( c*e, g, s );
      s = helpers::fnmadd( b*d, i, s );
      return helpers::fnmadd( a*f, h, s );
    // clang-format on
  }

  inline mat3 inverse( const mat3 &m ) {
    vec3 x0  = vec3( m._r[0].x, m._r[1].x, m._r[2].x );
    vec3 x1  = vec3( m._r[0].y, m._r[1].y, m._r[2].y );
    vec3 x2  = vec3( m._r[0].z, m._r[1].z, m._r[2].z );
    fp64 det = dot( x0, cross( x1, x2 ) );
    return mat3( cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) ) / det;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    // clang-format off
      return mat3(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx

namespace styx {

  // clang-format off
    inline mat4::mat4(fp64 s){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4::mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4::mat4(const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
    }
  // clang-format on

  // clang-format off
  inline mat4::mat4(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  // clang-format on

  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator += (const mat4 &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4 & mat4::operator -= (const mat4 &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4 & mat4::operator/=(fp64 o) {
      fp64 s = 1/o;
      _r[0].x *= s; _r[0].y *= s; _r[0].z *= s; _r[0].w *= s;
      _r[1].x *= s; _r[1].y *= s; _r[1].z *= s; _r[1].w *= s;
      _r[2].x *= s; _r[2].y *= s; _r[2].z *= s; _r[2].w *= s;
      _r[3].x *= s; _r[3].y *= s; _r[3].z *= s; _r[3].w *= s;
      return *this;
    }
  // clang-format on

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }

  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    r._r[3].w = 1;
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
           a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
           a._r[3].w == b._r[3].w;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
           a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
           a._r[3].w != b._r[3].w;
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  // Element ( i, j ) is fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ) with ak = a( i, k ) and
  // bk = b( k, j ), the form the SIMD code fuses in, as mat4f. Without FMA it is
  // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3.
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        fp64 s       = helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] );
        s            = helpers::fmadd( a._r[i].a[2], b._r[2].a[j], s );
        r._r[i].a[j] = helpers::fmadd( a._r[i].a[3], b._r[3].a[j], s );
      }
    }
    return r;
  }

  // Element j of v * m is fma( v3, m3j, fma( v2, m2j, fma( v0, m0j, v1 m1j ) ) ), the form of
  // a * b; without FMA ( ( v0 m0j + v1 m1j ) + v2 m2j ) + v3 m3j.
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec4 r;
    for( uint32 j = 0; j < 4; ++j ) {
      fp64 s = helpers::fmadd( v.x, m._r[0].a[j], v.y * m._r[1].a[j] );
      s      = helpers::fmadd( v.z, m._r[2].a[j], s );
      r.a[j] = helpers::fmadd( v.w, m._r[3].a[j], s );
    }
    return r;
  }

  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ), the same form.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      fp64 s = helpers::fmadd( m._r[i].x, v.x, m._r[i].y * v.y );
      s      = helpers::fmadd( m._r[i].z, v.z, s );
      r.a[i] = helpers::fmadd( m._r[i].w, v.w, s );
    }
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    // clang-format off
      return mat4(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    // clang-format off
      return mat4(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    // clang-format off
      fp64 n = 1/s;
      return mat4(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
    // clang-format on
  }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  // Laplace expansion along rows 0 and 1: with aij the 2x2 minor of rows 0, 1 in columns i, j and
  // bij the same for rows 2, 3,
  //   |M| = ( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 )
  // in the order the SIMD code adds them. With FMA each minor is fmsub( m0i, m1j, m0j m1i ), and
  // the two halves are fma( a23, b01, fmsub( a01, b23, a02 b13 ) ) and the same for the second
  // (more accurate than fusing less, explorations/fma).
  // a03 and b03 are written as -a30 and -b30, as the SIMD code gets them from the rows rotated by
  // one: the same value, but a minor that is exactly 0 is +0 both ways, so the sign of a zero
  // determinant would differ.
  inline fp64 determinant( const mat4 &m ) {
    // clang-format off
    fp64 m00 = m._r[0].x, m01 = m._r[0].y, m02 = m._r[0].z, m03 = m._r[0].w;
    fp64 m10 = m._r[1].x, m11 = m._r[1].y, m12 = m._r[1].z, m13 = m._r[1].w;
    fp64 m20 = m._r[2].x, m21 = m._r[2].y, m22 = m._r[2].z, m23 = m._r[2].w;
    fp64 m30 = m._r[3].x, m31 = m._r[3].y, m32 = m._r[3].z, m33 = m._r[3].w;
    // clang-format on
    fp64 a01 = helpers::fmsub( m00, m11, m01 * m10 );
    fp64 a12 = helpers::fmsub( m01, m12, m02 * m11 );
    fp64 a23 = helpers::fmsub( m02, m13, m03 * m12 );
    fp64 a30 = helpers::fmsub( m03, m10, m00 * m13 );
    fp64 a02 = helpers::fmsub( m00, m12, m02 * m10 );
    fp64 a13 = helpers::fmsub( m01, m13, m03 * m11 );
    fp64 b01 = helpers::fmsub( m20, m31, m21 * m30 );
    fp64 b12 = helpers::fmsub( m21, m32, m22 * m31 );
    fp64 b23 = helpers::fmsub( m22, m33, m23 * m32 );
    fp64 b30 = helpers::fmsub( m23, m30, m20 * m33 );
    fp64 b02 = helpers::fmsub( m20, m32, m22 * m30 );
    fp64 b13 = helpers::fmsub( m21, m33, m23 * m31 );
    fp64 s0  = helpers::fmsub( a01, b23, a02 * b13 );
    fp64 s1  = helpers::fmsub( a12, -b30, a13 * b02 );
    return helpers::fmadd( a23, b01, s0 ) + helpers::fmadd( a30, -b12, s1 );
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019), the formula every level computes: with M = [ A B ; C D ] in 2x2 blocks,
  // # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // A 2x2 block X is [ x0 x1 ; x2 x3 ] and X# = [ x3 -x1 ; -x2 x0 ]. |M| is the expansion along
  // row 0 with the adjugate's first column: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) )
  // rounds to exactly 0 far more often for nearly singular float matrices
  // (explorations/mat4_inverse).
  // With FMA every a b - c d and a b + c d fuses its first product, in the order of the SIMD
  // lanes (x1 = |D| a1 - ( b1 dc3 + b0 dc1 ), so b1 dc3 is fused), and each block element
  // |D| a0 - ( .. ) is fmsub( |D|, a0, .. ).
  inline mat4 inverse( const mat4 &m ) {
    // clang-format off
    fp64 a0 = m._r[0].x, a1 = m._r[0].y, b0 = m._r[0].z, b1 = m._r[0].w;
    fp64 a2 = m._r[1].x, a3 = m._r[1].y, b2 = m._r[1].z, b3 = m._r[1].w;
    fp64 c0 = m._r[2].x, c1 = m._r[2].y, d0 = m._r[2].z, d1 = m._r[2].w;
    fp64 c2 = m._r[3].x, c3 = m._r[3].y, d2 = m._r[3].z, d3 = m._r[3].w;
    // clang-format on
    fp64 det_a = helpers::fmsub( a0, a3, a1 * a2 );
    fp64 det_b = helpers::fmsub( b0, b3, b1 * b2 );
    fp64 det_c = helpers::fmsub( c0, c3, c1 * c2 );
    fp64 det_d = helpers::fmsub( d0, d3, d1 * d2 );
    // D#C and A#B
    fp64 dc0 = helpers::fmsub( d3, c0, d1 * c2 );
    fp64 dc1 = helpers::fmsub( d3, c1, d1 * c3 );
    fp64 dc2 = helpers::fmsub( d0, c2, d2 * c0 );
    fp64 dc3 = helpers::fmsub( d0, c3, d2 * c1 );
    fp64 ab0 = helpers::fmsub( a3, b0, a1 * b2 );
    fp64 ab1 = helpers::fmsub( a3, b1, a1 * b3 );
    fp64 ab2 = helpers::fmsub( a0, b2, a2 * b0 );
    fp64 ab3 = helpers::fmsub( a0, b3, a2 * b1 );
    // X = |D|A - B(D#C), Y = |B|C - D(A#B)#, Z = |C|B - A(D#C)#, W = |A|D - C(A#B)
    fp64 x0 = helpers::fmsub( det_d, a0, helpers::fmadd( b0, dc0, b1 * dc2 ) );
    fp64 x1 = helpers::fmsub( det_d, a1, helpers::fmadd( b1, dc3, b0 * dc1 ) );
    fp64 x2 = helpers::fmsub( det_d, a2, helpers::fmadd( b2, dc0, b3 * dc2 ) );
    fp64 x3 = helpers::fmsub( det_d, a3, helpers::fmadd( b3, dc3, b2 * dc1 ) );
    fp64 y0 = helpers::fmsub( det_b, c0, helpers::fmsub( d0, ab3, d1 * ab2 ) );
    fp64 y1 = helpers::fmsub( det_b, c1, helpers::fmsub( d1, ab0, d0 * ab1 ) );
    fp64 y2 = helpers::fmsub( det_b, c2, helpers::fmsub( d2, ab3, d3 * ab2 ) );
    fp64 y3 = helpers::fmsub( det_b, c3, helpers::fmsub( d3, ab0, d2 * ab1 ) );
    fp64 z0 = helpers::fmsub( det_c, b0, helpers::fmsub( a0, dc3, a1 * dc2 ) );
    fp64 z1 = helpers::fmsub( det_c, b1, helpers::fmsub( a1, dc0, a0 * dc1 ) );
    fp64 z2 = helpers::fmsub( det_c, b2, helpers::fmsub( a2, dc3, a3 * dc2 ) );
    fp64 z3 = helpers::fmsub( det_c, b3, helpers::fmsub( a3, dc0, a2 * dc1 ) );
    fp64 w0 = helpers::fmsub( det_a, d0, helpers::fmadd( c0, ab0, c1 * ab2 ) );
    fp64 w1 = helpers::fmsub( det_a, d1, helpers::fmadd( c1, ab3, c0 * ab1 ) );
    fp64 w2 = helpers::fmsub( det_a, d2, helpers::fmadd( c2, ab0, c3 * ab2 ) );
    fp64 w3 = helpers::fmsub( det_a, d3, helpers::fmadd( c3, ab3, c2 * ab1 ) );
    // |M| = row 0 . the adjugate's column 0, which is [ x3 -x2 z3 -z2 ]
    fp64 r = 1.0 / ( helpers::fmsub( a0, x3, a1 * x2 ) + helpers::fmsub( b0, z3, b1 * z2 ) );
    // clang-format off
    return mat4(
       x3 * r, -x1 * r,  y3 * r, -y1 * r,
      -x2 * r,  x0 * r, -y2 * r,  y0 * r,
       z3 * r, -z1 * r,  w3 * r, -w1 * r,
      -z2 * r,  z0 * r, -w2 * r,  w0 * r
    );
    // clang-format on
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
      }
    }
    return r;
  }

} // namespace styx

#include <math.h>

namespace styx {


  struct vec3;

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    this->i = i;
    this->j = j;
    this->k = k;
    this->r = r;
  }
  inline quat::quat( fp64 v ) {
    i = v;
    j = v;
    k = v;
    r = v;
  }
  inline quat::quat( const vec3 &v, fp64 o ) {
    i = v.i;
    j = v.j;
    k = v.k;
    r = o;
  }
  inline quat::quat( const vec_union &d ) { vec_union::operator=( d ); }

  inline quat &quat::operator=( const quat &o ) {
    VECMATH_CHECK_ALIGN( quat );
    i = o.i;
    j = o.j;
    k = o.k;
    r = o.r;
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    i += o.i;
    j += o.j;
    k += o.k;
    r += o.r;
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    i -= o.i;
    j -= o.j;
    k -= o.k;
    r -= o.r;
    return *this;
  }
  // The sums of operator*( quat, quat ) below, in the same order.
  inline quat &quat::operator*=( const quat &o ) {
    fp64 ai = i, aj = j, ak = k, ar = r;
    fp64 bi = o.i, bj = o.j, bk = o.k, br = o.r;
    i = helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj );
    j = helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi );
    k = helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br );
    r = helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    i *= o;
    j *= o;
    k *= o;
    r *= o;
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    i /= o.i;
    j /= o.j;
    k /= o.k;
    r /= o.r;
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    i /= o;
    j /= o;
    k /= o;
    r /= o;
    return *this;
  }

  inline vec_union_f quat::to128() const {
    return helpers::make_vec_union_f( (float)i, (float)j, (float)k, (float)r );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators
  inline bool operator==( const quat &a, const quat &b ) {
    return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) { return quat( -v.i, -v.j, -v.k, -v.r ); }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
  }
  // Each lane is ( ro + io ) + ( jo + ko ): ro = ar times an element of b, io, jo, ko = ai, aj, ak
  // times one, the formula's minus signs on the a factor (-x * y is -( x * y ) exactly, and adding
  // it gives the bits of subtracting x * y). With VECMATH_HAS_FMA each pair is fused on its first
  // product, fmadd( ar, b., io ) + fmadd( aj, b., ko ). The SIMD code adds the same terms in the
  // same order; pairs instead of a chain of sums make it slightly more accurate.
  inline quat operator*( const quat &a, const quat &b ) {
    fp64 ai = a.i, aj = a.j, ak = a.k, ar = a.r;
    fp64 bi = b.i, bj = b.j, bk = b.k, br = b.r;
    return quat(
      helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj ),
      helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi ),
      helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br ),
      helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk )
    );
  }
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( a.i * b, a.j * b, a.k * b, a.r * b );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( a * b.i, a * b.j, a * b.k, a * b.r );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( a.i / b, a.j / b, a.k / b, a.r / b );
  }

  // operations functions
  // ( ( ai bi + aj bj ) + ak bk ) + ar br, as ( fmadd( ai, bi, aj bj ) + ak bk ) + ar br: the
  // first pair fused with VECMATH_HAS_FMA, the order of the SIMD code's sum4_sd and dot4_sd. The
  // other products are their own statements, so clang doesn't fuse them into the sum.
  inline fp64 dot( const quat &a, const quat &b ) {
    fp64 k = a.k * b.k;
    fp64 r = a.r * b.r;
    return ( helpers::fmadd( a.i, b.i, a.j * b.j ) + k ) + r;
  }
  inline fp64 len( const quat &a ) { return sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  inline quat norm( const quat &a ) {
    fp64 l = sqrt( dot( a, a ) );
    return quat( a.i / l, a.j / l, a.k / l, a.r / l );
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    quat r;
    r.i = clamp( a.i, min.i, max.i );
    r.j = clamp( a.j, min.j, max.j );
    r.k = clamp( a.k, min.k, max.k );
    r.r = clamp( a.r, min.r, max.r );
    return r;
  }
  inline quat emin( const quat &a, const quat &b ) {
    quat r;
    r.i = min_define( a.i, b.i );
    r.j = min_define( a.j, b.j );
    r.k = min_define( a.k, b.k );
    r.r = min_define( a.r, b.r );
    return r;
  }
  inline quat emax( const quat &a, const quat &b ) {
    quat r;
    r.i = max_define( a.i, b.i );
    r.j = max_define( a.j, b.j );
    r.k = max_define( a.k, b.k );
    r.r = max_define( a.r, b.r );
    return r;
  }
  inline quat conj( const quat &a ) { return quat( -a.i, -a.j, -a.k, a.r ); }
  // r * quat( v, 0 ) * conj( r ). With VECMATH_HAS_FMA every product of t and of the result but
  // the first of each sum is fused into it (a chain: in the SIMD code the sums are lane by lane, so
  // it costs no shuffles), and tr = -dot( r.ijk, v ) as vec3's dot: fmadd( ri, vi, rj vj ) + rk vk.
  // The SIMD code computes the same operations in the same order.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    fp64 ti = helpers::fnmadd( r.k, v.j, helpers::fmadd( r.r, v.i, r.j * v.k ) );
    fp64 tj = helpers::fnmadd( r.i, v.k, helpers::fmadd( r.r, v.j, r.k * v.i ) );
    fp64 tk = helpers::fnmadd( r.j, v.i, helpers::fmadd( r.r, v.k, r.i * v.j ) );
    fp64 rk = r.k * v.k; // its own statement, so clang doesn't fuse it into the sum
    fp64 tr = -( helpers::fmadd( r.i, v.i, r.j * v.j ) + rk );

    return vec3(
      helpers::fmadd( tk, r.j, helpers::fnmadd( tj, r.k, helpers::fmsub( ti, r.r, tr * r.i ) ) ),
      helpers::fmadd( ti, r.k, helpers::fnmadd( tk, r.i, helpers::fmsub( tj, r.r, tr * r.j ) ) ),
      helpers::fmadd( tj, r.i, helpers::fnmadd( ti, r.j, helpers::fmsub( tk, r.r, tr * r.k ) ) )
    );
  }
  // t = 2 cross( u, v ) with u = r.ijk (cross's fmsub( a, b, c d ), then doubled: exact), result
  // fmadd( r.r, t, v ) + cross( u, t ). The SIMD code computes the same operations in the same
  // order.
  inline vec3 rotate_fast( const vec3 &v, const quat &r ) {
    fp64 tx = helpers::fmsub( r.j, v.z, r.k * v.y );
    fp64 ty = helpers::fmsub( r.k, v.x, r.i * v.z );
    fp64 tz = helpers::fmsub( r.i, v.y, r.j * v.x );
    tx      = tx + tx;
    ty      = ty + ty;
    tz      = tz + tz;
    fp64 cx = helpers::fmsub( r.j, tz, r.k * ty );
    fp64 cy = helpers::fmsub( r.k, tx, r.i * tz );
    fp64 cz = helpers::fmsub( r.i, ty, r.j * tx );
    return vec3(
      helpers::fmadd( r.r, tx, v.x ) + cx, helpers::fmadd( r.r, ty, v.y ) + cy,
      helpers::fmadd( r.r, tz, v.z ) + cz
    );
  }
  inline quat sgn( const quat &a ) {
    using std::copysign;
    return quat(
      copysign( 1.0, a.i ), copysign( 1.0, a.j ), copysign( 1.0, a.k ), copysign( 1.0, a.r )
    );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 o ) {
    x = o;
    y = o;
    z = 0;
    w = 0;
  }
  inline vec2::vec2( const vec_union &d ) {
    vec_union::operator=( d );
    z = 0;
    w = 0;
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    vec_union::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 o ) {
    x += o;
    y += o;
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 o ) {
    x -= o;
    y -= o;
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    return *this;
  }


  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( (float)x, (float)y, 0, 0 );
  }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2 &a, const vec2 &b ) { return a.x != b.x || a.y != b.y; }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    vec2 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }


  // ax bx + ay by, as fmadd( ax, bx, ay by ): fused with VECMATH_HAS_FMA, so every level of a
  // family gives the same bits (see fmadd in vecmath.h).
  inline fp64 dot( const vec2 &a, const vec2 &b ) { return helpers::fmadd( a.x, b.x, a.y * b.y ); }

  inline fp64 len( const vec2 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  inline vec2 norm( const vec2 &a ) {
    vec2 r;
    fp64 b = sqrt( dot( a, a ) );
    r.x    = a.x / b;
    r.y    = a.y / b;
    r.z    = 0;
    r.w    = 0;
    return r;
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    vec2 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 rot_90( const vec2 &a ) { return vec2( -a.y, a.x ); }
  inline vec2 rot_n90( const vec2 &a ) { return vec2( a.y, -a.x ); }

  inline vec2 sgn( const vec2 &a ) {
    using std::copysign;
    return vec2( copysign( 1.0, a.x ), copysign( 1.0, a.y ) );
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) {
    x = v;
    y = v;
    z = v;
    w = 0;
  }
  inline vec3::vec3( const vec_union &d ) {
    vec_union::operator=( d );
    w = 0;
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    vec_union::operator=( o ); // all four lanes: w is 0 in o
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    return *this;
  }

  inline vec3 &vec3::operator-=( const vec3 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( (float)x, (float)y, (float)z, 0 );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    vec3 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = 0;
    return r;
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x + b.x;
    ret.y = a.y + b.y;
    ret.z = a.z + b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    vec3 ret;
    ret.x = v.x + s;
    ret.y = v.y + s;
    ret.z = v.z + s;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x - b.x;
    ret.y = a.y - b.y;
    ret.z = a.z - b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x / b.x;
    ret.y = a.y / b.y;
    ret.z = a.z / b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = 0;
    return ret;
  }

  // ( ax bx + ay by ) + az bz, as fmadd( ax, bx, ay by ) + az bz: the first pair fused with
  // VECMATH_HAS_FMA, so every level of a family gives the same bits (see fmadd in vecmath.h). The
  // last product is its own statement, so clang doesn't fuse it into the sum.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    fp64 z = a.z * b.z;
    return helpers::fmadd( a.x, b.x, a.y * b.y ) + z;
  }

  // Each element a * b - c * d as fmsub( a, b, c d ), fused with VECMATH_HAS_FMA.
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = helpers::fmsub( a.y, b.z, a.z * b.y );
    ret.y = helpers::fmsub( a.z, b.x, a.x * b.z );
    ret.z = helpers::fmsub( a.x, b.y, a.y * b.x );
    ret.w = 0;
    return ret;
  }

  inline fp64 len( const vec3 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline vec3 norm( const vec3 &a ) {
    vec3 ret;
    fp64 b = sqrt( dot( a, a ) );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = 0;
    return ret;
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    vec3 ret;
    ret.x = clamp( a.x, min.x, max.x );
    ret.y = clamp( a.y, min.y, max.y );
    ret.z = clamp( a.z, min.z, max.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 sgn( const vec3 &a ) {
    using std::copysign;
    return vec3( copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ) );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    return a.x <= b.x && a.y <= b.y && a.z <= b.z;
  }
  inline vec3f float_below( const vec3 &x ) {
    vec3f r( x );
    for( uint32 k = 0; k < 3; ++k ) {
      if( fp64( r.a[k] ) > x.a[k] ) {
        r.a[k] -= std::fabs( r.a[k] ) * helpers::float_step_ratio + helpers::float_step_least;
      }
    }
    return r;
  }

} // namespace styx

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    this->x = v.x;
    this->y = v.y;
    this->z = v.z;
    this->w = w;
  }
  inline vec4::vec4( fp64 s ) {
    x = s;
    y = s;
    z = s;
    w = s;
  }
  inline vec4::vec4( const vec_union &d ) { vec_union::operator=( d ); }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    w += v;
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    w -= v;
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( (float)x, (float)y, (float)z, (float)w );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    vec4 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = -v.w;
    return r;
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = a.w + b.w;
    return r;
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = v.z + s;
    r.w = v.w + s;
    return r;
  }

  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = s + v.z;
    r.w = s + v.w;
    return r;
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = a.w - b.w;
    return r;
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = v.z - s;
    r.w = v.w - s;
    return r;
  }

  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = s - v.z;
    r.w = s - v.w;
    return r;
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = a.z * b.z;
    r.w = a.w * b.w;
    return r;
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = v.z * s;
    r.w = v.w * s;
    return r;
  }

  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = s * v.z;
    r.w = s * v.w;
    return r;
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = a.z / b.z;
    r.w = a.w / b.w;
    return r;
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = v.z / s;
    r.w = v.w / s;
    return r;
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = s / v.z;
    r.w = s / v.w;
    return r;
  }

  // ( ( ax bx + ay by ) + az bz ) + aw bw, as ( fmadd( ax, bx, ay by ) + az bz ) + aw bw: the
  // first pair fused with VECMATH_HAS_FMA, the order of the SIMD code's sum4_sd and dot4_sd. The
  // other products are their own statements, so clang doesn't fuse them into the sum.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    fp64 z = a.z * b.z;
    fp64 w = a.w * b.w;
    return ( helpers::fmadd( a.x, b.x, a.y * b.y ) + z ) + w;
  }

  inline fp64 len( const vec4 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }

  inline vec4 norm( const vec4 &a ) {
    vec4 r;
    fp64 b = sqrt( dot( a, a ) );

    r.x = a.x / b;
    r.y = a.y / b;
    r.z = a.z / b;
    r.w = a.w / b;
    return r;
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    vec4 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = clamp( a.z, min.z, max.z );
    r.w = clamp( a.w, min.w, max.w );
    return r;
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = min_define( a.z, b.z );
    r.w = min_define( a.w, b.w );
    return r;
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = max_define( a.z, b.z );
    r.w = max_define( a.w, b.w );
    return r;
  }

  inline vec4 sgn( const vec4 &a ) {
    using std::copysign;
    return vec4(
      copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ), copysign( 1.0, a.w )
    );
  }

} // namespace styx
#endif


// Explicit conversions shared by every SIMD path:
// - from the float storage (vec_union_f) to every vector/quat type. They use only the registers
//   of the level (the elements in the scalar build; cvt_vec_union picks AVX, SSE or the elements
//   itself, and copying a whole vec_union stays SSE-only on MSVC). Lanes the target type does not
//   have are zeroed: vec2 keeps x and y, vec3 keeps x, y and z, vec4 and quat keep all four.
// - between the precisions of each matrix size, row by row through the vector conversions;
// - from quaternions to rotation matrices (mat3, mat4) and to rotation-and-translation matrices
//   (mat4).
// The conversions from the double storage (vec_union) live in each path's own files.
// There are no operators that mix precisions: convert one operand first, e.g. vec2( v2f ).

namespace styx {

  // ---- float -> float (change of length) ----------------------------------------------------
#if defined( VECMATH_SCALAR )
  // Element by element: the scalar code reads the elements one by one, and the masked forms below
  // made MSVC's scalar build slower (benchmarks/chains, skinning, orthonormal: 13.8 -> 28 ns).
  inline vec2f::vec2f( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = 0;
    w = 0;
  }
  inline vec3f::vec3f( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = d.z;
    w = 0;
  }
  inline vec4f::vec4f( const vec_union_f &d ) { vec_union_f::operator=( d ); }
  inline quatf::quatf( const vec_union_f &d ) { vec_union_f::operator=( d ); }
#elif defined( VECMATH_HAS_NEON )
  inline vec2f::vec2f( const vec_union_f &d ) { s = neon::keep_xy_f32( d.s ); }
  inline vec3f::vec3f( const vec_union_f &d ) { s = neon::keep_xyz_f32( d.s ); }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }
#else
  // The unused lanes are zeroed in the register (and with a mask), never by element stores after
  // the whole-register write: the next load of the vector would wait for both stores (store
  // forwarding fails), as it did on MSVC.
  inline vec2f::vec2f( const vec_union_f &d ) { s = helpers::keep_xy_ps( d.s ); }
  inline vec3f::vec3f( const vec_union_f &d ) { s = helpers::keep_xyz_ps( d.s ); }
  inline vec4f::vec4f( const vec_union_f &d ) { s = d.s; }
  inline quatf::quatf( const vec_union_f &d ) { s = d.s; }
#endif

  // ---- float -> double ----------------------------------------------------------------------
#if defined( VECMATH_SCALAR )
  inline vec2::vec2( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = 0;
    w = 0;
  }
  inline vec3::vec3( const vec_union_f &d ) {
    x = d.x;
    y = d.y;
    z = d.z;
    w = 0;
  }
#elif defined( VECMATH_HAS_NEON )
  inline vec2::vec2( const vec_union_f &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d.s ) );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec3::vec3( const vec_union_f &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d.s ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( d.s ) );
  }
#else
  // Zeroed before the conversion: +0 float converts to +0 double.
  inline vec2::vec2( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( helpers::keep_xy_ps( d.s ) ) );
  }
  inline vec3::vec3( const vec_union_f &d ) {
    vec_union::operator=( helpers::cvt_vec_union( helpers::keep_xyz_ps( d.s ) ) );
  }
#endif
  inline vec4::vec4( const vec_union_f &d ) { vec_union::operator=( helpers::cvt_vec_union( d ) ); }
  inline quat::quat( const vec_union_f &d ) { vec_union::operator=( helpers::cvt_vec_union( d ) ); }

  // ---- matrices: change of precision ----------------------------------------------------------
  inline mat2::mat2( const mat2f &m ) : mat2( vec2( m( 0 ) ), vec2( m( 1 ) ) ) {}
  inline mat2f::mat2f( const mat2 &m ) : mat2f( vec2f( m( 0 ) ), vec2f( m( 1 ) ) ) {}
  inline mat3::mat3( const mat3f &m ) : mat3( vec3( m._r[0] ), vec3( m._r[1] ), vec3( m._r[2] ) ) {}
  inline mat3f::mat3f( const mat3 &m )
  : mat3f( vec3f( m._r[0] ), vec3f( m._r[1] ), vec3f( m._r[2] ) ) {}
  inline mat4::mat4( const mat4f &m )
  : mat4( vec4( m._r[0] ), vec4( m._r[1] ), vec4( m._r[2] ), vec4( m._r[3] ) ) {}
  inline mat4f::mat4f( const mat4 &m )
  : mat4f( vec4f( m._r[0] ), vec4f( m._r[1] ), vec4f( m._r[2] ), vec4f( m._r[3] ) ) {}

  // ---- matrices from quaternions --------------------------------------------------------------
  namespace helpers {
    // The matrix types from a rotation's elements, row by row, and a translation (mat4 only).
    inline mat3 quat_matrix_of(
      const mat3 *, fp64 a, fp64 b, fp64 c, fp64 d, fp64 e, fp64 f, fp64 g, fp64 h, fp64 k, fp64,
      fp64, fp64
    ) {
      return mat3( a, b, c, d, e, f, g, h, k );
    }
    inline mat3f quat_matrix_of(
      const mat3f *, fp32 a, fp32 b, fp32 c, fp32 d, fp32 e, fp32 f, fp32 g, fp32 h, fp32 k, fp32,
      fp32, fp32
    ) {
      return mat3f( a, b, c, d, e, f, g, h, k );
    }
    inline mat4 quat_matrix_of(
      const mat4 *, fp64 a, fp64 b, fp64 c, fp64 d, fp64 e, fp64 f, fp64 g, fp64 h, fp64 k, fp64 tx,
      fp64 ty, fp64 tz
    ) {
      return mat4( a, b, c, tx, d, e, f, ty, g, h, k, tz, 0, 0, 0, 1 );
    }
    inline mat4f quat_matrix_of(
      const mat4f *, fp32 a, fp32 b, fp32 c, fp32 d, fp32 e, fp32 f, fp32 g, fp32 h, fp32 k,
      fp32 tx, fp32 ty, fp32 tz
    ) {
      return mat4f( a, b, c, tx, d, e, f, ty, g, h, k, tz, 0, 0, 0, 1 );
    }

    // The rotation matrix of q = ( i, j, k, r ), with translation t in a mat4:
    //   [ rr + ii - jj - kk   2 ( ij - rk )       2 ( ik + rj )     ]
    //   [ 2 ( ij + rk )       rr - ii + jj - kk   2 ( jk - ri )     ]
    //   [ 2 ( ik - rj )       2 ( jk + ri )       rr - ii - jj + kk ]
    // Every element is quadratic in q, so for |q| != 1 the matrix is the rotation scaled by |q|^2,
    // as rotate's sandwich product. Each sum of two products is fmadd / fmsub (fused with
    // VECMATH_HAS_FMA), the doubling is exact. Shared by every level: one formula, the same bits.
    // The matrix is returned by value, never through an array of elements: MSVC at v3 doesn't
    // always inline this, and reading such an array back a row at a time (8 or 16 bytes from
    // separate 4- or 8-byte stores) defeats store forwarding: 12.4 against 5.6 ns per mat4f( q, t )
    // and its use (benchmarks/simulation, MSVC v3, 2026-12-08).
    template <class M, class F> inline M quat_matrix( F i, F j, F k, F r, F tx, F ty, F tz ) {
      F d0 = fmadd( r, r, i * i ), d1 = fmadd( j, j, k * k );
      F d2 = fmadd( r, r, j * j ), d3 = fmadd( i, i, k * k );
      F d4 = fmadd( r, r, k * k ), d5 = fmadd( i, i, j * j );
      F ij = fmsub( i, j, r * k ), ji = fmadd( i, j, r * k );
      F ik = fmadd( i, k, r * j ), ki = fmsub( i, k, r * j );
      F jk = fmsub( j, k, r * i ), kj = fmadd( j, k, r * i );
      return quat_matrix_of(
        static_cast<const M *>( nullptr ), d0 - d1, ij + ij, ik + ik, ji + ji, d2 - d3, jk + jk,
        ki + ki, kj + kj, d4 - d5, tx, ty, tz
      );
    }
  } // namespace helpers

  inline mat3::mat3( const quat &q )
  : mat3( helpers::quat_matrix<mat3, fp64>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat3f::mat3f( const quatf &q )
  : mat3f( helpers::quat_matrix<mat3f, fp32>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4::mat4( const quat &q )
  : mat4( helpers::quat_matrix<mat4, fp64>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4f::mat4f( const quatf &q )
  : mat4f( helpers::quat_matrix<mat4f, fp32>( q.i, q.j, q.k, q.r, 0, 0, 0 ) ) {}
  inline mat4::mat4( const quat &q, const vec3 &t )
  : mat4( helpers::quat_matrix<mat4, fp64>( q.i, q.j, q.k, q.r, t.x, t.y, t.z ) ) {}
  inline mat4f::mat4f( const quatf &q, const vec3f &t )
  : mat4f( helpers::quat_matrix<mat4f, fp32>( q.i, q.j, q.k, q.r, t.x, t.y, t.z ) ) {}

} // namespace styx

// Operations on vec3, quat and quatf that are the same at every level, written with the level's
// own. The angles go through styx's atan2 and sin_cos, not the C library's, whose last bits differ
// between compilers and machines.

namespace styx {
  inline bool is_finite( const vec3 &v ) {
    return std::isfinite( v.x ) && std::isfinite( v.y ) && std::isfinite( v.z );
  }

  inline vec3 clamp_len( const vec3 &v, fp64 most ) {
    const fp64 l2 = dot( v, v );
    return l2 > most * most ? v * ( most / std::sqrt( l2 ) ) : v;
  }

  inline vec3 rotate_between( const vec3 &v, const vec3 &from, const vec3 &to ) {
    const vec3 both = from + to;
    const fp64 d    = 1 + dot( from, to );
    return d > 1e-9 ? v - both * ( dot( v, to ) / d ) : v;
  }

  inline quat nlerp( const quat &a, const quat &b, fp64 along ) {
    const fp64 side = dot( a, b ) < 0 ? -1 : 1; // -b is the same turn as b
    return norm( a * ( 1 - along ) + b * ( side * along ) );
  }

  inline quatf nlerp( const quatf &a, const quatf &b, fp32 along ) {
    const fp32 side = dot( a, b ) < 0 ? -1.0f : 1.0f;
    return norm( a * ( 1 - along ) + b * ( side * along ) );
  }

  inline vec3 rotation_delta( const quat &r, const quat &r0 ) {
    const quat d    = r * conj( r0 );
    const fp64 sign = d.w < 0 ? -1 : 1;
    const vec3 v    = vec3( d.x, d.y, d.z ) * sign;
    const fp64 q    = dot( v, v );
    if( q < 0.02 * 0.02 ) {
      // 2 asin( |v| ) / |v| by its series, to 1e-15: a step turns a body by little
      return v * ( 2 + q * ( 1.0 / 3 + q * ( 3.0 / 20 + q * ( 5.0 / 56 + q * ( 35.0 / 576 ) ) ) ) );
    }
    const fp64 sn = std::sqrt( q );
    return v * ( 2 * atan2( sn, d.w * sign ) / sn );
  }

  inline quat rotation_step( const quat &q, const vec3 &w, fp64 h ) {
    const fp64 a2 = dot( w, w ) * h * h;
    if( a2 < 0.04 * 0.04 ) {
      // sine and cosine of the half angle by their series, to 1e-15
      const fp64 x    = 0.25 * a2;
      const fp64 sine = 0.5 * h * ( 1 - x * ( 1.0 / 6 - x * ( 1.0 / 120 - x * ( 1.0 / 5040 ) ) ) );
      const fp64 cosine = 1 - x * ( 0.5 - x * ( 1.0 / 24 - x * ( 1.0 / 720 ) ) );
      const quat turn   = quat( w * sine, cosine ) * q;
      // both of unit length, so one Newton step from 1 normalises to 1e-15 without a root
      const fp64 off =
        1 - ( turn.x * turn.x + turn.y * turn.y + turn.z * turn.z + turn.w * turn.w );
      return std::fabs( off ) < 1e-8 ? turn * ( 1 + 0.5 * off ) : norm( turn );
    }
    const fp64         a    = std::sqrt( a2 );
    const sincos_res64 half = sin_cos( 0.5 * a );
    return norm( quat( w * ( half.sin / ( a / h ) ), half.cos ) * q );
  }
} // namespace styx

#if defined( VECMATH_CONTRACT_OFF )
#pragma float_control( pop )
#undef VECMATH_CONTRACT_OFF
#endif

#endif // STYX_LAYER_VECMATH

#ifndef STYX_LAYER_BATCH
#define STYX_LAYER_BATCH

// The batch API (namespace styx::batch): one operation over many elements, where the per-value
// types (vec3, mat4) compute one value at a time. Each function takes arrays of its input types
// and writes or returns its results; the arrays need not be of one length, and each function
// documents its layout (one array of vec3, separate x, y and z arrays, triangles as consecutive
// corners or as index triples). Results are the same as the per-value code's, bit for bit, at
// each level.
//
// Layout, as in vecmath: one header per operation or group of operations (its .inl holds the
// definitions), each algorithm written once in helpers/ over the level's lanes, and the lanes per
// level in avx/, sse/ and scalar/. A function with code of its own for a level puts it in that
// level's folder.

// No implicit fusion in the batch code either, as in vecmath (see the pragma there): its results
// must equal the per-value code's at every level, so only the lanes' fmadd and fmsub fuse.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_BATCH_CONTRACT_OFF
#endif



// The point furthest from a line, a plane or a point, among many points. Quickhull finds
// its first tetrahedron with these when it doesn't start from the 26 directions' extremes.
//
// Each comes in two layouts with the same answers: an array of vec3s, and separate x, y and z
// arrays (point i is x[i], y[i], z[i]). The arrays are up to half as fast again at v3 and v4 from
// about 64 points, and about the same for few points; copying vec3s into arrays for one or two
// scans costs more than it saves.

namespace styx {
  namespace batch {

    // The first point (the lowest index on a tie) at the largest distance, and that distance.
    // Index 0 and distance -1 when there is none: n = 0, or points that aren't numbers.
    struct furthest_point {
      uint32 index;
      fp64   distance;
    };

    // The point furthest from the line through a with direction u (length 1): the distance of p
    // is len( d - u * dot( d, u ) ) with d = p - a. With `distances`, every point's distance is
    // written there too (n values), at about the same speed.
    furthest_point furthest_from_line(
      const vec3 *points, usize n, const vec3 &a, const vec3 &u, fp64 *distances = nullptr
    );
    furthest_point furthest_from_line(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &u,
      fp64 *distances = nullptr
    );

    // The point furthest from the plane through a with this normal (length 1), on either side:
    // the distance of p is fabs( dot( p - a, normal ) ). `distances` as above.
    furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &a, const vec3 &normal, fp64 *distances = nullptr
    );
    furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &normal,
      fp64 *distances = nullptr
    );

    // The point furthest from the plane dot( normal, p ) = offset, on either side: the distance of
    // p is fabs( dot( normal, p ) - offset ).
    furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &normal, fp64 offset
    );
    furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &normal, fp64 offset
    );

    // The point p that makes the largest triangle with a and b, which is the one furthest from
    // their line. The distance returned is that of p from the line, squared, times | b - a |^2:
    // len_sqr( cross( b - a, p - a ) ), which takes no division or square root.
    furthest_point largest_triangle( const vec3 *points, usize n, const vec3 &a, const vec3 &b );
    furthest_point largest_triangle(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &b
    );

    // The point furthest from c among those whose value (values[i]) is at least floor. The
    // distance returned is squared: dot( p - c, p - c ).
    furthest_point furthest_from_point(
      const vec3 *points, usize n, const vec3 &c, const fp64 *values, fp64 floor
    );
    furthest_point furthest_from_point(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *values,
      fp64 floor
    );

    // For each side of a box, the point furthest from c (the first on a tie) among those on the
    // side or beyond it: x <= side[0], x >= side[1], y <= side[2], y >= side[3], z <= side[4],
    // z >= side[5]. from[k] is a point to start side k from: it stays unless another stands
    // strictly further from c.
    struct side_points {
      uint32 index[6];
    };
    side_points furthest_at_sides(
      const vec3 *points, usize n, const vec3 &c, const fp64 *side, const uint32 *from
    );
    side_points furthest_at_sides(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *side,
      const uint32 *from
    );
  } // namespace batch
} // namespace styx



// The level's lanes, which the algorithms in helpers/ are written over: the avx code from the avx
// level, the sse code at v1 and v2, else the scalar code. Each file is included once (the single
// header keeps only the first include of a file).

#if defined( VECMATH_HAS_AVX )

// The batch code's lanes at the avx level and up: 4 doubles in an __m256d (namespace
// styx::batch::avx, not part of the API).

namespace styx {
  namespace batch {
    namespace avx {

      struct lanes {
        static constexpr usize width = 4;
        using reg                    = __m256d;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm256_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) {
          return _mm256_sub_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm256_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm256_min_pd( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm256_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) {
          return _mm256_div_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return _mm256_sqrt_pd( a ); }
        static STYX_FORCE_INLINE reg zero() { return _mm256_setzero_pd(); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return _mm256_set1_pd( a ); }

        // a * b + c and a * b - c, fused with VECMATH_HAS_FMA as vecmath's scalar formulas are.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
#if defined( VECMATH_HAS_FMA )
          return _mm256_fmadd_pd( a, b, c );
#else
          return _mm256_add_pd( _mm256_mul_pd( a, b ), c );
#endif
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
#if defined( VECMATH_HAS_FMA )
          return _mm256_fmsub_pd( a, b, c );
#else
          return _mm256_sub_pd( _mm256_mul_pd( a, b ), c );
#endif
        }

        // The largest and smallest lane, in every lane.
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          const __m256d t = _mm256_max_pd( a, _mm256_permute2f128_pd( a, a, 1 ) );
          return _mm256_max_pd( t, _mm256_permute_pd( t, 0x5 ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          const __m256d t = _mm256_min_pd( a, _mm256_permute2f128_pd( a, a, 1 ) );
          return _mm256_min_pd( t, _mm256_permute_pd( t, 0x5 ) );
        }
        static STYX_FORCE_INLINE fp64 first( const reg &a ) { return _mm256_cvtsd_f64( a ); }

        // Lane masks: all bits set where a > b (a < b), compared ordered (false with NaN); and
        // per lane, a where the mask is set, else b.
        using mask = __m256d;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_LT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm256_cmp_pd( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( _mm256_movemask_pd( m ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) { return _mm256_movemask_pd( m ) != 0; }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return _mm256_blendv_pd( b, a, m );
        }

        // Lane j's value into out[j].
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) {
          _mm256_storeu_pd( out, a );
        }

        // The indices of the points load_aos and load take from i, as doubles (exact below 2^53).
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          return _mm256_setr_pd(
            fp64( i ), fp64( i + 1 < e ? i + 1 : i ), fp64( i + 2 < e ? i + 2 : i ),
            fp64( i + 3 < e ? i + 3 : i )
          );
        }


        // Points i to i + 3 of an array of vec3 (each [ x y z 0 ]), transposed into x, y and z;
        // past e, point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const __m256d p0 = p[i].s;
          const __m256d p1 = p[i + 1 < e ? i + 1 : i].s;
          const __m256d p2 = p[i + 2 < e ? i + 2 : i].s;
          const __m256d p3 = p[i + 3 < e ? i + 3 : i].s;
          const __m256d t0 = _mm256_unpacklo_pd( p0, p1 ); // [ x0 x1 z0 z1 ]
          const __m256d t1 = _mm256_unpackhi_pd( p0, p1 ); // [ y0 y1 0 0 ]
          const __m256d t2 = _mm256_unpacklo_pd( p2, p3 ); // [ x2 x3 z2 z3 ]
          const __m256d t3 = _mm256_unpackhi_pd( p2, p3 ); // [ y2 y3 0 0 ]
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }


        // Points i to i + 3, all there (no clamps), transposed as load_aos does.
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const __m256d t0 = _mm256_unpacklo_pd( p[i].s, p[i + 1].s );
          const __m256d t1 = _mm256_unpackhi_pd( p[i].s, p[i + 1].s );
          const __m256d t2 = _mm256_unpacklo_pd( p[i + 2].s, p[i + 3].s );
          const __m256d t3 = _mm256_unpackhi_pd( p[i + 2].s, p[i + 3].s );
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, const vec3f &p2, const vec3f &p3, reg &x, reg &y, reg &z
        ) {
          const __m128 t0 = _mm_unpacklo_ps( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          const __m128 t1 = _mm_unpackhi_ps( p0.s, p1.s ); // [ z0 z1 . . ]
          const __m128 t2 = _mm_unpacklo_ps( p2.s, p3.s );
          const __m128 t3 = _mm_unpackhi_ps( p2.s, p3.s );
          x               = _mm256_cvtps_pd( _mm_movelh_ps( t0, t2 ) );
          y               = _mm256_cvtps_pd( _mm_movehl_ps( t2, t0 ) );
          z               = _mm256_cvtps_pd( _mm_movelh_ps( t1, t3 ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          widen_aos(
            p[i], p[i + 1 < e ? i + 1 : i], p[i + 2 < e ? i + 2 : i], p[i + 3 < e ? i + 3 : i], x,
            y, z
          );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1], p[i + 2], p[i + 3], x, y, z );
        }

        // Points p[idx[0]], p[idx[s]], p[idx[2 s]], p[idx[3 s]] (s = stride), all four, transposed:
        // for padded arrays, no clamps.
        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize stride, reg &x, reg &y, reg &z
        ) {
          const __m256d p0 = p[idx[0]].s;
          const __m256d p1 = p[idx[stride]].s;
          const __m256d p2 = p[idx[2 * stride]].s;
          const __m256d p3 = p[idx[3 * stride]].s;
          const __m256d t0 = _mm256_unpacklo_pd( p0, p1 );
          const __m256d t1 = _mm256_unpackhi_pd( p0, p1 );
          const __m256d t2 = _mm256_unpacklo_pd( p2, p3 );
          const __m256d t3 = _mm256_unpackhi_pd( p2, p3 );
          x                = _mm256_permute2f128_pd( t0, t2, 0x20 );
          y                = _mm256_permute2f128_pd( t1, t3, 0x20 );
          z                = _mm256_permute2f128_pd( t0, t2, 0x31 );
        }

        // The first count (1 to 4) lanes of x, y and z as vec3s (w = 0), and of a as doubles.
        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const __m256d w  = _mm256_setzero_pd();
          const __m256d t0 = _mm256_unpacklo_pd( x, y ); // [ x0 y0 x2 y2 ]
          const __m256d t1 = _mm256_unpackhi_pd( x, y ); // [ x1 y1 x3 y3 ]
          const __m256d t2 = _mm256_unpacklo_pd( z, w ); // [ z0 0 z2 0 ]
          const __m256d t3 = _mm256_unpackhi_pd( z, w ); // [ z1 0 z3 0 ]
          out[0].s         = _mm256_permute2f128_pd( t0, t2, 0x20 );
          if( count > 1 ) {
            out[1].s = _mm256_permute2f128_pd( t1, t3, 0x20 );
          }
          if( count > 2 ) {
            out[2].s = _mm256_permute2f128_pd( t0, t2, 0x31 );
          }
          if( count > 3 ) {
            out[3].s = _mm256_permute2f128_pd( t1, t3, 0x31 );
          }
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 4 ) {
            _mm256_storeu_pd( out, a );
            return;
          }
          // Lane by lane (a loop over a temporary became a call to memcpy).
          const __m128d lo = _mm256_castpd256_pd128( a );
          _mm_store_sd( out, lo );
          if( count > 1 ) {
            _mm_storeh_pd( out + 1, lo );
          }
          if( count > 2 ) {
            _mm_store_sd( out + 2, _mm256_extractf128_pd( a, 1 ) );
          }
        }

        // Points i to i + 3 of records stride doubles apart, each starting with x, y and z (stride
        // 4 for vec3s), transposed; past e, point i again.
        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64   *p0 = p + i * stride;
          const fp64   *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const fp64   *p2 = p + ( i + 2 < e ? i + 2 : i ) * stride;
          const fp64   *p3 = p + ( i + 3 < e ? i + 3 : i ) * stride;
          const __m256d a  = _mm256_insertf128_pd(
            _mm256_castpd128_pd256( _mm_loadu_pd( p0 ) ), _mm_loadu_pd( p2 ), 1
          ); // [ x0 y0 x2 y2 ]
          const __m256d b = _mm256_insertf128_pd(
            _mm256_castpd128_pd256( _mm_loadu_pd( p1 ) ), _mm_loadu_pd( p3 ), 1
          ); // [ x1 y1 x3 y3 ]
          x = _mm256_unpacklo_pd( a, b );
          y = _mm256_unpackhi_pd( a, b );
          z = _mm256_setr_pd( p0[2], p1[2], p2[2], p3[2] );
        }

        // The first count (1 to 4) lanes, whole numbers below 2^31, as uint32s.
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const __m128i v = _mm256_cvttpd_epi32( a );
          if( count == 4 ) {
            _mm_storeu_si128( reinterpret_cast<__m128i *>( out ), v );
            return;
          }
          out[0] = uint32( _mm_cvtsi128_si32( v ) );
          if( count > 1 ) {
            out[1] = uint32( _mm_extract_epi32( v, 1 ) );
          }
          if( count > 2 ) {
            out[2] = uint32( _mm_extract_epi32( v, 2 ) );
          }
        }

        // Values i to i + 3 of an array; past e, value i again.
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return _mm256_loadu_pd( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return _mm256_loadu_pd( a + i );
          }
          return _mm256_setr_pd( a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i] );
        }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return _mm256_cvtps_pd( _mm_loadu_ps( a ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          return _mm256_setr_pd( a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i] );
        }
      };
      // fp32 lanes: 8 floats in an __m256, for scans that compute in fp32 (the float-shapes
      // plan's mixed precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 8;
        using reg                    = __m256;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return _mm256_set1_ps( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm256_add_ps( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm256_mul_ps( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm256_max_ps( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          return uint32( _mm256_movemask_ps( _mm256_cmp_ps( a, b, _CMP_GE_OQ ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) {
          __m128 m = _mm_max_ps( _mm256_castps256_ps128( a ), _mm256_extractf128_ps( a, 1 ) );
          m        = _mm_max_ps( m, _mm_movehl_ps( m, m ) );
          m        = _mm_max_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        // For the one-pass fp32 scan: masks, select, the smallest, lane indices as floats.
        using mask = __m256;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm256_cmp_ps( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm256_cmp_ps( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return _mm256_blendv_ps( b, a, m );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm256_min_ps( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) {
          __m128 m = _mm_min_ps( _mm256_castps256_ps128( a ), _mm256_extractf128_ps( a, 1 ) );
          m        = _mm_min_ps( m, _mm_movehl_ps( m, m ) );
          m        = _mm_min_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        static STYX_FORCE_INLINE reg iota() { return _mm256_setr_ps( 0, 1, 2, 3, 4, 5, 6, 7 ); }
        // Lanes i to i + 7 as floats; past e, i.
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = fp32( i + k < e ? i + k : i );
          }
          return _mm256_load_ps( v );
        }
        // Values i to i + 7, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return _mm256_loadu_ps( a ); }
        // Values i to i + 7; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 8 <= e ) {
            return _mm256_loadu_ps( a + i );
          }
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = a[i + k < e ? i + k : i];
          }
          return _mm256_load_ps( v );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return _mm256_set_m128(
            _mm256_cvtpd_ps( _mm256_loadu_pd( a + 4 ) ), _mm256_cvtpd_ps( _mm256_loadu_pd( a ) )
          );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 8 <= e ) {
            return loadu( a + i );
          }
          alignas( 32 ) fp32 v[8];
          for( usize k = 0; k < 8; ++k ) {
            v[k] = fp32( a[i + k < e ? i + k : i] );
          }
          return _mm256_load_ps( v );
        }
      };
    } // namespace avx

    namespace helpers {
      using lanes   = avx::lanes;
      using lanes_f = avx::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_SSE2 )

// The batch code's lanes at v1 and v2: 2 doubles in an __m128d (namespace styx::batch::sse, not
// part of the API).

namespace styx {
  namespace batch {
    namespace sse {

      struct lanes {
        static constexpr usize width = 2;
        using reg                    = __m128d;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) {
          return _mm_sub_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm_min_pd( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) {
          return _mm_div_pd( a, b );
        }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return _mm_sqrt_pd( a ); }
        static STYX_FORCE_INLINE reg zero() { return _mm_setzero_pd(); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return _mm_set1_pd( a ); }
        // No FMA below v3.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
          return _mm_add_pd( _mm_mul_pd( a, b ), c );
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
          return _mm_sub_pd( _mm_mul_pd( a, b ), c );
        }

        using mask = __m128d;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm_cmpgt_pd( a, b );
        }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) {
          return _mm_cmplt_pd( a, b );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm_cmpeq_pd( a, b );
        }
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          return _mm_max_pd( a, _mm_shuffle_pd( a, a, 1 ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          return _mm_min_pd( a, _mm_shuffle_pd( a, a, 1 ) );
        }
        static STYX_FORCE_INLINE fp64   first( const reg &a ) { return _mm_cvtsd_f64( a ); }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( _mm_movemask_pd( m ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) { return _mm_movemask_pd( m ) != 0; }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return _mm_or_pd( _mm_and_pd( m, a ), _mm_andnot_pd( m, b ) ); // no blendv before SSE4.1
        }
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) { _mm_storeu_pd( out, a ); }
        static STYX_FORCE_INLINE reg  indices( usize i, usize e ) {
          return _mm_setr_pd( fp64( i ), fp64( i + 1 < e ? i + 1 : i ) );
        }


        // Points i and i + 1 of an array of vec3 (halves [ x y ] [ z 0 ]) as x, y and z; past e,
        // point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1 < e ? i + 1 : i];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        // Points i and i + 1, both there (no clamp).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, reg &x, reg &y, reg &z
        ) {
          const __m128 t = _mm_unpacklo_ps( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          x              = _mm_cvtps_pd( t );
          y              = _mm_cvtps_pd( _mm_movehl_ps( t, t ) );
          z              = _mm_cvtps_pd( _mm_unpackhi_ps( p0.s, p1.s ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1 < e ? i + 1 : i], x, y, z );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1], x, y, z );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize stride, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[idx[0]];
          const vec3 &p1 = p[idx[stride]];
          x              = _mm_unpacklo_pd( p0.h[0], p1.h[0] );
          y              = _mm_unpackhi_pd( p0.h[0], p1.h[0] );
          z              = _mm_unpacklo_pd( p0.h[1], p1.h[1] );
        }
        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const __m128d w = _mm_setzero_pd();
          out[0].h[0]     = _mm_unpacklo_pd( x, y );
          out[0].h[1]     = _mm_unpacklo_pd( z, w );
          if( count > 1 ) {
            out[1].h[0] = _mm_unpackhi_pd( x, y );
            out[1].h[1] = _mm_unpackhi_pd( z, w );
          }
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 2 ) {
            _mm_storeu_pd( out, a );
          } else {
            _mm_store_sd( out, a );
          }
        }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64   *p0 = p + i * stride;
          const fp64   *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const __m128d a = _mm_loadu_pd( p0 ), b = _mm_loadu_pd( p1 );
          x = _mm_unpacklo_pd( a, b );
          y = _mm_unpackhi_pd( a, b );
          z = _mm_setr_pd( p0[2], p1[2] );
        }
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const __m128i v = _mm_cvttpd_epi32( a );
          out[0]          = uint32( _mm_cvtsi128_si32( v ) );
          if( count > 1 ) {
            out[1] = uint32( _mm_cvtsi128_si32( _mm_srli_si128( v, 4 ) ) );
          }
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return _mm_loadu_pd( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return _mm_loadu_pd( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return _mm_cvtps_pd( _mm_castsi128_ps( _mm_loadl_epi64( (const __m128i *)a ) ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return loadu( a + i );
          }
          return _mm_set1_pd( a[i] );
        }
      };
      // fp32 lanes: 4 floats in an __m128, for scans that compute in fp32 (the float-shapes
      // plan's mixed precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 4;
        using reg                    = __m128;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return _mm_set1_ps( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm_add_ps( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm_mul_ps( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm_max_ps( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          return uint32( _mm_movemask_ps( _mm_cmpge_ps( a, b ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) {
          __m128 m = _mm_max_ps( a, _mm_movehl_ps( a, a ) );
          m        = _mm_max_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        // For the one-pass fp32 scan: masks, select (SSE2 only), the smallest, lane indices.
        using mask = __m128;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm_cmpgt_ps( a, b );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm_cmpeq_ps( a, b );
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return _mm_or_ps( _mm_and_ps( m, a ), _mm_andnot_ps( m, b ) );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm_min_ps( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) {
          __m128 m = _mm_min_ps( a, _mm_movehl_ps( a, a ) );
          m        = _mm_min_ss( m, _mm_shuffle_ps( m, m, 1 ) );
          return _mm_cvtss_f32( m );
        }
        static STYX_FORCE_INLINE reg iota() { return _mm_setr_ps( 0, 1, 2, 3 ); }
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          return _mm_setr_ps(
            fp32( i ), fp32( i + 1 < e ? i + 1 : i ), fp32( i + 2 < e ? i + 2 : i ),
            fp32( i + 3 < e ? i + 3 : i )
          );
        }
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return _mm_loadu_ps( a ); }
        // Values i to i + 3; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return _mm_loadu_ps( a + i );
          }
          return _mm_setr_ps(
            a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i + 3 < e ? i + 3 : i]
          );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return _mm_movelh_ps(
            _mm_cvtpd_ps( _mm_loadu_pd( a ) ), _mm_cvtpd_ps( _mm_loadu_pd( a + 2 ) )
          );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          return _mm_setr_ps(
            fp32( a[i] ), fp32( a[i + 1 < e ? i + 1 : i] ), fp32( a[i + 2 < e ? i + 2 : i] ),
            fp32( a[i + 3 < e ? i + 3 : i] )
          );
        }
      };
    } // namespace sse

    namespace helpers {
      using lanes   = sse::lanes;
      using lanes_f = sse::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_NEON )

// The batch code's lanes on ARM64 NEON: 2 doubles in a float64x2_t (namespace styx::batch::neon,
// not part of the API).

namespace styx {
  namespace batch {
    namespace neon {

      struct lanes {
        static constexpr usize width = 2;
        using reg                    = float64x2_t;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) { return vaddq_f64( a, b ); }
        static STYX_FORCE_INLINE reg sub( const reg &a, const reg &b ) { return vsubq_f64( a, b ); }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return vmaxnmq_f64( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return vminnmq_f64( a, b );
        }

        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) { return vmulq_f64( a, b ); }
        static STYX_FORCE_INLINE reg div( const reg &a, const reg &b ) { return vdivq_f64( a, b ); }
        static STYX_FORCE_INLINE reg sqrt( const reg &a ) { return vsqrtq_f64( a ); }
        static STYX_FORCE_INLINE reg zero() { return vdupq_n_f64( 0.0 ); }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return vdupq_n_f64( a ); }

        // a * b + c and a * b - c, fused with VECMATH_HAS_FMA as vecmath's formulas are.
        static STYX_FORCE_INLINE reg fmadd( const reg &a, const reg &b, const reg &c ) {
          return vfmaq_f64( c, a, b );
        }
        static STYX_FORCE_INLINE reg fmsub( const reg &a, const reg &b, const reg &c ) {
          return vfmaq_f64( vnegq_f64( c ), a, b );
        }

        using mask = uint64x2_t;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) { return vcgtq_f64( a, b ); }
        static STYX_FORCE_INLINE mask lt( const reg &a, const reg &b ) { return vcltq_f64( a, b ); }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) { return vceqq_f64( a, b ); }
        static STYX_FORCE_INLINE reg  hmax( const reg &a ) { return vpmaxnmq_f64( a, a ); }
        static STYX_FORCE_INLINE reg  hmin( const reg &a ) { return vpminnmq_f64( a, a ); }
        static STYX_FORCE_INLINE fp64 first( const reg &a ) { return vgetq_lane_f64( a, 0 ); }
        static STYX_FORCE_INLINE uint32 bits( const mask &m ) {
          return uint32( ( vgetq_lane_u64( m, 0 ) & 1u ) | ( vgetq_lane_u64( m, 1 ) & 2u ) );
        }
        static STYX_FORCE_INLINE bool any( const mask &m ) {
          return vmaxvq_u32( vreinterpretq_u32_u64( m ) ) != 0;
        }
        static STYX_FORCE_INLINE reg select( const mask &m, const reg &a, const reg &b ) {
          return vbslq_f64( m, a, b );
        }
        static STYX_FORCE_INLINE void store( fp64 *out, const reg &a ) { vst1q_f64( out, a ); }
        static STYX_FORCE_INLINE reg  indices( usize i, usize e ) {
          const fp64 v[2] = { fp64( i ), fp64( i + 1 < e ? i + 1 : i ) };
          return vld1q_f64( v );
        }

        // Points i and i + 1 of an array of vec3 (halves [ x y ] [ z 0 ]) as x, y and z; past e,
        // point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1 < e ? i + 1 : i];
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        // Points i and i + 1, both there (no clamp).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[i];
          const vec3 &p1 = p[i + 1];
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        // The same of vec3f, transposed as floats and then widened.
        static STYX_FORCE_INLINE void widen_aos(
          const vec3f &p0, const vec3f &p1, reg &x, reg &y, reg &z
        ) {
          const float32x4_t t = vzip1q_f32( p0.s, p1.s ); // [ x0 x1 y0 y1 ]
          x                   = vcvt_f64_f32( vget_low_f32( t ) );
          y                   = vcvt_f64_f32( vget_high_f32( t ) );
          z                   = vcvt_f64_f32( vget_low_f32( vzip2q_f32( p0.s, p1.s ) ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1 < e ? i + 1 : i], x, y, z );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          widen_aos( p[i], p[i + 1], x, y, z );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize stride, reg &x, reg &y, reg &z
        ) {
          const vec3 &p0 = p[idx[0]];
          const vec3 &p1 = p[idx[stride]];
          x              = vzip1q_f64( p0.h[0], p1.h[0] );
          y              = vzip2q_f64( p0.h[0], p1.h[0] );
          z              = vzip1q_f64( p0.h[1], p1.h[1] );
        }

        static STYX_FORCE_INLINE void store_aos(
          vec3 *out, usize count, const reg &x, const reg &y, const reg &z
        ) {
          const float64x2_t w = vdupq_n_f64( 0.0 );
          out[0].h[0]         = vzip1q_f64( x, y );
          out[0].h[1]         = vzip1q_f64( z, w );
          if( count > 1 ) {
            out[1].h[0] = vzip2q_f64( x, y );
            out[1].h[1] = vzip2q_f64( z, w );
          }
        }

        static STYX_FORCE_INLINE void store( fp64 *out, usize count, const reg &a ) {
          if( count == 2 ) {
            vst1q_f64( out, a );
          } else {
            out[0] = vgetq_lane_f64( a, 0 );
          }
        }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          const fp64       *p0 = p + i * stride;
          const fp64       *p1 = p + ( i + 1 < e ? i + 1 : i ) * stride;
          const float64x2_t a = vld1q_f64( p0 ), b = vld1q_f64( p1 );
          x = vzip1q_f64( a, b );
          y = vzip2q_f64( a, b );
          const fp64 zv[2] = { p0[2], p1[2] };
          z                = vld1q_f64( zv );
        }

        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize count, const reg &a ) {
          const uint64x2_t v = vcvtq_u64_f64( a );
          out[0]             = uint32( vgetq_lane_u64( v, 0 ) );
          if( count > 1 ) {
            out[1] = uint32( vgetq_lane_u64( v, 1 ) );
          }
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return vld1q_f64( a ); }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return vld1q_f64( a + i );
          }
          return vdupq_n_f64( a[i] );
        }

        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) {
          return vcvt_f64_f32( vld1_f32( a ) );
        }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 2 <= e ) {
            return loadu( a + i );
          }
          return vdupq_n_f64( fp64( a[i] ) );
        }
      };

      // fp32 lanes: 4 floats in a float32x4_t, for scans that compute in fp32.
      struct lanes_f {
        static constexpr usize width = 4;
        using reg                    = float32x4_t;

        static STYX_FORCE_INLINE reg set1( fp32 a ) { return vdupq_n_f32( a ); }
        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) { return vaddq_f32( a, b ); }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) { return vmulq_f32( a, b ); }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return vmaxnmq_f32( a, b );
        }
        // Lane k of a >= b as bit k.
        static STYX_FORCE_INLINE uint32 ge_bits( const reg &a, const reg &b ) {
          static constexpr uint32_t w[4] = { 1, 2, 4, 8 };
          return vaddvq_u32( vandq_u32( vcgeq_f32( a, b ), vld1q_u32( w ) ) );
        }
        static STYX_FORCE_INLINE fp32 hmax( const reg &a ) { return vmaxnmvq_f32( a ); }

        using mask = uint32x4_t;
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) { return vcgtq_f32( a, b ); }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) { return vceqq_f32( a, b ); }
        static STYX_FORCE_INLINE reg  select( const mask &m, const reg &a, const reg &b ) {
          return vbslq_f32( m, a, b );
        }
        static STYX_FORCE_INLINE reg  emin( const reg &a, const reg &b ) {
          return vminnmq_f32( a, b );
        }
        static STYX_FORCE_INLINE fp32 hmin( const reg &a ) { return vminnmvq_f32( a ); }
        static STYX_FORCE_INLINE reg  iota() {
          static constexpr fp32 v[4] = { 0.0f, 1.0f, 2.0f, 3.0f };
          return vld1q_f32( v );
        }
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          const fp32 v[4] = {
            fp32( i ), fp32( i + 1 < e ? i + 1 : i ), fp32( i + 2 < e ? i + 2 : i ),
            fp32( i + 3 < e ? i + 3 : i )
          };
          return vld1q_f32( v );
        }
        // Values i to i + 3, all there.
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return vld1q_f32( a ); }
        // Values i to i + 3; past e, value i again.
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return vld1q_f32( a + i );
          }
          const fp32 v[4] = {
            a[i], a[i + 1 < e ? i + 1 : i], a[i + 2 < e ? i + 2 : i], a[i + 3 < e ? i + 3 : i]
          };
          return vld1q_f32( v );
        }
        // The same from doubles, rounded to floats as they load.
        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) {
          return vcvt_high_f32_f64( vcvt_f32_f64( vld1q_f64( a ) ), vld1q_f64( a + 2 ) );
        }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize e ) {
          if( i + 4 <= e ) {
            return loadu( a + i );
          }
          const fp32 v[4] = {
            fp32( a[i] ), fp32( a[i + 1 < e ? i + 1 : i] ), fp32( a[i + 2 < e ? i + 2 : i] ),
            fp32( a[i + 3 < e ? i + 3 : i] )
          };
          return vld1q_f32( v );
        }
      };
    } // namespace neon

    namespace helpers {
      using lanes   = neon::lanes;
      using lanes_f = neon::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else

// The batch code's lanes in the scalar build: one double (namespace styx::batch::scalar, not
// part of the API).

namespace styx {
  namespace batch {
    namespace scalar {

      struct lanes {
        static constexpr usize width = 1;
        using reg                    = fp64;

        static STYX_FORCE_INLINE reg add( reg a, reg b ) { return a + b; }
        static STYX_FORCE_INLINE reg sub( reg a, reg b ) { return a - b; }
        static STYX_FORCE_INLINE reg emax( reg a, reg b ) { return a > b ? a : b; }
        static STYX_FORCE_INLINE reg emin( reg a, reg b ) { return a < b ? a : b; }
        static STYX_FORCE_INLINE reg mul( reg a, reg b ) { return a * b; }
        static STYX_FORCE_INLINE reg div( reg a, reg b ) { return a / b; }
        static STYX_FORCE_INLINE reg sqrt( reg a ) { return ::sqrt( a ); }
        static STYX_FORCE_INLINE reg zero() { return 0; }
        static STYX_FORCE_INLINE reg set1( fp64 a ) { return a; }
        static STYX_FORCE_INLINE reg fmadd( reg a, reg b, reg c ) {
          return styx::helpers::fmadd( a, b, c );
        }
        static STYX_FORCE_INLINE reg fmsub( reg a, reg b, reg c ) {
          return styx::helpers::fmsub( a, b, c );
        }

        using mask = bool;
        static STYX_FORCE_INLINE mask   gt( reg a, reg b ) { return a > b; }
        static STYX_FORCE_INLINE mask   lt( reg a, reg b ) { return a < b; }
        static STYX_FORCE_INLINE mask   eq( reg a, reg b ) { return a == b; }
        static STYX_FORCE_INLINE reg    hmax( reg a ) { return a; }
        static STYX_FORCE_INLINE reg    hmin( reg a ) { return a; }
        static STYX_FORCE_INLINE fp64   first( reg a ) { return a; }
        static STYX_FORCE_INLINE uint32 bits( mask m ) { return m ? 1u : 0u; }
        static STYX_FORCE_INLINE bool   any( mask m ) { return m; }
        static STYX_FORCE_INLINE reg    select( mask m, reg a, reg b ) { return m ? a : b; }
        static STYX_FORCE_INLINE void   store( fp64 *out, reg a ) { *out = a; }
        static STYX_FORCE_INLINE reg    indices( usize i, usize ) { return fp64( i ); }

        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize, reg &x, reg &y, reg &z
        ) {
          x = p[i].x;
          y = p[i].y;
          z = p[i].z;
        }

        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          x = p[i].x;
          y = p[i].y;
          z = p[i].z;
        }

        // The same of vec3f, widened.
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize, reg &x, reg &y, reg &z
        ) {
          load_aos_full( p, i, x, y, z );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          x = fp64( p[i].x );
          y = fp64( p[i].y );
          z = fp64( p[i].z );
        }

        static STYX_FORCE_INLINE void gather_aos_full(
          const vec3 *p, const uint32 *idx, usize, reg &x, reg &y, reg &z
        ) {
          x = p[idx[0]].x;
          y = p[idx[0]].y;
          z = p[idx[0]].z;
        }
        static STYX_FORCE_INLINE void store_aos( vec3 *out, usize, reg x, reg y, reg z ) {
          out[0] = vec3( x, y, z );
        }
        static STYX_FORCE_INLINE void store( fp64 *out, usize, reg a ) { out[0] = a; }

        static STYX_FORCE_INLINE void load_strided(
          const fp64 *p, usize stride, usize i, usize, reg &x, reg &y, reg &z
        ) {
          x = p[i * stride];
          y = p[i * stride + 1];
          z = p[i * stride + 2];
        }
        static STYX_FORCE_INLINE void store_u32( uint32 *out, usize, reg a ) {
          out[0] = uint32( a );
        }

        static STYX_FORCE_INLINE reg loadu( const fp64 *a ) { return a[0]; }
        static STYX_FORCE_INLINE reg load( const fp64 *a, usize i, usize ) { return a[i]; }
        // The same from floats, widened to doubles (exact).
        static STYX_FORCE_INLINE reg loadu( const fp32 *a ) { return fp64( a[0] ); }
        static STYX_FORCE_INLINE reg load( const fp32 *a, usize i, usize ) { return fp64( a[i] ); }
      };
      // fp32 lanes: one float, for scans that compute in fp32 (the float-shapes plan's mixed
      // precision). Only what those scans use.
      struct lanes_f {
        static constexpr usize width = 1;
        using reg                    = fp32;

        static STYX_FORCE_INLINE reg    set1( fp32 a ) { return a; }
        static STYX_FORCE_INLINE reg    add( reg a, reg b ) { return a + b; }
        static STYX_FORCE_INLINE reg    mul( reg a, reg b ) { return a * b; }
        static STYX_FORCE_INLINE reg    emax( reg a, reg b ) { return a > b ? a : b; }
        static STYX_FORCE_INLINE uint32 ge_bits( reg a, reg b ) { return a >= b ? 1u : 0u; }
        static STYX_FORCE_INLINE fp32   hmax( reg a ) { return a; }
        using mask = bool;
        static STYX_FORCE_INLINE mask gt( reg a, reg b ) { return a > b; }
        static STYX_FORCE_INLINE mask eq( reg a, reg b ) { return a == b; }
        static STYX_FORCE_INLINE reg  select( mask m, reg a, reg b ) { return m ? a : b; }
        static STYX_FORCE_INLINE reg  emin( reg a, reg b ) { return a < b ? a : b; }
        static STYX_FORCE_INLINE fp32 hmin( reg a ) { return a; }
        static STYX_FORCE_INLINE reg  indices( usize i, usize ) { return fp32( i ); }
        static STYX_FORCE_INLINE reg  iota() { return 0; }
        static STYX_FORCE_INLINE reg  loadu( const fp32 *a ) { return a[0]; }
        static STYX_FORCE_INLINE reg  load( const fp32 *a, usize i, usize ) { return a[i]; }
        static STYX_FORCE_INLINE reg  loadu( const fp64 *a ) { return fp32( a[0] ); }
        static STYX_FORCE_INLINE reg  load( const fp64 *a, usize i, usize ) { return fp32( a[i] ); }
      };
    } // namespace scalar

    namespace helpers {
      using lanes   = scalar::lanes;
      using lanes_f = scalar::lanes_f;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#endif
#endif
#endif

// At AVX-512 also the wide lanes, for the scans that use them.
#if defined( VECMATH_HAS_AVX512 )

// Wide lanes at AVX-512: 8 doubles in an __m512d (namespace styx::batch::avx512, not part of the
// API), for the scans where the full register pays: furthest_along on vec3s, whose transpose
// takes as many two-register permutes per 8 points as the avx one takes shuffles per 4. Only
// what that scan needs.

namespace styx {
  namespace batch {
    namespace avx512 {

      struct wide_lanes {
        static constexpr usize width = 8;
        using reg                    = __m512d;
        using mask                   = __mmask8;

        static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) {
          return _mm512_add_pd( a, b );
        }
        static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) {
          return _mm512_mul_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
          return _mm512_max_pd( a, b );
        }
        static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
          return _mm512_min_pd( a, b );
        }
        static STYX_FORCE_INLINE reg  set1( fp64 a ) { return _mm512_set1_pd( a ); }
        static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
          return _mm512_cmp_pd_mask( a, b, _CMP_GT_OQ );
        }
        static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
          return _mm512_cmp_pd_mask( a, b, _CMP_EQ_OQ );
        }
        static STYX_FORCE_INLINE reg select( mask m, const reg &a, const reg &b ) {
          return _mm512_mask_blend_pd( m, b, a );
        }
        static STYX_FORCE_INLINE reg hmax( const reg &a ) {
          return set1( _mm512_reduce_max_pd( a ) );
        }
        static STYX_FORCE_INLINE reg hmin( const reg &a ) {
          return set1( _mm512_reduce_min_pd( a ) );
        }
        static STYX_FORCE_INLINE fp64   first( const reg &a ) { return _mm512_cvtsd_f64( a ); }
        static STYX_FORCE_INLINE uint32 bits( mask m ) { return uint32( m ); }

        // The indices i to i + 7 as doubles, past e i again.
        static STYX_FORCE_INLINE reg indices( usize i, usize e ) {
          const reg at =
            _mm512_add_pd( set1( fp64( i ) ), _mm512_setr_pd( 0, 1, 2, 3, 4, 5, 6, 7 ) );
          const mask past = _mm512_cmp_pd_mask( at, set1( fp64( e ) ), _CMP_GE_OQ );
          return _mm512_mask_blend_pd( past, at, set1( fp64( i ) ) );
        }

        // Points two a register ([ x0 y0 z0 0 x1 y1 z1 0 ] and so on) into x, y and z: two
        // permutes per pair of registers, then 128-bit block shuffles.
        static STYX_FORCE_INLINE void transpose(
          const reg &q0, const reg &q1, const reg &q2, const reg &q3, reg &x, reg &y, reg &z
        ) {
          const __m512i ixy = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
          const __m512i iz  = _mm512_setr_epi64( 2, 6, 10, 14, 2, 6, 10, 14 );
          const reg     u   = _mm512_permutex2var_pd( q0, ixy, q1 ); // [ x0-3 y0-3 ]
          const reg     v   = _mm512_permutex2var_pd( q0, iz, q1 );  // [ z0-3 z0-3 ]
          const reg     u2  = _mm512_permutex2var_pd( q2, ixy, q3 ); // [ x4-7 y4-7 ]
          const reg     v2  = _mm512_permutex2var_pd( q2, iz, q3 );
          x                 = _mm512_shuffle_f64x2( u, u2, 0x44 );
          y                 = _mm512_shuffle_f64x2( u, u2, 0xEE );
          z                 = _mm512_shuffle_f64x2( v, v2, 0x44 );
        }

        static STYX_FORCE_INLINE reg two( const vec3 &a, const vec3 &b ) {
          return _mm512_insertf64x4( _mm512_castpd256_pd512( a.s ), b.s, 1 );
        }

        // Points i to i + 7 of an array of vec3, past e point i again.
        static STYX_FORCE_INLINE void load_aos(
          const vec3 *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          usize k[8];
          for( usize j = 0; j < 8; ++j ) {
            k[j] = i + j < e ? i + j : i;
          }
          transpose(
            two( p[k[0]], p[k[1]] ), two( p[k[2]], p[k[3]] ), two( p[k[4]], p[k[5]] ),
            two( p[k[6]], p[k[7]] ), x, y, z
          );
        }

        // Points i to i + 7, all there (no clamps).
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3 *p, usize i, reg &x, reg &y, reg &z
        ) {
          const fp64 *f = &p[i].x;
          transpose(
            _mm512_loadu_pd( f ), _mm512_loadu_pd( f + 8 ), _mm512_loadu_pd( f + 16 ),
            _mm512_loadu_pd( f + 24 ), x, y, z
          );
        }

        // The same of vec3f, widened two points a register and then transposed.
        static STYX_FORCE_INLINE reg two( const vec3f &a, const vec3f &b ) {
          return _mm512_cvtps_pd( _mm256_insertf128_ps( _mm256_castps128_ps256( a.s ), b.s, 1 ) );
        }
        static STYX_FORCE_INLINE void load_aos(
          const vec3f *p, usize i, usize e, reg &x, reg &y, reg &z
        ) {
          usize k[8];
          for( usize j = 0; j < 8; ++j ) {
            k[j] = i + j < e ? i + j : i;
          }
          transpose(
            two( p[k[0]], p[k[1]] ), two( p[k[2]], p[k[3]] ), two( p[k[4]], p[k[5]] ),
            two( p[k[6]], p[k[7]] ), x, y, z
          );
        }
        static STYX_FORCE_INLINE void load_aos_full(
          const vec3f *p, usize i, reg &x, reg &y, reg &z
        ) {
          const fp32 *f = &p[i].x;
          transpose(
            _mm512_cvtps_pd( _mm256_loadu_ps( f ) ), _mm512_cvtps_pd( _mm256_loadu_ps( f + 8 ) ),
            _mm512_cvtps_pd( _mm256_loadu_ps( f + 16 ) ),
            _mm512_cvtps_pd( _mm256_loadu_ps( f + 24 ) ), x, y, z
          );
        }
      };
    } // namespace avx512

    namespace helpers {
      using avx512::wide_lanes;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#endif


// The scans for the furthest point (namespace styx::batch::helpers, not part of the API), written
// once over the level's lanes. The formulas are vecmath's: dot is fmadd( ax, bx, ay by ) + az bz,
// fused with VECMATH_HAS_FMA, so the distances equal the per-value code's bit for bit.

namespace styx {
  namespace batch {
    namespace helpers {

      STYX_FORCE_INLINE lanes::reg dot_lanes(
        const lanes::reg &ax, const lanes::reg &ay, const lanes::reg &az, const lanes::reg &bx,
        const lanes::reg &by, const lanes::reg &bz
      ) {
        return lanes::add( lanes::fmadd( ax, bx, lanes::mul( ay, by ) ), lanes::mul( az, bz ) );
      }

      // The two layouts: lanes::width points from i (past n, point i again), the same with them
      // all there, and point i alone.
      struct from_vec3s {
        const vec3            *p;
        STYX_FORCE_INLINE void load(
          usize i, usize n, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          lanes::load_aos( p, i, n, x, y, z );
        }
        STYX_FORCE_INLINE void full( usize i, lanes::reg &x, lanes::reg &y, lanes::reg &z ) const {
          lanes::load_aos_full( p, i, x, y, z );
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return p[i]; }
      };

      struct from_arrays {
        const fp64            *px, *py, *pz;
        STYX_FORCE_INLINE void load(
          usize i, usize n, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          x = lanes::load( px, i, n );
          y = lanes::load( py, i, n );
          z = lanes::load( pz, i, n );
        }
        STYX_FORCE_INLINE void full( usize i, lanes::reg &x, lanes::reg &y, lanes::reg &z ) const {
          x = lanes::loadu( px + i );
          y = lanes::loadu( py + i );
          z = lanes::loadu( pz + i );
        }
        STYX_FORCE_INLINE vec3 at( usize i ) const { return vec3( px[i], py[i], pz[i] ); }
      };

      // What a scan measures: `all` the values it needs in every lane, `of` the distances of
      // lanes::width points from i (past n, point i again).
      struct line_distance {
        vec3 a, u;
        struct all {
          lanes::reg ax, ay, az, ux, uy, uz;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.ux = lanes::set1( u.x );
          r.uy = lanes::set1( u.y );
          r.uz = lanes::set1( u.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg dx = lanes::sub( x, s.ax );
          const lanes::reg dy = lanes::sub( y, s.ay );
          const lanes::reg dz = lanes::sub( z, s.az );
          const lanes::reg t  = dot_lanes( dx, dy, dz, s.ux, s.uy, s.uz );
          const lanes::reg ex = lanes::sub( dx, lanes::mul( s.ux, t ) );
          const lanes::reg ey = lanes::sub( dy, lanes::mul( s.uy, t ) );
          const lanes::reg ez = lanes::sub( dz, lanes::mul( s.uz, t ) );
          return lanes::sqrt( dot_lanes( ex, ey, ez, ex, ey, ez ) );
        }
      };

      struct plane_distance {
        vec3 a, normal;
        struct all {
          lanes::reg ax, ay, az, nx, ny, nz;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.nx = lanes::set1( normal.x );
          r.ny = lanes::set1( normal.y );
          r.nz = lanes::set1( normal.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg h = dot_lanes(
            lanes::sub( x, s.ax ), lanes::sub( y, s.ay ), lanes::sub( z, s.az ), s.nx, s.ny, s.nz
          );
          return lanes::emax( h, lanes::sub( lanes::zero(), h ) ); // | h |
        }
      };

      // The same from a plane given by its offset.
      struct plane_height {
        vec3 normal;
        fp64 offset;
        struct all {
          lanes::reg nx, ny, nz, offset;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.nx     = lanes::set1( normal.x );
          r.ny     = lanes::set1( normal.y );
          r.nz     = lanes::set1( normal.z );
          r.offset = lanes::set1( offset );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg h = lanes::sub( dot_lanes( s.nx, s.ny, s.nz, x, y, z ), s.offset );
          return lanes::emax( h, lanes::sub( lanes::zero(), h ) );
        }
      };

      // cross( e, p - a ) as vecmath's: each element fmsub( a, b, c d ).
      struct triangle_size {
        vec3 a, e;
        struct all {
          lanes::reg ax, ay, az, ex, ey, ez;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.ax = lanes::set1( a.x );
          r.ay = lanes::set1( a.y );
          r.az = lanes::set1( a.z );
          r.ex = lanes::set1( e.x );
          r.ey = lanes::set1( e.y );
          r.ez = lanes::set1( e.z );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize, usize
        ) const {
          const lanes::reg dx = lanes::sub( x, s.ax );
          const lanes::reg dy = lanes::sub( y, s.ay );
          const lanes::reg dz = lanes::sub( z, s.az );
          const lanes::reg cx = lanes::fmsub( s.ey, dz, lanes::mul( s.ez, dy ) );
          const lanes::reg cy = lanes::fmsub( s.ez, dx, lanes::mul( s.ex, dz ) );
          const lanes::reg cz = lanes::fmsub( s.ex, dy, lanes::mul( s.ey, dx ) );
          return dot_lanes( cx, cy, cz, cx, cy, cz );
        }
      };

      // -1 for a point whose value is below the floor.
      struct point_distance {
        vec3        c;
        const fp64 *values;
        fp64        floor;
        struct all {
          lanes::reg cx, cy, cz, floor, none;
        };
        STYX_FORCE_INLINE all spread() const {
          all r;
          r.cx    = lanes::set1( c.x );
          r.cy    = lanes::set1( c.y );
          r.cz    = lanes::set1( c.z );
          r.floor = lanes::set1( floor );
          r.none  = lanes::set1( -1 );
          return r;
        }
        STYX_FORCE_INLINE lanes::reg of(
          const all &s, const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, usize i,
          usize n
        ) const {
          const lanes::reg dx = lanes::sub( x, s.cx );
          const lanes::reg dy = lanes::sub( y, s.cy );
          const lanes::reg dz = lanes::sub( z, s.cz );
          const lanes::reg v  = lanes::load( values, i, n );
          return lanes::select(
            lanes::lt( v, s.floor ), s.none, dot_lanes( dx, dy, dz, dx, dy, dz )
          );
        }
      };

      // lanes::width points at a time, each lane keeping its largest distance and the index of the
      // first point that reached it (strictly greater replaces, from -1, so a distance that isn't
      // a number is passed over); then of the lanes that reach the overall largest, the lowest
      // index. The groups go round C chains (8 lanes in all, at least 2 chains), as in
      // furthest_along_chains. Store: writes every point's distance to out.
      template <bool Store, class Points, class Measure>
      STYX_FORCE_INLINE furthest_point
        furthest_measured( const Points &pts, const Measure &m, usize n, fp64 *out ) {
        typedef lanes               L;
        typedef L::reg              reg;
        constexpr usize             W = L::width, C = W >= 4 ? 2 : 8 / W;
        const typename Measure::all s    = m.spread();
        const reg                   iota = L::indices( 0, W );
        const reg                   step = L::set1( fp64( C * W ) );
        reg                         best[C], best_at[C], at[C];
        for( usize c = 0; c < C; ++c ) {
          best[c]    = L::set1( -1 );
          best_at[c] = L::zero();
          at[c]      = L::add( L::set1( fp64( c * W ) ), iota );
        }
        usize i = 0;
        for( ; i + C * W <= n; i += C * W ) {
          for( usize c = 0; c < C; ++c ) {
            const usize k = i + c * W;
            reg         x, y, z;
            pts.full( k, x, y, z );
            const reg v = m.of( s, x, y, z, k, n );
            if( Store ) {
              L::store( out + k, v );
            }
            const L::mask up = L::gt( v, best[c] );
            best[c]          = L::select( up, v, best[c] );
            best_at[c]       = L::select( up, at[c], best_at[c] );
            at[c]            = L::add( at[c], step );
          }
        }
        // The last groups: full ones on the chain whose indices come next, then a short one.
        for( usize c = 0; i + W <= n; i += W, ++c ) {
          reg x, y, z;
          pts.full( i, x, y, z );
          const reg v = m.of( s, x, y, z, i, n );
          if( Store ) {
            L::store( out + i, v );
          }
          const L::mask up = L::gt( v, best[c] );
          best[c]          = L::select( up, v, best[c] );
          best_at[c]       = L::select( up, at[c], best_at[c] );
        }
        if( i < n ) {
          reg x, y, z;
          pts.load( i, n, x, y, z );
          const reg v = m.of( s, x, y, z, i, n );
          if( Store ) {
            L::store( out + i, n - i, v );
          }
          const L::mask up = L::gt( v, best[0] );
          best[0]          = L::select( up, v, best[0] );
          best_at[0]       = L::select( up, L::indices( i, n ), best_at[0] );
        }
        reg top = best[0];
        for( usize c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        top           = L::hmax( top );
        const reg big = L::set1( 4294967296.0 );
        reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
        for( usize c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
        }
        const furthest_point r = { uint32( L::first( L::hmin( low ) ) ), L::first( top ) };
        return r;
      }

      // The largest squared distance from c per side and lane, as furthest_measured. A group with
      // no point at a side, the common one, is passed over after one test. Its indices count on
      // past the end and it is not inlined, both as in direction_extremes_lanes.
      template <class Points>
      STYX_NOINLINE side_points furthest_at_sides_lanes(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        typedef lanes   L;
        typedef L::reg  reg;
        constexpr usize W  = L::width;
        const reg       cx = L::set1( c.x ), cy = L::set1( c.y ), cz = L::set1( c.z );
        const reg       none = L::set1( -1 ), zero = L::zero(), step = L::set1( fp64( W ) );
        const uint32    full = ( 1u << W ) - 1;
        reg             s[6], best[6], best_at[6];
        reg             at = L::indices( 0, W );
        fp64            start[6];
        for( int k = 0; k < 6; ++k ) {
          const vec3 d = pts.at( from[k] ) - c;
          start[k]     = dot( d, d );
          s[k]         = L::set1( side[k] );
          best[k]      = L::set1( start[k] );
          best_at[k]   = L::set1( fp64( from[k] ) );
        }
        for( usize i = 0; i < n; i += W, at = L::add( at, step ) ) {
          reg x, y, z;
          if( i + W <= n ) {
            pts.full( i, x, y, z );
          } else {
            pts.load( i, n, x, y, z );
          }
          // How far inside each side: above 0 for all six, the point is at none.
          const reg in[6] = { L::sub( x, s[0] ), L::sub( s[1], x ), L::sub( y, s[2] ),
                              L::sub( s[3], y ), L::sub( z, s[4] ), L::sub( s[5], z ) };
          const reg least = L::emin(
            L::emin( L::emin( in[0], in[1] ), L::emin( in[2], in[3] ) ), L::emin( in[4], in[5] )
          );
          if( L::bits( L::gt( least, zero ) ) == full ) {
            continue;
          }
          const reg dx = L::sub( x, cx ), dy = L::sub( y, cy ), dz = L::sub( z, cz );
          const reg v = dot_lanes( dx, dy, dz, dx, dy, dz );
          for( int k = 0; k < 6; ++k ) {
            const reg     w  = L::select( L::gt( in[k], zero ), none, v );
            const L::mask up = L::gt( w, best[k] );
            best[k]          = L::select( up, w, best[k] );
            best_at[k]       = L::select( up, at, best_at[k] );
          }
        }
        side_points r;
        for( int k = 0; k < 6; ++k ) {
          const reg top = L::hmax( best[k] );
          const reg low =
            L::hmin( L::select( L::eq( best[k], top ), best_at[k], L::set1( 4294967296.0 ) ) );
          r.index[k] = L::first( top ) > start[k] ? uint32( L::first( low ) ) : from[k];
        }
        return r;
      }

      // For few points, one after another: the lanes' start and end cost more than they save.
      template <class Points>
      inline side_points furthest_at_sides_plain(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        side_points r;
        fp64        best[6];
        for( int k = 0; k < 6; ++k ) {
          r.index[k] = from[k];
          best[k]    = len_sqr( pts.at( from[k] ) - c );
        }
        for( usize i = 0; i < n; ++i ) {
          const vec3 q     = pts.at( i );
          const bool at[6] = { q.x <= side[0], q.x >= side[1], q.y <= side[2],
                               q.y >= side[3], q.z <= side[4], q.z >= side[5] };
          const fp64 d     = len_sqr( q - c );
          for( int k = 0; k < 6; ++k ) {
            if( at[k] && d > best[k] ) {
              best[k]    = d;
              r.index[k] = uint32( i );
            }
          }
        }
        return r;
      }

      // From how many points the lanes are faster (Zen 5, clang at v3, 2026-12-25).
      constexpr usize sides_lanes_from = 16;

      template <class Points>
      inline side_points furthest_at_sides(
        const Points &pts, usize n, const vec3 &c, const fp64 *side, const uint32 *from
      ) {
        return n >= sides_lanes_from ? furthest_at_sides_lanes( pts, n, c, side, from ) :
                                       furthest_at_sides_plain( pts, n, c, side, from );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx

namespace styx {
  namespace batch {

    inline furthest_point furthest_from_line(
      const vec3 *points, usize n, const vec3 &a, const vec3 &u, fp64 *distances
    ) {
      const helpers::from_vec3s    pts = { points };
      const helpers::line_distance m   = { a, u };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_line(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &u,
      fp64 *distances
    ) {
      const helpers::from_arrays   pts = { x, y, z };
      const helpers::line_distance m   = { a, u };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &a, const vec3 &normal, fp64 *distances
    ) {
      const helpers::from_vec3s     pts = { points };
      const helpers::plane_distance m   = { a, normal };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &normal,
      fp64 *distances
    ) {
      const helpers::from_arrays    pts = { x, y, z };
      const helpers::plane_distance m   = { a, normal };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &normal, fp64 offset
    ) {
      const helpers::from_vec3s   pts = { points };
      const helpers::plane_height m   = { normal, offset };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &normal, fp64 offset
    ) {
      const helpers::from_arrays  pts = { x, y, z };
      const helpers::plane_height m   = { normal, offset };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point largest_triangle(
      const vec3 *points, usize n, const vec3 &a, const vec3 &b
    ) {
      const helpers::from_vec3s    pts = { points };
      const helpers::triangle_size m   = { a, b - a };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point largest_triangle(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &b
    ) {
      const helpers::from_arrays   pts = { x, y, z };
      const helpers::triangle_size m   = { a, b - a };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline side_points furthest_at_sides(
      const vec3 *points, usize n, const vec3 &c, const fp64 *side, const uint32 *from
    ) {
      const helpers::from_vec3s pts = { points };
      return helpers::furthest_at_sides( pts, n, c, side, from );
    }

    inline side_points furthest_at_sides(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *side,
      const uint32 *from
    ) {
      const helpers::from_arrays pts = { x, y, z };
      return helpers::furthest_at_sides( pts, n, c, side, from );
    }

    inline furthest_point furthest_from_point(
      const vec3 *points, usize n, const vec3 &c, const fp64 *values, fp64 floor
    ) {
      const helpers::from_vec3s     pts = { points };
      const helpers::point_distance m   = { c, values, floor };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point furthest_from_point(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *values,
      fp64 floor
    ) {
      const helpers::from_arrays    pts = { x, y, z };
      const helpers::point_distance m   = { c, values, floor };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }
  } // namespace batch
} // namespace styx


// Extremes along the 26 directions with components in { -1, 0, 1 }: for each, the first point
// furthest along it. Used for the first simplex of a convex hull, the start table of a hull's
// support function, and bounding boxes along those directions.
//
// In all of these a point whose value is NaN is passed over, wherever it lies. When every point's
// is, an index is 0, and extents_along's least is above its most (plus and minus infinity).

namespace styx {
  namespace batch {

    // The 13 pairs of opposite directions with components in { -1, 0, 1 }, pair k along d[k] and
    // against it, in this order: the axes and the corner diagonals first, then the edge
    // diagonals.
    //    0 z         1 y         2 x
    //    3 x-y-z     4 x-y+z     5 x+y-z     6 x+y+z
    //    7 y-z       8 y+z       9 x-y      10 x-z      11 x+z      12 x+y
    // A point's value along d[k] is the plain sum or difference of its coordinates written
    // there, in that order, which is also its dot product with d[k] (exact for those
    // components).
    constexpr uint32 direction_pairs = 13;
    vec3             direction_of_pair( uint32 k );

    // For each pair, the first point furthest along its direction and the first furthest
    // against it (the lowest index on a tie).
    struct direction_extremes_res {
      uint32 along[direction_pairs];
      uint32 against[direction_pairs];
    };

    // Point i is points[i], n > 0. Only the first `pairs` pairs are computed (3: the axes, 7:
    // with the corner diagonals, or 13); the others are left 0.
    direction_extremes_res direction_extremes(
      const vec3 *points, usize n, uint32 pairs = direction_pairs
    );

    // Point i is ( x[i], y[i], z[i] ), n > 0; otherwise as above.
    direction_extremes_res direction_extremes(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, uint32 pairs = direction_pairs
    );

    // The index i of the point ( x[i], y[i], z[i] ) furthest along d, among n points: the one
    // with the largest ( x[i] d.x + y[i] d.y ) + z[i] d.z, computed with separate multiplies and
    // additions at every level. If several points tie, the lowest i wins. 0 for n = 0. A support
    // function's search over a convex shape's vertices.
    uint32 furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d );

    // The same over fp32 arrays, each value widened to fp64 as it loads: the answer is exactly
    // the fp64 arrays' answer on the widened values, at every level. A float hull's support.
    uint32 furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d );

    // The same answer computed mostly in fp32: bound is at least every |x[i]|, |y[i]| and |z[i]|
    // (a hull's largest coordinate). From the level's threshold on (320 points at avx and up, 112
    // at v1 and v2, 40 in the scalar build) it finds in fp32 every point that could be the
    // furthest, with a margin from bound, and decides those in fp64; below, the widened scan.
    // Either way the answer is the overload above's, exactly; from a few hundred points it takes a
    // third to a half of the time (explorations/mixed_precision). Many points within fp32's
    // resolution of the furthest, as on a large flat face seen along its normal, are each decided
    // in fp64 and slow it down.
    uint32 furthest_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    );

    // EXPERIMENT (explorations/fp32_support): the same computed in fp32 only, in one pass; where
    // values tie to within fp32's rounding it may pick a point a little short of the furthest.
    uint32 furthest_along_in_fp32(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    );

    // The same over points[0] to points[n - 1], with the same formula and answer. Slower than the
    // arrays above (about 1.75 times at avx, the transpose's shuffles), but for data that comes as
    // vec3s it saves building them; at AVX-512 it takes 8 points a register.
    uint32 furthest_along( const vec3 *points, usize n, const vec3 &d );

    // How far points reach along three directions and against them: the least and the most of
    // ( x[i] d.x + y[i] d.y ) + z[i] d.z over the points, with d the rows of m in turn. So the
    // points turned by m lie in the box from least to most. One pass for all six, computed as
    // furthest_along does; n > 0. A zero is always +0. The fp32 arrays are widened as they load.
    struct extents_res {
      vec3 least, most;
    };
    extents_res extents_along(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const mat3 &m
    );
    extents_res extents_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const mat3 &m
    );
    // The same over points[0] to points[n - 1], with the same result; vec3f is widened too.
    extents_res extents_along( const vec3 *points, usize n, const mat3 &m );
    extents_res extents_along( const vec3f *points, usize n, const mat3 &m );
  } // namespace batch
} // namespace styx




// direction_extremes' per-level choices, from the level's folder (each file included once).

#if defined( VECMATH_HAS_AVX )

// direction_extremes at the avx level and up (also v3 and v4, the same lanes) (namespace
// styx::batch::avx, not part of the API): from how many points the blocks with a search beat the
// one pass with index lanes, for 7 pairs on vec3 points (Quickhull's extremes) and for 13 pairs on
// separate x, y and z arrays (a hull's start table); and from how many points furthest_along's
// chains beat its max-then-search. Measured on Zen 5, clang, 2026-12-14, over distinct point sets
// with each call waiting on the last one's answer, as a build or a support query does. usize(
// -1 ): never.

namespace styx {
  namespace batch {
    namespace avx {
      struct extremes_level {
        static constexpr usize blocks_from_7  = 1600;
        static constexpr usize blocks_from_13 = usize( -1 );
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr usize chains_from = 8;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. Timed as a float hull's support in contact
        // queries, each support waiting on the last, 8 floats a register: it loses at 256 points,
        // breaks even at 320 and gains from 384 (clang and MSVC, 2026-12-19,
        // explorations/hull_climb). A benchmark repeating its directions had it gain from 96.
        static constexpr usize filtered_from = 320;
        // furthest_along on vec3s: from 64 points at avx and v3 and at v4 with 8 points a register
        // (2026-12-18, the support_scan exploration).
        static constexpr usize chains_aos_from = 64;
      };
    } // namespace avx

    namespace helpers {
      using extremes_level = avx::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_SSE2 )

// direction_extremes at v1 and v2 (namespace styx::batch::sse, not part of the API): from how many
// points the blocks with a search beat the one pass with index lanes, for 7 pairs on vec3 points
// (Quickhull's extremes) and for 13 pairs on separate x, y and z arrays (a hull's start table); and
// from how many points furthest_along's chains beat its max-then-search. Measured on Zen 5, clang,
// 2026-12-14, over distinct point sets with each call waiting on the last one's answer, as a build
// or a support query does. usize( -1 ): never.

namespace styx {
  namespace batch {
    namespace sse {
      struct extremes_level {
        static constexpr usize blocks_from_7  = 832;
        static constexpr usize blocks_from_13 = 3072;
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr usize chains_from = 8;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. Timed as a float hull's support in contact
        // queries, each support waiting on the last, 4 floats a register: it breaks even at 96
        // points and gains from 128, so the crossover between (clang and MSVC, 2026-12-19,
        // explorations/hull_climb). A benchmark repeating its directions had it gain from 48.
        static constexpr usize filtered_from = 112;
        // furthest_along on vec3s: never at v1 and v2: the search was faster up to 16,384 points
        // (2026-12-18, the support_scan exploration).
        static constexpr usize chains_aos_from = usize( -1 );
      };
    } // namespace sse

    namespace helpers {
      using extremes_level = sse::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_NEON )

// direction_extremes on ARM64 NEON (namespace styx::batch::neon, not part of the API):
// crossover thresholds between single-pass index-lane scans and block-max / search passes.
// NEON has 128-bit registers (2 doubles or 4 floats per register) with single-instruction bsl.

namespace styx {
  namespace batch {
    namespace neon {
      struct extremes_level {
        static constexpr usize blocks_from_7   = 2048;
        static constexpr usize blocks_from_13  = 512;
        static constexpr usize chains_from     = 8;
        static constexpr usize filtered_from   = 112;
        static constexpr usize chains_aos_from = 64;
      };
    } // namespace neon

    namespace helpers {
      using extremes_level = neon::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#else

// direction_extremes at the scalar build (namespace styx::batch::scalar, not part of the API): from
// how many points the blocks with a search beat the one pass with index lanes, for 7 pairs on vec3
// points (Quickhull's extremes) and for 13 pairs on separate x, y and z arrays (a hull's start
// table); and from how many points furthest_along's chains beat its max-then-search. Measured on
// Zen 5, clang, 2026-12-14, over distinct point sets with each call waiting on the last one's
// answer, as a build or a support query does. usize( -1 ): never.

namespace styx {
  namespace batch {
    namespace scalar {
      struct extremes_level {
        static constexpr usize blocks_from_7  = 1280;
        static constexpr usize blocks_from_13 = 768;
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr usize chains_from = 12;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. Timed as a float hull's support in contact
        // queries, each support waiting on the last, one float: it gains from 128 points with
        // clang and at every size with MSVC (0.5 to 0.75 of the time), so averaged over both it
        // breaks even at 32 and gains from 48 (2026-12-19, explorations/hull_climb).
        static constexpr usize filtered_from = 40;
        // furthest_along on vec3s: not measured, as the arrays.
        static constexpr usize chains_aos_from = 12;
      };
    } // namespace scalar

    namespace helpers {
      using extremes_level = scalar::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
#endif
#endif
#endif



// The extremes along the 26 directions (namespace styx::batch::helpers, not part of the API),
// written once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // The values along the first Pairs directions, in direction_of_pair's order.
      template <int Pairs, class Ops, typename T>
      STYX_FORCE_INLINE void pair_sums( const T &x, const T &y, const T &z, T *out ) {
        const T xp = Ops::add( x, y ), xm = Ops::sub( x, y );
        out[0] = z;
        out[1] = y;
        out[2] = x;
        if( Pairs > 3 ) {
          out[3] = Ops::sub( xm, z );
          out[4] = Ops::add( xm, z );
          out[5] = Ops::sub( xp, z );
          out[6] = Ops::add( xp, z );
        }
        if( Pairs > 7 ) {
          out[7]  = Ops::sub( y, z );
          out[8]  = Ops::add( y, z );
          out[9]  = xm;
          out[10] = Ops::sub( x, z );
          out[11] = Ops::add( x, z );
          out[12] = xp;
        }
      }

      // The value along direction k alone, the same operations as pair_sums.
      STYX_FORCE_INLINE fp64 pair_value( int k, fp64 x, fp64 y, fp64 z ) {
        fp64 v = 0;
        switch( k ) {
          case 0: {
            v = z;
          } break;
          case 1: {
            v = y;
          } break;
          case 2: {
            v = x;
          } break;
          case 3: {
            v = ( x - y ) - z;
          } break;
          case 4: {
            v = ( x - y ) + z;
          } break;
          case 5: {
            v = ( x + y ) - z;
          } break;
          case 6: {
            v = ( x + y ) + z;
          } break;
          case 7: {
            v = y - z;
          } break;
          case 8: {
            v = y + z;
          } break;
          case 9: {
            v = x - y;
          } break;
          case 10: {
            v = x - z;
          } break;
          case 11: {
            v = x + z;
          } break;
          case 12: {
            v = x + y;
          } break;
        }
        return v;
      }

      // The two layouts: lanes::width points from i, and point i alone.
      struct points_aos {
        const vec3            *p;
        STYX_FORCE_INLINE void load(
          usize i, usize e, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          lanes::load_aos( p, i, e, x, y, z );
        }
        STYX_FORCE_INLINE fp64 x( usize i ) const { return p[i].x; }
        STYX_FORCE_INLINE fp64 y( usize i ) const { return p[i].y; }
        STYX_FORCE_INLINE fp64 z( usize i ) const { return p[i].z; }
      };

      struct points_soa {
        const fp64            *px, *py, *pz;
        STYX_FORCE_INLINE void load(
          usize i, usize e, lanes::reg &x, lanes::reg &y, lanes::reg &z
        ) const {
          x = lanes::load( px, i, e );
          y = lanes::load( py, i, e );
          z = lanes::load( pz, i, e );
        }
        STYX_FORCE_INLINE fp64 x( usize i ) const { return px[i]; }
        STYX_FORCE_INLINE fp64 y( usize i ) const { return py[i]; }
        STYX_FORCE_INLINE fp64 z( usize i ) const { return pz[i]; }
      };

      // A NaN is never the largest or the smallest, and doesn't hide the values round it: emax and
      // emin give their second operand when either is NaN, so the new value goes first and the
      // largest so far second, and these make the first values fit to begin with.
      template <class L> STYX_FORCE_INLINE typename L::reg no_less( const typename L::reg &v ) {
        return L::emax( v, L::set1( -HUGE_VAL ) );
      }
      template <class L> STYX_FORCE_INLINE typename L::reg no_more( const typename L::reg &v ) {
        return L::emin( v, L::set1( HUGE_VAL ) );
      }

      // For few points: lanes::width points at a time, each lane keeping its largest and smallest
      // value per direction with the index of the first point that reached it (strictly greater or
      // smaller replaces); then of the lanes that reach the overall largest (smallest), the
      // lowest index. A short last group repeats its first point, whose copies count on with
      // indices past the end: they never win, since the first lane holds as large a value at a
      // lower index.
      //
      // Not inlined: it fills the registers, and inlined in a hull build at v2 (clang) the build's
      // speed changed with the code around it, by 8 to 15 % for a budget build of 1,024 points.
      template <int Pairs, class Points>
      STYX_NOINLINE direction_extremes_res direction_extremes_lanes( const Points &pts, usize n ) {
        const lanes::reg step = lanes::set1( fp64( lanes::width ) );
        lanes::reg       at   = lanes::indices( 0, lanes::width );
        lanes::reg       hi[Pairs], lo[Pairs], hi_at[Pairs], lo_at[Pairs];
        {
          lanes::reg x, y, z;
          pts.load( 0, n, x, y, z );
          pair_sums<Pairs, lanes>( x, y, z, hi );
          for( int k = 0; k < Pairs; ++k ) {
            lo[k]    = no_more<lanes>( hi[k] );
            hi[k]    = no_less<lanes>( hi[k] );
            hi_at[k] = lo_at[k] = at;
          }
        }
        for( usize i = lanes::width; i < n; i += lanes::width ) {
          lanes::reg x, y, z, v[direction_pairs];
          pts.load( i, n, x, y, z );
          pair_sums<Pairs, lanes>( x, y, z, v );
          at = lanes::add( at, step );
          for( int k = 0; k < Pairs; ++k ) {
            const lanes::mask up = lanes::gt( v[k], hi[k] ), down = lanes::lt( v[k], lo[k] );
            hi[k]    = lanes::select( up, v[k], hi[k] );
            hi_at[k] = lanes::select( up, at, hi_at[k] );
            lo[k]    = lanes::select( down, v[k], lo[k] );
            lo_at[k] = lanes::select( down, at, lo_at[k] );
          }
        }
        direction_extremes_res r;
        for( uint32 k = 0; k < direction_pairs; ++k ) {
          r.along[k] = r.against[k] = 0;
        }
        for( int k = 0; k < Pairs; ++k ) {
          // Without a branch: which lane holds the largest is random, so testing them one after
          // another mispredicted, up to a quarter of a small hull's build.
          const lanes::reg  big = lanes::set1( 4294967296.0 );
          const lanes::mask top = lanes::eq( hi[k], lanes::hmax( hi[k] ) );
          const lanes::mask low = lanes::eq( lo[k], lanes::hmin( lo[k] ) );
          const fp64 along   = lanes::first( lanes::hmin( lanes::select( top, hi_at[k], big ) ) );
          const fp64 against = lanes::first( lanes::hmin( lanes::select( low, lo_at[k], big ) ) );
          r.along[k]         = along < 4294967296.0 ? uint32( along ) : 0; // none only with NaN
          r.against[k]       = against < 4294967296.0 ? uint32( against ) : 0;
        }
        return r;
      }

      // For many points: lanes::width points at a time in blocks of 64, only the largest and
      // smallest value per block and the first block that reaches each (a third of the index
      // lanes' work per group); then that block alone is searched for the first point.
      template <int Pairs, class Points>
      direction_extremes_res direction_extremes_blocks( const Points &pts, usize n ) {
        const usize block = 64;
        fp64        hi[Pairs], lo[Pairs];
        usize       hi_at[Pairs], lo_at[Pairs];
        for( usize b = 0; b < n; b += block ) {
          const usize e = b + block < n ? b + block : n;
          lanes::reg  bh[Pairs], bl[Pairs];
          {
            lanes::reg x, y, z;
            pts.load( b, e, x, y, z );
            pair_sums<Pairs, lanes>( x, y, z, bh );
            for( int k = 0; k < Pairs; ++k ) {
              bl[k] = no_more<lanes>( bh[k] );
              bh[k] = no_less<lanes>( bh[k] );
            }
          }
          for( usize i = b + lanes::width; i < e; i += lanes::width ) {
            lanes::reg x, y, z, v[direction_pairs];
            pts.load( i, e, x, y, z );
            pair_sums<Pairs, lanes>( x, y, z, v );
            for( int k = 0; k < Pairs; ++k ) {
              bh[k] = lanes::emax( v[k], bh[k] );
              bl[k] = lanes::emin( v[k], bl[k] );
            }
          }
          for( int k = 0; k < Pairs; ++k ) {
            fp64 t[lanes::width], u[lanes::width];
            lanes::store( t, bh[k] );
            lanes::store( u, bl[k] );
            fp64 h = t[0], l = u[0];
            for( usize j = 1; j < lanes::width; ++j ) {
              h = t[j] > h ? t[j] : h;
              l = u[j] < l ? u[j] : l;
            }
            const bool first = b == 0;
            hi_at[k]         = first || h > hi[k] ? b : hi_at[k];
            hi[k]            = first || h > hi[k] ? h : hi[k];
            lo_at[k]         = first || l < lo[k] ? b : lo_at[k];
            lo[k]            = first || l < lo[k] ? l : lo[k];
          }
        }
        direction_extremes_res r;
        for( uint32 k = 0; k < direction_pairs; ++k ) {
          r.along[k] = r.against[k] = 0;
        }
        for( int k = 0; k < Pairs; ++k ) {
          for( int side = 0; side < 2; ++side ) {
            const usize b      = side == 0 ? hi_at[k] : lo_at[k];
            const usize e      = b + block < n ? b + block : n;
            const fp64  target = side == 0 ? hi[k] : lo[k];
            uint32     &out    = side == 0 ? r.along[k] : r.against[k];
            for( usize i = b; i < e; ++i ) {
              if( pair_value( k, pts.x( i ), pts.y( i ), pts.z( i ) ) == target ) {
                out = uint32( i );
                break;
              }
            }
          }
        }
        return r;
      }

      // The level's choice by the number of points (extremes_level, from the level's folder).
      template <class Points>
      direction_extremes_res direction_extremes( const Points &pts, usize n, uint32 pairs ) {
        if( pairs <= 3 ) {
          return direction_extremes_lanes<3>( pts, n );
        }
        if( pairs <= 7 ) {
          return n >= extremes_level::blocks_from_7 ? direction_extremes_blocks<7>( pts, n ) :
                                                      direction_extremes_lanes<7>( pts, n );
        }
        return n >= extremes_level::blocks_from_13 ?
                 direction_extremes_blocks<direction_pairs>( pts, n ) :
                 direction_extremes_lanes<direction_pairs>( pts, n );
      }

      // d in L's lanes, apart from the points (registers next to pointers would pad the struct).
      template <class L> struct along_dir {
        typename L::reg dx, dy, dz;
      };

      template <class L> STYX_FORCE_INLINE along_dir<L> along_dir_of( const vec3 &d ) {
        along_dir<L> r;
        r.dx = L::set1( d.x );
        r.dy = L::set1( d.y );
        r.dz = L::set1( d.z );
        return r;
      }

      // The values along d of points already loaded.
      template <class L>
      STYX_FORCE_INLINE typename L::reg sum_along(
        const typename L::reg &x, const typename L::reg &y, const typename L::reg &z,
        const along_dir<L> &d
      ) {
        return L::add( L::add( L::mul( x, d.dx ), L::mul( y, d.dy ) ), L::mul( z, d.dz ) );
      }

      // furthest_along's two layouts: the values along d of A::lanes_t::width points, at( i, e, d )
      // repeating point i past e, full( i, d ) with them all there (no clamps). load and load_full
      // only load them, for several directions.
      struct along_soa {
        using lanes_t = lanes;
        typedef along_dir<lanes> dir;
        const fp64              *x, *y, *z;
        STYX_FORCE_INLINE void   load(
          usize i, usize e, lanes::reg &px, lanes::reg &py, lanes::reg &pz
        ) const {
          px = lanes::load( x, i, e );
          py = lanes::load( y, i, e );
          pz = lanes::load( z, i, e );
        }
        STYX_FORCE_INLINE void load_full(
          usize i, lanes::reg &px, lanes::reg &py, lanes::reg &pz
        ) const {
          px = lanes::loadu( x + i );
          py = lanes::loadu( y + i );
          pz = lanes::loadu( z + i );
        }
        STYX_FORCE_INLINE lanes::reg at( usize i, usize e, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::load( x, i, e ), d.dx ), lanes::mul( lanes::load( y, i, e ), d.dy )
            ),
            lanes::mul( lanes::load( z, i, e ), d.dz )
          );
        }
        STYX_FORCE_INLINE lanes::reg full( usize i, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::loadu( x + i ), d.dx ), lanes::mul( lanes::loadu( y + i ), d.dy )
            ),
            lanes::mul( lanes::loadu( z + i ), d.dz )
          );
        }
      };

      // The same on fp32 arrays, each value widened to fp64 as it loads (the lanes' fp32 loads),
      // so the arithmetic is the fp64 layout's on the widened values. A layout of its own rather
      // than a template, so that it can compute its own way later.
      struct along_soa_f {
        using lanes_t = lanes;
        typedef along_dir<lanes> dir;
        const fp32              *x, *y, *z;
        STYX_FORCE_INLINE void   load(
          usize i, usize e, lanes::reg &px, lanes::reg &py, lanes::reg &pz
        ) const {
          px = lanes::load( x, i, e );
          py = lanes::load( y, i, e );
          pz = lanes::load( z, i, e );
        }
        STYX_FORCE_INLINE void load_full(
          usize i, lanes::reg &px, lanes::reg &py, lanes::reg &pz
        ) const {
          px = lanes::loadu( x + i );
          py = lanes::loadu( y + i );
          pz = lanes::loadu( z + i );
        }
        STYX_FORCE_INLINE lanes::reg at( usize i, usize e, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::load( x, i, e ), d.dx ), lanes::mul( lanes::load( y, i, e ), d.dy )
            ),
            lanes::mul( lanes::load( z, i, e ), d.dz )
          );
        }
        STYX_FORCE_INLINE lanes::reg full( usize i, const dir &d ) const {
          return lanes::add(
            lanes::add(
              lanes::mul( lanes::loadu( x + i ), d.dx ), lanes::mul( lanes::loadu( y + i ), d.dy )
            ),
            lanes::mul( lanes::loadu( z + i ), d.dz )
          );
        }
      };

      // vec3 points transposed into x, y and z by L's load_aos: the level's lanes, or at AVX-512
      // wide_lanes, 8 points a register.
      // Point is vec3, or vec3f, whose values are widened to fp64 as they load.
      template <class L, class Point = vec3> struct along_aos_in {
        using lanes_t = L;
        typedef typename L::reg reg;
        typedef along_dir<L>    dir;
        const Point            *p;
        STYX_FORCE_INLINE void  load( usize i, usize e, reg &x, reg &y, reg &z ) const {
          L::load_aos( p, i, e, x, y, z );
        }
        STYX_FORCE_INLINE void load_full( usize i, reg &x, reg &y, reg &z ) const {
          L::load_aos_full( p, i, x, y, z );
        }
        STYX_FORCE_INLINE reg at( usize i, usize e, const dir &d ) const {
          reg x, y, z;
          L::load_aos( p, i, e, x, y, z );
          return sum_along<L>( x, y, z, d );
        }
        STYX_FORCE_INLINE reg full( usize i, const dir &d ) const {
          reg x, y, z;
          L::load_aos_full( p, i, x, y, z );
          return sum_along<L>( x, y, z, d );
        }
      };
      typedef along_aos_in<lanes> along_aos;
#if defined( VECMATH_HAS_AVX512 )
      typedef along_aos_in<wide_lanes>        along_aos_wide;
      typedef along_aos_in<wide_lanes, vec3f> along_aos_f; // the widest, for either
#else
      typedef along_aos_in<lanes, vec3f> along_aos_f;
#endif

      // width points at a time, each lane keeping its largest dot product with d and the index of
      // the first point that reached it (strictly greater replaces); then of all lanes that reach
      // the overall largest, the lowest index. The groups go round C chains (8 lanes in all, at
      // least 2 chains), so that the compare and select feeding the next group overlap instead of
      // forming one long chain; each chain still sees its groups in order. A short last group
      // repeats its first point under that point's own index.
      template <class A>
      STYX_FORCE_INLINE uint32 furthest_along_chains( const A &a, usize n, const vec3 &dv ) {
        typedef typename A::lanes_t L;
        typedef typename L::reg     reg;
        typedef typename L::mask    mask;
        if( n == 0 ) {
          return 0;
        }
        const typename A::dir d = along_dir_of<L>( dv );
        constexpr usize       W = L::width, C = W >= 4 ? 2 : 8 / W;
        const reg             iota  = L::indices( 0, W );
        const reg             first = no_less<L>( a.at( 0, n, d ) ), first_at = L::indices( 0, n );
        const reg             step = L::set1( fp64( C * W ) );
        reg                   best[C], best_at[C], at[C];
        for( usize c = 0; c < C; ++c ) {
          best[c]    = first;
          best_at[c] = first_at;
          at[c]      = L::add( L::set1( fp64( ( c + 1 ) * W ) ), iota ); // group c + 1
        }
        usize i = W;
        for( ; i + C * W <= n; i += C * W ) {
          for( usize c = 0; c < C; ++c ) {
            const reg  v  = a.full( i + c * W, d );
            const mask up = L::gt( v, best[c] );
            best[c]       = L::select( up, v, best[c] );
            best_at[c]    = L::select( up, at[c], best_at[c] );
            at[c]         = L::add( at[c], step );
          }
        }
        // The last groups, on chain 0 (their indices follow its own), the index counted on except
        // in a short last group (converting a usize to a double is slow below AVX-512).
        reg tail_at = L::add( L::set1( fp64( uint32( i ) ) ), iota );
        for( ; i < n; i += W ) {
          const reg  v   = a.at( i, n, d );
          const reg  idx = i + W <= n ? tail_at : L::indices( i, n );
          const mask up  = L::gt( v, best[0] );
          best[0]        = L::select( up, v, best[0] );
          best_at[0]     = L::select( up, idx, best_at[0] );
          tail_at        = L::add( tail_at, L::set1( fp64( W ) ) );
        }
        // The largest over every lane, then the lowest index among the lanes that reach it.
        reg top = best[0];
        for( usize c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        top           = L::hmax( top );
        const reg big = L::set1( 4294967296.0 );
        reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
        for( usize c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
        }
        const fp64 index = L::first( L::hmin( low ) );
        return index < 4294967296.0 ? uint32( index ) : 0; // none equal only with NaN
      }

      // For few points: the largest dot product, then the first block with a lane that equals it,
      // which most often is an early one. Blocks of 4 points at every level (4 / width registers,
      // as vec4 does), so the largest goes in independent chains and the search tests 4 points per
      // branch. A point past n repeats the block's first point, so it can't be the first to match.
      template <class A>
      STYX_FORCE_INLINE uint32 furthest_along_search( const A &a, usize n, const vec3 &dv ) {
        typedef typename A::lanes_t L;
        typedef typename L::reg     reg;
        if( n == 0 ) {
          return 0;
        }
        const typename A::dir d = along_dir_of<L>( dv );
        constexpr usize       W = L::width, R = 4 / W;
        reg                   top[R];
        // Block i's register r: unclamped in a full block, else past n the block's first point.
        const usize full = n - n % 4;
        for( usize r = 0; r < R; ++r ) {
          top[r] =
            no_less<L>( full > 0 ? a.full( r * W, d ) : a.at( r * W < n ? r * W : 0, n, d ) );
        }
        usize i = 4;
        for( ; i < full; i += 4 ) {
          for( usize r = 0; r < R; ++r ) {
            top[r] = L::emax( a.full( i + r * W, d ), top[r] );
          }
        }
        if( i < n ) {
          for( usize r = 0; r < R; ++r ) {
            const usize j = i + r * W < n ? i + r * W : i;
            top[r]        = L::emax( a.at( j, n, d ), top[r] );
          }
        }
        reg t = top[0];
        for( usize r = 1; r < R; ++r ) {
          t = L::emax( t, top[r] );
        }
        t = L::hmax( t );
        for( i = 0; i < n; i += 4 ) {
          uint32 b = 0;
          for( usize r = 0; r < R; ++r ) {
            if( i < full ) {
              b |= L::bits( L::eq( a.full( i + r * W, d ), t ) ) << ( r * W );
            } else {
              const usize j = i + r * W < n ? i + r * W : i;
              b |= L::bits( L::eq( a.at( j, n, d ), t ) ) << ( r * W );
            }
          }
          if( b != 0 ) {
            const uint32 lane = ( b & 1 ) != 0 ? 0 : ( b & 2 ) != 0 ? 1 : ( b & 4 ) != 0 ? 2 : 3;
            return uint32( i ) + lane;
          }
        }
        return 0; // only with NaN in d or the points
      }

      // The least and the most along three directions, a register of points at a time, loaded once
      // for all three. Six comparisons for each keep the CPU as busy as their chains let it, so one
      // chain is enough.
      template <class A>
      STYX_FORCE_INLINE extents_res extents_along( const A &a, usize n, const mat3 &m ) {
        typedef typename A::lanes_t L;
        typedef typename L::reg     reg;
        const typename A::dir       d[3] =
          { along_dir_of<L>( m( 0 ) ), along_dir_of<L>( m( 1 ) ), along_dir_of<L>( m( 2 ) ) };
        constexpr usize W = L::width;
        reg             x, y, z, least[3], most[3];
        if( n >= W ) {
          a.load_full( 0, x, y, z );
        } else {
          a.load( 0, n, x, y, z );
        }
        for( uint32 k = 0; k < 3; ++k ) {
          const reg v = sum_along<L>( x, y, z, d[k] );
          least[k]    = no_more<L>( v );
          most[k]     = no_less<L>( v );
        }
        usize i = W;
        for( ; i + W <= n; i += W ) {
          a.load_full( i, x, y, z );
          for( uint32 k = 0; k < 3; ++k ) {
            const reg v = sum_along<L>( x, y, z, d[k] );
            least[k]    = L::emin( v, least[k] );
            most[k]     = L::emax( v, most[k] );
          }
        }
        if( i < n && n >= W ) { // the last W points, some of them again
          a.load_full( n - W, x, y, z );
          for( uint32 k = 0; k < 3; ++k ) {
            const reg v = sum_along<L>( x, y, z, d[k] );
            least[k]    = L::emin( v, least[k] );
            most[k]     = L::emax( v, most[k] );
          }
        }
        const vec3 low(
          L::first( L::hmin( least[0] ) ), L::first( L::hmin( least[1] ) ),
          L::first( L::hmin( least[2] ) )
        );
        const vec3 high(
          L::first( L::hmax( most[0] ) ), L::first( L::hmax( most[1] ) ),
          L::first( L::hmax( most[2] ) )
        );
        const vec3 zero( 0, 0, 0 ); // makes -0 +0: which came out went by the lanes' order
        return extents_res{ low + zero, high + zero };
      }

      // The search for few points, the chains from extremes_level::chains_from on.
      STYX_FORCE_INLINE uint32
        furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d ) {
        const along_soa a = { x, y, z };
        return n >= extremes_level::chains_from ? furthest_along_chains( a, n, d ) :
                                                  furthest_along_search( a, n, d );
      }

      // On fp32 arrays: the same, each value widened to fp64 as it loads, so the answer is the
      // fp64 scan's on the widened values.
      STYX_FORCE_INLINE uint32
        furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d ) {
        const along_soa_f a = { x, y, z };
        return n >= extremes_level::chains_from ? furthest_along_chains( a, n, d ) :
                                                  furthest_along_search( a, n, d );
      }

      // ---- furthest_along on fp32 arrays computed in fp32, decided in fp64 ----
      //
      // For coordinates at most bound in size and d rounded to fp32, the fp32 value
      // ( x dx + y dy ) + z dz is within about 4 u bound |d|_1 of the exact one (u = 2^-24: one
      // rounding of d, the products and the two sums), the fp64 value within far less. So the
      // point with the largest fp64 value has an fp32 value within twice their sum of the fp32
      // largest: the scan takes the fp32 largest of each block, then revisits the blocks that
      // reach that threshold and decides the points in it in fp64, with the formula of the fp64
      // scan, the lowest index on a tie. 8 u covers the threshold's own rounding. d is scaled to
      // a largest component of 1 for the fp32 part (the fp64 values keep d), so neither a tiny
      // nor a huge d loses fp32's range. (explorations/mixed_precision)

      struct along_f {
        lanes_f::reg dx, dy, dz;
        const fp32  *x, *y, *z;
        usize        n;
        // Values i to i + width - 1, all there.
        STYX_FORCE_INLINE lanes_f::reg full( usize i ) const {
          return lanes_f::add(
            lanes_f::add(
              lanes_f::mul( lanes_f::loadu( x + i ), dx ),
              lanes_f::mul( lanes_f::loadu( y + i ), dy )
            ),
            lanes_f::mul( lanes_f::loadu( z + i ), dz )
          );
        }
        // Values i to i + width - 1 of n < width points, past n value i again.
        STYX_FORCE_INLINE lanes_f::reg few( usize i ) const {
          return lanes_f::add(
            lanes_f::add(
              lanes_f::mul( lanes_f::load( x, i, n ), dx ),
              lanes_f::mul( lanes_f::load( y, i, n ), dy )
            ),
            lanes_f::mul( lanes_f::load( z, i, n ), dz )
          );
        }
        // Of points i to i + width - 1, those before e (<= n) whose value is at least t, as
        // bits (bit k for point i + k). A register past the end is the last one ending at n.
        STYX_FORCE_INLINE uint32 at_least( usize i, usize e, const lanes_f::reg &t ) const {
          constexpr usize W = lanes_f::width;
          if( i + W <= e ) {
            return lanes_f::ge_bits( full( i ), t );
          }
          if( n >= W ) {
            return lanes_f::ge_bits( full( n - W ), t ) >> ( i - ( n - W ) );
          }
          return lanes_f::ge_bits( few( i ), t ) & ( ( 1u << ( n - i ) ) - 1 );
        }
      };

      // The largest fp32 value of points s to e - 1 (e <= n), in four independent chains.
      STYX_FORCE_INLINE fp32 block_top( const along_f &a, usize s, usize e ) {
        constexpr usize W = lanes_f::width;
        lanes_f::reg    t[4];
        for( usize r = 0; r < 4; ++r ) {
          t[r] = lanes_f::set1( -HUGE_VALF );
        }
        usize i = s;
        for( ; i + 4 * W <= e; i += 4 * W ) {
          for( usize r = 0; r < 4; ++r ) {
            t[r] = lanes_f::emax( a.full( i + r * W ), t[r] );
          }
        }
        for( ; i + W <= e; i += W ) {
          t[0] = lanes_f::emax( a.full( i ), t[0] );
        }
        if( i < e ) {
          // The register ending at n repeats points before i, harmless for a maximum.
          t[1] = lanes_f::emax( a.n >= W ? a.full( a.n - W ) : a.few( i ), t[1] );
        }
        return lanes_f::hmax(
          lanes_f::emax( lanes_f::emax( t[0], t[1] ), lanes_f::emax( t[2], t[3] ) )
        );
      }

      STYX_FORCE_INLINE uint32 furthest_along_filtered(
        const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
      ) {
        const fp64 ax = d.x < 0 ? -d.x : d.x, ay = d.y < 0 ? -d.y : d.y, az = d.z < 0 ? -d.z : d.z;
        const fp64 top_d = ax > ay ? ( ax > az ? ax : az ) : ( ay > az ? ay : az );
        // A zero or non-finite d, or a bound too large or too small for fp32's arithmetic:
        // the widened scan (a zero d ties every point).
        if( !( top_d > 0 && top_d < 1e300 && bound > 1e-30f && bound < 1e30f ) ) {
          return furthest_along( x, y, z, n, d );
        }
        const fp64 s = 1.0 / top_d;
        along_f    a;
        a.dx = lanes_f::set1( fp32( d.x * s ) );
        a.dy = lanes_f::set1( fp32( d.y * s ) );
        a.dz = lanes_f::set1( fp32( d.z * s ) );
        a.x  = x;
        a.y  = y;
        a.z  = z;
        a.n  = n;
        // At most 256 blocks of a multiple of 4 registers, at least 2 of them.
        constexpr usize R     = 4 * lanes_f::width;
        usize           k     = ( n + R * 256 - 1 ) / ( R * 256 );
        const usize     size  = R * ( k < 2 ? 2 : k );
        const usize     count = n <= size ? 1 : ( n + size - 1 ) / size;
        fp32            tops[256];
        fp32            top = -HUGE_VALF;
        for( usize b = 0; b < count; ++b ) {
          const usize s0 = b * size, e = s0 + size < n ? s0 + size : n;
          tops[b] = block_top( a, s0, e );
          top     = tops[b] > top ? tops[b] : top;
        }
        const fp64         err  = 8.0 / 16777216.0 * fp64( bound ) * ( ax + ay + az ) * s;
        const fp32         thr  = fp32( fp64( top ) - 2.0 * err );
        const lanes_f::reg t    = lanes_f::set1( thr );
        fp64               best = 0;
        uint32             at   = 0;
        bool               any  = false;
        for( usize b = 0; b < count; ++b ) {
          if( tops[b] >= thr ) {
            const usize s0 = b * size, e = s0 + size < n ? s0 + size : n;
            for( usize i = s0; i < e; i += lanes_f::width ) {
              uint32 bits = a.at_least( i, e, t );
              while( bits != 0 ) {
                const usize j = i + styx::helpers::lowest_bit( bits );
                bits &= bits - 1;
                // The fp64 scan's formula, each product and sum rounded on its own.
                const fp64 px  = fp64( x[j] ) * d.x;
                const fp64 py  = fp64( y[j] ) * d.y;
                const fp64 pz  = fp64( z[j] ) * d.z;
                const fp64 pxy = px + py;
                const fp64 v   = pxy + pz;
                if( !any || v > best ) {
                  best = v;
                  at   = uint32( j );
                  any  = true;
                }
              }
            }
          }
        }
        return at; // 0 with no candidate: only with NaN in the points
      }

      // EXPERIMENT (explorations/fp32_support): fp32 arrays computed in fp32 only, in one pass as
      // furthest_along_chains: each lane keeps its largest fp32 value and the index of the first
      // point that reached it, then the lowest index among the lanes that reach the largest. No
      // divide: d is rounded to fp32 as it is, and the widened scan takes over where d or the
      // products could leave fp32's normal range. Where values tie to within fp32's rounding it
      // may pick a point up to about 8 u bound |d|_1 short of the furthest.
      STYX_FORCE_INLINE uint32 furthest_along_in_fp32(
        const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
      ) {
        typedef lanes_f L;
        typedef L::reg  reg;
        typedef L::mask mask;
        // |d|_1 (between the largest component and 3 times it), without branches: MSVC compiles
        // a ?: on doubles as a branch, which mispredicts as directions change.
        const fp64 sum_d = std::fabs( d.x ) + std::fabs( d.y ) + std::fabs( d.z );
        const fp64 reach = sum_d * fp64( bound );
        if( n == 0 || !( sum_d > 1e-30 && sum_d < 1e30 && reach > 1e-30 && reach < 1e30 ) ) {
          return furthest_along( x, y, z, n, d );
        }
        along_f a;
        a.dx              = L::set1( fp32( d.x ) );
        a.dy              = L::set1( fp32( d.y ) );
        a.dz              = L::set1( fp32( d.z ) );
        a.x               = x;
        a.y               = y;
        a.z               = z;
        a.n               = n;
        constexpr usize W = L::width, C = W >= 4 ? 2 : 8 / W;
        const reg       iota     = L::iota();
        const reg       lowest   = L::set1( -HUGE_VALF );
        const reg       first    = L::emax( n >= W ? a.full( 0 ) : a.few( 0 ), lowest );
        const reg       first_at = n >= W ? iota : L::indices( 0, n );
        const reg       step     = L::set1( fp32( C * W ) );
        reg             best[C], best_at[C], at[C];
        for( usize c = 0; c < C; ++c ) {
          best[c]    = first;
          best_at[c] = first_at;
          at[c]      = L::add( L::set1( fp32( ( c + 1 ) * W ) ), iota );
        }
        usize i = W;
        for( ; i + C * W <= n; i += C * W ) {
          for( usize c = 0; c < C; ++c ) {
            const reg  v  = a.full( i + c * W );
            const mask up = L::gt( v, best[c] );
            best[c]       = L::select( up, v, best[c] );
            best_at[c]    = L::select( up, at[c], best_at[c] );
            at[c]         = L::add( at[c], step );
          }
        }
        for( ; i < n; i += W ) {
          const reg  v   = i + W <= n ? a.full( i ) : a.few( i );
          const reg  idx = i + W <= n ? L::add( L::set1( fp32( i ) ), iota ) : L::indices( i, n );
          const mask up  = L::gt( v, best[0] );
          best[0]        = L::select( up, v, best[0] );
          best_at[0]     = L::select( up, idx, best_at[0] );
        }
        reg top = best[0];
        for( usize c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        const reg t   = L::set1( L::hmax( top ) );
        const reg big = L::set1( 16777216.0f );
        reg       low = L::select( L::eq( best[0], t ), best_at[0], big );
        for( usize c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], t ), best_at[c], big ) );
        }
        const fp32 index = L::hmin( low );
        return index < 16777216.0f ? uint32( index ) : 0; // none equal only with NaN
      }

      // fp32 arrays with a bound: the filtered scan from extremes_level::filtered_from points, the
      // widened one below.
      STYX_FORCE_INLINE uint32 furthest_along(
        const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
      ) {
        return n >= extremes_level::filtered_from ?
                 furthest_along_filtered( x, y, z, n, d, bound ) :
                 furthest_along( x, y, z, n, d );
      }

      // On vec3s: the same, with the chains 8 points a register at AVX-512 (wide_lanes).
      STYX_FORCE_INLINE uint32 furthest_along( const vec3 *p, usize n, const vec3 &d ) {
        if( n < extremes_level::chains_aos_from ) {
          const along_aos a = { p };
          return furthest_along_search( a, n, d );
        }
#if defined( VECMATH_HAS_AVX512 )
        const along_aos_wide a = { p };
#else
        const along_aos a = { p };
#endif
        return furthest_along_chains( a, n, d );
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx

namespace styx {
  namespace batch {

    inline vec3 direction_of_pair( uint32 k ) {
      const vec3 d[direction_pairs] = { vec3( 0, 0, 1 ),   vec3( 0, 1, 0 ),  vec3( 1, 0, 0 ),
                                        vec3( 1, -1, -1 ), vec3( 1, -1, 1 ), vec3( 1, 1, -1 ),
                                        vec3( 1, 1, 1 ),   vec3( 0, 1, -1 ), vec3( 0, 1, 1 ),
                                        vec3( 1, -1, 0 ),  vec3( 1, 0, -1 ), vec3( 1, 0, 1 ),
                                        vec3( 1, 1, 0 ) };
      return d[k < direction_pairs ? k : 0];
    }

    inline direction_extremes_res direction_extremes( const vec3 *points, usize n, uint32 pairs ) {
      const helpers::points_aos p = { points };
      return helpers::direction_extremes( p, n, pairs );
    }

    inline direction_extremes_res direction_extremes(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, uint32 pairs
    ) {
      const helpers::points_soa p = { x, y, z };
      return helpers::direction_extremes( p, n, pairs );
    }

    STYX_FORCE_INLINE uint32
      furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d ) {
      return helpers::furthest_along( x, y, z, n, d );
    }

    STYX_FORCE_INLINE uint32
      furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d ) {
      return helpers::furthest_along( x, y, z, n, d );
    }

    STYX_FORCE_INLINE uint32 furthest_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    ) {
      return helpers::furthest_along( x, y, z, n, d, bound );
    }

    STYX_FORCE_INLINE uint32 furthest_along_in_fp32(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d, fp32 bound
    ) {
      return helpers::furthest_along_in_fp32( x, y, z, n, d, bound );
    }

    STYX_FORCE_INLINE uint32 furthest_along( const vec3 *points, usize n, const vec3 &d ) {
      return helpers::furthest_along( points, n, d );
    }

    inline extents_res extents_along(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const mat3 &m
    ) {
      const helpers::along_soa a = { x, y, z };
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along(
      const fp32 *x, const fp32 *y, const fp32 *z, usize n, const mat3 &m
    ) {
      const helpers::along_soa_f a = { x, y, z };
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along( const vec3 *points, usize n, const mat3 &m ) {
#if defined( VECMATH_HAS_AVX512 )
      const helpers::along_aos_wide a = { points };
#else
      const helpers::along_aos a = { points };
#endif
      return helpers::extents_along( a, n, m );
    }

    inline extents_res extents_along( const vec3f *points, usize n, const mat3 &m ) {
      const helpers::along_aos_f a = { points };
      return helpers::extents_along( a, n, m );
    }
  } // namespace batch
} // namespace styx


// Operations of points against planes.

namespace styx {
  namespace batch {

    // For each of n points, the plane among m that it lies furthest above, if more than floor.
    // Point i is xyz[i s], xyz[i s + 1] and xyz[i s + 2], where s is the stride in doubles (4
    // for vec3s, and for records that start with x, y and z like them). Plane k is nx[k], ny[k],
    // nz[k] and no[k]: a point's distance above it is ( nx x + ny y ) + nz z - no, with separate
    // multiplies and additions at every level. Writes the plane to plane[i] (m for none) and the
    // distance to distance[i] (floor for none); on a tie the first plane wins. Quickhull hands
    // its points to faces this way.
    //
    // few_above is a hint that changes the speed, not the results: with it, each group of points
    // first takes only its largest distance and looks for the plane only when a point lies above
    // one, which is faster when most points lie below every plane (the input against a first
    // polytope, say) and slower when most lie above one.
    void furthest_planes(
      const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
      const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above = false
    );
  } // namespace batch
} // namespace styx




// Operations of points against planes (namespace styx::batch::helpers, not part of the API),
// written once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // A point's distance above plane k: ( nx x + ny y ) + nz z - no, unfused.
      STYX_FORCE_INLINE lanes::reg plane_distance(
        const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, fp64 nx, fp64 ny, fp64 nz,
        fp64 no
      ) {
        return lanes::sub(
          lanes::add(
            lanes::add( lanes::mul( lanes::set1( nx ), x ), lanes::mul( lanes::set1( ny ), y ) ),
            lanes::mul( lanes::set1( nz ), z )
          ),
          lanes::set1( no )
        );
      }

      // lanes::width points at a time against every plane in turn; each lane keeps its largest
      // distance and that plane's number (as a double) by compare and select, so the first plane
      // wins a tie, as a scalar loop with d > most does. With few_above, a first pass keeps only
      // the largest distance (emax), and a group with no point above floor is done after it.
      STYX_FORCE_INLINE void furthest_planes(
        const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
        const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above
      ) {
        const lanes::reg one = lanes::set1( 1 ), none = lanes::set1( fp64( m ) ),
                         low = lanes::set1( floor );
        for( usize i = 0; i < n; i += lanes::width ) {
          const usize count = n - i < lanes::width ? n - i : lanes::width;
          lanes::reg  x, y, z;
          lanes::load_strided( xyz, stride, i, n, x, y, z );
          if( few_above ) {
            lanes::reg top = low;
            for( usize k = 0; k < m; ++k ) {
              // the distance first: when it is NaN, emax gives the second
              top = lanes::emax( plane_distance( x, y, z, nx[k], ny[k], nz[k], no[k] ), top );
            }
            if( !lanes::any( lanes::gt( top, low ) ) ) {
              lanes::store( distance + i, count, low );
              lanes::store_u32( plane + i, count, none );
              continue;
            }
          }
          lanes::reg most = low, best = none, k_lanes = lanes::zero();
          for( usize k = 0; k < m; ++k ) {
            const lanes::reg  d      = plane_distance( x, y, z, nx[k], ny[k], nz[k], no[k] );
            const lanes::mask better = lanes::gt( d, most );
            most                     = lanes::select( better, d, most );
            best                     = lanes::select( better, k_lanes, best );
            k_lanes                  = lanes::add( k_lanes, one );
          }
          lanes::store( distance + i, count, most );
          lanes::store_u32( plane + i, count, best );
        }
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx

namespace styx {
  namespace batch {

    inline void furthest_planes(
      const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
      const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above
    ) {
      helpers::furthest_planes(
        xyz, stride, n, nx, ny, nz, no, m, floor, plane, distance, few_above
      );
    }
  } // namespace batch
} // namespace styx


// Operations on many triangles.

namespace styx {
  namespace batch {

    // Arrays marked padded are read and written up to n rounded up to a multiple of pad, so
    // every group of lanes is full: no clamps or partial stores. The caller makes the padding
    // valid input (repeating the last element) and ignores what is written there.
    constexpr usize pad = 4;

    // The planes of a fan of n triangles sharing the corner c, by index into points: triangle i
    // is points[edges[i s]], points[edges[i s + 1]] and points[c], or A, B and C, where s is the
    // stride in uint32s (2 for a plain list of edges; more to read the edges in place from
    // records that start with them). Its plane is written to normals[i] and offsets[i]: the
    // unit normal cross( B - A, C - A ) / its length (0 for a triangle without area) and the
    // offset dot( normal, A ), the same bits as computed with vec3. The edges, normals and
    // offsets are padded (see pad). Quickhull's new faces are such a fan, round the point it
    // adds, with the horizon's edges.
    void fan_planes(
      const vec3 *points, const uint32 *edges, usize stride, uint32 c, usize n, vec3 *normals,
      fp64 *offsets
    );
  } // namespace batch
} // namespace styx




// Operations on many triangles (namespace styx::batch::helpers, not part of the API), written
// once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // lanes::width triangles at a time, each step the per-value code's: the edges B - A and
      // C - A; their cross product as fmsub( u.y, v.z, u.z v.y ) and so on; its length as the
      // square root of fmadd( n.x, n.x, n.y n.y ) + n.z n.z; the division; the offset as
      // fmadd( m.x, A.x, m.y A.y ) + m.z A.z. A triangle without area gets the zero normal.
      STYX_FORCE_INLINE void fan_planes(
        const vec3 *points, const uint32 *edges, usize stride, uint32 c, usize n, vec3 *normals,
        fp64 *offsets
      ) {
        const lanes::reg cx = lanes::set1( points[c].x ), cy = lanes::set1( points[c].y ),
                         cz = lanes::set1( points[c].z );
        for( usize i = 0; i < n; i += lanes::width ) {
          const uint32 *e = edges + i * stride;
          lanes::reg    ax, ay, az, bx, by, bz;
          lanes::gather_aos_full( points, e, stride, ax, ay, az );
          lanes::gather_aos_full( points, e + 1, stride, bx, by, bz );
          const lanes::reg ux = lanes::sub( bx, ax ), uy = lanes::sub( by, ay ),
                           uz = lanes::sub( bz, az );
          const lanes::reg vx = lanes::sub( cx, ax ), vy = lanes::sub( cy, ay ),
                           vz = lanes::sub( cz, az );
          const lanes::reg nx = lanes::fmsub( uy, vz, lanes::mul( uz, vy ) );
          const lanes::reg ny = lanes::fmsub( uz, vx, lanes::mul( ux, vz ) );
          const lanes::reg nz = lanes::fmsub( ux, vy, lanes::mul( uy, vx ) );
          const lanes::reg l  = lanes::sqrt(
            lanes::add( lanes::fmadd( nx, nx, lanes::mul( ny, ny ) ), lanes::mul( nz, nz ) )
          );
          const lanes::mask some = lanes::gt( l, lanes::zero() );
          const lanes::reg  mx   = lanes::select( some, lanes::div( nx, l ), lanes::zero() );
          const lanes::reg  my   = lanes::select( some, lanes::div( ny, l ), lanes::zero() );
          const lanes::reg  mz   = lanes::select( some, lanes::div( nz, l ), lanes::zero() );
          const lanes::reg  o =
            lanes::add( lanes::fmadd( mx, ax, lanes::mul( my, ay ) ), lanes::mul( mz, az ) );
          lanes::store_aos( normals + i, lanes::width, mx, my, mz );
          lanes::store( offsets + i, lanes::width, o );
        }
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx

namespace styx {
  namespace batch {

    inline void fan_planes(
      const vec3 *points, const uint32 *edges, usize stride, uint32 c, usize n, vec3 *normals,
      fp64 *offsets
    ) {
      helpers::fan_planes( points, edges, stride, c, n, normals, offsets );
    }
  } // namespace batch
} // namespace styx


// Doubles in lanes (namespace styx::batch::wide), for kernels that work on 4 or 8 things at once
// and are written once over the lane type F: f64x4 at every level, and f64x8 at v4. The solvers of
// physics are written this way.
//
// What a lane type gives, all of it lane by lane:
//
//   + - * /, root( a ), size_of( a )     size_of is the absolute value
//   lower( a, b ), higher( a, b )        b where they are equal or either is NaN
//   mul_add( a, b, c )                   a b + c, fused with VECMATH_HAS_FMA
//   mul_take( a, b, c )                  c - a b, likewise
//   above( a, b )                        a mask, set where a > b
//   both, either, only_not( m, n )       masks: only_not is m and not n
//   bits_of( m )                         the mask's lanes as bits, lane 0 lowest
//   pick( m, a, b ), only( m, a )        a where set, else b, or 0
//   take4, give4                         F::width runs of four doubles to four Fs, and back
//
// f64x4 also has take_run( p ), four doubles in a row, and total_of( a ), the sum of its lanes.

#if defined( VECMATH_HAS_AVX )

// The four lanes from the avx level up: one register (wide.h).

namespace styx {
  namespace batch {
    namespace wide {
      struct f64x4 {
        static constexpr uint32 width = 4;
        using mask                    = __m256d;
        __m256d v;

        f64x4() = default;
        f64x4( __m256d a ) : v( a ) {}
        f64x4( fp64 a ) : v( _mm256_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( f64x4 a, f64x4 b ) { return _mm256_add_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator-( f64x4 a, f64x4 b ) { return _mm256_sub_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator*( f64x4 a, f64x4 b ) { return _mm256_mul_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator/( f64x4 a, f64x4 b ) { return _mm256_div_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 lower( f64x4 a, f64x4 b ) { return _mm256_min_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 higher( f64x4 a, f64x4 b ) { return _mm256_max_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 root( f64x4 a ) { return _mm256_sqrt_pd( a.v ); }
      STYX_FORCE_INLINE f64x4 size_of( f64x4 a ) {
        return _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), a.v );
      }
      // a b + c and c - a b, fused where the level has it
      STYX_FORCE_INLINE f64x4 mul_add( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
        return _mm256_fmadd_pd( a.v, b.v, c.v );
#else
        return a * b + c;
#endif
      }
      STYX_FORCE_INLINE f64x4 mul_take( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
        return _mm256_fnmadd_pd( a.v, b.v, c.v );
#else
        return c - a * b;
#endif
      }
      STYX_FORCE_INLINE __m256d above( f64x4 a, f64x4 b ) {
        return _mm256_cmp_pd( a.v, b.v, _CMP_GT_OQ );
      }
      STYX_FORCE_INLINE __m256d both( __m256d a, __m256d b ) { return _mm256_and_pd( a, b ); }
      STYX_FORCE_INLINE __m256d either( __m256d a, __m256d b ) { return _mm256_or_pd( a, b ); }
      // a and not b
      STYX_FORCE_INLINE __m256d only_not( __m256d a, __m256d b ) {
        return _mm256_andnot_pd( b, a );
      }
      STYX_FORCE_INLINE uint32 bits_of( __m256d m ) { return uint32( _mm256_movemask_pd( m ) ); }
      STYX_FORCE_INLINE f64x4  pick( __m256d m, f64x4 a, f64x4 b ) {
        return _mm256_blendv_pd( b.v, a.v, m );
      }
      // a where the mask is set, else 0
      STYX_FORCE_INLINE f64x4 only( __m256d m, f64x4 a ) { return _mm256_and_pd( m, a.v ); }

      // Four doubles in a row, and the sum of the lanes.
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) { return _mm256_loadu_pd( p ); }
      STYX_FORCE_INLINE fp64  total_of( f64x4 a ) {
        const __m128d two =
          _mm_add_pd( _mm256_castpd256_pd128( a.v ), _mm256_extractf128_pd( a.v, 1 ) );
        return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
      }

      // The vectors at p[0..3], each as styx lays out a vec3 or a quat, turned into lanes.
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const __m256d a = _mm256_loadu_pd( p[0] ), b = _mm256_loadu_pd( p[1] );
        const __m256d c = _mm256_loadu_pd( p[2] ), d = _mm256_loadu_pd( p[3] );
        const __m256d ab0 = _mm256_unpacklo_pd( a, b ), ab1 = _mm256_unpackhi_pd( a, b );
        const __m256d cd0 = _mm256_unpacklo_pd( c, d ), cd1 = _mm256_unpackhi_pd( c, d );
        x.v = _mm256_permute2f128_pd( ab0, cd0, 0x20 );
        y.v = _mm256_permute2f128_pd( ab1, cd1, 0x20 );
        z.v = _mm256_permute2f128_pd( ab0, cd0, 0x31 );
        w.v = _mm256_permute2f128_pd( ab1, cd1, 0x31 );
      }
      // And back.
      STYX_FORCE_INLINE void give4( fp64 *const *p, f64x4 x, f64x4 y, f64x4 z, f64x4 w ) {
        const __m256d xy0 = _mm256_unpacklo_pd( x.v, y.v ), xy1 = _mm256_unpackhi_pd( x.v, y.v );
        const __m256d zw0 = _mm256_unpacklo_pd( z.v, w.v ), zw1 = _mm256_unpackhi_pd( z.v, w.v );
        _mm256_storeu_pd( p[0], _mm256_permute2f128_pd( xy0, zw0, 0x20 ) );
        _mm256_storeu_pd( p[1], _mm256_permute2f128_pd( xy1, zw1, 0x20 ) );
        _mm256_storeu_pd( p[2], _mm256_permute2f128_pd( xy0, zw0, 0x31 ) );
        _mm256_storeu_pd( p[3], _mm256_permute2f128_pd( xy1, zw1, 0x31 ) );
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_SSE2 )

// The four lanes at v1 and v2: two registers of two (wide.h).

namespace styx {
  namespace batch {
    namespace wide {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          __m128d low, high;
        };
        __m128d low, high;

        f64x4() = default;
        f64x4( __m128d l, __m128d h ) : low( l ), high( h ) {}
        f64x4( fp64 a ) : low( _mm_set1_pd( a ) ), high( _mm_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_add_pd( a.low, b.low ), _mm_add_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_sub_pd( a.low, b.low ), _mm_sub_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_mul_pd( a.low, b.low ), _mm_mul_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_div_pd( a.low, b.low ), _mm_div_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_min_pd( a.low, b.low ), _mm_min_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_max_pd( a.low, b.low ), _mm_max_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 root( const f64x4 &a ) {
        return f64x4( _mm_sqrt_pd( a.low ), _mm_sqrt_pd( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 size_of( const f64x4 &a ) {
        const __m128d sign = _mm_set1_pd( -0.0 );
        return f64x4( _mm_andnot_pd( sign, a.low ), _mm_andnot_pd( sign, a.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return a * b + c;
      }
      STYX_FORCE_INLINE f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return c - a * b;
      }
      STYX_FORCE_INLINE f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        return f64x4::mask{ _mm_cmpgt_pd( a.low, b.low ), _mm_cmpgt_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_and_pd( a.low, b.low ), _mm_and_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_or_pd( a.low, b.low ), _mm_or_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_andnot_pd( b.low, a.low ), _mm_andnot_pd( b.high, a.high ) };
      }
      STYX_FORCE_INLINE uint32 bits_of( const f64x4::mask &m ) {
        return uint32( _mm_movemask_pd( m.low ) | _mm_movemask_pd( m.high ) << 2 );
      }
      STYX_FORCE_INLINE __m128d pick( __m128d m, __m128d a, __m128d b ) {
        return _mm_or_pd( _mm_and_pd( m, a ), _mm_andnot_pd( m, b ) );
      }
      STYX_FORCE_INLINE f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        return f64x4( pick( m.low, a.low, b.low ), pick( m.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        return f64x4( _mm_and_pd( m.low, a.low ), _mm_and_pd( m.high, a.high ) );
      }
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) {
        return f64x4( _mm_loadu_pd( p ), _mm_loadu_pd( p + 2 ) );
      }
      STYX_FORCE_INLINE fp64 total_of( const f64x4 &a ) {
        const __m128d two = _mm_add_pd( a.low, a.high );
        return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const __m128d a0 = _mm_loadu_pd( p[0] ), a1 = _mm_loadu_pd( p[0] + 2 );
        const __m128d b0 = _mm_loadu_pd( p[1] ), b1 = _mm_loadu_pd( p[1] + 2 );
        const __m128d c0 = _mm_loadu_pd( p[2] ), c1 = _mm_loadu_pd( p[2] + 2 );
        const __m128d d0 = _mm_loadu_pd( p[3] ), d1 = _mm_loadu_pd( p[3] + 2 );
        x = f64x4( _mm_unpacklo_pd( a0, b0 ), _mm_unpacklo_pd( c0, d0 ) );
        y = f64x4( _mm_unpackhi_pd( a0, b0 ), _mm_unpackhi_pd( c0, d0 ) );
        z = f64x4( _mm_unpacklo_pd( a1, b1 ), _mm_unpacklo_pd( c1, d1 ) );
        w = f64x4( _mm_unpackhi_pd( a1, b1 ), _mm_unpackhi_pd( c1, d1 ) );
      }
      STYX_FORCE_INLINE void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        _mm_storeu_pd( p[0], _mm_unpacklo_pd( x.low, y.low ) );
        _mm_storeu_pd( p[0] + 2, _mm_unpacklo_pd( z.low, w.low ) );
        _mm_storeu_pd( p[1], _mm_unpackhi_pd( x.low, y.low ) );
        _mm_storeu_pd( p[1] + 2, _mm_unpackhi_pd( z.low, w.low ) );
        _mm_storeu_pd( p[2], _mm_unpacklo_pd( x.high, y.high ) );
        _mm_storeu_pd( p[2] + 2, _mm_unpacklo_pd( z.high, w.high ) );
        _mm_storeu_pd( p[3], _mm_unpackhi_pd( x.high, y.high ) );
        _mm_storeu_pd( p[3] + 2, _mm_unpackhi_pd( z.high, w.high ) );
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
#else
#if defined( VECMATH_HAS_NEON )

// The four lanes on ARM64 NEON: two registers of two (wide.h).

namespace styx {
  namespace batch {
    namespace wide {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          uint64x2_t low, high;
        };
        float64x2_t low, high;

        f64x4() = default;
        f64x4( float64x2_t l, float64x2_t h ) : low( l ), high( h ) {}
        f64x4( fp64 a ) : low( vdupq_n_f64( a ) ), high( vdupq_n_f64( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vaddq_f64( a.low, b.low ), vaddq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vsubq_f64( a.low, b.low ), vsubq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vmulq_f64( a.low, b.low ), vmulq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vdivq_f64( a.low, b.low ), vdivq_f64( a.high, b.high ) );
      }
      // Not vminq and vmaxq, so that zeros and NaN come out as on x86.
      STYX_FORCE_INLINE f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        return f64x4(
          vbslq_f64( vcltq_f64( a.low, b.low ), a.low, b.low ),
          vbslq_f64( vcltq_f64( a.high, b.high ), a.high, b.high )
        );
      }
      STYX_FORCE_INLINE f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        return f64x4(
          vbslq_f64( vcgtq_f64( a.low, b.low ), a.low, b.low ),
          vbslq_f64( vcgtq_f64( a.high, b.high ), a.high, b.high )
        );
      }
      STYX_FORCE_INLINE f64x4 root( const f64x4 &a ) {
        return f64x4( vsqrtq_f64( a.low ), vsqrtq_f64( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 size_of( const f64x4 &a ) {
        return f64x4( vabsq_f64( a.low ), vabsq_f64( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return f64x4( vfmaq_f64( c.low, a.low, b.low ), vfmaq_f64( c.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return f64x4( vfmsq_f64( c.low, a.low, b.low ), vfmsq_f64( c.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        return f64x4::mask{ vcgtq_f64( a.low, b.low ), vcgtq_f64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vandq_u64( a.low, b.low ), vandq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vorrq_u64( a.low, b.low ), vorrq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vbicq_u64( a.low, b.low ), vbicq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE uint32 bits_of( const f64x4::mask &m ) {
        return uint32(
          ( vgetq_lane_u64( m.low, 0 ) & 1u ) | ( vgetq_lane_u64( m.low, 1 ) & 2u ) |
          ( vgetq_lane_u64( m.high, 0 ) & 4u ) | ( vgetq_lane_u64( m.high, 1 ) & 8u )
        );
      }
      STYX_FORCE_INLINE f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        return f64x4( vbslq_f64( m.low, a.low, b.low ), vbslq_f64( m.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        return f64x4(
          vreinterpretq_f64_u64( vandq_u64( m.low, vreinterpretq_u64_f64( a.low ) ) ),
          vreinterpretq_f64_u64( vandq_u64( m.high, vreinterpretq_u64_f64( a.high ) ) )
        );
      }
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) {
        return f64x4( vld1q_f64( p ), vld1q_f64( p + 2 ) );
      }
      STYX_FORCE_INLINE fp64 total_of( const f64x4 &a ) {
        return vaddvq_f64( vaddq_f64( a.low, a.high ) );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const float64x2_t a0 = vld1q_f64( p[0] ), a1 = vld1q_f64( p[0] + 2 );
        const float64x2_t b0 = vld1q_f64( p[1] ), b1 = vld1q_f64( p[1] + 2 );
        const float64x2_t c0 = vld1q_f64( p[2] ), c1 = vld1q_f64( p[2] + 2 );
        const float64x2_t d0 = vld1q_f64( p[3] ), d1 = vld1q_f64( p[3] + 2 );
        x = f64x4( vzip1q_f64( a0, b0 ), vzip1q_f64( c0, d0 ) );
        y = f64x4( vzip2q_f64( a0, b0 ), vzip2q_f64( c0, d0 ) );
        z = f64x4( vzip1q_f64( a1, b1 ), vzip1q_f64( c1, d1 ) );
        w = f64x4( vzip2q_f64( a1, b1 ), vzip2q_f64( c1, d1 ) );
      }
      STYX_FORCE_INLINE void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        vst1q_f64( p[0], vzip1q_f64( x.low, y.low ) );
        vst1q_f64( p[0] + 2, vzip1q_f64( z.low, w.low ) );
        vst1q_f64( p[1], vzip2q_f64( x.low, y.low ) );
        vst1q_f64( p[1] + 2, vzip2q_f64( z.low, w.low ) );
        vst1q_f64( p[2], vzip1q_f64( x.high, y.high ) );
        vst1q_f64( p[2] + 2, vzip1q_f64( z.high, w.high ) );
        vst1q_f64( p[3], vzip2q_f64( x.high, y.high ) );
        vst1q_f64( p[3] + 2, vzip2q_f64( z.high, w.high ) );
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
#else

// The four lanes at the scalar level: four doubles (wide.h).

namespace styx {
  namespace batch {
    namespace wide {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          bool m[4];
        };
        fp64 v[4];

        f64x4() = default;
        f64x4( fp64 a ) {
          for( int i = 0; i < 4; ++i ) {
            v[i] = a;
          }
        }
      };

      inline f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] + b.v[i];
        }
        return r;
      }
      inline f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] - b.v[i];
        }
        return r;
      }
      inline f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] * b.v[i];
        }
        return r;
      }
      inline f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] / b.v[i];
        }
        return r;
      }
      inline f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 root( const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = std::sqrt( a.v[i] );
        }
        return r;
      }
      inline f64x4 size_of( const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = std::fabs( a.v[i] );
        }
        return r;
      }
      // Fused where the target has it, as vecmath's scalar code.
      inline f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = styx::helpers::fmadd( a.v[i], b.v[i], c.v[i] );
        }
        return r;
      }
      inline f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = styx::helpers::fnmadd( a.v[i], b.v[i], c.v[i] );
        }
        return r;
      }
      inline f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = m.m[i] ? a.v[i] : b.v[i];
        }
        return r;
      }
      inline f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = m.m[i] ? a.v[i] : 0;
        }
        return r;
      }
      inline f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        f64x4::mask r;
        for( int i = 0; i < 4; ++i ) {
          r.m[i] = a.v[i] > b.v[i];
        }
        return r;
      }
      inline f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] && b.m[0], a.m[1] && b.m[1], a.m[2] && b.m[2], a.m[3] && b.m[3] }
        };
      }
      inline f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] || b.m[0], a.m[1] || b.m[1], a.m[2] || b.m[2], a.m[3] || b.m[3] }
        };
      }
      inline f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{
          { a.m[0] && !b.m[0], a.m[1] && !b.m[1], a.m[2] && !b.m[2], a.m[3] && !b.m[3] }
        };
      }
      inline uint32 bits_of( const f64x4::mask &a ) {
        return ( a.m[0] ? 1u : 0u ) | ( a.m[1] ? 2u : 0u ) | ( a.m[2] ? 4u : 0u ) |
               ( a.m[3] ? 8u : 0u );
      }
      inline f64x4 take_run( const fp64 *p ) {
        f64x4 r;
        for( int i = 0; i < 4; ++i ) {
          r.v[i] = p[i];
        }
        return r;
      }
      inline fp64 total_of( const f64x4 &a ) { return ( a.v[0] + a.v[2] ) + ( a.v[1] + a.v[3] ); }
      inline void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        for( int i = 0; i < 4; ++i ) {
          x.v[i] = p[i][0];
          y.v[i] = p[i][1];
          z.v[i] = p[i][2];
          w.v[i] = p[i][3];
        }
      }
      inline void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        for( int i = 0; i < 4; ++i ) {
          p[i][0] = x.v[i];
          p[i][1] = y.v[i];
          p[i][2] = z.v[i];
          p[i][3] = w.v[i];
        }
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
#endif
#endif
#endif

#if defined( VECMATH_HAS_AVX512 )

// The eight lanes at v4 (wide.h).

namespace styx {
  namespace batch {
    namespace wide {
      struct f64x8 {
        static constexpr uint32 width = 8;
        using mask                    = __mmask8;
        __m512d v;

        f64x8() = default;
        f64x8( __m512d a ) : v( a ) {}
        f64x8( fp64 a ) : v( _mm512_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x8 operator+( f64x8 a, f64x8 b ) { return _mm512_add_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator-( f64x8 a, f64x8 b ) { return _mm512_sub_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator*( f64x8 a, f64x8 b ) { return _mm512_mul_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator/( f64x8 a, f64x8 b ) { return _mm512_div_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 lower( f64x8 a, f64x8 b ) { return _mm512_min_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 higher( f64x8 a, f64x8 b ) { return _mm512_max_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 root( f64x8 a ) { return _mm512_sqrt_pd( a.v ); }
      STYX_FORCE_INLINE f64x8 size_of( f64x8 a ) { return _mm512_abs_pd( a.v ); }
      STYX_FORCE_INLINE f64x8 mul_add( f64x8 a, f64x8 b, f64x8 c ) {
        return _mm512_fmadd_pd( a.v, b.v, c.v );
      }
      STYX_FORCE_INLINE f64x8 mul_take( f64x8 a, f64x8 b, f64x8 c ) {
        return _mm512_fnmadd_pd( a.v, b.v, c.v );
      }
      STYX_FORCE_INLINE __mmask8 above( f64x8 a, f64x8 b ) {
        return _mm512_cmp_pd_mask( a.v, b.v, _CMP_GT_OQ );
      }
      STYX_FORCE_INLINE __mmask8 both( __mmask8 a, __mmask8 b ) { return __mmask8( a & b ); }
      STYX_FORCE_INLINE __mmask8 either( __mmask8 a, __mmask8 b ) { return __mmask8( a | b ); }
      STYX_FORCE_INLINE __mmask8 only_not( __mmask8 a, __mmask8 b ) { return __mmask8( a & ~b ); }
      STYX_FORCE_INLINE uint32   bits_of( __mmask8 m ) { return m; }
      STYX_FORCE_INLINE f64x8    pick( __mmask8 m, f64x8 a, f64x8 b ) {
        return _mm512_mask_blend_pd( m, b.v, a.v );
      }
      STYX_FORCE_INLINE f64x8 only( __mmask8 m, f64x8 a ) { return _mm512_maskz_mov_pd( m, a.v ); }

      // Two vectors in one register: p[i], then p[i + 4].
      STYX_FORCE_INLINE __m512d two_of( const fp64 *const *p, int i ) {
        return _mm512_insertf64x4(
          _mm512_castpd256_pd512( _mm256_loadu_pd( p[i] ) ), _mm256_loadu_pd( p[i + 4] ), 1
        );
      }
      // The rows ( a b ) and ( c d ) of a 4 x 4 transpose in both halves at once.
      STYX_FORCE_INLINE __m512d join_low( __m512d a, __m512d b ) {
        return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 0, 1, 8, 9, 4, 5, 12, 13 ), b );
      }
      STYX_FORCE_INLINE __m512d join_high( __m512d a, __m512d b ) {
        return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 2, 3, 10, 11, 6, 7, 14, 15 ), b );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x8 &x, f64x8 &y, f64x8 &z, f64x8 &w ) {
        const __m512d a = two_of( p, 0 ), b = two_of( p, 1 ), c = two_of( p, 2 ),
                      d   = two_of( p, 3 );
        const __m512d ab0 = _mm512_unpacklo_pd( a, b ), ab1 = _mm512_unpackhi_pd( a, b );
        const __m512d cd0 = _mm512_unpacklo_pd( c, d ), cd1 = _mm512_unpackhi_pd( c, d );
        x.v = join_low( ab0, cd0 );
        y.v = join_low( ab1, cd1 );
        z.v = join_high( ab0, cd0 );
        w.v = join_high( ab1, cd1 );
      }
      STYX_FORCE_INLINE void give4( fp64 *const *p, f64x8 x, f64x8 y, f64x8 z, f64x8 w ) {
        const __m512d xy0 = _mm512_unpacklo_pd( x.v, y.v ), xy1 = _mm512_unpackhi_pd( x.v, y.v );
        const __m512d zw0 = _mm512_unpacklo_pd( z.v, w.v ), zw1 = _mm512_unpackhi_pd( z.v, w.v );
        const __m512d out[4] = {
          join_low( xy0, zw0 ), join_low( xy1, zw1 ), join_high( xy0, zw0 ), join_high( xy1, zw1 )
        };
        for( int i = 0; i < 4; ++i ) {
          _mm256_storeu_pd( p[i], _mm512_castpd512_pd256( out[i] ) );
          _mm256_storeu_pd( p[i + 4], _mm512_extractf64x4_pd( out[i], 1 ) );
        }
      }
    } // namespace wide
  } // namespace batch
} // namespace styx
#endif

namespace styx {
  namespace batch {
    namespace wide {
      // One lane read or written: for building the lanes and storing them back, not in the loops.
      template <class F> inline fp64 lane( const F &a, uint32 i ) {
        return reinterpret_cast<const fp64 *>( &a )[i];
      }
      template <class F> inline void set_lane( F &a, uint32 i, fp64 x ) {
        reinterpret_cast<fp64 *>( &a )[i] = x;
      }

      // ---- Vectors in lanes ----

      template <class F> struct vec3x {
        F x, y, z;
      };

      template <class F>
      STYX_FORCE_INLINE vec3x<F> operator+( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{ a.x + b.x, a.y + b.y, a.z + b.z };
      }
      template <class F>
      STYX_FORCE_INLINE vec3x<F> operator-( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{ a.x - b.x, a.y - b.y, a.z - b.z };
      }
      template <class F> STYX_FORCE_INLINE vec3x<F> operator*( const vec3x<F> &a, const F &s ) {
        return vec3x<F>{ a.x * s, a.y * s, a.z * s };
      }
      template <class F> STYX_FORCE_INLINE F dot( const vec3x<F> &a, const vec3x<F> &b ) {
        return mul_add( a.x, b.x, mul_add( a.y, b.y, a.z * b.z ) );
      }
      template <class F> STYX_FORCE_INLINE vec3x<F> cross( const vec3x<F> &a, const vec3x<F> &b ) {
        return vec3x<F>{
          mul_take( a.z, b.y, a.y * b.z ), mul_take( a.x, b.z, a.z * b.x ),
          mul_take( a.y, b.x, a.x * b.y )
        };
      }
      // c + a s and c - a s
      template <class F>
      STYX_FORCE_INLINE vec3x<F> mul_add( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
        return vec3x<F>{ mul_add( a.x, s, c.x ), mul_add( a.y, s, c.y ), mul_add( a.z, s, c.z ) };
      }
      template <class F>
      STYX_FORCE_INLINE vec3x<F> mul_take( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
        return vec3x<F>{
          mul_take( a.x, s, c.x ), mul_take( a.y, s, c.y ), mul_take( a.z, s, c.z )
        };
      }

      template <class F> STYX_FORCE_INLINE vec3x<F> take_vec3( const vec3 *const *p ) {
        const fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<const fp64 *>( p[i] );
        }
        vec3x<F> r;
        F        w;
        take4( at, r.x, r.y, r.z, w );
        return r;
      }
      template <class F> STYX_FORCE_INLINE void give_vec3( vec3 *const *p, const vec3x<F> &a ) {
        fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<fp64 *>( p[i] );
        }
        give4( at, a.x, a.y, a.z, F( 0.0 ) );
      }

      template <class F> struct quatx {
        F x, y, z, w;
      };

      template <class F> STYX_FORCE_INLINE quatx<F> take_quat( const quat *const *p ) {
        const fp64 *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = reinterpret_cast<const fp64 *>( p[i] );
        }
        quatx<F> r;
        take4( at, r.x, r.y, r.z, r.w );
        return r;
      }

      // v turned back by the unit quaternion q.
      template <class F>
      STYX_FORCE_INLINE vec3x<F> rotate_back( const vec3x<F> &v, const quatx<F> &q ) {
        // v + 2 w ( v x u ) + 2 u x ( u x v ), with t = 2 ( v x u )
        const vec3x<F> u = { q.x, q.y, q.z };
        const vec3x<F> c = cross( v, u );
        const vec3x<F> t = c + c;
        return mul_add( t, q.w, v ) + cross( t, u );
      }

      // 1 / a where a is above 0, else 0.
      template <class F> STYX_FORCE_INLINE F inverse_or_0( const F &a ) {
        const typename F::mask some = above( a, F( 0.0 ) );
        return only( some, F( 1.0 ) / pick( some, a, F( 1.0 ) ) );
      }

      // A symmetric 3 x 3 matrix in lanes.
      template <class F> struct sym3x {
        F xx, xy, xz, yy, yz, zz;
      };

      template <class F> STYX_FORCE_INLINE vec3x<F> mul( const sym3x<F> &m, const vec3x<F> &v ) {
        return vec3x<F>{
          mul_add( m.xx, v.x, mul_add( m.xy, v.y, m.xz * v.z ) ),
          mul_add( m.xy, v.x, mul_add( m.yy, v.y, m.yz * v.z ) ),
          mul_add( m.xz, v.x, mul_add( m.yz, v.y, m.zz * v.z ) )
        };
      }
    } // namespace wide
  } // namespace batch
} // namespace styx

#if defined( STYX_BATCH_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_BATCH_CONTRACT_OFF
#endif

#endif // STYX_LAYER_BATCH
