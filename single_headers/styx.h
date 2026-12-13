#pragma once

#include <cmath>
#include <cstdint>
#include <immintrin.h>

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

    inline void check_align( const void *p, std::size_t align, const char *type ) {
      if( reinterpret_cast<std::uintptr_t>( p ) % align != 0 ) {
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
#if defined( __clang__ ) && defined( __FMA__ )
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
#define abs_def( a ) ( ( ( a ) > 0 ) ? ( a ) : ( -a ) )
#endif

#include <immintrin.h>

// The CPU level and the instruction sets it allows, for every part of styx that has level code
// (vecmath, mem::copy). Included by vecmath.h; include it alone where only the level is needed.

// CPU level. The build may define one of
//   VECMATH_SCALAR  no SIMD: the scalar code (reference build)
//   VECMATH_V1      x86-64 baseline: SSE2
//   VECMATH_V2      x86-64-v2: + SSE3, SSSE3, SSE4.1, SSE4.2
//   VECMATH_AVX     Sandy Bridge / Ivy Bridge: + AVX
//   VECMATH_V3      x86-64-v3: + AVX2, FMA
//   VECMATH_V4      x86-64-v4: + AVX-512 F, BW, CD, DQ, VL
// otherwise the level the compiler targets is used. Each level includes the ones above it.
#if defined( VECMATH_SSE4 ) || defined( VECMATH_SSE2 ) || defined( VECMATH_FLOAT ) || \
  defined( VECMATH_AVX2 ) || defined( VECMATH_DOUBLE )
#error \
  "the per-type SIMD paths are replaced by CPU levels: define one of VECMATH_SCALAR, VECMATH_V1, VECMATH_V2, VECMATH_AVX, VECMATH_V3, VECMATH_V4"
#endif
#if defined( VECMATH_SCALAR ) + defined( VECMATH_V1 ) + defined( VECMATH_V2 ) + \
    defined( VECMATH_AVX ) + defined( VECMATH_V3 ) + defined( VECMATH_V4 ) >    \
  1
#error "define at most one CPU level"
#endif
#if !defined( VECMATH_SCALAR ) && !defined( VECMATH_V1 ) && !defined( VECMATH_V2 ) && \
  !defined( VECMATH_AVX ) && !defined( VECMATH_V3 ) && !defined( VECMATH_V4 )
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
#else
#define VECMATH_SCALAR
#endif
#endif

// Instruction sets the code may use, derived from the level. The code tests these, never the
// level, so a branch for one instruction set serves every level that includes it.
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
// VECMATH_HAS_FMA: the code fuses multiply-adds (v3 and v4, and the scalar level when its target
// has FMA: __FMA__ on clang and gcc, /arch:AVX2 on MSVC, which defines __AVX2__ but not __FMA__).
// Levels with it give one set of results, levels without it another; within each set every level
// gives the same bits. The library fuses only where it says so (fmadd and the FMA intrinsics);
// clang's own contraction is off for the library's code (pragma at the top of this file).
#if defined( VECMATH_HAS_AVX2 ) || \
  ( defined( VECMATH_SCALAR ) &&   \
    ( defined( __FMA__ ) ||        \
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
    constexpr std::size_t copy_max_width = 64;
#elif defined( VECMATH_HAS_AVX )
    constexpr std::size_t copy_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 )
    constexpr std::size_t copy_max_width = 16;
#else
    constexpr std::size_t copy_max_width = 8;
#endif

    namespace copy_detail {
      constexpr bool pow2( std::size_t n ) { return n != 0 && ( n & ( n - 1 ) ) == 0; }

      template <std::size_t N, typename T> inline T *aligned( T *p ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        return static_cast<T *>( __builtin_assume_aligned( p, N ) );
#else
        return p;
#endif
      }

#if !defined( __clang__ ) && !defined( __GNUC__ )
      template <std::size_t W> struct int_of;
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
      template <std::size_t W> inline void piece( unsigned char *d, const unsigned char *s ) {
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
      template <std::size_t Size, std::size_t W>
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
      template <std::size_t V, std::size_t W>
      inline void quad( unsigned char *d, const unsigned char *s, std::size_t n ) {
        constexpr std::size_t w    = V < W ? V : W;
        std::size_t           b    = ( n & ( 2 * V ) ) / 2;
        std::size_t           last = n - V;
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
      template <std::size_t W>
      STYX_FORCE_INLINE void short_classes(
        unsigned char *d, const unsigned char *s, std::size_t n
      ) {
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
      template <std::size_t W>
      STYX_FORCE_INLINE void short_constant(
        unsigned char *d, const unsigned char *s, std::size_t n
      ) {
        if( n < W ) {
          short_classes<W>( d, s, n );
          return;
        }
        std::size_t i = 0;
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
      template <std::size_t W>
      STYX_NOINLINE void short_n( unsigned char *d, const unsigned char *s, std::size_t n ) {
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
      template <std::size_t W>
      inline void stream_piece( unsigned char *d, const unsigned char *s ) {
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
        if constexpr( W <= 8 ) {
          piece<W>( d, s );
        }
      }

      template <std::size_t W, bool Stream>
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
      template <std::size_t W>
      inline void large_back( unsigned char *d, const unsigned char *s, std::size_t n ) {
        unsigned char       *d_start = d;
        const unsigned char *s_start = s;
        d += n;
        s += n;
        piece<W>( d - W, s - W );
        std::size_t skip = ( ( reinterpret_cast<std::size_t>( d ) - 1 ) & ( W - 1 ) ) + 1;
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
      template <std::size_t W, bool Stream>
      STYX_NOINLINE void large( unsigned char *d, const unsigned char *s, std::size_t n ) {
        std::size_t at = reinterpret_cast<std::size_t>( d );
        if constexpr( !Stream ) {
          std::size_t ahead = ( at - reinterpret_cast<std::size_t>( s ) ) & 4095;
          if( ahead != 0 && ahead < 64 ) {
            if( n >= 4096 && n <= 16384 ) {
              large_back<W>( d, s, n );
              return;
            }
            at = reinterpret_cast<std::size_t>( s );
          }
        }
        unsigned char       *d_end = d + n;
        const unsigned char *s_end = s + n;
        piece<W>( d, s );
        std::size_t skip = W - ( at & ( W - 1 ) );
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
#endif
        }
        if( n != 0 ) {
          piece<W>( d_end - W, s_end - W );
        }
      }
    } // namespace copy_detail

    // From this many bytes the run-time copy takes the large path (explorations/mem_copy).
    constexpr std::size_t copy_large_min = 256;
    static_assert(
      copy_large_min >= 4 * copy_max_width && copy_large_min <= 256,
      "mem::copy: the large path needs 4 pieces, and short_n copies below 256 bytes"
    );

    template <std::size_t Size, std::size_t MaxWidth = copy_max_width, std::size_t Align = 1>
    inline void copy( void *dst, const void *src ) {
      static_assert( copy_detail::pow2( MaxWidth ), "mem::copy: MaxWidth must be a power of two" );
      static_assert( copy_detail::pow2( Align ), "mem::copy: Align must be a power of two" );
      constexpr std::size_t w = MaxWidth < copy_max_width ? MaxWidth : copy_max_width;
      unsigned char        *d = copy_detail::aligned<Align>( static_cast<unsigned char *>( dst ) );
      const unsigned char  *s =
        copy_detail::aligned<Align>( static_cast<const unsigned char *>( src ) );
      copy_detail::pieces<Size, w>( d, s );
    }

    template <std::size_t MaxWidth = copy_max_width, std::size_t Align = 1>
    inline void copy( void *dst, const void *src, std::size_t n ) {
      static_assert( copy_detail::pow2( MaxWidth ), "mem::copy: MaxWidth must be a power of two" );
      static_assert( copy_detail::pow2( Align ), "mem::copy: Align must be a power of two" );
      constexpr std::size_t w = MaxWidth < copy_max_width ? MaxWidth : copy_max_width;
      unsigned char        *d = copy_detail::aligned<Align>( static_cast<unsigned char *>( dst ) );
      const unsigned char  *s =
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

    inline void copy_stream( void *dst, const void *src, std::size_t n ) {
      constexpr std::size_t w = copy_max_width;
      unsigned char        *d = static_cast<unsigned char *>( dst );
      const unsigned char  *s = static_cast<const unsigned char *>( src );
      if( n >= 4 * w ) {
        copy_detail::large<w, true>( d, s, n );
        return;
      }
      copy_detail::short_n<w>( d, s, n );
    }
  } // namespace mem
} // namespace styx

// Speed options. Each is on when defined empty or non-zero and off when defined as 0, so
// -DVECMATH_FAST_TRIG=0 keeps quality trigonometry even with VECMATH_FAST_SIMD. The code tests the
// _ON forms. ( 0 - X - 1 ) is 1 for an empty X and -1 for X = 0.
//   VECMATH_FAST_SIMD: each operation may use its fastest SIMD algorithm, as long as it is as
//     stable and about as precise, even when that changes the order of the computation. Results
//     then differ between levels and from the scalar code in the last bits. Without it the SIMD
//     code follows the scalar formulas bit for bit. The README lists the operations it changes.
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
#if defined( USE_FAST_INTS )
  typedef int_fast8_t  int8;
  typedef int_fast16_t int16;
  typedef int_fast32_t int32;
  typedef int_fast64_t int64;

  typedef uint_fast8_t  uint8;
  typedef uint_fast16_t uint16;
  typedef uint_fast32_t uint32;
  typedef uint_fast64_t uint64;
#else
  typedef int8_t  int8;
  typedef int16_t int16;
  typedef int32_t int32;
  typedef int64_t int64;

  typedef uint8_t  uint8;
  typedef uint16_t uint16;
  typedef uint32_t uint32;
  typedef uint64_t uint64;
#endif

  typedef float  fp32;
  typedef double fp64;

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

  inline fp32 reps( fp32 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return ( e > 0 ) ? ( FEPS * fp32( 1 << ( e ) ) ) : FEPS;
  }

  inline fp64 reps( fp64 a ) {
    int e;
    (void)frexp( a, &e ); // only the exponent is needed
    return ( e > 0 ) ? ( DEPS * fp64( 1ull << ( e ) ) ) : DEPS;
  }

  inline bool close( fp32 a, fp32 b ) { return abs_def( ( a - b ) ) < reps( a ); }

  inline bool close( fp64 a, fp64 b ) { return abs_def( ( a - b ) ) < reps( a ); }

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
#endif

    // 4 floats -> 4 doubles, 4 doubles -> 4 floats: from and to an SSE register (v1 and up), and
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
        fp64     d;
        uint64_t u;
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
        a.d               = angle;
        uint64_t sign_sin = a.u & 0x8000000000000000ull;
        fp64     x        = std::fabs( angle );
        uint64_t j        = ( uint64_t( int32_t( x * FOPI ) ) + 1 ) & ~uint64_t( 1 ); // even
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
        uint64_t sign_cos = ( ~( j - 2 ) & 4 ) << 61;
        uint64_t poly     = ( ( j & 2 ) >> 1 ) - 1; // all ones in octants 0, 1 (mod 4)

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
#endif
    explicit mat2( const vec_union &r0, const vec_union &r1 );

    explicit mat2( const mat2f &m ); // change of precision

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
#endif
    explicit mat2f( const vec_union &r0, const vec_union &r1 );

    explicit mat2f( const mat2 &m ); // change of precision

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
#endif
    explicit mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3( const mat3f &m ); // change of precision
    // The rotation matrix of q: m * v turns v as rotate( v, q ) does (up to rounding). q must have
    // length 1; for another length the matrix is the rotation scaled by |q|^2, as rotate's result.
    explicit mat3( const quat &q );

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
#endif
    explicit quat( const vec_union &d );
    explicit quat( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit quat( const __m256d &d );
#endif

    quat &operator=( const quat &o );
#if defined( VECMATH_HAS_SSE2 )
    quat &operator=( const __m128 &o );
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
#endif
    explicit quatf( const vec_union &d );
    explicit quatf( const vec_union_f &d );

    quatf &operator=( const quatf &o );
#if defined( VECMATH_HAS_SSE2 )
    quatf &operator=( const __m128 &o );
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
  quatf sgn( const quatf &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx

namespace styx {

  struct vec2 : public vec_union {
    vec2() { VECMATH_CHECK_ALIGN( vec2 ); }
    vec2( fp64 x, fp64 y );
    explicit vec2( fp64 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec2( const __m128 &d );
#endif
    explicit vec2( const vec_union &d );
    explicit vec2( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec2( const __m256d &d );
#endif

    vec2 &operator=( const vec2 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2 &operator=( const __m128 &o );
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
#endif
    explicit vec2f( const vec_union &d );
    explicit vec2f( const vec_union_f &d );

    vec2f &operator=( const vec2f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2f &operator=( const __m128 &o );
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

  struct vec3 : public vec_union {
    vec3() { VECMATH_CHECK_ALIGN( vec3 ); }
    vec3( fp64 x, fp64 y, fp64 z );
    explicit vec3( fp64 v );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3( const __m128 &d );
#endif
    explicit vec3( const vec_union &d );
    explicit vec3( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec3( const __m256d &d );
#endif

    vec3 &operator=( const vec3 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3 &operator=( const __m128 &o );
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

} // namespace styx

namespace styx {

  struct vec3f : public vec_union_f {
    vec3f() { VECMATH_CHECK_ALIGN( vec3f ); }
    vec3f( fp32 x, fp32 y, fp32 z );
    explicit vec3f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3f( const __m128 &d );
#endif
    explicit vec3f( const vec_union &d );
    explicit vec3f( const vec_union_f &d );

    vec3f &operator=( const vec3f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3f &operator=( const __m128 &o );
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
#endif
    explicit vec4( const vec_union &d );
    explicit vec4( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec4( const __m256d &d );
#endif

    vec4 &operator=( const vec4 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4 &operator=( const __m128 &o );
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
#endif
    explicit vec4f( const vec_union &d );
    explicit vec4f( const vec_union_f &d );

    vec4f &operator=( const vec4f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4f &operator=( const __m128 &o );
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
// (with SSE4 and FMA branches) at v1 and v2; else the scalar code.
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

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( a ), avx::m3f_load( b ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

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
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( unit_axel.s, _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, helpers::mask_xyz_ps() );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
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

#else
// Each file is included once: the single header keeps only the first include of a file.
#if defined( VECMATH_HAS_SSE2 )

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

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = helpers::keep_xyz_ps( _mm_div_ps( a._r[0].s, b._r[0].s ) );
    r._r[1].s = helpers::keep_xyz_ps( _mm_div_ps( a._r[1].s, b._r[1].s ) );
    r._r[2].s = helpers::keep_xyz_ps( _mm_div_ps( a._r[2].s, b._r[2].s ) );
    return r;
  }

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
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( unit_axel.s, _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, helpers::mask_xyz_ps() );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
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

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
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
    x = o.x;
    y = o.y;
    z = o.z;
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
#endif

// Double types: the avx code (with AVX2 branches from v3) from the avx level; the sse code at v1
// and v2; else the scalar code.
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

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = avx::keep_xyz_pd( _mm256_div_pd( a._r[0].s, b._r[0].s ) );
    r._r[1].s = avx::keep_xyz_pd( _mm256_div_pd( a._r[1].s, b._r[1].s ) );
    r._r[2].s = avx::keep_xyz_pd( _mm256_div_pd( a._r[2].s, b._r[2].s ) );
    return r;
  }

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
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( unit_axel.s, _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 0, 1 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 1, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 1, 0, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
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

#else
// Each file is included once: the single header keeps only the first include of a file.
#if defined( VECMATH_HAS_SSE2 )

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

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_div_pd( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = _mm_div_sd( a._r[i].h[1], b._r[i].h[1] ); // 0 / 0 stays out of w
    }
    return r;
  }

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

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_sd( a.h[1], b.h[1] ) );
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

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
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
    x = o.x;
    y = o.y;
    z = o.z;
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

#if defined( VECMATH_CONTRACT_OFF )
#pragma float_control( pop )
#undef VECMATH_CONTRACT_OFF
#endif

// styx::os: the OS calls styx is built on, one plain function per call, with a branch per
// platform (Windows, POSIX). All of styx's OS-specific code lives here; the rest of styx
// (the arenas in styx::mem, the Timer in styx::timer) is written against these functions.
// They are public: code outside styx may call them too.

#include <cstdint>

namespace styx {
  namespace os {
    // The OS's high-resolution monotonic clock, raw: a tick count and the length of one tick.
    // The count only goes forward and is meant for measuring intervals (its zero point is
    // arbitrary). styx::timer::Timer wraps it for elapsed seconds.

    // The current tick count: QueryPerformanceCounter on Windows, std::chrono::steady_clock
    // elsewhere.
    std::int64_t ticks();

    // Seconds per tick, read from the OS once.
    double tick_seconds();
  } // namespace os
} // namespace styx

#if defined( _WIN32 )
#include <windows.h>

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      LARGE_INTEGER now;
      QueryPerformanceCounter( &now );
      return std::int64_t( now.QuadPart );
    }

    inline double tick_seconds() {
      static const double cached = []() {
        LARGE_INTEGER freq;
        QueryPerformanceFrequency( &freq );
        return 1.0 / double( freq.QuadPart );
      }();
      return cached;
    }
  } // namespace os
} // namespace styx

#else
#include <chrono>

namespace styx {
  namespace os {
    inline std::int64_t ticks() {
      return std::int64_t( std::chrono::steady_clock::now().time_since_epoch().count() );
    }

    inline double tick_seconds() {
      using period = std::chrono::steady_clock::period;
      return double( period::num ) / double( period::den );
    }
  } // namespace os
} // namespace styx
#endif

#include <cstddef>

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
      std::size_t page_size;           // commit granularity: 4 KiB on x86-64
      std::size_t reserve_granularity; // reservations start on multiples of this (64 KiB on
                                       // Windows, the page size elsewhere)
    };

    // The page size and reserve granularity, read from the OS once.
    page_info info();

    // Reserves `bytes` of address space, not yet usable. Returns nullptr on failure.
    void *reserve( std::size_t bytes );

    // Makes [p, p + bytes) readable and writable. Committing pages that are already committed is
    // allowed and keeps their contents. Returns false on failure (on Windows when the commit
    // limit, RAM plus page file, is reached).
    bool commit( void *p, std::size_t bytes );

    // Gives the RAM of [p, p + bytes) back to the OS and makes the range inaccessible again; it
    // stays reserved, and a later commit gives zeroed pages.
    void decommit( void *p, std::size_t bytes );

    // Releases a whole reservation: `p` and `bytes` as returned by and passed to reserve().
    void release( void *p, std::size_t bytes );
  } // namespace os
} // namespace styx

#if defined( _WIN32 )
#include <windows.h>

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        SYSTEM_INFO si;
        GetSystemInfo( &si );
        return page_info{ std::size_t( si.dwPageSize ), std::size_t( si.dwAllocationGranularity ) };
      }();
      return cached;
    }

    inline void *reserve( std::size_t bytes ) {
      return VirtualAlloc( nullptr, bytes, MEM_RESERVE, PAGE_NOACCESS );
    }

    inline bool commit( void *p, std::size_t bytes ) {
      return VirtualAlloc( p, bytes, MEM_COMMIT, PAGE_READWRITE ) != nullptr;
    }

    inline void decommit( void *p, std::size_t bytes ) {
      // MEM_DECOMMIT is what this call is for; MSVC's analyzer warns about it (C6250) as if
      // MEM_RELEASE had been meant.
      VirtualFree( p, bytes, MEM_DECOMMIT );
    }

    inline void release( void *p, std::size_t bytes ) {
      (void)bytes; // MEM_RELEASE takes size 0 and frees the whole reservation
      VirtualFree( p, 0, MEM_RELEASE );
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

namespace styx {
  namespace os {
    inline page_info info() {
      static const page_info cached = []() {
        const std::size_t page = std::size_t( sysconf( _SC_PAGESIZE ) );
        return page_info{ page, page };
      }();
      return cached;
    }

    inline void *reserve( std::size_t bytes ) {
      void *p = mmap(
        nullptr, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
      if( p == MAP_FAILED ) {
        return nullptr;
      }
      return p;
    }

    inline bool commit( void *p, std::size_t bytes ) {
      return mprotect( p, bytes, PROT_READ | PROT_WRITE ) == 0;
    }

    inline void decommit( void *p, std::size_t bytes ) {
      // Map fresh inaccessible pages over the range: drops the old pages and their RAM at once,
      // on Linux and macOS alike (mprotect alone would keep the contents, and macOS's
      // MADV_DONTNEED doesn't free right away).
      mmap(
        p, bytes, PROT_NONE, MAP_FIXED | MAP_PRIVATE | MAP_ANONYMOUS | STYX_MEM_MAP_NORESERVE, -1, 0
      );
    }

    inline void release( void *p, std::size_t bytes ) { munmap( p, bytes ); }
  } // namespace os
} // namespace styx

#undef STYX_MEM_MAP_NORESERVE
#endif

#include <utility>

namespace styx {
  namespace xor_shift {
    struct Rng32 {
      static constexpr uint32 MAX_XRAND = 0xFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint32 state;

      explicit Rng32( uint32 seed );
      void reseed( uint32 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

    struct Rng64 {
      static constexpr uint64 MAX_XRAND = 0xFFFFFFFFFFFFFFFF;
      static constexpr fp64   FACTOR    = fp64( 1 ) / fp64( MAX_XRAND );

      uint64 state;

      explicit Rng64( uint64 seed );
      void reseed( uint64 seed );
      fp32 frand();
      fp64 drand();
      fp32 frand( fp32 lower, fp32 upper );
      fp64 drand( fp64 lower, fp64 upper );
    };

  } // namespace xor_shift
} // namespace styx

namespace styx {
  namespace xor_shift {
    inline uint32 xor_shift_rand_32( uint32 state ) {
      state ^= ( state << 3 );
      state ^= ( state >> 13 );
      state ^= ( state << 7 );
      return state * uint32( 0x69069 );
    }

    inline uint64 xor_shift_rand_64( uint64 state ) {
      state ^= state << 12;
      state ^= state << 25;
      state ^= state >> 27;
      return state * uint64( 0x2545F4914F6CDD1D );
    }

    Rng32::Rng32( uint32 seed ) { state = seed; }

    void Rng32::reseed( uint32 seed ) { state = seed; }

    fp32 Rng32::frand() {
      state = xor_shift_rand_32( state );
      return fp32( FACTOR * ( state - 1 ) );
    }
    fp64 Rng32::drand() {
      state = xor_shift_rand_32( state );
      return FACTOR * ( state - 1 );
    }

    fp32 Rng32::frand( fp32 lower, fp32 upper ) {
      fp32 range  = upper - lower;
      fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }
    fp64 Rng32::drand( fp64 lower, fp64 upper ) {
      fp64 range  = upper - lower;
      fp64 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    Rng64::Rng64( uint64 seed ) { state = seed; }

    void Rng64::reseed( uint64 seed ) { state = seed; }

    fp32 Rng64::frand() {
      state = xor_shift_rand_64( state );
      return fp32( FACTOR * ( state - 1 ) );
    }

    fp64 Rng64::drand() {
      state = xor_shift_rand_64( state );
      return FACTOR * ( state - 1 );
    }

    fp32 Rng64::frand( fp32 lower, fp32 upper ) {
      fp32 range  = upper - lower;
      fp32 scaled = frand() * range; // own statement: clang doesn't fuse it into the add
      return scaled + lower;
    }

    fp64 Rng64::drand( fp64 lower, fp64 upper ) {
      fp64 range  = upper - lower;
      fp64 scaled = drand() * range; // own statement: clang doesn't fuse it into the add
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
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#else
#include <cpuid.h>
#endif

#ifndef _XCR_XFEATURE_ENABLED_MASK
#define _XCR_XFEATURE_ENABLED_MASK 0
#endif

// CPUID and XGETBV for runtime feature detection. MSVC has intrinsics for both. clang and gcc
// use <cpuid.h> and inline asm instead, because their _xgetbv intrinsic only compiles when the
// target already enables xsave (e.g. -march=native), which a generic x86-64 build does not.
// The four registers CPUID returns.
struct cpuid_res {
  int eax, ebx, ecx, edx;
};

#if defined( _MSC_VER ) && !defined( __clang__ )
inline cpuid_res styx_cpuid( int leaf ) {
  int r[4]; // the intrinsic itself writes into an array
  __cpuidex( r, leaf, 0 );
  cpuid_res res = { r[0], r[1], r[2], r[3] };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) { return _xgetbv( xcr ); }
#else
inline cpuid_res styx_cpuid( int leaf ) {
  unsigned int a, b, c, d; // __cpuid_count is a macro that assigns to its last 4 arguments
  __cpuid_count( (unsigned int)leaf, 0, a, b, c, d );
  cpuid_res res = { (int)a, (int)b, (int)c, (int)d };
  return res;
}
inline unsigned long long styx_xgetbv( unsigned int xcr ) {
  unsigned int lo, hi;
  __asm__ volatile( "xgetbv" : "=a"( lo ), "=d"( hi ) : "c"( xcr ) );
  return ( (unsigned long long)hi << 32 ) | lo;
}
#endif

struct cpuinfo {
  //  Misc.
  bool MMX;
  bool x64;
  bool ABM; // Advanced Bit Manipulation
  bool RDRAND;
  bool BMI1;
  bool BMI2;
  bool ADX;
  bool PREFETCHWT1;

  //  SIMD: 128-bit
  bool SSE;
  bool SSE2;
  bool SSE3;
  bool SSSE3;
  bool SSE41;
  bool SSE42;
  bool SSE4a;
  bool AES;
  bool SHA;

  //  SIMD: 256-bit
  bool AVX;
  bool XOP;
  bool FMA3;
  bool FMA4;
  bool AVX2;

  //  SIMD: 512-bit
  bool AVX512F;    //  AVX512 Foundation
  bool AVX512CD;   //  AVX512 Conflict Detection
  bool AVX512PF;   //  AVX512 Prefetch
  bool AVX512ER;   //  AVX512 Exponential + Reciprocal
  bool AVX512VL;   //  AVX512 Vector Length Extensions
  bool AVX512BW;   //  AVX512 Byte + Word
  bool AVX512DQ;   //  AVX512 Doubleword + Quadword
  bool AVX512IFMA; //  AVX512 Integer 52-bit Fused Multiply-Add
  bool AVX512VBMI; //  AVX512 Vector Byte Manipulation Instructions

  cpuinfo() {
    cpuid_res info = styx_cpuid( 0 );
    int       nIds = info.eax;

    info            = styx_cpuid( 0x80000000 );
    unsigned nExIds = info.eax;

    //  Detect Features
    if( nIds >= 0x00000001 ) {
      info = styx_cpuid( 0x00000001 );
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
    }
    if( nIds >= 0x00000007 ) {
      info = styx_cpuid( 0x00000007 );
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
      info  = styx_cpuid( 0x80000001 );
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
    cpuid_res cpuInfo             = styx_cpuid( 1 );
    bool      osUsesXSAVE_XRSTORE = cpuInfo.ecx & ( 1 << 27 ) || false;
    if( osUsesXSAVE_XRSTORE ) {
      // Check if the OS will save the YMM registers
      unsigned long long xcrFeatureMask = styx_xgetbv( _XCR_XFEATURE_ENABLED_MASK );
      avx_256_sup                       = ( xcrFeatureMask & 0x6 ) || false;
      avx_512_sup                       = ( xcrFeatureMask & 0xe6 ) || false;
    }
    AVX  = AVX && avx_256_sup;
    AVX2 = AVX2 && avx_256_sup;

    AVX512F    = AVX512F && avx_512_sup;
    AVX512CD   = AVX512CD && avx_512_sup;
    AVX512PF   = AVX512PF && avx_512_sup;
    AVX512ER   = AVX512ER && avx_512_sup;
    AVX512VL   = AVX512VL && avx_512_sup;
    AVX512BW   = AVX512BW && avx_512_sup;
    AVX512DQ   = AVX512DQ && avx_512_sup;
    AVX512IFMA = AVX512IFMA && avx_512_sup;
    AVX512VBMI = AVX512VBMI && avx_512_sup;
  }

  void print_support() const {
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
  }
};

namespace styx {
  namespace util {
    template <class T> void swap( T &a, T &b ) {
      T tmp( std::move( a ) );
      a = std::move( b );
      b = std::move( tmp );
    }
  } // namespace util
} // namespace styx

// styx::mem: memory for styx's higher-level code. styx never allocates behind the caller's back;
// code that needs memory takes it from an arena the caller owns.

#include <cstddef>
#include <cstdint>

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
    struct arena_state {
      char       *data;       // first usable byte
      std::size_t pos;        // bytes in use
      std::size_t end;        // bytes usable now (committed); a push past it takes the slow path
      std::size_t cap;        // bytes it can ever hold; end < cap means it can grow
      std::size_t step;       // bytes committed per grow (unused while end == cap)
      std::size_t initial;    // bytes kept committed by reset_and_decommit (growing only)
      std::size_t reserved;   // bytes reserved from the OS, for release (0: not the arena's own)
      std::size_t lead;       // bytes from the reservation's start to data (an alignment above
                              // the reserve granularity); release frees from data - lead
      std::size_t data_align; // the largest power of two data is a multiple of (0: no data);
                              // a push aligned to at most this aligns pos alone
      std::size_t high;       // the most pos was before any rewind; the peak is max( high, pos )
      std::size_t resets; // resets and releases so far (not pops), so a collection can check under
                          // STYX_MEM_CHECK that its memory hasn't been reset under it
      arena_link link;    // its tracker's list, if tracked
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
      std::size_t in_use;    // bytes pushed since the last reset (pos)
      std::size_t peak;      // the most in use at any time since creation (exact)
      std::size_t committed; // bytes committed from the OS and usable (0 for a buffer arena)
      std::size_t reserved;  // bytes of address space reserved from the OS (0 for a buffer arena)
    };

    // The sums over a tracker's arenas, from its last update(). The sums are exact at the moment
    // of the update; their _peak fields are the largest sums seen by any update so far, so a
    // peak that rises and falls between two updates is missed. `peaks` is the sum of the arenas'
    // own exact peaks: at least the true peak of `in_use`, more if the arenas peaked at
    // different times.
    struct memory_report {
      std::size_t arenas;
      std::size_t in_use, in_use_peak;
      std::size_t peaks;
      std::size_t committed, committed_peak;
      std::size_t reserved, reserved_peak;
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
      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Objects of a trivially destructible T, aligned to alignof( T ) and constructed in place
      // (the same as the typed arenas' pushes): push<T>() default-initialises one, push( value )
      // copies value, push_array<T>( n ) makes n in a row, push_array( values, n ) copies n from
      // values. The _zeroed forms zero the bytes first; the try_ forms return nullptr when the
      // arena is full.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      // Resizes the block at p, `old_size` bytes, to `new_size` bytes in place, when it is the
      // arena's last push (it ends at the position) and the new size fits (a growing arena
      // commits more if it must). True when it did; false changes nothing, and the caller
      // pushes a new block and copies. Shrinking the last block always succeeds. This is how
      // a collection grows without copying while nothing has been pushed after it.
      bool resize_last( void *p, std::size_t old_size, std::size_t new_size );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const;       // the most bytes in use at any time since creation
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state

      // How many times the arena has been reset or released: a collection that keeps the count
      // from when it was made can check, under STYX_MEM_CHECK, that its memory is still valid.
      std::size_t reset_count() const;

      private:
      arena_state *s_;
    };

    // An arena over memory the caller owns (a static buffer, the stack, memory from another
    // allocator). It never frees that memory and never grows; the whole buffer is usable.
    class buffer_arena {
      public:
      buffer_arena( void *memory, std::size_t bytes, memory_tracker *tracker = nullptr );
      ~buffer_arena(); // lets go of the buffer (and unpoisons it under STYX_MEM_POISON)
      buffer_arena( const buffer_arena & )            = delete;
      buffer_arena &operator=( const buffer_arena & ) = delete;
      buffer_arena( buffer_arena &&other ) noexcept;
      buffer_arena &operator=( buffer_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const;       // the most bytes in use at any time since creation
      void        reset();                  // ends the lifetime of everything in it; O(1)
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        release(); // lets go of the buffer (the caller still owns it); then empty
                  operator arena_ref();

      private:
      arena_state s_;
    };

    // An arena of `bytes` taken from the OS at creation (reserved and committed at once) and
    // given back by the destructor or release(). It never grows. The OS hands out whole pages,
    // so it takes `bytes` rounded up to the page size; capacity() is `bytes`. If the OS refuses
    // the memory, construction reports through STYX_MEM_FAIL and aborts.
    class fixed_arena {
      public:
      explicit fixed_arena( std::size_t bytes, memory_tracker *tracker = nullptr );
      ~fixed_arena();
      fixed_arena( const fixed_arena & )            = delete;
      fixed_arena &operator=( const fixed_arena & ) = delete;
      fixed_arena( fixed_arena &&other ) noexcept;
      fixed_arena &operator=( fixed_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t high_water() const; // the most bytes in use at any time since creation
      void        reset(); // ends the lifetime of everything in it; O(1), keeps the memory
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        release();                // gives the memory back to the OS now; then empty
                  operator arena_ref();

      private:
      arena_state s_;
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
      growing_arena(
        std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker = nullptr
      );
      ~growing_arena();
      growing_arena( const growing_arena & )            = delete;
      growing_arena &operator=( const growing_arena & ) = delete;
      growing_arena( growing_arena &&other ) noexcept;
      growing_arena &operator=( growing_arena &&other ) noexcept;

      void *push_bytes( std::size_t size, std::size_t align );
      void *try_push_bytes( std::size_t size, std::size_t align );
      void *push_bytes_zeroed( std::size_t size, std::size_t align );
      void *try_push_bytes_zeroed( std::size_t size, std::size_t align );

      // Typed pushes, as on arena_ref.
      template <class T> T *push();
      template <class T> T *push( const T &value );
      template <class T> T *push_array( std::size_t n );
      template <class T> T *push_array( const T *values, std::size_t n );
      template <class T> T *try_push();
      template <class T> T *try_push( const T &value );
      template <class T> T *try_push_array( std::size_t n );
      template <class T> T *try_push_array( const T *values, std::size_t n );
      template <class T> T *push_zeroed();
      template <class T> T *push_array_zeroed( std::size_t n );
      template <class T> T *try_push_zeroed();
      template <class T> T *try_push_array_zeroed( std::size_t n );

      std::size_t pos() const;
      std::size_t capacity() const;
      std::size_t committed() const;  // bytes usable without another commit
      std::size_t high_water() const; // the most bytes in use at any time since creation
      void        reset();            // ends the lifetime of everything in it; O(1), keeps commits
      bool        pop( std::size_t bytes ); // ends the last `bytes` pushed; see arena_state
      void        reset_and_decommit(); // reset, and give the pages above `initial` back to the OS
      void        release();            // gives the memory back to the OS now; then empty
                  operator arena_ref();

      private:
      arena_state s_;
    };
  } // namespace mem
} // namespace styx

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
      static_assert( sizeof( std::size_t ) == 8, "the relaxed stores are 64-bit" );
      inline void store_relaxed( std::size_t &field, std::size_t value ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        __iso_volatile_store64(
          reinterpret_cast<volatile long long *>( &field ), static_cast<long long>( value )
        );
#else
        __atomic_store_n( &field, value, __ATOMIC_RELAXED );
#endif
      }
      inline std::size_t load_relaxed( const std::size_t &field ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        return static_cast<std::size_t>(
          __iso_volatile_load64( reinterpret_cast<const volatile long long *>( &field ) )
        );
#else
        return __atomic_load_n( &field, __ATOMIC_RELAXED );
#endif
      }

      // The most bytes the arena has held: high keeps the peaks of earlier fills (rewind_to
      // records them), pos is the current one.
      inline std::size_t high_water( const arena_state &s ) {
        return s.pos > s.high ? s.pos : s.high;
      }

      // The byte a reset fills freed memory with under STYX_MEM_POISON without ASan.
      constexpr unsigned char poison_fill = 0xDD;

      // The poison hooks (see STYX_MEM_POISON above); empty without it.

      // [p, p + n) is no longer in use: poisoned under ASan, filled with poison_fill without.
      inline void poison_freed( char *p, std::size_t n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#elif defined( STYX_MEM_POISON )
        std::memset( p, poison_fill, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is new, not yet pushed memory: poisoned under ASan (it is fresh, so nothing
      // to fill without).
      inline void poison_new( char *p, std::size_t n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is handed out by a push, or given back to its owner (a released buffer, OS
      // memory about to be released): unpoisoned under ASan.
      inline void unpoison( char *p, std::size_t n ) {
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
      inline std::size_t address_align( const void *p ) {
        const std::uintptr_t a = reinterpret_cast<std::uintptr_t>( p );
        return std::size_t( a & ( ~a + 1 ) );
      }

      // The first position at or after pos whose address is a multiple of `align`. When the
      // data is aligned at least as much (the usual case: OS arenas start on a page), aligning
      // pos is enough; only a larger alignment needs the data's address. Keeping the address
      // out of the usual case takes two operations off the chain from one push's pos to the
      // next (explorations/arena_push).
      STYX_NOINLINE inline std::size_t aligned_pos_by_address(
        const arena_state &s, std::size_t align
      ) {
        const std::uintptr_t base    = reinterpret_cast<std::uintptr_t>( s.data );
        const std::uintptr_t mask    = std::uintptr_t( align - 1 );
        const std::uintptr_t aligned = ( base + s.pos + mask ) & ~mask;
        return std::size_t( aligned - base );
      }
      inline std::size_t aligned_pos( const arena_state &s, std::size_t align ) {
        if( !STYX_LIKELY( align <= s.data_align ) ) {
          return aligned_pos_by_address( s, align ); // rare: kept out of the push's code
        }
        const std::size_t mask = align - 1;
        return ( s.pos + mask ) & ~mask;
      }

      // Where a push of `size` bytes aligned to `align` would start, if it fits in what is usable
      // now: true and `start` set, or false.
      inline bool fits(
        const arena_state &s, std::size_t size, std::size_t align, std::size_t &start
      ) {
        start = aligned_pos( s, align );
        return start <= s.end && size <= s.end - start;
      }

      inline std::size_t round_up( std::size_t n, std::size_t to ) {
        return ( n + to - 1 ) / to * to;
      }

      // Whether a push of `size` bytes aligned to `align` would fit below `cap` if the arena
      // grew all the way: true and `start` set, or false.
      inline bool fits_cap(
        const arena_state &s, std::size_t size, std::size_t align, std::size_t &start
      ) {
        start = aligned_pos( s, align );
        return start <= s.cap && size <= s.cap - start;
      }

      // Commits more of the reserve so that `end` reaches at least `needed`: a whole `step` at
      // least, or what the push needs if that is more, never past `cap`. `end` is a whole number
      // of pages until it reaches `cap`, so the commit starts on a page. False if the OS refuses.
      inline bool grow( arena_state &s, std::size_t needed ) {
        const std::size_t page = os::info().page_size;
        std::size_t       to   = s.end + s.step;
        if( to < needed ) {
          to = round_up( needed, page );
        }
        if( to > s.reserved ) {
          to = s.reserved;
        }
        if( !os::commit( s.data + s.end, to - s.end ) ) {
          return false;
        }
        const std::size_t old_end = s.end;
        store_relaxed( s.end, to < s.cap ? to : s.cap );
        poison_new( s.data + old_end, s.end - old_end );
        return true;
      }

      // The slow path: the push doesn't fit in what is usable now. An arena with end < cap
      // grows; the fixed kinds (end == cap) are full. nullptr when the push doesn't fit below
      // cap or the OS refuses the commit.
      STYX_NOINLINE inline void *push_slow( arena_state &s, std::size_t size, std::size_t align ) {
        std::size_t start;
        if( s.end == s.cap || !fits_cap( s, size, align, start ) || !grow( s, start + size ) ) {
          return nullptr;
        }
        store_relaxed( s.pos, start + size );
        unpoison( s.data + start, size );
        return s.data + start;
      }

      [[noreturn]] STYX_NOINLINE inline void push_fail(
        const arena_state &s, std::size_t size, std::size_t align, const char *kind
      ) {
        char        msg[256];
        std::size_t start;
        if( s.end < s.cap && fits_cap( s, size, align, start ) ) {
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
      inline void *try_push( arena_state &s, std::size_t size, std::size_t align ) {
        std::size_t start;
        if( STYX_LIKELY( fits( s, size, align, start ) ) ) {
          store_relaxed( s.pos, start + size );
          unpoison( s.data + start, size );
          return s.data + start;
        }
        return push_slow( s, size, align );
      }

      // As try_push, but never null: a full arena is reported through STYX_MEM_FAIL, then abort.
      inline void *push( arena_state &s, std::size_t size, std::size_t align, const char *kind ) {
        std::size_t start;
        if( STYX_LIKELY( fits( s, size, align, start ) ) ) {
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

      inline void *zeroed( void *p, std::size_t size ) {
        if( p != nullptr ) {
          std::memset( p, 0, size );
        }
        return p;
      }

      // Moves the position down to `pos` (at or below it), freeing what was above, without
      // counting a reset: rewind_to and resize_last share it.
      inline void lower_pos( arena_state &s, std::size_t pos ) {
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
      inline void rewind_to( arena_state &s, std::size_t pos ) {
        lower_pos( s, pos );
        ++s.resets;
      }

      // Resizes the block at p, `old_size` bytes, to `new_size` in place when it ends at the
      // position and the new size fits below cap, committing more on a growing arena. True when
      // it did; false leaves the arena as it was. The block's end is compared as an address,
      // so a p from another arena is simply not the last block.
      inline bool resize_last(
        arena_state &s, void *p, std::size_t old_size, std::size_t new_size
      ) {
        const std::uintptr_t block = reinterpret_cast<std::uintptr_t>( p );
        if(
          s.data == nullptr || old_size > s.pos ||
          block + old_size != reinterpret_cast<std::uintptr_t>( s.data ) + s.pos
        ) {
          return false;
        }
        const std::size_t start = s.pos - old_size;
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
        const std::size_t resets = s.resets + 1;
        s                        = empty_state();
        s.resets                 = resets;
      }

      [[noreturn]] inline void fail( const char *msg ) {
        STYX_MEM_FAIL( msg );
        abort_quietly();
      }

      // Moves the position down by `bytes`, ending the lifetime of the last pushes, and keeps the
      // memory for the pushes that follow; false, changing nothing, when fewer bytes are in use.
      // Not counted as a reset: collections made earlier keep passing the STYX_MEM_CHECK reset
      // check, so one whose memory was popped isn't caught.
      inline bool pop( arena_state &s, std::size_t bytes ) {
        if( bytes > s.pos ) {
          return false;
        }
        lower_pos( s, s.pos - bytes );
        return true;
      }

      // Reserves address space for `bytes` (a whole number of pages) of data starting at a
      // multiple of `align`. A reservation starts on the reserve granularity (64 KiB on Windows,
      // a page elsewhere); a larger alignment reserves `align` more and starts the data inside,
      // `lead` bytes in. Returns the data, or nullptr if the OS refuses.
      inline char *reserve_aligned(
        std::size_t bytes, std::size_t align, std::size_t &reserved, std::size_t &lead
      ) {
        const std::size_t granularity = os::info().reserve_granularity;
        const std::size_t extra       = align > granularity ? align : 0;
        if( bytes > SIZE_MAX / 2 - extra ) {
          return nullptr; // no address space is that large
        }
        reserved   = bytes + extra;
        char *base = static_cast<char *>( os::reserve( reserved ) );
        if( base == nullptr ) {
          return nullptr;
        }
        const std::uintptr_t mask = std::uintptr_t( align - 1 );
        char                *data =
          reinterpret_cast<char *>( ( reinterpret_cast<std::uintptr_t>( base ) + mask ) & ~mask );
        lead = std::size_t( data - base );
        return data;
      }

      // The state of an arena over `bytes` of memory the caller owns; all of it usable at once.
      inline arena_state make_buffer( void *memory, std::size_t bytes ) {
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
          const std::size_t top = round_up( s.end, os::info().page_size );
          os::decommit( s.data + s.initial, top - s.initial );
          store_relaxed( s.end, s.initial );
        }
      }

      // The state of a fixed arena of `bytes`, its data aligned to `align`: reserved and
      // committed at once. An OS refusal goes through STYX_MEM_FAIL, then abort.
      inline arena_state make_fixed( std::size_t bytes, std::size_t align, const char *kind ) {
        if( bytes == 0 ) {
          return empty_state();
        }
        const std::size_t page     = os::info().page_size;
        const std::size_t body     = bytes > SIZE_MAX / 2 ? bytes : round_up( bytes, page );
        std::size_t       reserved = 0, lead = 0;
        char             *data = reserve_aligned( body, align, reserved, lead );
        if( data != nullptr && !os::commit( data, body ) ) {
          os::release( data - lead, reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          char msg[160];
          std::snprintf( msg, sizeof msg, "styx: %s: the OS refused %zu bytes", kind, body );
          fail( msg );
        }
        poison_new( data, bytes );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = bytes;
        s.cap         = bytes;
        s.reserved    = reserved;
        s.lead        = lead;
        s.data_align  = address_align( data );
        return s;
      }

      // The state of a growing arena, its data aligned to `align`: `cap` bytes reserved,
      // `initial` committed. Bad sizes or an OS refusal go through STYX_MEM_FAIL, then abort.
      inline arena_state make_growing(
        std::size_t initial, std::size_t step, std::size_t cap, std::size_t align, const char *kind
      ) {
        char msg[192];
        if( initial > cap || ( step == 0 && initial < cap ) ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: %s: bad sizes: initial %zu, step %zu, cap %zu (need initial <= cap, and step "
            "> 0 when initial < cap)",
            kind, initial, step, cap
          );
          fail( msg );
        }
        if( cap == 0 ) {
          return empty_state();
        }
        const std::size_t page  = os::info().page_size;
        const std::size_t body  = cap > SIZE_MAX / 2 ? cap : round_up( cap, page );
        std::size_t       first = round_up( initial, page );
        if( first > cap ) {
          first = cap; // the whole reserve: commit it all, end == cap
        }
        std::size_t reserved = 0, lead = 0;
        char       *data = reserve_aligned( body, align, reserved, lead );
        if( data != nullptr && first != 0 && !os::commit( data, round_up( first, page ) ) ) {
          os::release( data - lead, reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          std::snprintf(
            msg, sizeof msg, "styx: %s: the OS refused %zu bytes (%zu reserved)", kind,
            round_up( first, page ), body
          );
          fail( msg );
        }
        const std::size_t grow_by = step > SIZE_MAX / 2 ? body : round_up( step, page );
        poison_new( data, first );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = first;
        s.cap         = cap;
        s.step        = grow_by;
        s.initial     = first;
        s.reserved    = reserved;
        s.lead        = lead;
        s.data_align  = address_align( data );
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
      inline std::size_t array_bytes( std::size_t n, std::size_t size ) {
        return n > SIZE_MAX / size ? SIZE_MAX : n * size;
      }

      // n elements of `size` bytes, for a typed arena's sizes; an overflow goes through
      // STYX_MEM_FAIL, then abort.
      inline std::size_t element_bytes( std::size_t n, std::size_t size, const char *kind ) {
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
      inline void check_index(
        const arena_state &s, std::size_t i, std::size_t size, const char *kind
      ) {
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
      inline bool typed_pop( arena_state &s, std::size_t n, std::size_t size ) {
        return n <= s.pos / size && pop( s, n * size );
      }
      // The typed arenas' last(): the last element, or nullptr when there is none.
      inline void *typed_last( const arena_state &s, std::size_t size ) {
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
      template <class T> T *place_array( void *p, std::size_t n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        for( std::size_t i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }
      // n elements copy-constructed from values[0..n), which must not lie in the pushed range.
      // A type whose copy constructor is trivial (it copies the bytes) is copied with mem::copy,
      // as std::uninitialized_copy uses memcpy: the compilers don't turn the loop into a copy as
      // fast for large blocks (explorations/arena_fill).
      template <class T> T *place_copies( void *p, const T *values, std::size_t n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        if constexpr( std::is_trivially_copy_constructible<T>::value ) {
          if( n != 0 ) {
            mem::copy( static_cast<void *>( a ), values, n * sizeof( T ) );
          }
        } else {
          for( std::size_t i = 0; i < n; ++i ) {
            new( a + i ) T( values[i] );
          }
        }
        return a;
      }
      template <class T> T *construct_copies( void *p, const T *values, std::size_t n ) {
        return p == nullptr ? nullptr : place_copies<T>( p, values, n );
      }
      template <class T> T *construct_array( void *p, std::size_t n ) {
        check_type<T>();
        if( p == nullptr ) {
          return nullptr;
        }
        T *a = static_cast<T *>( p );
        for( std::size_t i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }

      // The typed arenas' fast path. A typed arena's data starts at a multiple of alignof( T )
      // and every push is a whole number of elements, so pos is always a multiple of
      // sizeof( T ), itself a multiple of alignof( T ): the next push starts at pos, with no
      // alignment step. Only the fit is checked (pos <= end always). What doesn't fit takes the
      // untyped slow path, whose alignment step then changes nothing.
      inline void *try_push_packed( arena_state &s, std::size_t size, std::size_t align ) {
        if( STYX_LIKELY( size <= s.end - s.pos ) ) {
          char *p = s.data + s.pos;
          store_relaxed( s.pos, s.pos + size );
          unpoison( p, size );
          return p;
        }
        return push_slow( s, size, align );
      }
      inline void *push_packed(
        arena_state &s, std::size_t size, std::size_t align, const char *kind
      ) {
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
      void *push_for( arena_state &s, std::size_t size, std::size_t align, const char *kind ) {
        if constexpr( packed ) {
          return push_packed( s, size, align, kind );
        } else {
          return push( s, size, align, kind );
        }
      }
      template <bool packed>
      void *try_push_for( arena_state &s, std::size_t size, std::size_t align ) {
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
      T *typed_push_array( arena_state &s, std::size_t n, const char *kind ) {
        return place_array<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_copies( arena_state &s, const T *values, std::size_t n, const char *kind ) {
        return place_copies<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), values, n
        );
      }
      template <class T, bool packed = true>
      T *typed_try_push_copies( arena_state &s, const T *values, std::size_t n ) {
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
      template <class T, bool packed = true>
      T *typed_try_push_array( arena_state &s, std::size_t n ) {
        return construct_array<T>(
          try_push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ) ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_zeroed( arena_state &s, const char *kind ) {
        return place<T>(
          std::memset( push_for<packed>( s, sizeof( T ), alignof( T ), kind ), 0, sizeof( T ) )
        );
      }
      template <class T, bool packed = true>
      T *typed_push_array_zeroed( arena_state &s, std::size_t n, const char *kind ) {
        const std::size_t bytes = array_bytes( n, sizeof( T ) );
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
      T *typed_try_push_array_zeroed( arena_state &s, std::size_t n ) {
        const std::size_t bytes = array_bytes( n, sizeof( T ) );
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

    inline void *arena_ref::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( *s_, size, align, "arena" );
    }
    inline void *arena_ref::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( *s_, size, align );
    }
    inline void *arena_ref::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( *s_, size, align, "arena" ), size );
    }
    inline void *arena_ref::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( *s_, size, align ), size );
    }
    template <class T> inline T *arena_ref::push() {
      return helpers::typed_push<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push( const T &value ) {
      return helpers::typed_push<T, false>( *s_, value, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( *s_, values, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push() {
      return helpers::typed_try_push<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( *s_, value );
    }
    template <class T> inline T *arena_ref::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( *s_, n );
    }
    template <class T> inline T *arena_ref::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( *s_, values, n );
    }
    template <class T> inline T *arena_ref::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( *s_, n );
    }
    inline bool arena_ref::resize_last( void *p, std::size_t old_size, std::size_t new_size ) {
      return helpers::resize_last( *s_, p, old_size, new_size );
    }
    inline std::size_t arena_ref::pos() const { return s_->pos; }
    inline std::size_t arena_ref::capacity() const { return s_->cap; }
    inline std::size_t arena_ref::high_water() const { return helpers::high_water( *s_ ); }
    inline std::size_t arena_ref::reset_count() const { return s_->resets; }
    inline bool        arena_ref::pop( std::size_t bytes ) { return helpers::pop( *s_, bytes ); }

    // buffer_arena

    inline buffer_arena::buffer_arena( void *memory, std::size_t bytes, memory_tracker *tracker )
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
    inline void *buffer_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "buffer_arena" );
    }
    inline void *buffer_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *buffer_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "buffer_arena" ), size );
    }
    inline void *buffer_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *buffer_arena::push() {
      return helpers::typed_push<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *buffer_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *buffer_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *buffer_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t buffer_arena::pos() const { return s_.pos; }
    inline std::size_t buffer_arena::capacity() const { return s_.cap; }
    inline std::size_t buffer_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void        buffer_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool        buffer_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void        buffer_arena::release() {
      helpers::release( s_ ); // reserved == 0: lets go of the buffer without freeing it
    }
    inline buffer_arena::operator arena_ref() { return arena_ref( s_ ); }

    // fixed_arena

    inline fixed_arena::fixed_arena( std::size_t bytes, memory_tracker *tracker )
    : s_( helpers::make_fixed( bytes, 1, "fixed_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline fixed_arena::~fixed_arena() { helpers::release( s_ ); }
    inline fixed_arena::fixed_arena( fixed_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline fixed_arena &fixed_arena::operator=( fixed_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *fixed_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "fixed_arena" );
    }
    inline void *fixed_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *fixed_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "fixed_arena" ), size );
    }
    inline void *fixed_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *fixed_arena::push() {
      return helpers::typed_push<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *fixed_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *fixed_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *fixed_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t  fixed_arena::pos() const { return s_.pos; }
    inline std::size_t  fixed_arena::capacity() const { return s_.cap; }
    inline std::size_t  fixed_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void         fixed_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool         fixed_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void         fixed_arena::release() { helpers::release( s_ ); }
    inline fixed_arena::operator arena_ref() { return arena_ref( s_ ); }

    // growing_arena

    inline growing_arena::growing_arena(
      std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker
    )
    : s_( helpers::make_growing( initial, step, cap, 1, "growing_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline growing_arena::~growing_arena() { helpers::release( s_ ); }
    inline growing_arena::growing_arena( growing_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline growing_arena &growing_arena::operator=( growing_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *growing_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "growing_arena" );
    }
    inline void *growing_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *growing_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "growing_arena" ), size );
    }
    inline void *growing_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *growing_arena::push() {
      return helpers::typed_push<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *growing_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *growing_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *growing_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t growing_arena::pos() const { return s_.pos; }
    inline std::size_t growing_arena::capacity() const { return s_.cap; }
    inline std::size_t growing_arena::committed() const { return s_.end; }
    inline std::size_t growing_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void        growing_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool        growing_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void        growing_arena::reset_and_decommit() { helpers::reset_and_decommit( s_ ); }
    inline void        growing_arena::release() { helpers::release( s_ ); }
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
        const std::size_t pos  = load_relaxed( s.pos );
        const std::size_t high = load_relaxed( s.high );
        const std::size_t end  = load_relaxed( s.end );
        const bool        os   = s.reserved != 0;
        return arena_stats{ pos, pos > high ? pos : high, os ? end : 0, s.reserved };
      }

      inline void raise( std::size_t &peak, std::size_t value ) {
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

#include <cstddef>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _BitScanForward64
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
    constexpr std::size_t equal_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr std::size_t equal_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 )
    constexpr std::size_t equal_max_width = 16;
#else
    constexpr std::size_t equal_max_width = 8;
#endif
    // From this many bytes equal loops with an early exit (equal_detail::long_n).
    constexpr std::size_t equal_long_min = 256;

    namespace equal_detail {
      // One register of W bytes: diff( a, b ) is zero where the bytes at a and b agree, either
      // ORs two, any tells whether one has a bit set.
      template <std::size_t W> struct lane;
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
      template <std::size_t V, std::size_t W>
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
      template <std::size_t V, std::size_t W>
      inline bool quad( const unsigned char *a, const unsigned char *b, std::size_t n ) {
        constexpr std::size_t w = V < W ? V : W;
        using L                 = lane<w>;
        std::size_t     m       = ( n & ( 2 * V ) ) / 2;
        std::size_t     last    = n - V;
        typename L::reg d       = L::either(
          L::either( block<V, w>( a, b ), block<V, w>( a + m, b + m ) ),
          L::either( block<V, w>( a + last - m, b + last - m ), block<V, w>( a + last, b + last ) )
        );
        return !L::any( d );
      }

      // n < 256 bytes: a branch per factor of 4 in n and none inside a class, as
      // copy_detail::short_n. Out of line, as memcmp is a call.
      template <std::size_t W>
      STYX_NOINLINE bool short_n( const unsigned char *a, const unsigned char *b, std::size_t n ) {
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
      template <std::size_t W>
      STYX_NOINLINE bool long_n( const unsigned char *a, const unsigned char *b, std::size_t n ) {
        using L = lane<W>;
        for( std::size_t i = 0; i + 4 * W <= n; i += 4 * W ) {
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

    template <std::size_t MaxWidth = equal_max_width>
    inline bool equal( const void *a, const void *b, std::size_t n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 4,
        "mem::equal: MaxWidth must be a power of two of at least 4"
      );
      constexpr std::size_t w  = MaxWidth < equal_max_width ? MaxWidth : equal_max_width;
      const unsigned char  *pa = static_cast<const unsigned char *>( a );
      const unsigned char  *pb = static_cast<const unsigned char *>( b );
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
    constexpr std::size_t compare_max_width = 64;
#elif defined( VECMATH_HAS_AVX2 )
    constexpr std::size_t compare_max_width = 32;
#elif defined( VECMATH_HAS_SSE2 )
    constexpr std::size_t compare_max_width = 16;
#else
    constexpr std::size_t compare_max_width = 8;
#endif
    // From this many bytes compare loops with an early exit (compare_detail::long_n).
    constexpr std::size_t compare_long_min = 256;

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
      // The index of the lowest set bit; x != 0.
      inline unsigned ctz64( u64 x ) {
#if defined( __clang__ ) || defined( __GNUC__ )
        return unsigned( __builtin_ctzll( x ) );
#elif defined( _MSC_VER )
        unsigned long i;
        _BitScanForward64( &i, x );
        return unsigned( i );
#else
#error "styx: mem::compare needs a bit scan for this compiler"
#endif
      }
      template <class T> inline int order( T x, T y ) { return ( x > y ) - ( x < y ); }

      // The order of a[i] and b[i], with no branch; i == n (no difference) reads byte 0, which
      // then agrees (n > 0).
      inline int order_at(
        const unsigned char *a, const unsigned char *b, std::size_t i, std::size_t n
      ) {
        std::size_t j = i == n ? 0 : i;
        return order( a[j], b[j] );
      }

      // Below 16 bytes, with no branch inside each class: the bytes as big-endian numbers.
      inline int short_order( const unsigned char *a, const unsigned char *b, std::size_t n ) {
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
      inline int words( const unsigned char *a, const unsigned char *b, std::size_t n ) {
        for( std::size_t i = 0; i + 8 < n; i += 8 ) {
          u64 x = load_be64( a + i ), y = load_be64( b + i );
          if( x != y ) {
            return order( x, y );
          }
        }
        return order( load_be64( a + n - 8 ), load_be64( b + n - 8 ) );
      }

      // The mask of the bytes that differ in the W bytes at a and b, bit i for byte i.
      template <std::size_t W> inline u64 neq( const unsigned char *a, const unsigned char *b );
#if defined( VECMATH_HAS_SSE2 )
      template <> inline u64 neq<16>( const unsigned char *a, const unsigned char *b ) {
        __m128i x = _mm_loadu_si128( reinterpret_cast<const __m128i *>( a ) );
        __m128i y = _mm_loadu_si128( reinterpret_cast<const __m128i *>( b ) );
        return u64( unsigned( _mm_movemask_epi8( _mm_cmpeq_epi8( x, y ) ) ) ^ 0xFFFFu );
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
      template <std::size_t V, std::size_t W>
      inline u64 block_neq( const unsigned char *a, const unsigned char *b ) {
        if constexpr( V == W ) {
          return neq<W>( a, b );
        } else {
          return block_neq<V / 2, W>( a, b ) |
                 ( block_neq<V / 2, W>( a + V / 2, b + V / 2 ) << ( V / 2 ) );
        }
      }

      // at plus the first differing byte of the V bytes there, or first when they agree: a
      // conditional move, not a branch (the top bit keeps the bit scan defined for no difference).
      template <std::size_t V, std::size_t W>
      inline std::size_t first_at(
        const unsigned char *a, const unsigned char *b, std::size_t at, std::size_t first
      ) {
        u64         d = block_neq<V, W>( a + at, b + at );
        std::size_t i = at + ctz64( d | ( u64( 1 ) << 63 ) );
        return d != 0 ? i : first;
      }

      // n from V to 4 V: four blocks of V at 0, q, q2 and n - V, with q = ( n - V ) / 3 rounded
      // up and q2 = 2 q no further than n - V, so they are in ascending order and no gap is wider
      // than V. The first block in that order with a difference holds the first differing byte
      // (every byte before it lies in an earlier block, or earlier in this one), so a chain from
      // the last block to the first finds it. Taking the least index over blocks in mem::equal's
      // layout instead, MSVC branched on which block differed, which mispredicts (7-13 against
      // 3.5 ns for differing bytes of 16 to 64).
      template <std::size_t V, std::size_t W>
      inline int quad( const unsigned char *a, const unsigned char *b, std::size_t n ) {
        constexpr std::size_t w     = V < W ? V : W;
        std::size_t           last  = n - V;
        std::size_t           q     = ( last + 2 ) / 3;
        std::size_t           q2    = 2 * q < last ? 2 * q : last;
        std::size_t           first = n;
        first                       = first_at<V, w>( a, b, last, first );
        first                       = first_at<V, w>( a, b, q2, first );
        first                       = first_at<V, w>( a, b, q, first );
        first                       = first_at<V, w>( a, b, 0, first );
        return order_at( a, b, first, n );
      }

      // n < 256 bytes: a branch per factor of 4 in n, as mem::equal. Out of line, as memcmp is.
      template <std::size_t W>
      STYX_NOINLINE int short_n( const unsigned char *a, const unsigned char *b, std::size_t n ) {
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
      template <std::size_t W>
      STYX_NOINLINE int long_n( const unsigned char *a, const unsigned char *b, std::size_t n ) {
        if constexpr( W == 8 ) {
          return words( a, b, n );
        } else {
          using L = equal_detail::lane<W>;
          for( std::size_t i = 0;; i += 4 * W ) {
            std::size_t at = i + 4 * W <= n ? i : n - 4 * W;
            if( !L::any( equal_detail::block<4 * W, W>( a + at, b + at ) ) ) {
              if( at + 4 * W >= n ) {
                return 0;
              }
              continue;
            }
            std::size_t first = n;
            first             = first_at<W, W>( a, b, at + 3 * W, first );
            first             = first_at<W, W>( a, b, at + 2 * W, first );
            first             = first_at<W, W>( a, b, at + W, first );
            first             = first_at<W, W>( a, b, at, first );
            return order_at( a, b, first, n );
          }
        }
      }
    } // namespace compare_detail

    static_assert(
      compare_long_min >= 4 * compare_max_width && compare_long_min <= 256,
      "mem::compare: the long path needs 4 registers, and short_n compares below 256 bytes"
    );

    template <std::size_t MaxWidth = compare_max_width>
    inline int compare( const void *a, const void *b, std::size_t n ) {
      static_assert(
        copy_detail::pow2( MaxWidth ) && MaxWidth >= 8,
        "mem::compare: MaxWidth must be a power of two of at least 8"
      );
      constexpr std::size_t w  = MaxWidth < compare_max_width ? MaxWidth : compare_max_width;
      const unsigned char  *pa = static_cast<const unsigned char *>( a );
      const unsigned char  *pb = static_cast<const unsigned char *>( b );
      if( n >= compare_long_min ) {
        return compare_detail::long_n<w>( pa, pb, n );
      }
      return compare_detail::short_n<w>( pa, pb, n );
    }
  } // namespace mem
} // namespace styx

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
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( *s_, n, "typed arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( *s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( *s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( *s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( *s_, values, n, "typed arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( *s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( *s_, "typed arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( *s_, n, "typed arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( *s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( *s_, n );
      }
      std::size_t count() const { return ( *s_ ).pos / sizeof( T ); }
      bool        pop( std::size_t n = 1 ) { return helpers::typed_pop( *s_, n, sizeof( T ) ); }
      T          *last() { return static_cast<T *>( helpers::typed_last( *s_, sizeof( T ) ) ); }
      const T    *last() const {
        return static_cast<const T *>( helpers::typed_last( *s_, sizeof( T ) ) );
      }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( *s_ ) / sizeof( T ); }
      std::size_t capacity() const { return ( *s_ ).cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( ( *s_ ).data ); }
      const T    *data() const { return reinterpret_cast<const T *>( ( *s_ ).data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( *s_, i, sizeof( T ), "typed arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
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

      typed_buffer_arena( T *memory, std::size_t count, memory_tracker *tracker = nullptr )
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
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_buffer_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_buffer_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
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

      explicit typed_fixed_arena( std::size_t count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_fixed(
            helpers::element_bytes( count, sizeof( T ), "typed_fixed_arena" ), alignof( T ),
            "typed_fixed_arena"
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
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_fixed_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_fixed_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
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

      typed_growing_arena(
        std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker = nullptr
      )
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
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_growing_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_growing_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      T          *begin() { return data(); }
      T          *end() { return data() + count(); }
      const T    *begin() const { return data(); }
      const T    *end() const { return data() + count(); }
      std::size_t committed() const { return s_.end / sizeof( T ); } // fit without a commit
      void        reset() { helpers::rewind_to( s_, 0 ); } // ends every element's lifetime; O(1)
      bool        pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T          *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T    *last() const {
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
//   (the dedicated array is mem::typed_growing_arena<T>, with view() for its slice)
//   hash_map<K, V>    a hash map with its entries in insertion order, erase by marking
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
      [[noreturn]] inline void array_full( std::size_t capacity ) {
        char msg[160];
        std::snprintf( msg, sizeof msg, "styx: fixed_array full: capacity %zu", capacity );
        mem::helpers::fail( msg );
      }

      // The largest power of two of elements of `size` bytes that fits in `block_bytes`, at
      // least 1.
      constexpr std::size_t elements_per_block( std::size_t size, std::size_t block_bytes ) {
        std::size_t n = 1;
        while( n * 2 * size <= block_bytes ) {
          n *= 2;
        }
        return n;
      }

      // log2 of a power of two.
      constexpr std::size_t log2( std::size_t power_of_two ) {
        std::size_t s = 0;
        while( ( std::size_t( 1 ) << s ) < power_of_two ) {
          ++s;
        }
        return s;
      }

      // A size given to a block array whose size is fixed at compile time, and not the same.
      [[noreturn]] inline void block_size_mismatch( std::size_t given, std::size_t fixed ) {
        char msg[160];
        std::snprintf(
          msg, sizeof msg, "styx: block_array: block size %zu given, fixed at %zu", given, fixed
        );
        mem::helpers::fail( msg );
      }

      // A block array's elements per block and its log2: constants when the block size is fixed
      // at compile time (BlockBytes > 0), so indexing shifts and masks by immediates; fields set
      // from the size given at run time when BlockBytes is 0.
      template <class T, std::size_t BlockBytes> struct block_geometry {
        static constexpr std::size_t per_block = elements_per_block( sizeof( T ), BlockBytes );
        static constexpr std::size_t shift     = log2( per_block );

        explicit block_geometry( std::size_t block_bytes ) {
          if( block_bytes != BlockBytes ) {
            block_size_mismatch( block_bytes, BlockBytes );
          }
        }
      };

      template <class T> struct block_geometry<T, 0> {
        std::size_t per_block; // elements per block, a power of two
        std::size_t shift;     // log2( per_block )

        explicit block_geometry( std::size_t block_bytes )
        : per_block( elements_per_block( sizeof( T ), block_bytes ) ), shift( log2( per_block ) ) {}
      };

      // A block array's directory of block pointers.
      struct directory {
        void      **blocks;
        std::size_t cap;
      };

      // Room for one more block pointer: the same directory, or a new one twice as large (4 to
      // start) with the `count` pointers copied over. The old one stays until the arena's reset.
      inline directory grow_directory(
        mem::arena_ref a, void **blocks, std::size_t count, std::size_t cap, const char *kind
      ) {
        if( count < cap ) {
          return directory{ blocks, cap };
        }
        const std::size_t new_cap = cap != 0 ? cap * 2 : 4;
        void            **d       = static_cast<void **>( a.push_bytes(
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
      inline void check_index( std::size_t i, std::size_t count, const char *kind ) {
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
        mem::arena_ref a, const void *data, std::size_t resets, const char *kind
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
      T          *data;
      std::size_t count;

      T &operator[]( std::size_t i ) const {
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
      std::size_t    count;
      std::size_t    cap;
      std::size_t    resets; // the arena's reset count when data was taken

      fixed_array( mem::arena_ref a, std::size_t capacity )
      : arena( a ),
        data(
          static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( capacity, sizeof( T ), "fixed_array" ), alignof( T )
          ) )
        ),
        count( 0 ), cap( capacity ), resets( a.reset_count() ) {}
      fixed_array( const fixed_array & )            = delete;
      fixed_array &operator=( const fixed_array & ) = delete;
      fixed_array( fixed_array &&other ) noexcept
      : arena( other.arena ), data( other.data ), count( other.count ), cap( other.cap ),
        resets( other.resets ) {
        other.empty();
      }
      // The old elements stay in their arena until its reset.
      fixed_array &operator=( fixed_array &&other ) noexcept {
        if( this != &other ) {
          arena  = other.arena;
          data   = other.data;
          count  = other.count;
          cap    = other.cap;
          resets = other.resets;
          other.empty();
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
      bool pop( std::size_t n = 1 ) {
        if( n > count ) {
          return false;
        }
        count -= n;
        return true;
      }
      // The last element, or nullptr when there is none: read it here before popping it.
      T *last() const { return count != 0 ? data + count - 1 : nullptr; }

      T &operator[]( std::size_t i ) const {
        helpers::check_resets( arena, data, resets, "fixed_array" );
        helpers::check_index( i, count, "fixed_array" );
        return data[i];
      }
      T *begin() const { return data; }
      T *end() const { return data + count; }

      private:
      void empty() {
        data  = nullptr;
        count = 0;
        cap   = 0;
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
    //   for( std::size_t k = 0; k < a.blocks; ++k ) {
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
    template <class T, std::size_t BlockBytes = 4096>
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
      std::size_t    blocks;  // blocks in use
      std::size_t    taken;   // blocks taken from the arena: in use, then kept by clear()
      std::size_t    dir_cap; // block pointers the directory has room for
      std::size_t    count;   // elements
      std::size_t    resets;  // the arena's reset count when the directory was first taken

      // block_bytes is needed only with BlockBytes 0; otherwise it must be BlockBytes, so that
      // code can pass the size to an array of either kind.
      explicit block_array(
        mem::arena_ref a, std::size_t block_bytes = BlockBytes != 0 ? BlockBytes : 4096
      )
      : geometry( block_bytes ), arena( a ), dir( nullptr ), blocks( 0 ), taken( 0 ), dir_cap( 0 ),
        count( 0 ), resets( a.reset_count() ) {}
      block_array( const block_array & )            = delete;
      block_array &operator=( const block_array & ) = delete;
      block_array( block_array &&other ) noexcept
      : geometry( other ), arena( other.arena ), dir( other.dir ), blocks( other.blocks ),
        taken( other.taken ), dir_cap( other.dir_cap ), count( other.count ),
        resets( other.resets ) {
        other.empty();
      }
      // The old elements stay in their arena until its reset.
      block_array &operator=( block_array &&other ) noexcept {
        if( this != &other ) {
          static_cast<geometry &>( *this ) = other;
          arena                            = other.arena;
          dir                              = other.dir;
          blocks                           = other.blocks;
          taken                            = other.taken;
          dir_cap                          = other.dir_cap;
          count                            = other.count;
          resets                           = other.resets;
          other.empty();
        }
        return *this;
      }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }

      // Ends the last n elements, keeping their blocks for the pushes that follow; false,
      // changing nothing, when fewer are there.
      bool pop( std::size_t n = 1 ) {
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

      T &operator[]( std::size_t i ) const {
        helpers::check_resets( arena, dir, resets, "block_array" );
        helpers::check_index( i, count, "block_array" );
        return static_cast<T *>( dir[i >> shift] )[i & ( per_block - 1 )];
      }

      // Block k's elements: per_block of them, fewer in the last block.
      slice<T> block( std::size_t k ) const {
        helpers::check_index( k, blocks, "block_array block" );
        return slice<T>{
          static_cast<T *>( dir[k] ), k + 1 < blocks ? per_block : count - ( k << shift )
        };
      }

      private:
      void empty() {
        dir     = nullptr;
        blocks  = 0;
        taken   = 0;
        dir_cap = 0;
        count   = 0;
      }
      T *slot() {
        helpers::check_resets( arena, dir, resets, "block_array" );
        const std::size_t in_block = count & ( per_block - 1 );
        if( in_block == 0 ) {
          if( blocks == taken ) {
            if( dir == nullptr ) {
              resets = arena.reset_count();
            }
            const helpers::directory d =
              helpers::grow_directory( arena, dir, taken, dir_cap, "block_array" );
            dir                     = d.blocks;
            dir_cap                 = d.cap;
            const std::size_t bytes = per_block * sizeof( T );
            const std::size_t line  = bytes >= 1024 && alignof( T ) < 64 ? 64 : alignof( T );
            dir[taken]              = arena.push_bytes( bytes, line );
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

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <cstddef>
#include <cstdint>
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h>
#endif

// The hash map's slot table, kept apart from the map's template so the growth strategy can be
// swapped without touching it. A slot is 64 bits: the entry's index in the high half, its hash
// tag in the low half. Tag 0 is an empty slot. A live tag has bit 0 set; erasing clears it, so
// an erased slot never matches a lookup's tag but still continues a probe. A tag's home slot
// comes from its own bits, so rebuilding the table needs no key and no hash.

namespace styx {
  namespace col {
    namespace helpers {
      struct slot_table {
        std::uint64_t *slots; // null before the first insert
        std::size_t    mask;  // slot count - 1; the slot count is a power of two
        std::size_t    used;  // slots not empty: live and erased
      };

      inline std::uint32_t live_tag( std::uint64_t hash ) {
        return std::uint32_t( hash >> 32 ) | 1u;
      }
      inline std::uint32_t erased_tag( std::uint32_t tag ) {
        const std::uint32_t t = tag & ~1u;
        return t != 0 ? t : 2u; // never 0, which would end probes early
      }
      inline std::size_t home_slot( std::uint32_t tag, std::size_t mask ) {
        return std::size_t( tag >> 1 ) & mask;
      }

      // Whether one more slot can be used without passing 3/4 full.
      inline bool slots_have_room( const slot_table &t ) {
        return t.slots != nullptr && ( t.used + 1 ) * 4 <= ( t.mask + 1 ) * 3;
      }

      // A table with room for `live` entries at most 3/8 full (so a full table doubles), at
      // least 16 slots; the old table's live slots are placed into it and the old one is left
      // in the arena. Adds the bytes taken to `bytes`.
      inline slot_table rebuild_slots(
        mem::arena_ref a, const slot_table &old, std::size_t live, std::size_t *bytes
      ) {
        std::size_t n = 16;
        while( live * 8 > n * 3 ) {
          n *= 2;
        }
        if( n > ( std::size_t( 1 ) << 32 ) ) {
          mem::helpers::fail( "styx: hash_map: more than 2^32 slots" );
        }
        const std::size_t size =
          mem::helpers::element_bytes( n, sizeof( std::uint64_t ), "hash_map" );
        slot_table t{ static_cast<std::uint64_t *>( a.push_bytes_zeroed( size, 64 ) ), n - 1, 0 };
        *bytes += size;
        if( old.slots != nullptr ) {
          for( std::size_t i = 0; i <= old.mask; ++i ) {
            const std::uint64_t s = old.slots[i];
            if( ( s & 1u ) != 0 ) {
              std::size_t j = home_slot( std::uint32_t( s ), t.mask );
              while( t.slots[j] != 0 ) {
                j = ( j + 1 ) & t.mask;
              }
              t.slots[j] = s;
              ++t.used;
            }
          }
        }
        return t;
      }

      // The index of the lowest set bit of w, which isn't 0.
      inline std::size_t lowest_bit( std::uint64_t w ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        unsigned long bit;
        _BitScanForward64( &bit, w );
        return std::size_t( bit );
#elif defined( __GNUC__ ) || defined( __clang__ )
        return std::size_t( __builtin_ctzll( w ) );
#else
#error "styx: lowest_bit needs a count of trailing zero bits for this compiler"
#endif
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
      std::size_t size;

      str_slice();                                   // empty
      str_slice( const char *z );                    // a zero-terminated string, such as a literal
      str_slice( const char *p, std::size_t n );     // n bytes at p
      explicit str_slice( slice<const char> bytes ); // bytes taken to be text

      char operator[]( std::size_t i ) const; // the index is checked under STYX_MEM_CHECK
    };

    // Finished text: a str_slice whose byte data[size] is zero, so data can go straight to
    // printf, fopen and the OS. Functions that need the zero take a str; cutting a str gives a
    // str_slice, since the piece may not end at the zero. A string_builder or copy() makes one
    // in an arena; a literal is one too. It is never changed.
    struct str : str_slice {
      str();                               // ""
      str( const char *z );                // a zero-terminated string, such as a literal
      str( const char *p, std::size_t n ); // p[n] must be 0 (checked under STYX_MEM_CHECK)
    };

    const char       *begin( str_slice s );
    const char       *end( str_slice s );
    slice<const char> bytes( str_slice s );

    // Pieces. Positions past the end are clamped, so these never fail: take( s, 100 ) of a
    // 5-byte s is s.
    str_slice take( str_slice s, std::size_t n );                     // the first n bytes
    str_slice drop( str_slice s, std::size_t n );                     // all but the first n bytes
    str_slice take_last( str_slice s, std::size_t n );                // the last n bytes
    str_slice drop_last( str_slice s, std::size_t n );                // all but the last n bytes
    str_slice sub( str_slice s, std::size_t start, std::size_t end ); // bytes [start, end)
    str_slice trim( str_slice s );       // without leading and trailing ASCII white space
    str_slice trim_start( str_slice s ); // without leading ASCII white space
    str_slice trim_end( str_slice s );   // without trailing ASCII white space

    // Searching: the index of the first (or last) match, or s.size when there is none, so
    // take( s, find( s, ',' ) ) is everything before the first comma, or all of s.
    std::size_t find( str_slice s, char c );
    std::size_t find( str_slice s, str_slice what ); // an empty `what` is found at 0
    std::size_t find_last( str_slice s, char c );
    bool        contains( str_slice s, str_slice what );
    bool        starts_with( str_slice s, str_slice prefix );
    bool        ends_with( str_slice s, str_slice suffix );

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
    struct parsed_int64 {
      int64     value;
      str_slice rest;
      bool      ok;
    };
    struct parsed_uint64 {
      uint64    value;
      str_slice rest;
      bool      ok;
    };
    struct parsed_fp64 {
      fp64      value;
      str_slice rest;
      bool      ok;
    };
    parsed_int64  parse_int64( str_slice s );
    parsed_uint64 parse_uint64( str_slice s );
    parsed_fp64   parse_fp64( str_slice s );

    // UTF-8. decode_utf8 reads the character starting at byte i (i < s.size): its code point and
    // its size in bytes. Bytes that aren't valid UTF-8 (a stray continuation byte, a cut-off or
    // overlong sequence, a surrogate, a value above U+10FFFF) decode one byte at a time as
    // U+FFFD with valid false, so a walk always moves on:
    //   for( std::size_t i = 0; i < s.size; i += decode_utf8( s, i ).size ) { ... }
    // encode_utf8 gives a code point's bytes (U+FFFD for one that isn't a valid character).
    struct code_point {
      char32_t    value;
      std::size_t size;
      bool        valid;
    };
    struct utf8_bytes {
      char        bytes[4];
      std::size_t size;
    };
    code_point  decode_utf8( str_slice s, std::size_t i );
    utf8_bytes  encode_utf8( char32_t c );
    bool        valid_utf8( str_slice s );
    std::size_t count_code_points( str_slice s ); // an invalid byte counts as one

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

      // a * b as 128 bits, folded to 64 by XOR of the halves: every input bit reaches many
      // output bits, unlike a plain 64-bit multiply, where the top bit only ever flips the top
      // bit (wyhash's and rapidhash's mixing step).
      template <class W> inline W load( const char *p ) {
        W w;
        mem::copy<sizeof( W )>( &w, p );
        return w;
      }

      // Whether the n <= 32 bytes at a and b are the same, with no loop (a loop here, clang
      // vectorises and sets up in front of the map's probe, costing every find): two or four
      // overlapping 8-byte words, two overlapping 4-byte words, or the bytes that also tell texts
      // below 4 bytes apart in hash().
      inline bool same_short( const char *a, const char *b, std::size_t n ) {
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

      // splitmix64's finalizer.
      inline uint64 mix( uint64 x ) {
        x ^= x >> 30;
        x *= 0xbf58476d1ce4e5b9ull;
        x ^= x >> 27;
        x *= 0x94d049bb133111ebull;
        x ^= x >> 31;
        return x;
      }

      // Two digits per entry: "00" "01" ... "99".
      constexpr char k_digit_pairs[] = "0001020304050607080910111213141516171819"
                                       "2021222324252627282930313233343536373839"
                                       "4041424344454647484950515253545556575859"
                                       "6061626364656667686970717273747576777879"
                                       "8081828384858687888990919293949596979899";

      // The number of decimal digits of v (1 to 20).
      inline std::size_t digit_count( uint64 v ) {
        std::size_t n = 1;
        uint64      p = 10;
        while( n < 20 && v >= p ) {
          ++n;
          p *= 10;
        }
        return n;
      }

      // Writes v's digits at p, two at a time from the end; returns how many (at most 20).
      inline std::size_t format_uint( char *p, uint64 v ) {
        const std::size_t n = digit_count( v );
        char             *e = p + n;
        while( v >= 100 ) {
          const std::size_t r = std::size_t( v % 100 );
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
      inline std::size_t format_int( char *p, int64 v ) {
        if( v < 0 ) {
          p[0] = '-';
          return 1 + format_uint( p + 1, 0 - uint64( v ) );
        }
        return format_uint( p, uint64( v ) );
      }

      // A string builder's buffer: its bytes and how many it can hold.
      struct text_block {
        char       *data;
        std::size_t cap;
      };

      // The smallest buffer a builder starts with.
      constexpr std::size_t k_min_text_block = 32;

      // A buffer of at least `need` bytes holding the `size` bytes of `data` (null when there is
      // none yet, cap 0): twice the capacity, or `need` if more. It grows in place when the
      // buffer is still the arena's last push, and otherwise is a new push with the bytes copied
      // over; the old buffer stays until the arena's reset.
      inline text_block grow_text(
        mem::arena_ref a, char *data, std::size_t size, std::size_t cap, std::size_t need
      ) {
        std::size_t new_cap = cap * 2;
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
    inline str_slice::str_slice( const char *p, std::size_t n ) : data( p ), size( n ) {}
    inline str_slice::str_slice( slice<const char> bytes )
    : data( bytes.count != 0 ? bytes.data : "" ), size( bytes.count ) {}
    inline char str_slice::operator[]( std::size_t i ) const {
      helpers::check_index( i, size, "str_slice" );
      return data[i];
    }

    inline str::str() : str_slice() {}
    inline str::str( const char *z ) : str_slice( z ) {}
    inline str::str( const char *p, std::size_t n ) : str_slice( p, n ) {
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

    inline str_slice take( str_slice s, std::size_t n ) {
      return str_slice( s.data, n < s.size ? n : s.size );
    }
    inline str_slice drop( str_slice s, std::size_t n ) {
      const std::size_t k = n < s.size ? n : s.size;
      return str_slice( s.data + k, s.size - k );
    }
    inline str_slice take_last( str_slice s, std::size_t n ) {
      return drop( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice drop_last( str_slice s, std::size_t n ) {
      return take( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice sub( str_slice s, std::size_t start, std::size_t end ) {
      const std::size_t e = end < s.size ? end : s.size;
      const std::size_t b = start < e ? start : e;
      return str_slice( s.data + b, e - b );
    }
    inline str_slice trim_start( str_slice s ) {
      std::size_t i = 0;
      while( i < s.size && helpers::is_space( s.data[i] ) ) {
        ++i;
      }
      return str_slice( s.data + i, s.size - i );
    }
    inline str_slice trim_end( str_slice s ) {
      std::size_t n = s.size;
      while( n > 0 && helpers::is_space( s.data[n - 1] ) ) {
        --n;
      }
      return str_slice( s.data, n );
    }
    inline str_slice trim( str_slice s ) { return trim_end( trim_start( s ) ); }

    // Searching

    inline std::size_t find( str_slice s, char c ) {
      if( s.size == 0 ) {
        return 0;
      }
      const void *p = std::memchr( s.data, c, s.size );
      return p != nullptr ? std::size_t( static_cast<const char *>( p ) - s.data ) : s.size;
    }
    inline std::size_t find( str_slice s, str_slice what ) {
      if( what.size == 0 ) {
        return 0;
      }
      if( what.size > s.size ) {
        return s.size;
      }
      const std::size_t last = s.size - what.size; // the last start that fits
      std::size_t       i    = 0;
      while( i <= last ) {
        const void *p = std::memchr( s.data + i, what.data[0], last - i + 1 );
        if( p == nullptr ) {
          return s.size;
        }
        i = std::size_t( static_cast<const char *>( p ) - s.data );
        if( mem::equal( s.data + i, what.data, what.size ) ) {
          return i;
        }
        ++i;
      }
      return s.size;
    }
    inline std::size_t find_last( str_slice s, char c ) {
      for( std::size_t i = s.size; i > 0; --i ) {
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
      const std::size_t i = find( s, sep );
      if( i == s.size ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + 1 ), true };
    }
    inline cut_res cut( str_slice s, str_slice sep ) {
      const std::size_t i = find( s, sep );
      if( i == s.size && sep.size != 0 ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + sep.size ), true };
    }

    // Comparing and hashing

    inline int compare( str_slice a, str_slice b ) {
      const std::size_t n = a.size < b.size ? a.size : b.size;
      const int         c = mem::compare( a.data, b.data, n );
      if( c != 0 ) {
        return c;
      }
      return a.size < b.size ? -1 : a.size > b.size ? 1 : 0;
    }
    // Texts up to 32 bytes, as map keys mostly are, are compared here a word at a time: a call to
    // memcmp cost the hash map about 3 ns per hit with clang and MSVC. Longer ones go to
    // mem::equal.
    STYX_FORCE_INLINE bool operator==( str_slice a, str_slice b ) {
      const std::size_t n = a.size;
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
      std::size_t  n  = s.size;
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
      return helpers::mix( helpers::mul_fold( w ^ k1, h ^ k2 ) );
    }

    // Numbers

    inline parsed_int64 parse_int64( str_slice s ) {
      int64                        v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_int64{ 0, s, false };
      }
      return parsed_int64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }
    inline parsed_uint64 parse_uint64( str_slice s ) {
      uint64                       v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_uint64{ 0, s, false };
      }
      return parsed_uint64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }
    inline parsed_fp64 parse_fp64( str_slice s ) {
      fp64                         v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_fp64{ 0, s, false };
      }
      return parsed_fp64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }

    // UTF-8

    inline code_point decode_utf8( str_slice s, std::size_t i ) {
      helpers::check_index( i, s.size, "decode_utf8" );
      const code_point     bad  = code_point{ 0xFFFD, 1, false };
      const unsigned char *p    = reinterpret_cast<const unsigned char *>( s.data ) + i;
      const std::size_t    left = s.size - i;
      const unsigned       c0   = p[0];
      if( c0 < 0x80 ) {
        return code_point{ char32_t( c0 ), 1, true };
      }
      std::size_t n;
      char32_t    cp;
      char32_t    min; // the smallest code point that needs n bytes: below it is overlong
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
      for( std::size_t k = 1; k < n; ++k ) {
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
      std::size_t i = 0;
      while( i < s.size ) {
        const code_point c = decode_utf8( s, i );
        if( !c.valid ) {
          return false;
        }
        i += c.size;
      }
      return true;
    }

    inline std::size_t count_code_points( str_slice s ) {
      std::size_t n = 0;
      for( std::size_t i = 0; i < s.size; i += decode_utf8( s, i ).size ) {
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
      static uint64 of( K k ) { return helpers::mix( uint64( k ) ); }
    };
    template <class K> struct key_hash<K, typename std::enable_if<std::is_enum<K>::value>::type> {
      static uint64 of( K k ) {
        return helpers::mix( uint64( static_cast<typename std::underlying_type<K>::type>( k ) ) );
      }
    };
    template <class K> struct key_hash<K *> {
      static uint64 of( const K *k ) { return helpers::mix( uint64( std::uintptr_t( k ) ) ); }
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
    template <class K, class V, std::size_t EntriesPerBlock = 256> class hash_map {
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
      std::size_t count    = 0; // live entries
      std::size_t appended = 0; // entries ever appended, erased ones included
      std::size_t bytes    = 0; // bytes taken from the arena, old slot tables included (not the
                                // padding the arena adds to align them)

      // `reserve` is a hint: that many inserts won't rebuild the slot table.
      explicit hash_map( mem::arena_ref a, std::size_t reserve = 0 );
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
      std::size_t slot_count() const { return table_.slots != nullptr ? table_.mask + 1 : 0; }
      std::size_t slots_used() const { return table_.used; }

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
        void enter( std::size_t k );
        void load_word();
        void advance();

        const hash_map      *m_      = nullptr;
        entry               *e_      = nullptr; // the block's entries; null at the end
        const std::uint64_t *erased_ = nullptr; // the block's erased words
        std::uint64_t        w_      = 0;       // live bits of word j_ not visited yet
        std::size_t          i_      = 0;       // the entry in the block
        std::size_t          j_      = 0;       // the erased word
        std::size_t          n_      = 0;       // entries in the block
        std::size_t          k_      = 0;       // the block
      };
      iterator begin() const;
      iterator end() const { return iterator(); }

      private:
      struct block {
        entry         e[EntriesPerBlock];
        std::uint64_t erased[( EntriesPerBlock + 63 ) / 64]; // a set bit per erased entry
      };
      struct probe {
        std::size_t slot;  // where the key is, or the empty slot that ends its probe
        std::size_t index; // the entry's index, when found
        bool        found;
      };

      entry &at( std::size_t i ) const {
        return static_cast<block *>( dir_[i / EntriesPerBlock] )->e[i % EntriesPerBlock];
      }
      void  check() const { helpers::check_resets( arena_, table_.slots, resets_, "hash_map" ); }
      probe find_slot( const K &k ) const;
      insert_res slot_for( const K &k );
      void       add_block();
      void       take( hash_map &o );

      mem::arena_ref      arena_;
      helpers::slot_table table_   = { nullptr, 0, 0 };
      void              **dir_     = nullptr; // the entry blocks
      std::size_t         dir_cap_ = 0;
      std::size_t         resets_  = 0;
    };

    // A new map on `a` holding `m`'s live entries in the same order, with no erased entries
    // and a slot table sized for them: the way to drop what erases and growth left behind.
    template <class K, class V, std::size_t E>
    hash_map<K, V, E> copy_live( mem::arena_ref a, const hash_map<K, V, E> &m );
  } // namespace col
} // namespace styx

#include <cstddef>
#include <cstdint>
#include <new>

namespace styx {
  namespace col {
    template <class K, class V, std::size_t E>
    hash_map<K, V, E>::hash_map( mem::arena_ref a, std::size_t reserve )
    : arena_( a ), resets_( a.reset_count() ) {
      if( reserve != 0 ) {
        // A table at most 3/8 full for half the reserve is at most 3/4 full for all of it.
        table_ = helpers::rebuild_slots( arena_, table_, ( reserve + 1 ) / 2, &bytes );
      }
    }

    template <class K, class V, std::size_t E>
    hash_map<K, V, E>::hash_map( hash_map &&other ) noexcept : arena_( other.arena_ ) {
      take( other );
    }

    template <class K, class V, std::size_t E>
    hash_map<K, V, E> &hash_map<K, V, E>::operator=( hash_map &&other ) noexcept {
      if( this != &other ) {
        take( other );
      }
      return *this;
    }

    template <class K, class V, std::size_t E> V *hash_map<K, V, E>::find( const K &k ) const {
      check();
      if( table_.slots == nullptr ) {
        return nullptr;
      }
      // The probe written out rather than through find_slot: MSVC keeps it tighter.
      const std::uint32_t tag = helpers::live_tag( key_hash<K>::of( k ) );
      std::size_t         i   = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const std::uint64_t s = table_.slots[i];
        if( std::uint32_t( s ) == tag ) {
          entry &e = at( std::size_t( s >> 32 ) );
          if( e.key == k ) {
            return &e.value;
          }
        } else if( s == 0 ) {
          return nullptr;
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    template <class K, class V, std::size_t E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::insert( const K &k, const V &value ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V( value );
      }
      return r;
    }

    template <class K, class V, std::size_t E> V &hash_map<K, V, E>::operator[]( const K &k ) {
      const insert_res r = slot_for( k );
      if( r.inserted ) {
        new( r.value ) V();
      }
      return *r.value;
    }

    template <class K, class V, std::size_t E> bool hash_map<K, V, E>::erase( const K &k ) {
      check();
      if( table_.slots == nullptr ) {
        return false;
      }
      const probe p = find_slot( k );
      if( !p.found ) {
        return false;
      }
      const std::uint64_t s = table_.slots[p.slot];
      table_.slots[p.slot] =
        ( s & ~std::uint64_t( 0xffffffffu ) ) | helpers::erased_tag( std::uint32_t( s ) );
      const std::size_t off = p.index % E;
      static_cast<block *>( dir_[p.index / E] )->erased[off / 64] |= std::uint64_t( 1 )
                                                                     << ( off % 64 );
      --count;
      return true;
    }

    template <class K, class V, std::size_t E>
    typename hash_map<K, V, E>::iterator hash_map<K, V, E>::begin() const {
      check();
      return iterator( this );
    }

    // --- iteration ----------------------------------------------------------------------------

    // The live entries of a block are the clear bits of its erased words. w_ holds the live bits
    // of word j_ not visited yet; each step takes its lowest bit, so a random pattern of erased
    // entries costs no mispredicted branch per entry.

    template <class K, class V, std::size_t E>
    hash_map<K, V, E>::iterator::iterator( const hash_map *m ) : m_( m ) {
      if( m->appended != 0 ) {
        enter( 0 );
        advance();
      }
    }

    template <class K, class V, std::size_t E>
    void hash_map<K, V, E>::iterator::enter( std::size_t k ) {
      block            *b    = static_cast<block *>( m_->dir_[k] );
      const std::size_t left = m_->appended - k * E;
      k_                     = k;
      e_                     = b->e;
      erased_                = b->erased;
      n_                     = left < E ? left : E;
      j_                     = 0;
      load_word();
    }

    template <class K, class V, std::size_t E> void hash_map<K, V, E>::iterator::load_word() {
      std::uint64_t     w    = ~erased_[j_];
      const std::size_t rest = n_ - j_ * 64;
      if( rest < 64 ) {
        w &= ( std::uint64_t( 1 ) << rest ) - 1;
      }
      w_ = w;
    }

    // On to the next live entry, or to the end (e_ null). Forced inline: MSVC otherwise calls it
    // per entry with the iterator in memory.
    template <class K, class V, std::size_t E>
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
      i_ = j_ * 64 + helpers::lowest_bit( w_ );
      w_ &= w_ - 1;
    }

    // --- private --------------------------------------------------------------------------------

    template <class K, class V, std::size_t E>
    typename hash_map<K, V, E>::probe hash_map<K, V, E>::find_slot( const K &k ) const {
      const std::uint32_t tag = helpers::live_tag( key_hash<K>::of( k ) );
      std::size_t         i   = helpers::home_slot( tag, table_.mask );
      for( ;; ) {
        const std::uint64_t s = table_.slots[i];
        if( s == 0 ) {
          return probe{ i, 0, false };
        }
        if( std::uint32_t( s ) == tag ) {
          const std::size_t index = std::size_t( s >> 32 );
          if( at( index ).key == k ) {
            return probe{ i, index, true };
          }
        }
        i = ( i + 1 ) & table_.mask;
      }
    }

    // The value slot of `k`: its own if it is there, else a new entry with the key set and the
    // value not yet constructed.
    template <class K, class V, std::size_t E>
    typename hash_map<K, V, E>::insert_res hash_map<K, V, E>::slot_for( const K &k ) {
      check();
      if( table_.slots == nullptr ) {
        resets_ = arena_.reset_count();
      }
      if( !helpers::slots_have_room( table_ ) ) {
        table_ = helpers::rebuild_slots( arena_, table_, count, &bytes );
      }
      const probe p = find_slot( k );
      if( p.found ) {
        return insert_res{ &at( p.index ).value, false };
      }
      const std::size_t index = appended;
      if( index % E == 0 ) {
        add_block();
      }
      entry &e = at( index );
      new( &e.key ) K( k );
      table_.slots[p.slot] =
        ( std::uint64_t( index ) << 32 ) | helpers::live_tag( key_hash<K>::of( k ) );
      ++table_.used;
      ++appended;
      ++count;
      return insert_res{ &e.value, true };
    }

    template <class K, class V, std::size_t E> void hash_map<K, V, E>::add_block() {
      if( appended >= 0xffffffffu ) {
        helpers::map_too_many_entries();
      }
      const std::size_t        n = appended / E;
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

    template <class K, class V, std::size_t E> void hash_map<K, V, E>::take( hash_map &o ) {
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

    template <class K, class V, std::size_t E>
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
      template <std::size_t N> void append( const char ( &z )[N] );
      void                          append( char c );
      void append_code_point( char32_t c ); // as UTF-8; U+FFFD for one that isn't a character
      void append_int( int64 v );
      void append_uint( uint64 v );
      void append_fp64( fp64 v ); // the shortest text that reads back as v (std::to_chars)
      void append_fixed( fp64 v, int decimals ); // as printf's "%.*f" (std::to_chars)

      std::size_t size() const;     // bytes appended so far
      str_slice   contents() const; // the text so far; valid until the next append
      str         finish();         // the finished text; the builder is then empty

      private:
      char *room( std::size_t n ); // where n more bytes go, with one more for the zero after
      void  grow( std::size_t n ); // room's growth

      mem::arena_ref arena_;
      char          *data_; // null until the first append after construction or finish()
      std::size_t    size_;
      std::size_t    cap_;
      std::size_t    resets_; // the arena's reset count when data_ was taken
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
    : arena_( other.arena_ ), data_( other.data_ ), size_( other.size_ ), cap_( other.cap_ ),
      resets_( other.resets_ ) {
      other.data_ = nullptr;
      other.size_ = 0;
      other.cap_  = 0;
    }
    inline string_builder &string_builder::operator=( string_builder &&other ) noexcept {
      if( this != &other ) {
        arena_      = other.arena_;
        data_       = other.data_;
        size_       = other.size_;
        cap_        = other.cap_;
        resets_     = other.resets_;
        other.data_ = nullptr;
        other.size_ = 0;
        other.cap_  = 0;
      }
      return *this;
    }

    // Forced inline: MSVC called room for every append, which made a join of names 1.4-1.6x as
    // slow as with an inline check and std::memcpy; now it is 0.9-1.0x. grow is left to the
    // compiler: forced out of line it cost clang 0.2-0.6 ns per name (explorations/arena_string).
    STYX_FORCE_INLINE char *string_builder::room( std::size_t n ) {
      helpers::check_resets( arena_, data_, resets_, "string_builder" );
      if( n >= cap_ - size_ ) {
        grow( n );
      }
      return data_ + size_;
    }
    inline void string_builder::grow( std::size_t n ) {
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
    template <std::size_t N> STYX_FORCE_INLINE void string_builder::append( const char ( &z )[N] ) {
      const std::size_t n = std::strlen( z );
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
      for( std::size_t i = 0; i < b.size; ++i ) {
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
      const std::size_t          n = 32; // the longest is 24: -1.7976931348623157e+308
      char                      *p = room( n );
      const std::to_chars_result r = std::to_chars( p, p + n, v );
      size_ += std::size_t( r.ptr - p );
    }
    inline void string_builder::append_fixed( fp64 v, int decimals ) {
      if( decimals < 0 ) {
        decimals = 0;
      }
      // Below 1e15 the integer part has at most 16 digits; a larger value can take 309.
      std::size_t n = 24 + std::size_t( decimals );
      for( int attempt = 0; attempt < 2; ++attempt ) {
        char                      *p = room( n );
        const std::to_chars_result r =
          std::to_chars( p, p + n, v, std::chars_format::fixed, decimals );
        if( r.ec == std::errc() ) {
          size_ += std::size_t( r.ptr - p );
          return;
        }
        n = 320 + std::size_t( decimals );
      }
    }

    inline std::size_t string_builder::size() const { return size_; }
    inline str_slice   string_builder::contents() const {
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

// No implicit fusion in the geometric code either, as in vecmath (see the pragma there): the
// collision algorithms branch on floating-point results, so a level must not change them by
// contracting a * b + c where the compiler chooses.
#if defined( __clang__ ) && defined( __FMA__ )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_GEOMETRIC_CONTRACT_OFF
#endif

namespace styx {
  namespace geometric {

    // The kinds of convex shape. Each is a core in its own local space, with its centre of mass
    // at the origin and its axis along y; a shape's radius rounds the core (the shape is the core
    // plus a sphere of that radius). The values are fixed, so a debugger's number maps to a name.
    // The names carry a shape_ prefix since a plain enum's names live in namespace geometric.
    enum shape_type : uint32 {
      shape_point     = 0, // a single point; with a radius, a sphere
      shape_segment   = 1, // a segment along y; with a radius, a capsule
      shape_rectangle = 2, // a rectangle in the xz-plane; with a radius, a lozenge
      shape_disc      = 3, // a disc in the xz-plane; with a radius, a wheel
      shape_ellipse   = 4, // an ellipse in the xz-plane
      shape_box       = 5, // a box; with a radius, a rounded box
      shape_ellipsoid = 6, // an ellipsoid
      shape_cylinder  = 7, // a cylinder along y
      shape_frustum   = 8, // a cone with its top cut off, along y; a cone when one radius is 0
      shape_hull      = 9, // the convex hull of a point set (hull_data); with a radius, rounded
    };

    // The convex hull of a point set, made by make_hull_data (hull.h) in an arena. A shape points
    // to it and never owns it, so many shapes can share one. The vertices are relative to the
    // hull's centre of mass (its volume centroid; the centroid of its area for a flat hull, the
    // middle for a segment): an input point p is at p - centroid.
    //
    // The vertices are kept as separate x, y and z arrays for the support function, padded to a
    // multiple of 4 with copies of vertex 0. Faces are convex polygons (coplanar triangles
    // merged), counter-clockwise seen from outside, each with its plane. A flat hull has two
    // faces, the polygon seen from each side; a segment or a point has none.
    struct hull_data {
      const fp64   *x;                 // padded_count each
      const fp64   *y;                 //
      const fp64   *z;                 //
      const vec3   *normals;           // face_count, outward, length 1
      const fp64   *offsets;           // face_count: dot( normal, p ) == offset on the face
      const uint32 *face_first;        // face_count + 1: face f's vertices are the entries
      const uint32 *face_vertices;     // face_first[f] up to face_first[f + 1] here
      const uint32 *vertex_first;      // vertex_count + 1: vertex v's neighbours along edges are
      const uint32 *vertex_neighbours; // the entries vertex_first[v] up to vertex_first[v + 1]
      uint32        vertex_count;
      uint32        padded_count; // vertex_count rounded up to a multiple of 4
      uint32        face_count;
      uint32        dimension; // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      fp64          volume;    // 0 unless dimension is 3
      vec3          centroid;  // the centre of mass, in the input's space
    };

    // The core's parameters, one member per shape_type. No member assumes where the origin is
    // relative to the geometry beyond what its comment says, so a generator can move the origin
    // (the frustum stores both cap heights).
    union shape_params {
      fp64 values[4]; // every parameter at once; shape_params p = {} zeroes them all
      struct {
        fp64 half_length; // the ends are at y = +-half_length
      } segment;
      struct {
        fp64 half_x, half_z;
      } rectangle;
      struct {
        fp64 radius;
      } disc;
      struct {
        fp64 radius_x, radius_z;
      } ellipse;
      struct {
        fp64 half_x, half_y, half_z;
      } box;
      struct {
        fp64 radius_x, radius_y, radius_z;
      } ellipsoid;
      struct {
        fp64 half_height, radius; // the caps are at y = +-half_height
      } cylinder;
      struct {
        // the caps' heights, bottom_y < top_y; make_frustum sets them from one height, so
        // that the origin is the centre of mass
        fp64 bottom_y, top_y;
        fp64 bottom_radius, top_radius; // either may be 0 (a cone)
      } frustum;
      struct {
        const hull_data *data; // borrowed: it must outlive the shape
      } hull;
    };

    // A shape in its own local space: what kind it is, its parameters (read the member type
    // names) and its rounding radius. Fill it through the generator functions below, so the type
    // and the parameters agree.
    struct shape_core {
      shape_type   type;
      fp64         radius;
      shape_params params;
    };

    // A shape placed in the world: its core turned by rotation and moved to position. position is
    // where the core's origin, its centre of mass, ends up. rotation must have length 1.
    struct shape {
      vec3       position;
      quat       rotation;
      shape_core core;
    };

    // Generator functions. They take the natural parameters, with position at the middle of the
    // shape's extent along its axis, and move the core onto its centre of mass themselves (only
    // the frustum moves; the other shapes are symmetric). Sizes must not be negative.
    shape make_point( const vec3 &position, fp64 radius = 0 );
    shape make_sphere( const vec3 &position, fp64 radius );
    shape make_segment(
      const vec3 &position, const quat &rotation, fp64 half_length, fp64 radius = 0
    );
    shape make_rectangle(
      const vec3 &position, const quat &rotation, fp64 half_x, fp64 half_z, fp64 radius = 0
    );
    shape make_disc(
      const vec3 &position, const quat &rotation, fp64 disc_radius, fp64 radius = 0
    );
    shape make_ellipse(
      const vec3 &position, const quat &rotation, fp64 radius_x, fp64 radius_z, fp64 radius = 0
    );
    shape make_box(
      const vec3 &position, const quat &rotation, const vec3 &half_extents, fp64 radius = 0
    );
    shape make_ellipsoid(
      const vec3 &position, const quat &rotation, const vec3 &radii, fp64 radius = 0
    );
    shape make_cylinder(
      const vec3 &position, const quat &rotation, fp64 half_height, fp64 cylinder_radius,
      fp64 radius = 0
    );
    // height must be above 0. position is the middle of the axis, half the height above the
    // bottom cap; the core moves so that the origin is the centre of mass, rounding included.
    shape make_frustum(
      const vec3 &position, const quat &rotation, fp64 height, fp64 bottom_radius, fp64 top_radius,
      fp64 radius = 0
    );

    // A shape of the hull made by make_hull_data, its centre of mass at position. With a radius
    // the centre of mass is still the core's (a rounded hull's true one is near it).
    shape make_hull(
      const vec3 &position, const quat &rotation, const hull_data *hull, fp64 radius = 0
    );

    // The point of the shape furthest in direction d (support mapping): a point p of the shape
    // with dot( p, d ) as large as possible. d need not have length 1; for d = 0 the result is
    // some point of the core. The core version works in the core's local space.
    vec3 support( const shape_core &core, const vec3 &d );
    vec3 support( const shape &s, const vec3 &d );

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    namespace helpers {

      // a scaled by 1 / |a| in the xz-plane (y dropped); 0 when a has no xz part.
      inline vec3 xz_unit( const vec3 &a ) {
        fp64 l = sqrt( a.x * a.x + a.z * a.z );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return vec3( a.x / l, 0, a.z / l );
      }

      // Support point of the ellipsoid with radii r in direction d: ( r^2 * d ) / |r * d|.
      inline vec3 ellipsoid_support( const vec3 &r, const vec3 &d ) {
        vec3 rd = r * d;
        fp64 l  = len( rd );
        if( l == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return ( r * rd ) / l;
      }

      // Volume and first moment along y of a frustum rounded by a sphere of radius r, both
      // without the factor pi: the integrals of R( y )^2 and y R( y )^2 over y, where R( y ) is the
      // radius of the solid's cross-section at height y. The frustum has its caps at y0 < y1 with
      // radii r0 and r1.
      //
      // The solid is the frustum's profile (a trapezoid in the half-plane of distance from the
      // axis and height) grown by r, turned about the axis. Its outer edge has three pieces: an
      // arc of radius r about the bottom rim, the slanted side moved out by r, and an arc about
      // the top rim. The side piece is a straight line, so its integrands are polynomials of
      // degree 3 at most and Simpson's rule with one interval is exact. The arcs use Simpson's
      // rule after a change of variable that removes the square root's infinite slope at the
      // arc's end (t = -r + u^2 below, t = r - u^2 above).
      struct frustum_moments {
        fp64 volume; // integral of R^2 dy
        fp64 moment; // integral of y R^2 dy
      };

      // One arc piece: R = rim_radius + sqrt( r^2 - t^2 ), y = rim_y + t, for t from -r to t_end
      // (lower arc) or from t_end to r (upper arc).
      inline frustum_moments frustum_arc_moments(
        fp64 rim_radius, fp64 rim_y, fp64 r, fp64 t_end, bool upper
      ) {
        const int       n    = 32; // Simpson intervals, even
        frustum_moments res  = { 0, 0 };
        fp64            span = upper ? r - t_end : t_end + r;
        if( r <= 0 || span <= 0 ) {
          return res;
        }
        fp64 u_end = sqrt( span );
        fp64 h     = u_end / n;
        for( int i = 0; i <= n; ++i ) {
          fp64 u      = h * i;
          fp64 t      = upper ? r - u * u : -r + u * u;
          fp64 s      = r * r - t * t;
          s           = s > 0 ? sqrt( s ) : 0;
          fp64 radius = rim_radius + s;
          fp64 w      = radius * radius * 2 * u; // R^2 dt / du
          fp64 c      = ( i == 0 || i == n ) ? 1 : ( i % 2 == 1 ? 4 : 2 );
          res.volume += c * w;
          res.moment += c * ( rim_y + t ) * w;
        }
        res.volume *= h / 3;
        res.moment *= h / 3;
        return res;
      }

      inline frustum_moments frustum_rounded_moments( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 r ) {
        // The side's outward normal in ( distance, height ): ( y1 - y0, -( r1 - r0 ) ) / length.
        fp64 dy = y1 - y0;
        fp64 dr = r1 - r0;
        fp64 l  = sqrt( dy * dy + dr * dr );
        fp64 nr = l > 0 ? dy / l : 1;
        fp64 ny = l > 0 ? -dr / l : 0;

        // The side moved out by r: from ( r0 + r nr, y0 + r ny ) to ( r1 + r nr, y1 + r ny ).
        fp64 a_r = r0 + r * nr, a_y = y0 + r * ny;
        fp64 b_r = r1 + r * nr, b_y = y1 + r * ny;

        frustum_moments res = { 0, 0 };
        if( b_y > a_y ) {
          fp64 m_r = ( a_r + b_r ) / 2, m_y = ( a_y + b_y ) / 2;
          fp64 c     = ( b_y - a_y ) / 6;
          res.volume = c * ( a_r * a_r + 4 * m_r * m_r + b_r * b_r );
          res.moment = c * ( a_y * a_r * a_r + 4 * m_y * m_r * m_r + b_y * b_r * b_r );
        }
        frustum_moments lower = frustum_arc_moments( r0, y0, r, r * ny, false );
        frustum_moments upper = frustum_arc_moments( r1, y1, r, r * ny, true );
        res.volume += lower.volume + upper.volume;
        res.moment += lower.moment + upper.moment;
        return res;
      }

      // Height of the centre of mass of the rounded frustum above its bottom cap, for a frustum of
      // the given height with caps of radius r0 (bottom) and r1 (top), rounded by r. Exact for
      // r = 0; with rounding, within about 1e-7 of the size (checked against a brute-force
      // integration).
      inline fp64 frustum_centroid_height( fp64 height, fp64 r0, fp64 r1, fp64 r ) {
        frustum_moments m = frustum_rounded_moments( 0, height, r0, r1, r );
        if( m.volume <= 0 ) {
          return height / 2;
        }
        return m.moment / m.volume;
      }

      // The hull's vertex furthest in direction d: the dot products 4 at a time, the largest
      // kept per lane, then the first vertex that reaches the largest (the lowest index on a tie,
      // at every CPU level). The padding repeats vertex 0, so it never wins over it.
      inline vec4 hull_dots(
        const hull_data &h, std::size_t i, const vec4 &dx, const vec4 &dy, const vec4 &dz
      ) {
        vec4 x( h.x[i], h.x[i + 1], h.x[i + 2], h.x[i + 3] );
        vec4 y( h.y[i], h.y[i + 1], h.y[i + 2], h.y[i + 3] );
        vec4 z( h.z[i], h.z[i + 1], h.z[i + 2], h.z[i + 3] );
        return x * dx + y * dy + z * dz;
      }

      inline vec3 hull_support( const hull_data &h, const vec3 &d ) {
        vec4        dx( d.x ), dy( d.y ), dz( d.z );
        std::size_t n    = h.padded_count;
        vec4        best = hull_dots( h, 0, dx, dy, dz );
        for( std::size_t i = 4; i < n; i += 4 ) {
          best = emax( best, hull_dots( h, i, dx, dy, dz ) );
        }
        fp64 m = best( 0 );
        for( uint32 k = 1; k < 4; ++k ) {
          m = best( k ) > m ? best( k ) : m;
        }
        for( std::size_t i = 0; i < n; i += 4 ) {
          vec4 v = hull_dots( h, i, dx, dy, dz );
          for( uint32 k = 0; k < 4; ++k ) {
            if( v( k ) == m ) {
              return vec3( h.x[i + k], h.y[i + k], h.z[i + k] );
            }
          }
        }
        return vec3( h.x[0], h.y[0], h.z[0] ); // only with NaN in d or the vertices
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    // generator functions

    inline shape make_point( const vec3 &position, fp64 radius ) {
      shape_params p = {};
      return shape{ position, quat::identity(), { shape_point, radius, p } };
    }

    inline shape make_sphere( const vec3 &position, fp64 radius ) {
      return make_point( position, radius );
    }

    inline shape make_segment(
      const vec3 &position, const quat &rotation, fp64 half_length, fp64 radius
    ) {
      shape_params p = {};
      p.segment      = { half_length };
      return shape{ position, rotation, { shape_segment, radius, p } };
    }

    inline shape make_rectangle(
      const vec3 &position, const quat &rotation, fp64 half_x, fp64 half_z, fp64 radius
    ) {
      shape_params p = {};
      p.rectangle    = { half_x, half_z };
      return shape{ position, rotation, { shape_rectangle, radius, p } };
    }

    inline shape make_disc(
      const vec3 &position, const quat &rotation, fp64 disc_radius, fp64 radius
    ) {
      shape_params p = {};
      p.disc         = { disc_radius };
      return shape{ position, rotation, { shape_disc, radius, p } };
    }

    inline shape make_ellipse(
      const vec3 &position, const quat &rotation, fp64 radius_x, fp64 radius_z, fp64 radius
    ) {
      shape_params p = {};
      p.ellipse      = { radius_x, radius_z };
      return shape{ position, rotation, { shape_ellipse, radius, p } };
    }

    inline shape make_box(
      const vec3 &position, const quat &rotation, const vec3 &half_extents, fp64 radius
    ) {
      shape_params p = {};
      p.box          = { half_extents.x, half_extents.y, half_extents.z };
      return shape{ position, rotation, { shape_box, radius, p } };
    }

    inline shape make_ellipsoid(
      const vec3 &position, const quat &rotation, const vec3 &radii, fp64 radius
    ) {
      shape_params p = {};
      p.ellipsoid    = { radii.x, radii.y, radii.z };
      return shape{ position, rotation, { shape_ellipsoid, radius, p } };
    }

    inline shape make_cylinder(
      const vec3 &position, const quat &rotation, fp64 half_height, fp64 cylinder_radius,
      fp64 radius
    ) {
      shape_params p = {};
      p.cylinder     = { half_height, cylinder_radius };
      return shape{ position, rotation, { shape_cylinder, radius, p } };
    }

    inline shape make_frustum(
      const vec3 &position, const quat &rotation, fp64 height, fp64 bottom_radius, fp64 top_radius,
      fp64 radius
    ) {
      // c: the centre of mass's height above the bottom cap. The core's origin goes there, and
      // the placed position moves by the same amount along the turned axis.
      fp64 c = helpers::frustum_centroid_height( height, bottom_radius, top_radius, radius );
      shape_params p = {};
      p.frustum      = { -c, height - c, bottom_radius, top_radius };
      vec3 offset    = rotate( vec3( 0, c - height / 2, 0 ), rotation );
      return shape{ position + offset, rotation, { shape_frustum, radius, p } };
    }

    // support mappings

    inline shape make_hull(
      const vec3 &position, const quat &rotation, const hull_data *hull, fp64 radius
    ) {
      shape_params p = {};
      p.hull         = { hull };
      return shape{ position, rotation, { shape_hull, radius, p } };
    }

    inline vec3 support( const shape_core &core, const vec3 &d ) {
      const shape_params &p = core.params;
      vec3                res( 0, 0, 0 );
      switch( core.type ) {
        case shape_point: {
        } break;
        case shape_segment: {
          res = vec3( 0, sgn( d.y ) * p.segment.half_length, 0 );
        } break;
        case shape_rectangle: {
          res = vec3( sgn( d.x ) * p.rectangle.half_x, 0, sgn( d.z ) * p.rectangle.half_z );
        } break;
        case shape_disc: {
          res = helpers::xz_unit( d ) * p.disc.radius;
        } break;
        case shape_ellipse: {
          vec3 r( p.ellipse.radius_x, 0, p.ellipse.radius_z );
          res = helpers::ellipsoid_support( r, d );
        } break;
        case shape_box: {
          res = sgn( d ) * vec3( p.box.half_x, p.box.half_y, p.box.half_z );
        } break;
        case shape_ellipsoid: {
          vec3 r( p.ellipsoid.radius_x, p.ellipsoid.radius_y, p.ellipsoid.radius_z );
          res = helpers::ellipsoid_support( r, d );
        } break;
        case shape_cylinder: {
          res   = helpers::xz_unit( d ) * p.cylinder.radius;
          res.y = sgn( d.y ) * p.cylinder.half_height;
        } break;
        case shape_frustum: {
          // The furthest point is on one of the two rims: compare them.
          vec3 u       = helpers::xz_unit( d );
          fp64 ud      = u.x * d.x + u.z * d.z; // |d| in the xz-plane
          fp64 bottom  = p.frustum.bottom_radius * ud + p.frustum.bottom_y * d.y;
          fp64 top     = p.frustum.top_radius * ud + p.frustum.top_y * d.y;
          bool use_top = top >= bottom;
          res          = u * ( use_top ? p.frustum.top_radius : p.frustum.bottom_radius );
          res.y        = use_top ? p.frustum.top_y : p.frustum.bottom_y;
        } break;
        case shape_hull: {
          res = helpers::hull_support( *p.hull.data, d );
        } break;
      }
      fp64 r = core.radius;
      if( r != 0 ) {
        fp64 l = len( d );
        if( l > 0 ) {
          res += d * ( r / l );
        }
      }
      return res;
    }

    inline vec3 support( const shape &s, const vec3 &d ) {
      vec3 local = rotate( d, conj( s.rotation ) );
      return s.position + rotate( support( s.core, local ), s.rotation );
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    // Distance and intersection of two convex shapes with GJK (Gilbert, Johnson and Keerthi),
    // using the signed-volume method of Montanari, Petrinic and Barbieri (2017) for the point of
    // the simplex closest to the origin. GJK runs on the cores; the radii are added afterwards,
    // which is exact (the shape is the core plus a sphere), so rounded shapes converge as fast as
    // their cores and an overlap within the radii is still measured.
    //
    // Every query works on the shapes' support functions alone, so every shape kind pairs with
    // every other. The results are bit-identical across the CPU levels of one FMA family.
    //
    // Accuracy: GJK stops when the distance is known within 1e-12 of itself. On curved shapes
    // (ellipsoids, cylinders, discs, frustums, rounding doesn't count) the last support points
    // cluster and rounding can end the progress before that; such a distance is still an upper
    // bound, and was within 1e-8 of itself in the tests (mostly 1e-10). Polyhedra and capsules
    // come out within a few ulps of the exact distance.

    // How a distance query ended.
    enum gjk_status : uint32 {
      gjk_separated = 0, // the shapes are apart: distance > 0
      gjk_shallow   = 1, // the cores are apart but the radii overlap: distance <= 0 is minus the
                         // depth, and the points and normal hold as when separated
      gjk_deep = 2,      // the cores touch or overlap: only the status is known (the depth needs
                         // EPA); distance is 0 and the points and normal are 0
    };

    // The result of distance(). point_a - point_b == normal * distance, up to rounding.
    struct distance_res {
      gjk_status status;
      bool       converged;  // false: stopped at the iteration limit; distance is an upper bound
      uint32     iterations; // support calls on each shape
      fp64       distance;   // between the shapes, radii included; minus the depth when shallow
      vec3       point_a;    // the closest point on A's surface (radius included), world space
      vec3       point_b;    // the closest point on B's surface
      vec3       normal;     // length 1, from B towards A: moving A by -distance * normal along
                             // it makes the shapes touch
    };

    // The distance between two shapes, their closest points and the normal. `direction` is a
    // guess of the normal (last frame's, for example); 0 starts from the shapes' positions.
    distance_res distance(
      const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 )
    );

    // Whether two shapes touch or overlap, radii included. Stops as soon as a separating
    // direction is found, so it is cheaper than distance() for shapes that are apart.
    bool gjk_intersect( const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 ) );
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    namespace helpers {
      // GJK stops when the distance's relative error is below this: |v|^2 - v.w <= it * |v|^2
      // bounds the gap between |v| (an upper bound) and v.w / |v| (a lower bound).
      constexpr fp64 gjk_relative_tolerance = 1e-12;
      // The cores count as touching when |v| is below this times the largest simplex vertex,
      // where rounding keeps |v| from reaching 0 (the square of 1e-12).
      constexpr fp64   gjk_touch_tolerance = 1e-24;
      constexpr uint32 gjk_max_iterations  = 128;

      // A shape prepared for a query: its core without the radius, and its rotation as a matrix,
      // made once (the support function turns the direction in and the point out).
      struct gjk_shape {
        mat3       rotation;
        vec3       position;
        shape_core core;
        fp64       _pad[6]; // unused: makes the padding to mat3's 64-byte alignment explicit
                            // (MSVC warns about implicit padding)
      };

      inline gjk_shape gjk_prepare( const shape &s ) {
        gjk_shape g;
        g.core        = s.core;
        g.core.radius = 0;
        g.rotation    = mat3( s.rotation );
        g.position    = s.position;
        return g;
      }

      // The core's furthest point in world direction d: d * rotation is the direction in the
      // core's local space (the transpose turns it back).
      inline vec3 gjk_support( const gjk_shape &s, const vec3 &d ) {
        return s.position + s.rotation * support( s.core, d * s.rotation );
      }

      // A simplex vertex: the point of the Minkowski difference A - B and the points of A and
      // B it came from, for the witness points.
      struct gjk_vertex {
        vec3 w, a, b;
      };

      // The signed-volume step's answer: which simplex vertices span the closest point and their
      // barycentric weights, in the order given.
      struct gjk_sub {
        uint32 count;
        uint32 index[4];
        fp64   weight[4];
      };

      inline bool gjk_same_sign( fp64 a, fp64 b ) {
        return ( a > 0 && b > 0 ) || ( a < 0 && b < 0 );
      }

      inline gjk_sub gjk_one( uint32 i ) {
        gjk_sub r;
        r.count     = 1;
        r.index[0]  = i;
        r.weight[0] = 1;
        return r;
      }

      inline vec3 gjk_point( const gjk_vertex *s, const gjk_sub &r ) {
        vec3 v = s[r.index[0]].w * r.weight[0];
        for( uint32 k = 1; k < r.count; ++k ) {
          v += s[r.index[k]].w * r.weight[k];
        }
        return v;
      }

      // The axis along which |a| is largest (the first, on a tie).
      inline uint32 gjk_largest_axis( const vec3 &a ) {
        const fp64 x = a.x < 0 ? -a.x : a.x;
        const fp64 y = a.y < 0 ? -a.y : a.y;
        const fp64 z = a.z < 0 ? -a.z : a.z;
        if( x >= y && x >= z ) {
          return 0;
        }
        return y >= z ? 1 : 2;
      }

      // The closest point to the origin on segment i, j. The origin is projected onto the
      // line, and the weights come from the coordinate along which the segment is longest,
      // which keeps them accurate (Montanari et al.'s S1D).
      inline gjk_sub gjk_segment( const gjk_vertex *s, uint32 i, uint32 j ) {
        const vec3 a  = s[i].w;
        const vec3 b  = s[j].w;
        const vec3 t  = b - a;
        const fp64 tt = dot( t, t );
        if( tt == 0 ) {
          return gjk_one( i );
        }
        const vec3   p  = a - t * ( dot( a, t ) / tt );
        const uint32 k  = gjk_largest_axis( t );
        const fp64   mu = a( k ) - b( k );
        const fp64   ca = p( k ) - b( k ); // a's weight times mu
        const fp64   cb = a( k ) - p( k ); // b's weight times mu
        if( gjk_same_sign( mu, ca ) && gjk_same_sign( mu, cb ) ) {
          gjk_sub r;
          r.count     = 2;
          r.index[0]  = i;
          r.index[1]  = j;
          r.weight[0] = ca / mu;
          r.weight[1] = cb / mu;
          return r;
        }
        return gjk_one( gjk_same_sign( mu, ca ) ? i : j );
      }

      // Twice the signed area of p, q, r projected onto the plane of axes k and l.
      inline fp64 gjk_area( const vec3 &p, const vec3 &q, const vec3 &r, uint32 k, uint32 l ) {
        return ( q( k ) - p( k ) ) * ( r( l ) - p( l ) ) -
               ( q( l ) - p( l ) ) * ( r( k ) - p( k ) );
      }

      // The best of the candidates so far: the one closest to the origin, the first on a tie.
      struct gjk_best {
        gjk_sub sub; // count 0 until a candidate came
        fp64    dd;  // its squared distance
      };

      inline gjk_best gjk_none() {
        gjk_best b;
        b.sub.count = 0;
        b.dd        = 0;
        return b;
      }

      inline gjk_best gjk_closer( const gjk_vertex *s, const gjk_best &best, const gjk_sub &r ) {
        const vec3 v = gjk_point( s, r );
        const fp64 d = dot( v, v );
        if( best.sub.count == 0 || d < best.dd ) {
          gjk_best b;
          b.sub = r;
          b.dd  = d;
          return b;
        }
        return best;
      }

      // The closest point to the origin on triangle i, j, k. The origin is projected onto the
      // plane, and its weights come from signed areas in the coordinate plane where the
      // triangle's projection is largest (S2D). When a weight isn't positive, the origin lies
      // beyond the opposite edge, and the answer is on one of those edges.
      inline gjk_sub gjk_triangle( const gjk_vertex *s, uint32 i, uint32 j, uint32 k ) {
        const vec3 a  = s[i].w;
        const vec3 b  = s[j].w;
        const vec3 c  = s[k].w;
        const vec3 n  = cross( b - a, c - a );
        const fp64 nn = dot( n, n );
        fp64       ca = 0, cb = 0, cc = 0, mu = 0;
        if( nn > 0 ) {
          const vec3   p = n * ( dot( a, n ) / nn );
          const uint32 x = gjk_largest_axis( n );
          const uint32 u = x == 2 ? 0 : x + 1;
          const uint32 w = u == 2 ? 0 : u + 1;
          mu             = gjk_area( a, b, c, u, w );
          ca             = gjk_area( p, b, c, u, w );
          cb             = gjk_area( a, p, c, u, w );
          cc             = gjk_area( a, b, p, u, w );
          if( gjk_same_sign( mu, ca ) && gjk_same_sign( mu, cb ) && gjk_same_sign( mu, cc ) ) {
            gjk_sub r;
            r.count     = 3;
            r.index[0]  = i;
            r.index[1]  = j;
            r.index[2]  = k;
            r.weight[0] = ca / mu;
            r.weight[1] = cb / mu;
            r.weight[2] = cc / mu;
            return r;
          }
        }
        gjk_best best = gjk_none();
        if( !gjk_same_sign( mu, ca ) ) {
          best = gjk_closer( s, best, gjk_segment( s, j, k ) );
        }
        if( !gjk_same_sign( mu, cb ) ) {
          best = gjk_closer( s, best, gjk_segment( s, i, k ) );
        }
        if( !gjk_same_sign( mu, cc ) ) {
          best = gjk_closer( s, best, gjk_segment( s, i, j ) );
        }
        return best.sub;
      }

      // The closest point to the origin in tetrahedron 0..3. The weights are the cofactors of
      // the 4x4 system [w0 w1 w2 w3; 1 1 1 1] * weights = [0 0 0 1] (Cramer's rule, S3D). All of
      // the determinant's sign: the origin is inside. Otherwise the faces whose opposite vertex
      // has a weight of the other sign face the origin, and the answer is on one of them.
      inline gjk_sub gjk_tetrahedron( const gjk_vertex *s ) {
        const vec3 w0 = s[0].w, w1 = s[1].w, w2 = s[2].w, w3 = s[3].w;
        const fp64 c0 = -dot( w1, cross( w2, w3 ) );
        const fp64 c1 = dot( w0, cross( w2, w3 ) );
        const fp64 c2 = -dot( w0, cross( w1, w3 ) );
        const fp64 c3 = dot( w0, cross( w1, w2 ) );
        const fp64 m  = c0 + c1 + c2 + c3;
        if(
          gjk_same_sign( m, c0 ) && gjk_same_sign( m, c1 ) && gjk_same_sign( m, c2 ) &&
          gjk_same_sign( m, c3 )
        ) {
          gjk_sub r;
          r.count = 4;
          for( uint32 k = 0; k < 4; ++k ) {
            r.index[k] = k;
          }
          r.weight[0] = c0 / m;
          r.weight[1] = c1 / m;
          r.weight[2] = c2 / m;
          r.weight[3] = c3 / m;
          return r;
        }
        gjk_best best = gjk_none();
        if( !gjk_same_sign( m, c0 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 1, 2, 3 ) );
        }
        if( !gjk_same_sign( m, c1 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 2, 3 ) );
        }
        if( !gjk_same_sign( m, c2 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 1, 3 ) );
        }
        if( !gjk_same_sign( m, c3 ) ) {
          best = gjk_closer( s, best, gjk_triangle( s, 0, 1, 2 ) );
        }
        return best.sub;
      }

      inline gjk_sub gjk_closest( const gjk_vertex *s, uint32 count ) {
        switch( count ) {
          case 1: {
            return gjk_one( 0 );
          } break;
          case 2: {
            return gjk_segment( s, 0, 1 );
          } break;
          case 3: {
            return gjk_triangle( s, 0, 1, 2 );
          } break;
        }
        return gjk_tetrahedron( s );
      }

      // What a GJK run found. v is the point of A - B closest to the origin (A's core point
      // minus B's), point_a and point_b the cores' closest points.
      struct gjk_run {
        bool       deep;      // the cores touch or overlap
        bool       intersect; // intersect mode: the shapes, radii included, touch or overlap
        bool       converged;
        uint32     iterations;
        vec3       v;
        vec3       point_a;
        vec3       point_b;
        gjk_vertex simplex[4]; // the final simplex, for EPA to start from
        uint32     count;
      };

      // GJK on two prepared cores from a starting simplex of 1 to 4 support points of A - B
      // (each with the points of A and B it came from), such as the points another algorithm
      // found on the way. radius < 0 runs to convergence for the distance; radius >= 0 (the sum
      // of the shapes' radii) answers only whether the shapes intersect and stops as soon as
      // that is known. iterations is the count to start from (gjk() counts its first support).
      inline gjk_run gjk_seeded(
        const gjk_shape &a, const gjk_shape &b, const gjk_vertex *seed, uint32 seeds, fp64 radius,
        uint32 iterations
      ) {
        gjk_run run;
        run.deep       = false;
        run.intersect  = false;
        run.converged  = true;
        run.iterations = iterations;

        gjk_vertex s[4];
        uint32     count      = 1;
        gjk_sub    sub        = gjk_one( 0 );
        vec3       v          = seed[0].w;
        bool       deep_start = false; // the seed already holds the origin
        s[0]                  = seed[0];
        // The seeds without repeats: a point given twice (MPR's last support point is often a
        // corner of its portal) would make a flat tetrahedron, whose signs can pass as holding
        // the origin.
        gjk_vertex u[4];
        uint32     unique = 0;
        for( uint32 k = 0; k < seeds; ++k ) {
          bool known = false;
          for( uint32 j = 0; j < unique; ++j ) {
            known = known || u[j].w == seed[k].w;
          }
          if( !known ) {
            u[unique++] = seed[k];
          }
        }
        if( unique > 1 ) {
          const gjk_sub start = gjk_closest( u, unique );
          v                   = gjk_point( u, start );
          count               = start.count;
          sub                 = start;
          for( uint32 k = 0; k < count; ++k ) {
            s[k]         = u[start.index[k]];
            sub.index[k] = k;
          }
          deep_start = count == 4;
        }
        fp64 vv      = dot( v, v );
        fp64 largest = 0; // the largest |w|^2 in the simplex
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 ww = dot( s[k].w, s[k].w );
          largest       = ww > largest ? ww : largest;
        }
        if( deep_start ) {
          run.deep      = true;
          run.intersect = true;
        }

        const fp64 rr = radius >= 0 ? radius * radius : 0;
        while( !deep_start ) {
          if( vv <= gjk_touch_tolerance * largest ) {
            run.deep      = true;
            run.intersect = true;
            break;
          }
          if( radius >= 0 && vv <= rr ) {
            run.intersect = true; // within the radii already
            break;
          }
          if( run.iterations == gjk_max_iterations ) {
            run.converged = false;
            run.intersect = vv <= rr;
            break;
          }
          gjk_vertex n;
          n.a = gjk_support( a, -v );
          n.b = gjk_support( b, v );
          n.w = n.a - n.b;
          ++run.iterations;
          const fp64 vw = dot( v, n.w );
          if( radius >= 0 && vw > 0 && vw * vw > rr * vv ) {
            break; // v separates the cores by more than the radii
          }
          if( vv - vw <= gjk_relative_tolerance * vv ) {
            run.intersect = vv <= rr;
            break; // converged
          }
          bool known = false;
          for( uint32 k = 0; k < count; ++k ) {
            known = known || ( s[k].w == n.w );
          }
          if( known ) {
            run.intersect = vv <= rr;
            break; // no progress: v is as close as rounding allows
          }

          // The new simplex: the vertices the closest point needs, with the new one.
          gjk_vertex t[4];
          for( uint32 k = 0; k < count; ++k ) {
            t[k] = s[k];
          }
          t[count]           = n;
          const gjk_sub next = gjk_closest( t, count + 1 );
          const vec3    nv   = gjk_point( t, next );
          const fp64    nvv  = dot( nv, nv );
          if( next.count == 4 ) {
            for( uint32 k = 0; k < 4; ++k ) {
              s[k] = t[k];
            }
            count         = 4;
            sub           = next;
            run.deep      = true;
            run.intersect = true;
            break;
          }
          if( nvv >= vv ) {
            run.intersect = vv <= rr;
            break; // rounding stopped the progress: keep the last simplex
          }
          for( uint32 k = 0; k < next.count; ++k ) {
            s[k] = t[next.index[k]];
          }
          count   = next.count;
          sub     = next;
          v       = nv;
          vv      = nvv;
          largest = 0;
          for( uint32 k = 0; k < count; ++k ) {
            const fp64 ww = dot( s[k].w, s[k].w );
            largest       = ww > largest ? ww : largest;
          }
          for( uint32 k = 0; k < count; ++k ) {
            sub.index[k] = k;
          }
        }

        run.v     = v;
        run.count = count;
        for( uint32 k = 0; k < count; ++k ) {
          run.simplex[k] = s[k];
        }
        run.point_a = s[0].a * sub.weight[0];
        run.point_b = s[0].b * sub.weight[0];
        for( uint32 k = 1; k < count; ++k ) {
          run.point_a += s[k].a * sub.weight[k];
          run.point_b += s[k].b * sub.weight[k];
        }
        return run;
      }

      // GJK from the support point in -direction (the shapes' offset when direction is 0).
      inline gjk_run gjk(
        const gjk_shape &a, const gjk_shape &b, const vec3 &direction, fp64 radius
      ) {
        vec3 d = direction;
        if( d.x == 0 && d.y == 0 && d.z == 0 ) {
          d = a.position - b.position;
          if( d.x == 0 && d.y == 0 && d.z == 0 ) {
            d = vec3( 1, 0, 0 );
          }
        }
        gjk_vertex first;
        first.a = gjk_support( a, -d );
        first.b = gjk_support( b, d );
        first.w = first.a - first.b;
        return gjk_seeded( a, b, &first, 1, radius, 1 );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline distance_res distance( const shape &a, const shape &b, const vec3 &direction ) {
      const helpers::gjk_shape sa  = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb  = helpers::gjk_prepare( b );
      const helpers::gjk_run   run = helpers::gjk( sa, sb, direction, -1.0 );

      distance_res res;
      res.converged  = run.converged;
      res.iterations = run.iterations;
      res.distance   = 0;
      res.point_a    = vec3( 0, 0, 0 );
      res.point_b    = vec3( 0, 0, 0 );
      res.normal     = vec3( 0, 0, 0 );
      if( run.deep ) {
        res.status = gjk_deep;
        return res;
      }
      const fp64 d = len( run.v );
      res.normal   = run.v / d;
      res.point_a  = run.point_a - res.normal * a.core.radius;
      res.point_b  = run.point_b + res.normal * b.core.radius;
      res.distance = d - ( a.core.radius + b.core.radius );
      res.status   = res.distance > 0 ? gjk_separated : gjk_shallow;
      return res;
    }

    inline bool gjk_intersect( const shape &a, const shape &b, const vec3 &direction ) {
      const helpers::gjk_shape sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb = helpers::gjk_prepare( b );
      const fp64               r  = a.core.radius + b.core.radius;
      return helpers::gjk( sa, sb, direction, r ).intersect;
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    // The contact between two shapes: whether they overlap, how deep, the normal and the points.
    // Two queries give it. contact() is the default: MPR on the cores first, which ends the query
    // for shapes that are apart, then GJK or EPA only when the answer needs them, started from
    // what MPR found. gjk_epa_contact() runs GJK for the distance between the cores, then EPA
    // when the cores overlap; it is the one to use when the distance of separated shapes is
    // needed. Both add the radii exactly, so an overlap within the radii (shallow) needs no EPA.
    // EPA (the expanding polytope algorithm) builds its polytope in the scratch arena and gives
    // it back before returning.
    //
    // The margin keeps most contacts out of EPA: a box, cylinder or frustum whose radius is below
    // it is treated as its core moved in by the difference plus that much radius, so the query
    // sees the shape with its edges and corners rounded by the margin, and the cores only overlap
    // once the shapes are more than the margin deep. The stored shapes don't change. Shapes
    // without volume can't move in, and ellipsoids and hulls are used as they are. 0 turns it
    // off, and then the results are those of the exact shapes.

    enum contact_status : uint32 {
      contact_separated = 0, // the shapes are apart: distance > 0
      contact_shallow   = 1, // they overlap, the cores don't: distance <= 0 is minus the depth
      contact_deep      = 2, // the cores overlap too; EPA found the depth
    };

    // point_a - point_b == normal * distance, up to rounding, when the shapes overlap, and from
    // gjk_epa_contact() also when they are apart; contact() gives no distance for separated
    // shapes, and then distance, points and normal are 0.
    struct contact_res {
      contact_status status;
      bool           converged;     // false: GJK or EPA stopped before its tolerance
      bool           chosen_normal; // deep with cores that have no volume between them (two
                                    // segments crossing, discs in one plane, spheres with one
                                    // centre): the normal is the one along which the cores
                                    // need no move, picked with the direction given
      uint32 mpr_iterations;        // contact() only
      uint32 gjk_iterations;
      uint32 epa_iterations;
      fp64   distance; // radii and margin included; minus the depth when they overlap
      vec3   point_a;  // A's surface point: the closest, or the deepest inside B
      vec3   point_b;  // B's surface point
      vec3   normal;   // length 1, from B towards A: moving A by -distance * normal
                       // makes the shapes touch
    };

    // `direction` is a guess of the normal (last frame's, for example); 0 starts from the shapes'
    // positions. Memory: only a deep contact uses `scratch`, as measured 20 to 32 KB and at
    // most about 60 KB (at EPA's 128-iteration limit), all given back before returning.
    //
    // Accuracy: on boxes and hulls EPA ends on a face of A - B and the depth is exact to rounding;
    // on curved cores it converges slowly and stops within 1e-9 of the depth, relative, or at 128
    // iterations with converged false (about 1 in 400 deep pairs of curved shapes in the tests).
    contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 )
    );

    // The default contact query: the same result as gjk_epa_contact() for shapes that overlap,
    // and status separated with nothing else for shapes that are apart. MPR runs on the cores;
    // a support point more than the radii below the origin's side proves the shapes apart and
    // ends the query. When MPR finds the origin inside the cores, its tetrahedron starts EPA;
    // when the cores are apart but maybe within the radii, GJK started from MPR's support points
    // decides, and gives the shallow depth. As measured on the thesis's shapes: about 50 against
    // 900 ns for pairs that are apart, 25% faster for resting shallow contacts, within 2% of
    // gjk_epa_contact() for deep ones. Memory and accuracy as gjk_epa_contact().
    contact_res contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 )
    );
  } // namespace geometric
} // namespace styx

#include <cfloat>

namespace styx {
  namespace geometric {

    // The convex hull of `count` points, written to `out` (the work memory goes to `scratch`,
    // which may be the same arena). Quickhull, with a tolerance that scales with the points'
    // coordinates: points within it of the hull are left out, and neighbouring triangles in one
    // plane are merged into one polygon face, so a box's corners give six square faces.
    //
    // Points that span no volume give a flat hull (a convex polygon), a segment or a point, as
    // hull_data::dimension says. nullptr when count is 0. The vertices are moved onto the
    // hull's centre of mass, hull_data::centroid in the input's space; place a shape of it with
    // make_hull at that point to cover the input points.
    //
    // Memory, for n points: `out` gets at most 164 * n + 256 bytes, reached when every point
    // ends up on the hull (fewer hull vertices, less). `scratch` has no bound as tight: it grows
    // with the faces Quickhull keeps alive on the way, which depends on the points. As measured:
    // about 25 KB at least (its lists grow in 1 and 4 KB blocks), then about 490 bytes per point
    // when every point ends up on the hull, 430 for points on two rings and 50 when most points lie
    // inside. A growing arena, or a fixed one with room to spare, is the safe choice; a fixed
    // arena that runs out stops through STYX_MEM_FAIL.
    const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch
    );

  } // namespace geometric
} // namespace styx

#include <cfloat>
#include <utility>

namespace styx {
  namespace geometric {
    namespace helpers {

      // No face, vertex or point: the end of a list, nothing found.
      constexpr uint32 qh_none = 0xFFFFFFFFu;

      // ---- The face mesh, shared by Quickhull and (later) EPA ----------------------------------

      // A triangle of the mesh: its corners counter-clockwise seen from outside, the face across
      // each edge (edge e runs from v[e] to v[( e + 1 ) % 3]), its plane, and the head of its
      // list of points that lie above it.
      struct fm_face {
        vec3   normal; // outward, length 1 (0 for a degenerate triangle)
        fp64   offset; // dot( normal, p ) == offset on the plane
        uint32 v[3];
        uint32 n[3];
        uint32 conflict; // first point above the face (Quickhull), qh_none if none
        uint32 mark;     // the search that last visited the face
        uint32 born;     // the face's creation number: its slot is reused once it dies
        bool   alive;
      };

      // A face slot and the creation number its face had: still that face while the numbers
      // match.
      struct fm_born {
        uint32 face;
        uint32 born;
      };

      // A horizon edge as add_cone needs it: its corners, the face beyond it and that face's edge.
      struct fm_rim {
        uint32 a;
        uint32 b;
        uint32 g;
        uint32 ge;
      };

      // An edge of the horizon: edge e of a face that the eye sees, whose neighbour it doesn't.
      struct fm_edge {
        uint32 face;
        uint32 e;
      };

      // A frame of the horizon search: a visible face and which of its edges are left.
      struct fm_frame {
        uint32 face;
        uint32 first; // the first edge to look across
        uint32 done;  // edges looked across so far
        uint32 count; // edges to look across: 3 for the first face, 2 after (not the way in)
      };

      // The mesh's lists grow in 4 KB blocks: EPA's polytope is a few dozen faces, and a larger
      // block would be mostly empty. Dead faces' slots are reused, so the faces take room for
      // the most alive at once (2n - 4 for a hull of n points, and the cone being added), not
      // for every face ever made. The search's lists and the free slots hold a few dozen entries
      // at a time, in 1 KB blocks.
      //
      // The sizes are template arguments, so that indexing shifts by constants;
      // explorations/hull_memory builds with others to see what the blocks cost.
      template <std::size_t Large, std::size_t Small> struct fm_mesh_sized {
        col::block_array<vec3, Large>     points;
        col::block_array<fm_face, Large>  faces;
        col::block_array<uint32, Small>   free;    // dead faces' slots, to reuse
        col::block_array<uint32, Small>   visible; // the last search's visible faces
        col::block_array<fm_edge, Small>  horizon; // the last search's horizon, a loop
        col::block_array<fm_frame, Small> stack;
        col::block_array<fm_rim, Small>   rim;    // add_cone's horizon, read up front
        col::block_array<uint32, Small>   cone;   // the last add_cone's faces, in order
        uint32                            search; // the current search's mark
        uint32                            born;   // faces made so far
        fp64                              eps;    // a point further than this above a face sees it

        explicit fm_mesh_sized( mem::arena_ref a )
        : points( a ), faces( a ), free( a ), visible( a ), horizon( a ), stack( a ), rim( a ),
          cone( a ), search( 0 ), born( 0 ), eps( 0 ) {}

        fp64 distance( uint32 f, const vec3 &p ) const {
          return dot( faces[f].normal, p ) - faces[f].offset;
        }

        uint32 add_face( uint32 a, uint32 b, uint32 c ) {
          fm_face f;
          vec3    n = cross( points[b] - points[a], points[c] - points[a] );
          fp64    l = len( n );
          f.normal  = l > 0 ? n / l : vec3( 0, 0, 0 );
          f.offset  = dot( f.normal, points[a] );
          f.v[0]    = a;
          f.v[1]    = b;
          f.v[2]    = c;
          f.n[0] = f.n[1] = f.n[2] = qh_none;
          f.conflict               = qh_none;
          f.mark                   = 0;
          f.born                   = born++;
          f.alive                  = true;
          if( free.count > 0 ) {
            const uint32 slot = *free.last();
            free.pop();
            faces[slot] = f;
            return slot;
          }
          faces.push( f );
          return uint32( faces.count - 1 );
        }

        // Which edge of face f borders face g.
        uint32 edge_to( uint32 f, uint32 g ) const {
          const fm_face &x = faces[f];
          return x.n[0] == g ? 0 : ( x.n[1] == g ? 1 : 2 );
        }

        // Finds the faces that the point `eye` sees, starting from `start` (which must see it),
        // and the horizon around them: the edges between a face it sees and one it doesn't, as a
        // closed loop, each edge's end the next one's start. A depth-first search over the
        // faces, crossing each edge the way the faces are wound.
        void find_horizon( uint32 start, const vec3 &eye ) {
          ++search;
          visible.clear();
          horizon.clear();
          stack.clear();
          faces[start].mark = search;
          visible.push( start );
          stack.push( fm_frame{ start, 0, 0, 3 } );
          while( stack.count > 0 ) {
            fm_frame &top = *stack.last();
            if( top.done == top.count ) {
              stack.pop();
              continue;
            }
            uint32 f = top.face;
            uint32 e = ( top.first + top.done ) % 3;
            top.done += 1;
            uint32 g = faces[f].n[e];
            if( faces[g].mark == search ) {
              continue;
            }
            if( distance( g, eye ) > eps ) {
              faces[g].mark = search;
              visible.push( g );
              stack.push( fm_frame{ g, ( edge_to( g, f ) + 1 ) % 3, 0, 2 } );
            } else {
              horizon.push( fm_edge{ f, e } );
            }
          }
        }

        // Replaces the visible faces with a fan of new faces from the horizon to vertex `eye`, in
        // horizon order, listed in `cone`. The visible faces die first and their slots are
        // reused, so everything the fan needs from them is read before.
        void add_cone( uint32 eye ) {
          rim.clear();
          for( std::size_t i = 0; i < horizon.count; ++i ) {
            const fm_edge &he = horizon[i];
            const fm_face &f  = faces[he.face];
            const uint32   g  = f.n[he.e];
            rim.push( fm_rim{ f.v[he.e], f.v[( he.e + 1 ) % 3], g, edge_to( g, he.face ) } );
          }
          for( std::size_t i = 0; i < visible.count; ++i ) {
            faces[visible[i]].alive = false;
            free.push( visible[i] );
          }
          cone.clear();
          const std::size_t h = rim.count;
          for( std::size_t i = 0; i < h; ++i ) {
            const fm_rim &r    = rim[i];
            const uint32  nf   = add_face( r.a, r.b, eye );
            faces[nf].n[0]     = r.g;
            faces[r.g].n[r.ge] = nf;
            cone.push( nf );
          }
          for( std::size_t i = 0; i < h; ++i ) {
            const uint32 nf = cone[i];
            faces[nf].n[1]  = cone[( i + 1 ) % h];
            faces[nf].n[2]  = cone[( i + h - 1 ) % h];
          }
        }
      };

      // The mesh with the library's block sizes.
      using fm_mesh = fm_mesh_sized<4096, 1024>;

      // ---- Small helpers ----------------------------------------------------------------------

      // Distance from p to the line through a with direction u (length 1).
      inline fp64 qh_line_distance( const vec3 &p, const vec3 &a, const vec3 &u ) {
        vec3 d = p - a;
        return len( d - u * dot( d, u ) );
      }

      inline fp64 qh_segment_distance( const vec3 &p, const vec3 &a, const vec3 &b ) {
        vec3 ab = b - a;
        fp64 l2 = len_sqr( ab );
        fp64 t  = 0;
        if( l2 > 0 ) {
          t = dot( p - a, ab ) / l2;
          t = t < 0 ? 0 : ( t > 1 ? 1 : t );
        }
        return len( p - ( a + ab * t ) );
      }

      // Sorts idx[0..n) by ( u[i], v[i] ) ascending, then index (heapsort: no recursion, no extra
      // memory, the same order every time).
      inline bool qh_less( const fp64 *u, const fp64 *v, uint32 a, uint32 b ) {
        if( u[a] != u[b] ) {
          return u[a] < u[b];
        }
        if( v[a] != v[b] ) {
          return v[a] < v[b];
        }
        return a < b;
      }

      inline void qh_sift(
        uint32 *idx, std::size_t root, std::size_t end, const fp64 *u, const fp64 *v
      ) {
        for( ;; ) {
          std::size_t child = 2 * root + 1;
          if( child >= end ) {
            return;
          }
          if( child + 1 < end && qh_less( u, v, idx[child], idx[child + 1] ) ) {
            ++child;
          }
          if( !qh_less( u, v, idx[root], idx[child] ) ) {
            return;
          }
          std::swap( idx[root], idx[child] );
          root = child;
        }
      }

      inline void qh_sort( uint32 *idx, std::size_t n, const fp64 *u, const fp64 *v ) {
        if( n < 2 ) {
          return;
        }
        for( std::size_t start = n / 2; start-- > 0; ) {
          qh_sift( idx, start, n, u, v );
        }
        for( std::size_t end = n - 1; end > 0; --end ) {
          std::swap( idx[0], idx[end] );
          qh_sift( idx, 0, end, u, v );
        }
      }

      // ---- The result, before it is written out -----------------------------------------------

      // Polygons over input point indices, in scratch memory.
      template <std::size_t Block> struct qh_polys_sized {
        col::block_array<uint32, Block> first; // polygon k: verts[first[k] .. first[k +
                                               // 1])
        col::block_array<uint32, Block> verts;
        col::block_array<vec3, Block>   normals;

        explicit qh_polys_sized( mem::arena_ref a ) : first( a ), verts( a ), normals( a ) {
          first.push( 0 );
        }

        void close( const vec3 &normal ) {
          first.push( uint32( verts.count ) );
          normals.push( normal );
        }

        std::size_t count() const { return normals.count; }
      };

      using qh_polys = qh_polys_sized<4096>;

      // Writes the hull: the vertices the polygons use (in input order, moved onto the centroid),
      // the faces with their planes, and each vertex's neighbours along the edges.
      template <std::size_t Block>
      const hull_data *qh_write(
        const vec3 *points, std::size_t n, const qh_polys_sized<Block> &polys, const uint32 *extra,
        std::size_t extra_count, uint32 dimension, fp64 volume, const vec3 &centroid,
        mem::arena_ref out, mem::arena_ref scratch
      ) {
        // The vertices: those the faces use, or `extra` when there are no faces.
        uint32 *remap = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          remap[i] = qh_none;
        }
        for( std::size_t i = 0; i < polys.verts.count; ++i ) {
          remap[polys.verts[i]] = 0;
        }
        for( std::size_t i = 0; i < extra_count; ++i ) {
          remap[extra[i]] = 0;
        }
        uint32 nv = 0;
        for( std::size_t i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            remap[i] = nv++;
          }
        }
        uint32 padded = ( nv + 3 ) & ~uint32( 3 );
        fp64  *x      = out.push_array<fp64>( padded );
        fp64  *y      = out.push_array<fp64>( padded );
        fp64  *z      = out.push_array<fp64>( padded );
        for( std::size_t i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            vec3 p      = points[i] - centroid;
            x[remap[i]] = p.x;
            y[remap[i]] = p.y;
            z[remap[i]] = p.z;
          }
        }
        for( uint32 i = nv; i < padded; ++i ) {
          x[i] = x[0];
          y[i] = y[0];
          z[i] = z[0];
        }

        // The faces, their planes through the moved vertices.
        uint32  nf      = uint32( polys.count() );
        vec3   *normals = out.push_array<vec3>( nf );
        fp64   *offsets = out.push_array<fp64>( nf );
        uint32 *ffirst  = out.push_array<uint32>( nf + 1 );
        uint32 *fverts  = out.push_array<uint32>( polys.verts.count );
        for( std::size_t i = 0; i < polys.verts.count; ++i ) {
          fverts[i] = remap[polys.verts[i]];
        }
        for( uint32 f = 0; f <= nf; ++f ) {
          ffirst[f] = polys.first[f];
        }
        for( uint32 f = 0; f < nf; ++f ) {
          normals[f] = polys.normals[f];
          fp64 o     = -DBL_MAX;
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            uint32 v = fverts[k];
            fp64   d = dot( normals[f], vec3( x[v], y[v], z[v] ) );
            o        = d > o ? d : o;
          }
          offsets[f] = o;
        }

        // Neighbours: each directed edge a -> b of a face gives a its neighbour b. A closed hull
        // has every edge in two faces, once each way, so each neighbour comes once. A flat
        // hull's two faces give each edge both ways in each; the first face alone is enough.
        // A segment's two ends are each other's neighbours.
        uint32 *vfirst = out.push_array_zeroed<uint32>( nv + 1 );
        uint32  scan   = dimension == 2 ? 1 : nf;
        for( uint32 f = 0; f < scan; ++f ) {
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            vfirst[fverts[k] + 1] += dimension == 2 ? 2 : 1;
          }
        }
        if( dimension == 1 ) {
          vfirst[1] = 1;
          vfirst[2] = 1;
        }
        for( uint32 v = 0; v < nv; ++v ) {
          vfirst[v + 1] += vfirst[v];
        }
        uint32 *vn   = out.push_array<uint32>( vfirst[nv] );
        uint32 *fill = scratch.push_array<uint32>( nv + 1 );
        for( uint32 v = 0; v <= nv; ++v ) {
          fill[v] = vfirst[v];
        }
        for( uint32 f = 0; f < scan; ++f ) {
          uint32 b = ffirst[f], e = ffirst[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            uint32 a      = fverts[k];
            uint32 c      = fverts[k + 1 < e ? k + 1 : b];
            vn[fill[a]++] = c;
            if( dimension == 2 ) {
              vn[fill[c]++] = a;
            }
          }
        }
        if( dimension == 1 ) {
          vn[0] = 1;
          vn[1] = 0;
        }

        hull_data *h         = out.push<hull_data>();
        h->x                 = x;
        h->y                 = y;
        h->z                 = z;
        h->normals           = normals;
        h->offsets           = offsets;
        h->face_first        = ffirst;
        h->face_vertices     = fverts;
        h->vertex_first      = vfirst;
        h->vertex_neighbours = vn;
        h->vertex_count      = nv;
        h->padded_count      = padded;
        h->face_count        = nf;
        h->dimension         = dimension;
        h->volume            = volume;
        h->centroid          = centroid;
        return h;
      }

      // ---- Flat input -------------------------------------------------------------------------

      // The convex polygon of points that lie in one plane (normal nrm, through points[a]): a
      // monotone chain in the plane's coordinates, dropping points on an edge.
      inline const hull_data *qh_flat(
        const vec3 *points, std::size_t n, uint32 a, uint32 b, const vec3 &nrm, fp64 eps,
        mem::arena_ref out, mem::arena_ref scratch
      ) {
        vec3    u   = norm( points[b] - points[a] );
        vec3    w   = cross( nrm, u );
        fp64   *pu  = scratch.push_array<fp64>( n );
        fp64   *pw  = scratch.push_array<fp64>( n );
        uint32 *idx = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          vec3 d = points[i] - points[a];
          pu[i]  = dot( d, u );
          pw[i]  = dot( d, w );
          idx[i] = uint32( i );
        }
        qh_sort( idx, n, pu, pw );

        // Lower then upper chain, counter-clockwise seen from +nrm. A point that doesn't turn
        // left by more than eps (from the line through the last two) is dropped.
        uint32     *chain = scratch.push_array<uint32>( 2 * n + 1 );
        std::size_t k     = 0;
        for( int pass = 0; pass < 2; ++pass ) {
          std::size_t base = k;
          for( std::size_t j = 0; j < n; ++j ) {
            uint32 i = pass == 0 ? idx[j] : idx[n - 1 - j];
            while( k >= base + 2 ) {
              uint32 p = chain[k - 2], q = chain[k - 1];
              fp64   ex = pu[q] - pu[p], ey = pw[q] - pw[p];
              fp64   fx = pu[i] - pu[p], fy = pw[i] - pw[p];
              fp64   l = sqrt( ex * ex + ey * ey );
              if( l > 0 && ( ex * fy - ey * fx ) / l > eps ) {
                break;
              }
              --k;
            }
            chain[k++] = i;
          }
          --k; // the last point starts the other chain
        }

        qh_polys polys( scratch );
        for( std::size_t i = 0; i < k; ++i ) {
          polys.verts.push( chain[i] );
        }
        polys.close( nrm );
        for( std::size_t i = k; i-- > 0; ) {
          polys.verts.push( chain[i] );
        }
        polys.close( -nrm );

        // The area centroid: a fan of triangles from the first vertex.
        vec3 c( 0, 0, 0 );
        fp64 area = 0;
        for( std::size_t i = 1; i + 1 < k; ++i ) {
          vec3 p0 = points[chain[0]], p1 = points[chain[i]], p2 = points[chain[i + 1]];
          fp64 t = dot( cross( p1 - p0, p2 - p0 ), nrm ) / 2;
          c += ( p0 + p1 + p2 ) * ( t / 3 );
          area += t;
        }
        c = area > 0 ? c / area : points[chain[0]];
        return qh_write( points, n, polys, nullptr, 0, 2, 0, c, out, scratch );
      }

      // ---- Quickhull --------------------------------------------------------------------------

      // Quickhull with the face mesh's lists, the processing queue and the polygons in blocks of
      // Large bytes and the search's lists in blocks of Small bytes.
      template <std::size_t Large, std::size_t Small>
      const hull_data *quickhull_sized(
        const vec3 *points, std::size_t n, mem::arena_ref out, mem::arena_ref scratch
      ) {
        // The tolerance scales with the coordinates' size (Gregorius, "Implementing Quickhull").
        fp64 mx = 0, my = 0, mz = 0;
        for( std::size_t i = 0; i < n; ++i ) {
          mx = fabs( points[i].x ) > mx ? fabs( points[i].x ) : mx;
          my = fabs( points[i].y ) > my ? fabs( points[i].y ) : my;
          mz = fabs( points[i].z ) > mz ? fabs( points[i].z ) : mz;
        }
        fp64 eps = 3 * ( mx + my + mz ) * DBL_EPSILON;

        // The first simplex: the two furthest apart of the six axis extremes, the point furthest
        // from their line, the point furthest from their plane. Each smaller than eps means the
        // points are a point, a segment or flat.
        uint32 ext[6] = { 0, 0, 0, 0, 0, 0 };
        for( std::size_t i = 1; i < n; ++i ) {
          const vec3 &p = points[i];
          ext[0]        = p.x < points[ext[0]].x ? uint32( i ) : ext[0];
          ext[1]        = p.x > points[ext[1]].x ? uint32( i ) : ext[1];
          ext[2]        = p.y < points[ext[2]].y ? uint32( i ) : ext[2];
          ext[3]        = p.y > points[ext[3]].y ? uint32( i ) : ext[3];
          ext[4]        = p.z < points[ext[4]].z ? uint32( i ) : ext[4];
          ext[5]        = p.z > points[ext[5]].z ? uint32( i ) : ext[5];
        }
        uint32 i0 = ext[0], i1 = ext[1];
        fp64   best = -1;
        for( int a = 0; a < 6; ++a ) {
          for( int b = a + 1; b < 6; ++b ) {
            fp64 d = len( points[ext[b]] - points[ext[a]] );
            if( d > best ) {
              best = d;
              i0   = ext[a];
              i1   = ext[b];
            }
          }
        }
        if( best <= eps ) {
          uint32 one = 0;
          return qh_write( points, n, qh_polys( scratch ), &one, 1, 0, 0, points[0], out, scratch );
        }
        vec3   u  = norm( points[i1] - points[i0] );
        uint32 i2 = i0;
        best      = -1;
        for( std::size_t i = 0; i < n; ++i ) {
          fp64 d = qh_line_distance( points[i], points[i0], u );
          if( d > best ) {
            best = d;
            i2   = uint32( i );
          }
        }
        if( best <= eps ) {
          // A segment: its ends are the extremes along the line.
          uint32 lo = i0, hi = i0;
          for( std::size_t i = 0; i < n; ++i ) {
            fp64 t = dot( points[i] - points[i0], u );
            lo     = t < dot( points[lo] - points[i0], u ) ? uint32( i ) : lo;
            hi     = t > dot( points[hi] - points[i0], u ) ? uint32( i ) : hi;
          }
          uint32 ends[2] = { lo, hi };
          vec3   mid     = ( points[lo] + points[hi] ) * 0.5;
          return qh_write( points, n, qh_polys( scratch ), ends, 2, 1, 0, mid, out, scratch );
        }
        vec3   nrm = norm( cross( points[i1] - points[i0], points[i2] - points[i0] ) );
        uint32 i3  = i0;
        best       = -1;
        for( std::size_t i = 0; i < n; ++i ) {
          fp64 d = fabs( dot( points[i] - points[i0], nrm ) );
          if( d > best ) {
            best = d;
            i3   = uint32( i );
          }
        }
        if( best <= eps ) {
          return qh_flat( points, n, i0, i1, nrm, eps, out, scratch );
        }

        // The tetrahedron, wound so that each face looks away from the fourth corner.
        fm_mesh_sized<Large, Small> m( scratch );
        m.eps = eps;
        for( std::size_t i = 0; i < n; ++i ) {
          m.points.push( points[i] );
        }
        if( dot( points[i3] - points[i0], nrm ) > 0 ) {
          std::swap( i1, i2 );
        }
        uint32 f0 = m.add_face( i0, i1, i2 );
        uint32 f1 = m.add_face( i0, i3, i1 );
        uint32 f2 = m.add_face( i1, i3, i2 );
        uint32 f3 = m.add_face( i2, i3, i0 );
        // Each face's edge e borders the face that shares its two corners.
        uint32 tet[4] = { f0, f1, f2, f3 };
        // Every face in creation order; an entry whose slot was reused is stale.
        col::block_array<fm_born, Large> order( scratch );
        for( int a = 0; a < 4; ++a ) {
          order.push( fm_born{ tet[a], m.faces[tet[a]].born } );
        }
        for( int a = 0; a < 4; ++a ) {
          for( int e = 0; e < 3; ++e ) {
            uint32 p = m.faces[tet[a]].v[e], q = m.faces[tet[a]].v[( e + 1 ) % 3];
            for( int b = 0; b < 4; ++b ) {
              for( int k = 0; k < 3 && b != a; ++k ) {
                if( m.faces[tet[b]].v[k] == q && m.faces[tet[b]].v[( k + 1 ) % 3] == p ) {
                  m.faces[tet[a]].n[e] = tet[b];
                }
              }
            }
          }
        }

        // Each point goes on the list of the face it lies furthest above, if any.
        uint32 *next = scratch.push_array<uint32>( n );
        for( std::size_t i = 0; i < n; ++i ) {
          next[i] = qh_none;
          if( i == i0 || i == i1 || i == i2 || i == i3 ) {
            continue;
          }
          uint32 face = qh_none;
          fp64   d    = eps;
          for( int a = 0; a < 4; ++a ) {
            fp64 x = m.distance( tet[a], points[i] );
            if( x > d ) {
              d    = x;
              face = tet[a];
            }
          }
          if( face != qh_none ) {
            next[i]                = m.faces[face].conflict;
            m.faces[face].conflict = uint32( i );
          }
        }

        // Faces in creation order: a face's points only ever move to newer faces, so one pass
        // over the growing list finishes the hull.
        for( std::size_t k = 0; k < order.count; ++k ) {
          const fm_born  fb = order[k];
          const fm_face &ff = m.faces[fb.face];
          if( ff.born != fb.born || !ff.alive || ff.conflict == qh_none ) {
            continue;
          }
          const uint32 f   = fb.face;
          uint32       eye = qh_none;
          fp64         d   = -1;
          for( uint32 p = m.faces[f].conflict; p != qh_none; p = next[p] ) {
            fp64 x = m.distance( f, points[p] );
            if( x > d ) {
              d   = x;
              eye = p;
            }
          }
          m.find_horizon( f, points[eye] );

          // The visible faces' points, apart from the eye, need new faces.
          uint32 orphans = qh_none;
          for( std::size_t v = 0; v < m.visible.count; ++v ) {
            fm_face &vf = m.faces[m.visible[v]];
            for( uint32 p = vf.conflict; p != qh_none; ) {
              uint32 nx = next[p];
              if( p != eye ) {
                next[p] = orphans;
                orphans = p;
              }
              p = nx;
            }
            vf.conflict = qh_none;
          }

          m.add_cone( eye );
          for( std::size_t c = 0; c < m.cone.count; ++c ) {
            order.push( fm_born{ m.cone[c], m.faces[m.cone[c]].born } );
          }
          for( uint32 p = orphans; p != qh_none; ) {
            uint32 nx   = next[p];
            uint32 face = qh_none;
            fp64   most = eps;
            for( std::size_t c = 0; c < m.cone.count; ++c ) {
              const uint32 g = m.cone[c];
              fp64         x = m.distance( g, points[p] );
              if( x > most ) {
                most = x;
                face = g;
              }
            }
            if( face != qh_none ) {
              next[p]                = m.faces[face].conflict;
              m.faces[face].conflict = p;
            }
            p = nx;
          }
        }

        // The live faces in creation order, numbered from 0 (`live` maps a number to its slot,
        // `number` a slot to its number).
        uint32     *live   = scratch.push_array<uint32>( m.faces.count );
        uint32     *number = scratch.push_array<uint32>( m.faces.count );
        std::size_t nf     = 0;
        for( std::size_t k = 0; k < order.count; ++k ) {
          const fm_born fb = order[k];
          if( m.faces[fb.face].born == fb.born && m.faces[fb.face].alive ) {
            number[fb.face] = uint32( nf );
            live[nf++]      = fb.face;
          }
        }

        // Merge neighbouring triangles that lie in one plane: across an edge where neither
        // triangle's far corner is more than eps below the other's plane. Union-find, each group
        // named by its oldest face.
        uint32 *group = scratch.push_array<uint32>( nf );
        for( std::size_t f = 0; f < nf; ++f ) {
          group[f] = uint32( f );
        }
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32 sf = live[f];
          for( uint32 e = 0; e < 3; ++e ) {
            const uint32 sg = m.faces[sf].n[e];
            const uint32 g  = number[sg];
            if( g < f ) {
              continue;
            }
            uint32 ge    = m.edge_to( sg, sf );
            uint32 far_g = m.faces[sg].v[( ge + 2 ) % 3];
            uint32 far_f = m.faces[sf].v[( e + 2 ) % 3];
            if( m.distance( sf, points[far_g] ) > -eps && m.distance( sg, points[far_f] ) > -eps ) {
              uint32 a = f, b = g;
              while( group[a] != a ) {
                a = group[a];
              }
              while( group[b] != b ) {
                b = group[b];
              }
              if( a < b ) {
                group[b] = a;
              } else {
                group[a] = b;
              }
            }
          }
        }
        for( std::size_t f = 0; f < nf; ++f ) {
          uint32 r = uint32( f );
          while( group[r] != r ) {
            r = group[r];
          }
          group[f] = r;
        }

        // Each group's polygon: its boundary edges, chained end to start, from the first one
        // found; collinear corners dropped. The normal sums the triangles' area vectors. From a
        // boundary edge the next one starts at its end: turn around that corner through the
        // group's faces until an edge leaves the group.
        vec3   *area       = scratch.push_array<vec3>( nf );
        uint32 *start_face = scratch.push_array<uint32>( nf ); // the first boundary edge's face
        uint32 *start_edge = scratch.push_array<uint32>( nf ); // and its edge
        for( std::size_t f = 0; f < nf; ++f ) {
          area[f]       = vec3( 0, 0, 0 );
          start_face[f] = qh_none;
        }
        for( uint32 f = 0; f < nf; ++f ) {
          const fm_face &x = m.faces[live[f]];
          uint32         r = group[f];
          area[r] += cross( points[x.v[1]] - points[x.v[0]], points[x.v[2]] - points[x.v[0]] );
          for( uint32 e = 0; e < 3 && start_face[r] == qh_none; ++e ) {
            if( group[number[x.n[e]]] != r ) {
              start_face[r] = f;
              start_edge[r] = e;
            }
          }
        }
        qh_polys_sized<Large> polys( scratch );
        uint32               *loop = scratch.push_array<uint32>( n + 1 );
        for( uint32 r = 0; r < nf; ++r ) {
          if( start_face[r] == qh_none ) {
            continue;
          }
          std::size_t k = 0;
          uint32      f = start_face[r], e = start_edge[r];
          do {
            loop[k++] = m.faces[live[f]].v[e];
            uint32 ee = ( e + 1 ) % 3; // the next edge, from this one's end
            for( ;; ) {
              const uint32 g = number[m.faces[live[f]].n[ee]];
              if( group[g] != r ) {
                break;
              }
              ee = ( m.edge_to( live[g], live[f] ) + 1 ) % 3;
              f  = g;
            }
            e = ee;
          } while( ( f != start_face[r] || e != start_edge[r] ) && k <= n );
          std::size_t kept = 0;
          for( std::size_t i = 0; i < k; ++i ) {
            uint32 prev = loop[( i + k - 1 ) % k], cur = loop[i], nxt = loop[( i + 1 ) % k];
            if( qh_segment_distance( points[cur], points[prev], points[nxt] ) > eps ) {
              polys.verts.push( cur );
              ++kept;
            }
          }
          if( kept < 3 ) {
            polys.verts.pop( kept );
            continue;
          }
          polys.close( norm( area[r] ) );
        }

        // Volume and centroid: tetrahedra from a reference corner to each face's fan.
        vec3 o = points[polys.verts[0]];
        vec3 c( 0, 0, 0 );
        fp64 vol = 0;
        for( std::size_t f = 0; f < polys.count(); ++f ) {
          uint32 b = polys.first[f], e = polys.first[f + 1];
          vec3   p0 = points[polys.verts[b]];
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            vec3 p1 = points[polys.verts[k]], p2 = points[polys.verts[k + 1]];
            fp64 t = dot( p0 - o, cross( p1 - o, p2 - o ) ) / 6;
            c += ( o + p0 + p1 + p2 ) * ( t / 4 );
            vol += t;
          }
        }
        c = vol > 0 ? c / vol : o;
        return qh_write( points, n, polys, nullptr, 0, 3, vol, c, out, scratch );
      }

      inline const hull_data *quickhull(
        const vec3 *points, std::size_t n, mem::arena_ref out, mem::arena_ref scratch
      ) {
        return quickhull_sized<4096, 1024>( points, n, out, scratch );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( count == 0 ) {
        return nullptr;
      }
      return helpers::quickhull( points, count, out, scratch );
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    namespace helpers {
      // EPA stops when the support point in the closest face's normal is within this of the
      // face, relative to the face's distance (or the size, for a distance near 0).
      constexpr fp64   epa_relative_tolerance = 1e-9;
      constexpr uint32 epa_max_iterations     = 128;

      // What EPA found about the cores' overlap. point_a - point_b == -normal * depth.
      struct epa_res {
        bool   volume;    // false: A - B has no volume, and the normal was chosen
        bool   converged; // false: stopped at the iteration limit, or the polytope broke down
        uint32 iterations;
        fp64   depth;   // how far A must move along normal for the cores to touch, >= 0
        vec3   normal;  // length 1, from B towards A
        vec3   point_a; // A's core point and B's core point at the deepest place
        vec3   point_b;
      };

      // The point of A - B furthest in direction d, with the points of A and B it came from.
      inline gjk_vertex epa_support( const gjk_shape &a, const gjk_shape &b, const vec3 &d ) {
        gjk_vertex v;
        v.a = gjk_support( a, d );
        v.b = gjk_support( b, -d );
        v.w = v.a - v.b;
        return v;
      }

      // The result when A - B has no volume (two points, segments or flat cores that overlap):
      // along `n`, a direction in which A - B has no extent, the cores need no move at all, so the
      // depth is 0 and the radii make the whole overlap. n is turned to point from B towards A.
      inline epa_res epa_flat( const gjk_vertex &any, vec3 n, const vec3 &hint ) {
        if( dot( n, hint ) < 0 ) {
          n = -n;
        }
        epa_res r;
        r.volume     = false;
        r.converged  = true;
        r.iterations = 0;
        r.depth      = 0;
        r.normal     = n;
        r.point_a    = any.a;
        r.point_b    = any.b;
        return r;
      }

      // A unit vector perpendicular to t (not 0): t crossed with the axis it is least along.
      inline vec3 epa_perpendicular( const vec3 &t ) {
        const fp64 x = t.x < 0 ? -t.x : t.x;
        const fp64 y = t.y < 0 ? -t.y : t.y;
        const fp64 z = t.z < 0 ? -t.z : t.z;
        vec3       axis( 0, 0, 1 );
        if( x <= y && x <= z ) {
          axis = vec3( 1, 0, 0 );
        } else if( y <= z ) {
          axis = vec3( 0, 1, 0 );
        }
        const vec3 p = cross( t, axis );
        return p / len( p );
      }

      // The part of `want` perpendicular to unit t, or another perpendicular when there is none.
      inline vec3 epa_perpendicular_to( const vec3 &t, const vec3 &want ) {
        const vec3 p = want - t * dot( want, t );
        const fp64 l = len( p );
        return l > 1e-9 * len( want ) && l > 0 ? p / l : epa_perpendicular( t );
      }

      // Adds face a, b, c turned so that it faces away from `inside`.
      inline void epa_face( fm_mesh &m, uint32 a, uint32 b, uint32 c, const vec3 &inside ) {
        const vec3 n = cross( m.points[b] - m.points[a], m.points[c] - m.points[a] );
        if( dot( n, inside - m.points[a] ) > 0 ) {
          m.add_face( a, c, b );
        } else {
          m.add_face( a, b, c );
        }
      }

      // Links each face's edges to the face across them (the starting polytope is small).
      inline void epa_link( fm_mesh &m ) {
        const uint32 n = uint32( m.faces.count );
        for( uint32 f = 0; f < n; ++f ) {
          for( uint32 e = 0; e < 3; ++e ) {
            const uint32 a = m.faces[f].v[e];
            const uint32 b = m.faces[f].v[( e + 1 ) % 3];
            for( uint32 g = 0; g < n; ++g ) {
              for( uint32 k = 0; k < 3; ++k ) {
                if( m.faces[g].v[k] == b && m.faces[g].v[( k + 1 ) % 3] == a ) {
                  m.faces[f].n[e] = g;
                }
              }
            }
          }
        }
      }

      // EPA's polytope: the face mesh over the points of A - B, with the points of A and B each
      // came from.
      struct epa_polytope {
        fm_mesh                mesh;
        col::block_array<vec3> pa;
        col::block_array<vec3> pb;

        explicit epa_polytope( mem::arena_ref a ) : mesh( a ), pa( a ), pb( a ) {}

        uint32 add_point( const gjk_vertex &v ) {
          mesh.points.push( v.w );
          pa.push( v.a );
          pb.push( v.b );
          return uint32( mesh.points.count - 1 );
        }
      };

      // The live face closest to the origin (the first, on a tie), qh_none if none is left.
      inline uint32 epa_closest( const fm_mesh &m ) {
        uint32 best = qh_none;
        for( uint32 f = 0; f < uint32( m.faces.count ); ++f ) {
          const fm_face &x = m.faces[f];
          if(
            x.alive && ( x.normal.x != 0 || x.normal.y != 0 || x.normal.z != 0 ) &&
            ( best == qh_none || x.offset < m.faces[best].offset )
          ) {
            best = f;
          }
        }
        return best;
      }

      // The origin projected onto face f, as weights of its corners (the signed-volume triangle
      // step).
      inline gjk_sub epa_weights( const epa_polytope &poly, uint32 f ) {
        gjk_vertex t[3];
        for( uint32 k = 0; k < 3; ++k ) {
          t[k].w = poly.mesh.points[poly.mesh.faces[f].v[k]];
        }
        return gjk_triangle( t, 0, 1, 2 );
      }

      // The origin projected onto the plane of face f, as the corners' weights (some negative when
      // the projection lies outside the triangle).
      inline gjk_sub epa_plane_weights( const epa_polytope &poly, uint32 f ) {
        const fm_face &face = poly.mesh.faces[f];
        const vec3    &w0   = poly.mesh.points[face.v[0]];
        const vec3    &w1   = poly.mesh.points[face.v[1]];
        const vec3    &w2   = poly.mesh.points[face.v[2]];
        const vec3     q    = face.normal * face.offset;
        const fp64     all  = dot( face.normal, cross( w1 - w0, w2 - w0 ) );
        gjk_sub        w;
        w.count     = 3;
        w.index[0]  = 0;
        w.index[1]  = 1;
        w.index[2]  = 2;
        w.weight[0] = dot( face.normal, cross( w1 - q, w2 - q ) ) / all;
        w.weight[1] = dot( face.normal, cross( w2 - q, w0 - q ) ) / all;
        w.weight[2] = 1 - w.weight[0] - w.weight[1];
        return w;
      }

      // The result at face `best`: its depth and normal, and the points of A and B at the origin's
      // projection. A flat part of A - B is split into coplanar triangles with the same offset,
      // and the projection may lie in another of them than `best`: then that one gives the points.
      // On a curved flat part (a cylinder's cap) the triangles only fill a polygon inside it, and
      // the projection may lie in none of them: then the plane's weights give the points (exact
      // when one side's points are the same at every corner, as against a cap).
      inline epa_res epa_at_face( const epa_polytope &poly, uint32 best, fp64 eps ) {
        const fm_mesh &m = poly.mesh;
        uint32         f = best;
        gjk_sub        w = epa_weights( poly, best );
        if( w.count < 3 ) {
          const fm_face &b = m.faces[best];
          for( uint32 g = 0; g < uint32( m.faces.count ); ++g ) {
            const fm_face &x = m.faces[g];
            if(
              g == best || !x.alive || x.offset > b.offset + eps ||
              dot( x.normal, b.normal ) < 1 - 1e-12
            ) {
              continue;
            }
            const gjk_sub wg = epa_weights( poly, g );
            if( wg.count == 3 ) {
              f = g;
              w = wg;
              break;
            }
          }
          if( w.count < 3 ) {
            w = epa_plane_weights( poly, best );
          }
        }
        const fm_face &face = m.faces[f];
        epa_res        r;
        r.volume     = true;
        r.converged  = false;
        r.iterations = 0;
        r.depth      = m.faces[best].offset;
        r.normal     = -m.faces[best].normal;
        r.point_a    = poly.pa[face.v[w.index[0]]] * w.weight[0];
        r.point_b    = poly.pb[face.v[w.index[0]]] * w.weight[0];
        for( uint32 k = 1; k < w.count; ++k ) {
          r.point_a += poly.pa[face.v[w.index[k]]] * w.weight[k];
          r.point_b += poly.pb[face.v[w.index[k]]] * w.weight[k];
        }
        return r;
      }

      // EPA on two prepared cores that overlap, from GJK's final simplex. The simplex is first
      // blown up to a polytope with volume around the origin (more support points, as thesis
      // section 2.5 does); then the face of the polytope closest to the origin is pushed out to
      // the support point in its normal until that point is no further out than the face. The
      // polytope lives in `scratch`, which is rewound before returning. `hint` is the direction
      // to use when A - B has no volume (made perpendicular to it as needed).
      inline epa_res epa(
        const gjk_shape &a, const gjk_shape &b, const gjk_run &run, const vec3 &hint,
        mem::arena_ref scratch
      ) {
        gjk_vertex p[4];
        uint32     count = run.count;
        for( uint32 k = 0; k < count; ++k ) {
          p[k] = run.simplex[k];
        }

        // The tolerance for "no extent": rounding in the world coordinates of the shapes' points.
        fp64 size = 0;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 s = len( p[k].a ) + len( p[k].b );
          size         = s > size ? s : size;
        }
        const fp64 eps = 64 * DBL_EPSILON * ( size > 1 ? size : 1 );

        // Blow up a point to a segment.
        if( count == 1 ) {
          const vec3 axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                                 vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
          for( uint32 k = 0; k < 6 && count == 1; ++k ) {
            const gjk_vertex v = epa_support( a, b, axes[k] );
            if( len( v.w - p[0].w ) > eps ) {
              p[count++] = v;
            }
          }
          if( count == 1 ) {
            const vec3 h = len( hint ) > 0 ? hint / len( hint ) : vec3( 0, 1, 0 );
            return epa_flat( p[0], h, h );
          }
        }
        // A segment to a triangle.
        if( count == 2 ) {
          const vec3 t     = ( p[1].w - p[0].w ) / len( p[1].w - p[0].w );
          const vec3 e1    = epa_perpendicular( t );
          const vec3 e2    = cross( t, e1 );
          const vec3 ds[4] = { e1, -e1, e2, -e2 };
          for( uint32 k = 0; k < 4 && count == 2; ++k ) {
            const gjk_vertex v = epa_support( a, b, ds[k] );
            const vec3       d = v.w - p[0].w;
            if( len( d - t * dot( d, t ) ) > eps ) {
              p[count++] = v;
            }
          }
          if( count == 2 ) {
            const vec3 h = len( hint ) > 0 ? hint : vec3( 0, 1, 0 );
            return epa_flat( p[0], epa_perpendicular_to( t, h ), h );
          }
        }
        // A triangle to a tetrahedron, with an apex on whichever side has extent (the origin,
        // on the triangle, is then on a face: EPA's first step pushes that face out).
        if( count == 3 ) {
          vec3 n              = cross( p[1].w - p[0].w, p[2].w - p[0].w );
          n                   = n / len( n );
          const gjk_vertex up = epa_support( a, b, n );
          if( dot( up.w - p[0].w, n ) > eps ) {
            p[count++] = up;
          } else {
            const gjk_vertex down = epa_support( a, b, -n );
            if( dot( p[0].w - down.w, n ) <= eps ) {
              return epa_flat( p[0], n, len( hint ) > 0 ? hint : n );
            }
            p[count++] = down;
          }
        }

        const std::size_t start = scratch.pos();
        epa_res           res;
        {
          epa_polytope poly( scratch );
          poly.mesh.eps = eps;
          vec3 inside( 0, 0, 0 );
          for( uint32 k = 0; k < 4; ++k ) {
            poly.add_point( p[k] );
            inside += p[k].w;
          }
          inside = inside * 0.25;
          epa_face( poly.mesh, 0, 1, 2, inside );
          epa_face( poly.mesh, 0, 1, 3, inside );
          epa_face( poly.mesh, 0, 2, 3, inside );
          epa_face( poly.mesh, 1, 2, 3, inside );
          epa_link( poly.mesh );

          // The closest face's offset is a lower bound on the depth and never falls; the support
          // value in a face's normal is an upper bound. Rounding can break the polytope when the
          // bounds are close: then the lower bound falls or passes the upper bound, and EPA keeps
          // the last face that was right.
          fp64   upper      = DBL_MAX;
          bool   have       = false;
          uint32 iterations = 0;
          bool   converged  = false;
          for( ;; ) {
            const uint32 best = epa_closest( poly.mesh );
            if( best == qh_none ) {
              break;
            }
            const fm_face &face = poly.mesh.faces[best];
            if( have && ( face.offset < res.depth - eps || face.offset > upper + eps ) ) {
              break;
            }
            res  = epa_at_face( poly, best, eps );
            have = true;
            if( iterations == epa_max_iterations ) {
              break;
            }
            const gjk_vertex v = epa_support( a, b, face.normal );
            ++iterations;
            const fp64 h   = dot( face.normal, v.w );
            upper          = h < upper ? h : upper;
            const fp64 tol = epa_relative_tolerance * face.offset > eps ?
                               epa_relative_tolerance * face.offset :
                               eps;
            if( h - face.offset <= tol ) {
              converged = true;
              break;
            }
            const uint32 eye = poly.add_point( v );
            poly.mesh.find_horizon( best, v.w );
            if( poly.mesh.horizon.count < 3 ) {
              break;
            }
            poly.mesh.add_cone( eye );
          }
          if( !have ) {
            // Every face collapsed: rounding left no volume after all.
            res = epa_flat( p[0], vec3( 0, 1, 0 ), len( hint ) > 0 ? hint : vec3( 0, 1, 0 ) );
          }
          res.converged  = have && converged;
          res.iterations = iterations;
        }
        scratch.pop( scratch.pos() - start );
        return res;
      }

      // ---- The contact query's margin -----------------------------------------------------------

      // A frustum's caps and radii moved in by s on every side (the inner parallel body), or
      // false when nothing is left. Where a radius would go below 0 the cone ends at its apex.
      struct frustum_inset {
        bool valid;
        fp64 bottom_y, top_y, bottom_radius, top_radius;
      };

      inline frustum_inset inset_frustum( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 s ) {
        frustum_inset f;
        f.valid      = false;
        const fp64 h = y1 - y0;
        const fp64 d = r1 - r0;
        const fp64 k = s * sqrt( h * h + d * d ) / h; // how far the side moves in, across the axis
        f.bottom_y   = y0 + s;
        f.top_y      = y1 - s;
        f.bottom_radius = r0 + ( f.bottom_y - y0 ) * d / h - k;
        f.top_radius    = r0 + ( f.top_y - y0 ) * d / h - k;
        if( f.top_y <= f.bottom_y || ( f.bottom_radius < 0 && f.top_radius < 0 ) ) {
          return f;
        }
        if( f.top_radius < 0 || f.bottom_radius < 0 ) {
          const fp64 apex = y0 + ( k - r0 ) * h / d; // where the moved side reaches the axis
          if( f.top_radius < 0 ) {
            f.top_y      = apex;
            f.top_radius = 0;
          } else {
            f.bottom_y      = apex;
            f.bottom_radius = 0;
          }
          if( f.top_y <= f.bottom_y ) {
            return f;
          }
        }
        f.valid = true;
        return f;
      }

      // The shape the contact query works on: when its radius is below `margin`, a box,
      // cylinder or frustum has its core moved in by the difference and gets it back as radius,
      // so the shape is the same but for edges and corners rounded by the margin. A core too thin
      // for the whole difference moves in as far as it can. Shapes without volume can't move in,
      // and ellipsoids and hulls are left as they are.
      inline shape contact_shape( const shape &s, fp64 margin ) {
        shape      t    = s;
        const fp64 want = margin - s.core.radius;
        if( want <= 0 ) {
          return t;
        }
        shape_params &p  = t.core.params;
        fp64          in = 0;
        switch( s.core.type ) {
          case shape_box: {
            fp64 most = p.box.half_x < p.box.half_y ? p.box.half_x : p.box.half_y;
            most      = p.box.half_z < most ? p.box.half_z : most;
            in        = want < most ? want : most;
            p.box.half_x -= in;
            p.box.half_y -= in;
            p.box.half_z -= in;
          } break;
          case shape_cylinder: {
            fp64 most = p.cylinder.half_height < p.cylinder.radius ? p.cylinder.half_height :
                                                                     p.cylinder.radius;
            in        = want < most ? want : most;
            p.cylinder.half_height -= in;
            p.cylinder.radius -= in;
          } break;
          case shape_frustum: {
            // The whole difference if it fits, else the most that fits, by bisection (a sharp
            // cone keeps little).
            const fp64 y0 = p.frustum.bottom_y, y1 = p.frustum.top_y;
            const fp64 r0 = p.frustum.bottom_radius, r1 = p.frustum.top_radius;
            in = want;
            if( !inset_frustum( y0, y1, r0, r1, in ).valid ) {
              fp64 lo = 0, hi = want;
              for( uint32 k = 0; k < 64; ++k ) {
                const fp64 mid = 0.5 * ( lo + hi );
                if( inset_frustum( y0, y1, r0, r1, mid ).valid ) {
                  lo = mid;
                } else {
                  hi = mid;
                }
              }
              in = lo;
            }
            if( in > 0 ) {
              const frustum_inset f   = inset_frustum( y0, y1, r0, r1, in );
              p.frustum.bottom_y      = f.bottom_y;
              p.frustum.top_y         = f.top_y;
              p.frustum.bottom_radius = f.bottom_radius;
              p.frustum.top_radius    = f.top_radius;
            }
          } break;
          default: {
          } break;
        }
        t.core.radius += in;
        return t;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx

#include <cfloat>

namespace styx {
  namespace geometric {
    namespace helpers {
      // MPR stops refining when the support point in the portal's normal is within this of the
      // portal, relative to the size of A - B there.
      constexpr fp64   mpr_relative_tolerance = 1e-9;
      constexpr uint32 mpr_max_iterations     = 128;

      // The prepared shape with its radius: MPR works on the whole shape, not the core.
      inline gjk_shape mpr_prepare( const shape &s ) {
        gjk_shape p   = gjk_prepare( s );
        p.core.radius = s.core.radius;
        return p;
      }

      inline gjk_vertex mpr_support( const gjk_shape &a, const gjk_shape &b, const vec3 &d ) {
        gjk_vertex v;
        v.a = gjk_support( a, d );
        v.b = gjk_support( b, -d );
        v.w = v.a - v.b;
        return v;
      }

      inline vec3 mpr_unit( const vec3 &v ) { return v / len( v ); }

      // What portal discovery found.
      enum mpr_found : uint32 {
        mpr_apart  = 0, // the origin is outside A - B
        mpr_portal = 1, // v[1], v[2], v[3] form a portal the ray from v[0] to the origin crosses
        mpr_on_ray = 2, // the origin lies on the segment v[0] to v[1]
        mpr_flat   = 3, // A - B has no extent across v[0], v[1]: MPR can't decide
      };

      // The state of one query: v[0] the interior point, v[1..3] the portal.
      struct mpr_state {
        gjk_vertex v[4];
        fp64       eps; // rounding at the size of A - B
        uint32     iterations;
        vec3       flat_normal; // mpr_flat: a direction in which A - B has no extent
      };

      // The portal's normal, away from v[0] (not of length 1).
      inline vec3 mpr_portal_normal( const mpr_state &s ) {
        return cross( s.v[2].w - s.v[1].w, s.v[3].w - s.v[1].w );
      }

      // Replaces a portal vertex with v4 so that the ray from v[0] through the origin still
      // crosses the portal.
      inline void mpr_expand( mpr_state &s, const gjk_vertex &v4 ) {
        const vec3 x = cross( v4.w, s.v[0].w );
        if( dot( s.v[1].w, x ) > 0 ) {
          if( dot( s.v[2].w, x ) > 0 ) {
            s.v[1] = v4;
          } else {
            s.v[3] = v4;
          }
        } else {
          if( dot( s.v[3].w, x ) > 0 ) {
            s.v[2] = v4;
          } else {
            s.v[1] = v4;
          }
        }
      }

      // Whether v4 lies no further out along the unit normal n than the portal does (within the
      // tolerance): then the portal is on the boundary of A - B.
      inline bool mpr_reached( const mpr_state &s, const gjk_vertex &v4, const vec3 &n ) {
        const fp64 d4  = dot( v4.w, n );
        fp64       gap = d4 - dot( s.v[1].w, n );
        const fp64 g2  = d4 - dot( s.v[2].w, n );
        const fp64 g3  = d4 - dot( s.v[3].w, n );
        gap            = g2 < gap ? g2 : gap;
        gap            = g3 < gap ? g3 : gap;
        const fp64 tol = mpr_relative_tolerance * ( d4 > 0 ? d4 : -d4 );
        return gap <= ( tol > s.eps ? tol : s.eps );
      }

      // Finds a portal: three support points whose triangle the ray from the interior point v[0]
      // towards the origin crosses (the first phase of MPR).
      inline mpr_found mpr_discover( const gjk_shape &a, const gjk_shape &b, mpr_state &s ) {
        s.iterations    = 0;
        s.v[0].a        = a.position;
        s.v[0].b        = b.position;
        s.v[0].w        = a.position - b.position;
        const fp64 size = len( a.position ) + len( b.position ) + 1; // the scale of the coordinates
        s.eps           = 64 * DBL_EPSILON * size;
        const bool centred = len( s.v[0].w ) <= s.eps;
        if( centred ) {
          // The centres coincide, so the origin is inside: a nearby point serves as the interior
          // point, unless A - B has no extent towards it.
          s.v[0].w = vec3( 16 * s.eps, 0, 0 );
        }

        vec3 n = -s.v[0].w;
        s.v[1] = mpr_support( a, b, n );
        if( dot( s.v[1].w, n ) <= 0 ) {
          s.flat_normal = vec3( 1, 0, 0 );
          return centred ? mpr_flat : mpr_apart;
        }
        n = cross( s.v[0].w, s.v[1].w );
        if( len( n ) <= s.eps * len( s.v[1].w - s.v[0].w ) ) {
          return mpr_on_ray; // v[0], the origin and v[1] are in line, v[1] beyond the origin
        }
        s.v[2] = mpr_support( a, b, n );
        // Within rounding of the plane counts as nothing beyond it, or A - B without volume (a
        // point and a segment) could pass for a portal on rounding errors.
        if( dot( s.v[2].w, n ) <= s.eps * len( n ) ) {
          // Nothing beyond the plane through v[0], v[1] and the origin: the origin is outside,
          // unless A - B is flat in that plane.
          const gjk_vertex o = mpr_support( a, b, -n );
          s.flat_normal      = mpr_unit( n );
          return dot( o.w, -n ) <= s.eps * len( n ) && dot( s.v[2].w, n ) >= -s.eps * len( n ) ?
                   mpr_flat :
                   mpr_apart;
        }
        n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        if( dot( n, s.v[0].w ) > 0 ) {
          const gjk_vertex t = s.v[1];
          s.v[1]             = s.v[2];
          s.v[2]             = t;
          n                  = -n;
        }
        for( ;; ) {
          if( s.iterations == mpr_max_iterations ) {
            s.flat_normal = mpr_unit( n );
            return mpr_flat; // no portal found: rounding, let GJK decide
          }
          ++s.iterations;
          s.v[3] = mpr_support( a, b, n );
          if( dot( s.v[3].w, n ) <= s.eps * len( n ) ) {
            return mpr_apart;
          }
          if( dot( cross( s.v[1].w, s.v[3].w ), s.v[0].w ) < 0 ) {
            s.v[2] = s.v[3]; // the origin is outside the face v0, v1, v3
          } else if( dot( cross( s.v[3].w, s.v[2].w ), s.v[0].w ) < 0 ) {
            s.v[1] = s.v[3]; // the origin is outside the face v0, v3, v2
          } else {
            return mpr_portal;
          }
          n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        }
      }

      // The answer when MPR can't decide (A - B without volume): GJK's.
      inline bool mpr_fallback( const gjk_shape &a, const gjk_shape &b ) {
        gjk_shape ca   = a;
        gjk_shape cb   = b;
        ca.core.radius = 0;
        cb.core.radius = 0;
        return gjk( ca, cb, vec3( 0, 0, 0 ), a.core.radius + b.core.radius ).intersect;
      }

      // Whether the shapes intersect: refines the portal until the origin is on its inner side
      // (inside the tetrahedron with v[0]) or the support plane beyond it leaves the origin out.
      inline bool mpr_intersect( const gjk_shape &a, const gjk_shape &b ) {
        mpr_state       s;
        const mpr_found f = mpr_discover( a, b, s );
        if( f == mpr_apart ) {
          return false;
        }
        if( f == mpr_on_ray ) {
          return true;
        }
        if( f == mpr_flat ) {
          return mpr_fallback( a, b );
        }
        for( ;; ) {
          const vec3 n = mpr_portal_normal( s );
          if( dot( s.v[1].w, n ) >= 0 ) {
            return true; // the origin is inside the tetrahedron
          }
          if( s.iterations == mpr_max_iterations ) {
            return mpr_fallback( a, b );
          }
          ++s.iterations;
          const gjk_vertex v4 = mpr_support( a, b, n );
          if( dot( v4.w, n ) < 0 ) {
            return false; // the support plane leaves the origin outside
          }
          const fp64 l = len( n );
          if( l == 0 || mpr_reached( s, v4, n / l ) ) {
            return false; // the portal is on the boundary and the origin beyond it
          }
          mpr_expand( s, v4 );
        }
      }

      // The depth estimate and its points.
      struct mpr_run {
        bool   intersect;
        bool   converged;
        uint32 iterations;
        fp64   depth;   // along the normal, >= 0
        vec3   normal;  // length 1, from B towards A
        vec3   point_a; // A's and B's points: point_a - point_b == -normal * depth
        vec3   point_b;
      };

      // The result at the portal, which lies on the boundary of A - B: its plane is a supporting
      // plane there, so the depth is the origin's distance to it along its normal. The points
      // come from the point of the portal closest to the origin's projection onto it, as weights
      // of the corners, so they stay on their shapes; when the projection falls outside the
      // portal, point_a - point_b differs from normal * distance sideways by that much.
      inline mpr_run mpr_at_portal( const mpr_state &s, mpr_run r ) {
        const vec3 n = mpr_unit( mpr_portal_normal( s ) );
        r.depth      = dot( s.v[1].w, n );
        r.depth      = r.depth > 0 ? r.depth : 0;
        r.normal     = -n;
        gjk_vertex t[3];
        for( uint32 k = 0; k < 3; ++k ) {
          t[k]   = s.v[k + 1];
          t[k].w = s.v[k + 1].w - n * r.depth; // moved so that the projection is the origin
        }
        const gjk_sub w = gjk_triangle( t, 0, 1, 2 );
        r.point_a       = t[w.index[0]].a * w.weight[0];
        r.point_b       = t[w.index[0]].b * w.weight[0];
        for( uint32 k = 1; k < w.count; ++k ) {
          r.point_a += t[w.index[k]].a * w.weight[k];
          r.point_b += t[w.index[k]].b * w.weight[k];
        }
        return r;
      }

      // Whether the shapes intersect and, if they do, a depth: the portal the ray from the
      // interior point (the centres' difference) through the origin crosses is pushed out to the
      // boundary of A - B, and the depth is along its normal. An estimate: the least depth may be
      // along another direction.
      inline mpr_run mpr_penetration( const gjk_shape &a, const gjk_shape &b ) {
        mpr_run r;
        r.intersect  = false;
        r.converged  = true;
        r.iterations = 0;
        r.depth      = 0;
        r.normal     = vec3( 0, 0, 0 );
        r.point_a    = vec3( 0, 0, 0 );
        r.point_b    = vec3( 0, 0, 0 );

        mpr_state       s;
        const mpr_found f = mpr_discover( a, b, s );
        r.iterations      = s.iterations;
        if( f == mpr_apart ) {
          return r;
        }
        if( f == mpr_on_ray ) {
          r.intersect = true;
          r.depth     = len( s.v[1].w );
          r.normal    = -s.v[1].w / r.depth;
          r.point_a   = s.v[1].a;
          r.point_b   = s.v[1].b;
          return r;
        }
        if( f == mpr_flat ) {
          r.intersect = mpr_fallback( a, b );
          r.normal    = s.flat_normal; // no extent across it: no depth
          r.point_a   = a.position;
          r.point_b   = a.position;
          return r;
        }
        bool inside = false;
        for( ;; ) {
          const vec3 n = mpr_portal_normal( s );
          const fp64 l = len( n );
          if( !inside && dot( s.v[1].w, n ) >= 0 ) {
            inside = true; // from here on the portal only moves out to the boundary
          }
          if( s.iterations == mpr_max_iterations || l == 0 ) {
            r.converged = false;
            break;
          }
          ++s.iterations;
          const gjk_vertex v4 = mpr_support( a, b, n );
          if( !inside && dot( v4.w, n ) < 0 ) {
            r.iterations = s.iterations;
            return r; // apart
          }
          if( mpr_reached( s, v4, n / l ) ) {
            if( !inside ) {
              r.iterations = s.iterations;
              return r; // the boundary, with the origin beyond it
            }
            break;
          }
          mpr_expand( s, v4 );
        }
        r.intersect  = inside;
        r.iterations = s.iterations;
        if( !inside ) {
          r.intersect = mpr_fallback( a, b ); // undecided at the limit
          return r;
        }
        return mpr_at_portal( s, r );
      }

      // How MPR on the cores ended (mpr_core).
      enum mpr_core_end : uint32 {
        mpr_core_far    = 0, // the shapes, radii included, are apart
        mpr_core_inside = 1, // the cores overlap: s.v[0..3] holds the origin
        mpr_core_near   = 2, // the cores are apart but maybe within the radii, or MPR couldn't
                             // decide (flat A - B, the origin on its ray, the iteration limit)
      };

      // MPR on the cores, what the MPR-first queries start with. seed holds the support points
      // found (never the interior point v[0], which is not one), to start GJK from when near.
      struct mpr_core_run {
        mpr_core_end end;
        uint32       iterations;
        uint32       seeds;
        mpr_state    s;
        gjk_vertex   seed[4];
      };

      // Whether support value h in direction n (any length) proves the shapes apart: below
      // minus the radii, compared in squares.
      inline bool mpr_far( fp64 h, const vec3 &n, fp64 radius ) {
        return h < 0 && h * h > radius * radius * dot( n, n );
      }

      // Ends a core run: the support points v[1 .. last] become GJK's seeds, then *v if given.
      inline const mpr_core_run &mpr_core_finish(
        mpr_core_run &r, mpr_core_end end, uint32 last, const gjk_vertex *v
      ) {
        r.end = end;
        for( uint32 k = 1; k <= last; ++k ) {
          r.seed[r.seeds++] = r.s.v[k];
        }
        if( v != nullptr ) {
          r.seed[r.seeds++] = *v;
        }
        r.iterations = r.s.iterations;
        return r;
      }

      // Ends a core run at support point v in direction n, which shows the origin outside the
      // cores: far if it proves the shapes apart, else near.
      inline const mpr_core_run &mpr_core_outside(
        mpr_core_run &r, const gjk_vertex &v, const vec3 &n, uint32 last, fp64 radius
      ) {
        const mpr_core_end end = mpr_far( dot( v.w, n ), n, radius ) ? mpr_core_far : mpr_core_near;
        return mpr_core_finish( r, end, last, &v );
      }

      // MPR's portal discovery and refinement on the cores a and b (prepared with radius 0),
      // where every time the origin turns out to lie outside the cores, the support point that
      // shows it is tested against the radii: far when it proves the shapes apart, near when it
      // doesn't. radius is the sum of the shapes' radii.
      inline mpr_core_run mpr_core( const gjk_shape &a, const gjk_shape &b, fp64 radius ) {
        mpr_core_run r;
        r.seeds            = 0;
        mpr_state &s       = r.s;
        s.iterations       = 0;
        s.v[0].a           = a.position;
        s.v[0].b           = b.position;
        s.v[0].w           = a.position - b.position;
        const fp64 size    = len( a.position ) + len( b.position ) + 1;
        s.eps              = 64 * DBL_EPSILON * size;
        const bool centred = len( s.v[0].w ) <= s.eps;
        if( centred ) {
          s.v[0].w = vec3( 16 * s.eps, 0, 0 ); // a nearby interior point
        }

        // Discovery, as mpr_discover.
        vec3 n = -s.v[0].w;
        s.v[1] = mpr_support( a, b, n );
        if( dot( s.v[1].w, n ) <= 0 ) {
          if( centred ) {
            return mpr_core_finish( r, mpr_core_near, 1, nullptr ); // no extent towards it: flat
          }
          return mpr_core_outside( r, s.v[1], n, 0, radius );
        }
        n = cross( s.v[0].w, s.v[1].w );
        if( len( n ) <= s.eps * len( s.v[1].w - s.v[0].w ) ) {
          return mpr_core_finish( r, mpr_core_near, 1, nullptr ); // the origin on the ray: GJK
                                                                  // decides
        }
        s.v[2] = mpr_support( a, b, n );
        // Within rounding of the plane counts as nothing beyond it: A - B without volume
        // (two points, a point and a segment, flat cores) would otherwise send the portal search
        // round on rounding errors until the iteration limit. A support value that small is
        // never far, so GJK decides.
        if( dot( s.v[2].w, n ) <= s.eps * len( n ) ) {
          const gjk_vertex o = mpr_support( a, b, -n );
          if( dot( o.w, -n ) <= s.eps * len( n ) && dot( s.v[2].w, n ) >= -s.eps * len( n ) ) {
            return mpr_core_finish( r, mpr_core_near, 2, nullptr ); // flat in that plane
          }
          return mpr_core_outside( r, s.v[2], n, 1, radius );
        }
        n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        if( dot( n, s.v[0].w ) > 0 ) {
          const gjk_vertex t = s.v[1];
          s.v[1]             = s.v[2];
          s.v[2]             = t;
          n                  = -n;
        }
        for( ;; ) {
          if( s.iterations == mpr_max_iterations ) {
            return mpr_core_finish( r, mpr_core_near, 2, nullptr );
          }
          ++s.iterations;
          s.v[3] = mpr_support( a, b, n );
          if( dot( s.v[3].w, n ) <= s.eps * len( n ) ) {
            return mpr_core_outside( r, s.v[3], n, 2, radius );
          }
          if( dot( cross( s.v[1].w, s.v[3].w ), s.v[0].w ) < 0 ) {
            s.v[2] = s.v[3];
          } else if( dot( cross( s.v[3].w, s.v[2].w ), s.v[0].w ) < 0 ) {
            s.v[1] = s.v[3];
          } else {
            break; // a portal
          }
          n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
        }

        // Refinement, as mpr_intersect.
        for( ;; ) {
          n = mpr_portal_normal( s );
          if( dot( s.v[1].w, n ) >= 0 ) {
            // EPA needs a tetrahedron with volume. When A - B is flat (two crossing segments
            // with one centre), the interior point was moved a hair off its plane and the
            // tetrahedron is flat to rounding: GJK decides, and hands EPA its own simplex.
            if( dot( s.v[1].w - s.v[0].w, n ) <= 64 * s.eps * len( n ) ) {
              return mpr_core_finish( r, mpr_core_near, 3, nullptr );
            }
            return mpr_core_finish( r, mpr_core_inside, 0, nullptr );
          }
          if( s.iterations == mpr_max_iterations ) {
            return mpr_core_finish( r, mpr_core_near, 3, nullptr );
          }
          ++s.iterations;
          const gjk_vertex v4 = mpr_support( a, b, n );
          const fp64       l  = len( n );
          if( dot( v4.w, n ) < 0 || l == 0 || mpr_reached( s, v4, n / l ) ) {
            return mpr_core_outside( r, v4, n, 3, radius ); // the support plane, or the boundary,
                                                            // leaves it out
          }
          mpr_expand( s, v4 );
        }
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction
    ) {
      const shape              ma  = helpers::contact_shape( a, margin );
      const shape              mb  = helpers::contact_shape( b, margin );
      const helpers::gjk_shape sa  = helpers::gjk_prepare( ma );
      const helpers::gjk_shape sb  = helpers::gjk_prepare( mb );
      const helpers::gjk_run   run = helpers::gjk( sa, sb, direction, -1.0 );
      const fp64               ra  = ma.core.radius;
      const fp64               rb  = mb.core.radius;

      contact_res res;
      res.converged      = run.converged;
      res.chosen_normal  = false;
      res.mpr_iterations = 0;
      res.gjk_iterations = run.iterations;
      res.epa_iterations = 0;
      fp64 core          = 0; // the cores' distance, minus their depth when they overlap
      vec3 pa            = run.point_a;
      vec3 pb            = run.point_b;
      if( !run.deep ) {
        core       = len( run.v );
        res.normal = run.v / core;
      } else {
        vec3 hint = direction;
        if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
          hint = a.position - b.position;
        }
        const helpers::epa_res e = helpers::epa( sa, sb, run, hint, scratch );
        res.converged            = res.converged && e.converged;
        res.chosen_normal        = !e.volume;
        res.epa_iterations       = e.iterations;
        core                     = -e.depth;
        res.normal               = e.normal;
        pa                       = e.point_a;
        pb                       = e.point_b;
      }
      res.point_a  = pa - res.normal * ra;
      res.point_b  = pb + res.normal * rb;
      res.distance = core - ( ra + rb );
      res.status =
        !run.deep ? ( res.distance > 0 ? contact_separated : contact_shallow ) : contact_deep;
      return res;
    }

    inline contact_res contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction
    ) {
      const shape              ma = helpers::contact_shape( a, margin );
      const shape              mb = helpers::contact_shape( b, margin );
      const helpers::gjk_shape sa = helpers::gjk_prepare( ma );
      const helpers::gjk_shape sb = helpers::gjk_prepare( mb );
      const fp64               ra = ma.core.radius;
      const fp64               rb = mb.core.radius;

      contact_res res;
      res.status         = contact_separated;
      res.converged      = true;
      res.chosen_normal  = false;
      res.gjk_iterations = 0;
      res.epa_iterations = 0;
      res.distance       = 0;
      res.point_a        = vec3( 0, 0, 0 );
      res.point_b        = vec3( 0, 0, 0 );
      res.normal         = vec3( 0, 0, 0 );

      const helpers::mpr_core_run m = helpers::mpr_core( sa, sb, ra + rb );
      res.mpr_iterations            = m.iterations;
      if( m.end == helpers::mpr_core_far ) {
        return res;
      }
      helpers::gjk_run run;
      if( m.end == helpers::mpr_core_inside ) {
        // MPR's tetrahedron holds the origin: all EPA needs to start.
        run.deep       = true;
        run.intersect  = true;
        run.converged  = true;
        run.iterations = 0;
        run.v          = vec3( 0, 0, 0 );
        run.point_a    = vec3( 0, 0, 0 );
        run.point_b    = vec3( 0, 0, 0 );
        run.count      = 4;
        for( uint32 k = 0; k < 4; ++k ) {
          run.simplex[k] = m.s.v[k];
        }
      } else {
        // Near: GJK's intersect mode first, which stops as soon as the shapes are known apart;
        // only when they intersect does it go on to the cores' distance, from that run's simplex.
        const helpers::gjk_run first = helpers::gjk_seeded( sa, sb, m.seed, m.seeds, ra + rb, 0 );
        res.gjk_iterations           = first.iterations;
        res.converged                = first.converged;
        if( !first.intersect ) {
          return res;
        }
        run = first.deep ?
                first :
                helpers::gjk_seeded( sa, sb, first.simplex, first.count, -1.0, first.iterations );
        res.gjk_iterations = run.iterations;
        res.converged      = run.converged;
      }

      fp64 core = 0; // the cores' distance, minus their depth when they overlap
      vec3 pa   = run.point_a;
      vec3 pb   = run.point_b;
      if( !run.deep ) {
        core = len( run.v );
        if( core > ra + rb ) {
          return res; // apart after all, within rounding of the radii
        }
        res.normal = run.v / core;
      } else {
        vec3 hint = direction;
        if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
          hint = a.position - b.position;
        }
        const helpers::epa_res e = helpers::epa( sa, sb, run, hint, scratch );
        res.converged            = res.converged && e.converged;
        res.chosen_normal        = !e.volume;
        res.epa_iterations       = e.iterations;
        core                     = -e.depth;
        res.normal               = e.normal;
        pa                       = e.point_a;
        pb                       = e.point_b;
      }
      res.point_a  = pa - res.normal * ra;
      res.point_b  = pb + res.normal * rb;
      res.distance = core - ( ra + rb );
      res.status   = run.deep ? contact_deep : contact_shallow;
      return res;
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    // A triangle mesh that approximates a shape, for drawing (debug rendering). It is in the
    // core's local space: draw it with the placed shape's rotation and position. Positions and
    // normals are floats, as renderers want them.
    struct debug_mesh {
      col::slice<vec3f>  positions;
      col::slice<vec3f>  normals; // length 1, one per position
      col::slice<uint32> indices; // three per triangle, counter-clockwise seen from outside
    };

    // Builds the mesh by sampling the support function: the vertices of a sphere mesh are
    // directions, each maps to the shape's furthest point in it, and the sphere's triangles are
    // kept. The sphere starts as an octahedron, so every local axis is sampled, and is split
    // evenly, a level at a time, until the shape's point at every edge's middle direction lies
    // within max_error of the segment between its ends' points. Points that land on the same spot
    // are merged, so a box's corners collapse their triangles onto its faces. Flat faces with a
    // curved rim (discs, ellipses, the caps of cylinders and frustums without rounding) are
    // rebuilt as a fan from their centre over their rim points. Smooth parts get the sampling
    // direction as their normal, sharp ones (edges, corners, flat faces) the face normal.
    //
    // max_error is in the shape's units and must be above 0. max_triangles caps the sphere mesh,
    // so the mesh may stay coarser than max_error. The mesh goes to `out`; the work memory to
    // `scratch`, which may be the same arena.
    //
    // Memory, with T = max_triangles (or 128, the fewest it starts from, if that is more): the
    // mesh has at most T triangles, and `out` gets at most 84 * T + 256 bytes (every corner a
    // vertex of its own); shared vertices make it about 28 bytes per triangle. An unrounded hull's
    // mesh is its faces: at most 36 bytes per entry of its face lists, plus 256. `scratch`, as
    // measured: about 35 KB at least (its lists grow in 4 KB blocks), then up to about 200
    // bytes per triangle of T when the error makes it refine to the budget.
    debug_mesh make_debug_mesh(
      const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
      uint32 max_triangles = 1 << 16
    );

  } // namespace geometric
} // namespace styx

#include <utility>

namespace styx {
  namespace geometric {
    namespace helpers {

      // No vertex: a vertex with no output vertex yet, the end of a list, nothing found.
      constexpr uint32 dm_none = 0xFFFFFFFFu;

      struct dm_tri {
        uint32 v[3]; // counter-clockwise seen from outside
      };

      inline uint64 dm_edge_key( uint32 a, uint32 b ) {
        return a < b ? ( uint64( a ) << 32 ) | b : ( uint64( b ) << 32 ) | a;
      }

      // Distance from p to the segment from a to b.
      inline fp64 dm_segment_distance( const vec3 &p, const vec3 &a, const vec3 &b ) {
        vec3 ab = b - a;
        fp64 l2 = len_sqr( ab );
        fp64 t  = 0;
        if( l2 > 0 ) {
          t = dot( p - a, ab ) / l2;
          t = t < 0 ? 0 : ( t > 1 ? 1 : t );
        }
        return len( p - ( a + ab * t ) );
      }

      // Distance from p to the triangle a, b, c.
      inline fp64 dm_triangle_distance(
        const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c
      ) {
        vec3 n  = cross( b - a, c - a );
        fp64 n2 = len_sqr( n );
        if(
          n2 > 0 && dot( cross( b - a, p - a ), n ) >= 0 && dot( cross( c - b, p - b ), n ) >= 0 &&
          dot( cross( a - c, p - c ), n ) >= 0
        ) {
          return fabs( dot( p - a, n ) ) / sqrt( n2 );
        }
        fp64 ab = dm_segment_distance( p, a, b );
        fp64 bc = dm_segment_distance( p, b, c );
        fp64 ca = dm_segment_distance( p, c, a );
        fp64 m  = ab < bc ? ab : bc;
        return m < ca ? m : ca;
      }

      // The sphere mesh being refined: its vertices' directions (length 1) and the shape's
      // support points for them, and each split edge's midpoint vertex.
      struct dm_sphere {
        const shape_core             *core;
        col::block_array<vec3>        dirs;
        col::block_array<vec3>        pts;
        col::hash_map<uint64, uint32> mids;

        dm_sphere( const shape_core &c, mem::arena_ref a )
        : core( &c ), dirs( a ), pts( a ), mids( a ) {}

        uint32 add( const vec3 &d ) {
          dirs.push( d );
          pts.push( support( *core, d ) );
          return uint32( dirs.count - 1 );
        }

        // How far the shape's point at the edge's middle direction lies from the triangle of
        // the edge and its third corner c. The edge is as good as the better of its two
        // triangles: on the diagonal of a flat strip (a capsule's tube) the point lands on the
        // other triangle.
        fp64 edge_error( uint32 a, uint32 b, uint32 c ) const {
          vec3 p = support( *core, norm( dirs[a] + dirs[b] ) );
          return dm_triangle_distance( p, pts[a], pts[b], pts[c] );
        }

        // The edge's midpoint vertex, made the first time it is asked for.
        uint32 split( uint32 a, uint32 b ) {
          uint64 key = dm_edge_key( a, b );
          if( uint32 *m = mids.find( key ) ) {
            return *m;
          }
          uint32 m = add( norm( dirs[a] + dirs[b] ) );
          mids.insert( key, m );
          return m;
        }
      };

      // The 8 triangles of an octahedron: its vertices are the six axis directions, so every
      // level of splitting keeps them, and every face whose normal is a local axis (a box's) is
      // sampled straight along its normal.
      inline void dm_octahedron( dm_sphere &s, col::block_array<dm_tri> &tris ) {
        s.add( vec3( 1, 0, 0 ) );
        s.add( vec3( -1, 0, 0 ) );
        s.add( vec3( 0, 1, 0 ) );
        s.add( vec3( 0, -1, 0 ) );
        s.add( vec3( 0, 0, 1 ) );
        s.add( vec3( 0, 0, -1 ) );
        // clang-format off
        const uint32 f[8][3] = {
          { 0, 2, 4 }, { 4, 2, 1 }, { 1, 2, 5 }, { 5, 2, 0 },
          { 4, 3, 0 }, { 1, 3, 4 }, { 5, 3, 1 }, { 0, 3, 5 },
        };
        // clang-format on
        for( int i = 0; i < 8; ++i ) {
          dm_tri t = { { f[i][0], f[i][1], f[i][2] } };
          vec3   a = s.dirs[t.v[0]], b = s.dirs[t.v[1]], c = s.dirs[t.v[2]];
          if( dot( cross( b - a, c - a ), a + b + c ) < 0 ) {
            t.v[1] = f[i][2];
            t.v[2] = f[i][1];
          }
          tris.push( t );
        }
      }

      // Whether some edge of the mesh is further than max_error from the shape.
      inline bool dm_too_coarse(
        const dm_sphere &s, const col::block_array<dm_tri> &tris, fp64 max_error,
        mem::arena_ref scratch
      ) {
        col::hash_map<uint64, fp64> best( scratch, 2 * tris.count );
        for( std::size_t i = 0; i < tris.count; ++i ) {
          const dm_tri &t = tris[i];
          for( int e = 0; e < 3; ++e ) {
            uint32 a = t.v[e], b = t.v[( e + 1 ) % 3], c = t.v[( e + 2 ) % 3];
            fp64   x = s.edge_error( a, b, c );
            uint64 k = dm_edge_key( a, b );
            if( fp64 *old = best.find( k ) ) {
              *old = x < *old ? x : *old;
            } else {
              best.insert( k, x );
            }
          }
        }
        for( std::size_t i = 0; i < tris.count; ++i ) {
          const dm_tri &t = tris[i];
          for( int e = 0; e < 3; ++e ) {
            if( *best.find( dm_edge_key( t.v[e], t.v[( e + 1 ) % 3] ) ) > max_error ) {
              return true;
            }
          }
        }
        return false;
      }

      // Splits every triangle of `in` into 4 in `out`, at its edges' midpoints.
      inline void dm_split_all(
        dm_sphere &s, const col::block_array<dm_tri> &in, col::block_array<dm_tri> &out
      ) {
        for( std::size_t i = 0; i < in.count; ++i ) {
          const dm_tri &t  = in[i];
          uint32        v0 = t.v[0], v1 = t.v[1], v2 = t.v[2];
          uint32        m0 = s.split( v0, v1 ), m1 = s.split( v1, v2 ), m2 = s.split( v2, v0 );
          out.push( dm_tri{ { v0, m0, m2 } } );
          out.push( dm_tri{ { m0, v1, m1 } } );
          out.push( dm_tri{ { m2, m1, v2 } } );
          out.push( dm_tri{ { m0, m1, m2 } } );
        }
      }

      // The key of grid cell ( x, y, z ). Different cells may share a key; the merge checks the
      // distance anyway, so that only costs time.
      inline uint64 dm_cell_key( int64 x, int64 y, int64 z ) {
        return uint64( x ) * 0x9E3779B97F4A7C15ull ^ uint64( y ) * 0xC2B2AE3D27D4EB4Full ^
               uint64( z ) * 0x165667B19E3779F9ull;
      }

      inline vec3f dm_float( const vec3 &a ) {
        return vec3f( fp32( a.x ), fp32( a.y ), fp32( a.z ) );
      }

      // How a kind is sampled. Most start from an octahedron. The ones built round the y axis use
      // a latitude and longitude grid round y: discs, ellipses, cylinders and frustums have a flat
      // face bounded by a curve, and on a sphere whose rings don't line up every ring above such
      // a face lands on its rim and the triangles between them cross. On the grid every ring has
      // the same azimuths, so the rings nest; without rounding they land on the same rim points
      // and their triangles collapse in the merge, leaving the pole's fan: the face. A segment
      // (a capsule) gains too: its tube needs rings, not the octahedron's even density.
      enum dm_start : uint32 { dm_start_octahedron = 0, dm_start_grid = 1 };

      inline dm_start dm_start_for( const shape_core &core ) {
        switch( core.type ) {
          case shape_segment:
          case shape_disc:
          case shape_ellipse:
          case shape_cylinder:
          case shape_frustum: {
            return dm_start_grid;
          } break;
          default: {
            return dm_start_octahedron;
          } break;
        }
      }

      // 4 * 2^k unit vectors round the y axis, from +x towards +z, made by halving (no
      // trigonometry: the same bits on every machine).
      inline vec3 *dm_azimuths( int k, mem::arena_ref scratch ) {
        std::size_t n = 4;
        vec3       *c = scratch.push_array<vec3>( n );
        c[0]          = vec3( 1, 0, 0 );
        c[1]          = vec3( 0, 0, 1 );
        c[2]          = vec3( -1, 0, 0 );
        c[3]          = vec3( 0, 0, -1 );
        for( int l = 0; l < k; ++l ) {
          vec3 *d = scratch.push_array<vec3>( 2 * n );
          for( std::size_t i = 0; i < n; ++i ) {
            d[2 * i]     = c[i];
            d[2 * i + 1] = norm( c[i] + c[( i + 1 ) % n] );
          }
          c = d;
          n *= 2;
        }
        return c;
      }

      // 2 * 2^k + 1 elevations from straight down to straight up, as ( cos, sin, 0 ), by halving.
      inline vec3 *dm_elevations( int k, mem::arena_ref scratch ) {
        std::size_t n = 3;
        vec3       *e = scratch.push_array<vec3>( n );
        e[0]          = vec3( 0, -1, 0 );
        e[1]          = vec3( 1, 0, 0 );
        e[2]          = vec3( 0, 1, 0 );
        for( int l = 0; l < k; ++l ) {
          vec3 *d = scratch.push_array<vec3>( 2 * n - 1 );
          for( std::size_t i = 0; i + 1 < n; ++i ) {
            d[2 * i]     = e[i];
            d[2 * i + 1] = norm( e[i] + e[i + 1] );
          }
          d[2 * n - 2] = e[n - 1];
          e            = d;
          n            = 2 * n - 1;
        }
        return e;
      }

      inline vec3 dm_grid_dir( const vec3 &azimuth, const vec3 &elevation ) {
        return norm( vec3( elevation.x * azimuth.x, elevation.y, elevation.x * azimuth.z ) );
      }

      struct dm_grid_errors {
        fp64 around; // the worst edge along a ring
        fp64 up;     // the worst edge between rings
      };

      // How far the shape's points at the middles of the grid's edges lie from the edges.
      inline dm_grid_errors dm_grid_error(
        const shape_core &core, int ka, int ke, mem::arena_ref scratch
      ) {
        const vec3    *az  = dm_azimuths( ka, scratch );
        const vec3    *az2 = dm_azimuths( ka + 1, scratch );
        const vec3    *el  = dm_elevations( ke, scratch );
        const vec3    *el2 = dm_elevations( ke + 1, scratch );
        std::size_t    na = std::size_t( 4 ) << ka, ne = ( std::size_t( 2 ) << ke ) + 1;
        dm_grid_errors r = { 0, 0 };
        for( std::size_t j = 0; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            vec3 a = support( core, dm_grid_dir( az[i], el[j] ) );
            if( j > 0 ) {
              vec3 b   = support( core, dm_grid_dir( az[( i + 1 ) % na], el[j] ) );
              vec3 p   = support( core, dm_grid_dir( az2[2 * i + 1], el[j] ) );
              fp64 x   = dm_segment_distance( p, a, b );
              r.around = x > r.around ? x : r.around;
            }
            vec3 b = support( core, dm_grid_dir( az[i], el[j + 1] ) );
            vec3 p = support( core, dm_grid_dir( az[i], el2[2 * j + 1] ) );
            fp64 x = dm_segment_distance( p, a, b );
            r.up   = x > r.up ? x : r.up;
          }
        }
        return r;
      }

      // Adds a triangle of sphere vertices, turned to face outwards; none if two are the same.
      inline void dm_push_outward(
        const dm_sphere &s, col::block_array<dm_tri> &tris, uint32 a, uint32 b, uint32 c
      ) {
        if( a == b || b == c || a == c ) {
          return;
        }
        vec3 p = s.dirs[a], q = s.dirs[b], r = s.dirs[c];
        if( dot( cross( q - p, r - p ), p + q + r ) < 0 ) {
          std::swap( b, c );
        }
        tris.push( dm_tri{ { a, b, c } } );
      }

      // The grid with 4 * 2^ka azimuths and 2 * 2^ke elevation steps; the poles are one vertex
      // each.
      inline void dm_grid(
        dm_sphere &s, col::block_array<dm_tri> &tris, int ka, int ke, mem::arena_ref scratch
      ) {
        const vec3 *az = dm_azimuths( ka, scratch );
        const vec3 *el = dm_elevations( ke, scratch );
        std::size_t na = std::size_t( 4 ) << ka, ne = ( std::size_t( 2 ) << ke ) + 1;
        uint32      south = s.add( vec3( 0, -1, 0 ) );
        uint32      first = uint32( s.dirs.count );
        for( std::size_t j = 1; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            s.add( dm_grid_dir( az[i], el[j] ) );
          }
        }
        uint32 north = s.add( vec3( 0, 1, 0 ) );
        for( std::size_t j = 0; j + 1 < ne; ++j ) {
          for( std::size_t i = 0; i < na; ++i ) {
            std::size_t i1 = ( i + 1 ) % na;
            uint32      a  = j == 0 ? south : uint32( first + ( j - 1 ) * na + i );
            uint32      b  = j == 0 ? south : uint32( first + ( j - 1 ) * na + i1 );
            uint32      c  = j + 2 == ne ? north : uint32( first + j * na + i1 );
            uint32      d  = j + 2 == ne ? north : uint32( first + j * na + i );
            dm_push_outward( s, tris, a, b, c );
            dm_push_outward( s, tris, a, c, d );
          }
        }
      }

      // The mesh being written, in scratch memory: positions, normals and indices.
      struct dm_out {
        col::fixed_array<vec3f>  pos;
        col::fixed_array<vec3f>  nor;
        col::fixed_array<uint32> idx;

        dm_out( mem::arena_ref a, std::size_t max_vertices )
        : pos( a, max_vertices ), nor( a, max_vertices ), idx( a, max_vertices ) {}

        uint32 vertex( const vec3 &p, const vec3 &n ) {
          pos.push( dm_float( p ) );
          nor.push( dm_float( n ) );
          return uint32( pos.count - 1 );
        }
      };

      // Merges the sphere's support points that lie within a tolerance of each other, keeps the
      // triangles that stay triangles and face outwards, and writes the mesh to `out`.
      inline debug_mesh dm_build(
        const dm_sphere &s, const col::block_array<dm_tri> &tris, mem::arena_ref out,
        mem::arena_ref scratch
      ) {
        std::size_t nv     = s.dirs.count;
        fp64        extent = 0;
        for( std::size_t i = 0; i < nv; ++i ) {
          fp64 l = len( s.pts[i] );
          extent = l > extent ? l : extent;
        }
        fp64 tol = extent > 0 ? extent * 1e-9 : 1;

        // Merge on a grid of cells tol wide: a point joins the first earlier point within tol in
        // its cell or a neighbouring one, in index order, so the result is the same every time.
        uint32                       *rep  = scratch.push_array<uint32>( nv );
        uint32                       *next = scratch.push_array<uint32>( nv );
        uint32                       *mult = scratch.push_array_zeroed<uint32>( nv );
        col::hash_map<uint64, uint32> cells( scratch, nv );
        for( std::size_t i = 0; i < nv; ++i ) {
          const vec3 &p     = s.pts[i];
          int64       cx    = int64( std::floor( p.x / tol ) );
          int64       cy    = int64( std::floor( p.y / tol ) );
          int64       cz    = int64( std::floor( p.z / tol ) );
          uint32      found = dm_none;
          for( int64 dx = -1; dx <= 1 && found == dm_none; ++dx ) {
            for( int64 dy = -1; dy <= 1 && found == dm_none; ++dy ) {
              for( int64 dz = -1; dz <= 1 && found == dm_none; ++dz ) {
                uint32 *head = cells.find( dm_cell_key( cx + dx, cy + dy, cz + dz ) );
                for( uint32 j = head ? *head : dm_none; j != dm_none; j = next[j] ) {
                  if( len( s.pts[j] - p ) <= tol ) {
                    found = j;
                    break;
                  }
                }
              }
            }
          }
          if( found != dm_none ) {
            rep[i] = found;
          } else {
            rep[i]       = uint32( i );
            uint64  key  = dm_cell_key( cx, cy, cz );
            uint32 *head = cells.find( key );
            if( head ) {
              next[i] = *head;
              *head   = uint32( i );
            } else {
              next[i] = dm_none;
              cells.insert( key, uint32( i ) );
            }
          }
          ++mult[rep[i]];
        }

        std::size_t nt = tris.count;
        dm_out      o( scratch, 3 * nt );
        uint32     *shared = scratch.push_array<uint32>( nv );
        for( std::size_t i = 0; i < nv; ++i ) {
          shared[i] = dm_none;
        }

        // A corner whose point came from one direction only, and whose direction is close to the
        // face's normal, lies on a smooth part: it shares a vertex with its direction as normal.
        // Other corners (merged points: edges and corners of the shape, points on flat faces) get
        // a vertex of their own with the face's normal.
        const fp64 smooth_cos = 0.866; // within 30 degrees
        for( std::size_t i = 0; i < nt; ++i ) {
          const dm_tri &t    = tris[i];
          uint32        r[3] = { rep[t.v[0]], rep[t.v[1]], rep[t.v[2]] };
          if( r[0] == r[1] || r[1] == r[2] || r[0] == r[2] ) {
            continue;
          }
          vec3 a  = s.pts[r[0]];
          vec3 n  = cross( s.pts[r[1]] - a, s.pts[r[2]] - a );
          fp64 nl = len( n );
          if( nl <= 1e-12 * extent * extent ) {
            continue;
          }
          if( dot( n, s.dirs[t.v[0]] + s.dirs[t.v[1]] + s.dirs[t.v[2]] ) <= 0 ) {
            continue; // facing inwards: the support function had a tie here
          }
          vec3 fn = n / nl;
          for( int c = 0; c < 3; ++c ) {
            uint32 v = r[c];
            if( mult[v] == 1 && dot( s.dirs[v], fn ) > smooth_cos ) {
              if( shared[v] == dm_none ) {
                shared[v] = o.vertex( s.pts[v], s.dirs[v] );
              }
              o.idx.push( shared[v] );
            } else {
              o.idx.push( o.vertex( s.pts[v], fn ) );
            }
          }
        }

        debug_mesh m;
        m.positions = { out.push_array( o.pos.data, o.pos.count ), o.pos.count };
        m.normals   = { out.push_array( o.nor.data, o.nor.count ), o.nor.count };
        m.indices   = { out.push_array( o.idx.data, o.idx.count ), o.idx.count };
        return m;
      }

      // An unrounded hull with faces needs no sampling: each face as a fan of triangles, with
      // the face's normal.
      inline debug_mesh dm_hull_faces( const hull_data &h, mem::arena_ref out ) {
        uint32  nv  = h.face_first[h.face_count];
        uint32  nt  = nv - 2 * h.face_count;
        vec3f  *pos = out.push_array<vec3f>( nv );
        vec3f  *nor = out.push_array<vec3f>( nv );
        uint32 *idx = out.push_array<uint32>( 3 * nt );
        uint32  t   = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          uint32 b = h.face_first[f], e = h.face_first[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            uint32 v = h.face_vertices[k];
            pos[k]   = dm_float( vec3( h.x[v], h.y[v], h.z[v] ) );
            nor[k]   = dm_float( h.normals[f] );
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            idx[t++] = b;
            idx[t++] = k;
            idx[t++] = k + 1;
          }
        }
        debug_mesh m;
        m.positions = { pos, nv };
        m.normals   = { nor, nv };
        m.indices   = { idx, std::size_t( t ) };
        return m;
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline debug_mesh make_debug_mesh(
      const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
      uint32 max_triangles
    ) {
      if( core.type == shape_hull && core.radius == 0 && core.params.hull.data->face_count > 0 ) {
        return helpers::dm_hull_faces( *core.params.hull.data, out );
      }

      const int max_levels = 12;

      helpers::dm_sphere                s( core, scratch );
      col::block_array<helpers::dm_tri> tris( scratch );
      if( helpers::dm_start_for( core ) == helpers::dm_start_grid ) {
        // From 8 azimuths and 4 elevation steps, double whichever direction is too coarse while
        // the grid fits the budget.
        int ka = 1, ke = 1;
        for( int level = 0; level < max_levels; ++level ) {
          helpers::dm_grid_errors e      = helpers::dm_grid_error( core, ka, ke, scratch );
          int                     ka2    = ka + ( e.around > max_error ? 1 : 0 );
          int                     ke2    = ke + ( e.up > max_error ? 1 : 0 );
          uint64                  needed = ( uint64( 4 ) << ka2 ) * ( uint64( 4 ) << ke2 );
          if( ( ka2 == ka && ke2 == ke ) || needed > max_triangles ) {
            break;
          }
          ka = ka2;
          ke = ke2;
        }
        helpers::dm_grid( s, tris, ka, ke, scratch );
      } else {
        // Two levels always (128 triangles), so every side of the shape is sampled; then a level
        // at a time while some edge is further than max_error from the shape and the next level
        // fits the budget.
        const int forced_levels = 2;
        helpers::dm_octahedron( s, tris );
        for( int level = 0; level < max_levels; ++level ) {
          if(
            level >= forced_levels && ( 4 * tris.count > max_triangles ||
                                        !helpers::dm_too_coarse( s, tris, max_error, scratch ) )
          ) {
            break;
          }
          col::block_array<helpers::dm_tri> next( scratch );
          helpers::dm_split_all( s, tris, next );
          tris = std::move( next );
        }
      }
      return helpers::dm_build( s, tris, out, scratch );
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {
    // Minkowski portal refinement (MPR, Snethen's XenoCollide), an alternative to GJK and EPA.
    // It casts a ray in A - B from an interior point (the difference of the shapes' positions)
    // towards the origin and refines a triangle of support points, the portal, that the ray
    // crosses. It works on the whole shapes, radii included, needs no memory, and answers
    // whether they intersect; the penetration query also pushes the portal out to the boundary
    // for a depth along that ray.
    //
    // That depth is an estimate: the least depth (what gjk_epa_contact() finds with EPA) may be
    // along another direction, so it is at least the true depth. It suits shapes whose positions
    // are near their middles, where the ray points roughly the right way. When A - B has no volume
    // (flat cores without radius) MPR can't cast its ray and GJK answers instead.

    struct penetration_res {
      bool   intersect;
      bool   converged;  // false: stopped at the iteration limit
      uint32 iterations; // support pairs fetched, besides the first three
      fp64   distance;   // minus the depth along the normal; 0 when apart
      vec3   point_a;    // A's and B's points where the ray meets the boundary, each on its
      vec3   point_b;    // shape and its supporting plane; point_a - point_b matches normal *
                         // distance along the normal, not sideways (the ray isn't the normal)
      vec3 normal;       // length 1, from B towards A: moving A by -distance * normal makes them
                         // touch along it (0 when apart)
    };

    // Whether two shapes touch or overlap, by MPR on the whole shapes, radii included: exact,
    // with no other algorithm except for flat differences (GJK). Against intersect(), measured
    // on the thesis's shapes and on volume cores with radii 0.15 to 0.4 (explorations/collision,
    // hybrid.cpp, v3): with no or small radii it is about 6 ns faster when the shapes are apart
    // and up to 16% faster where many pairs come within the radii (156 against 181 ns); with
    // large radii intersect() is about twice as fast for shapes mostly apart (58 against 114
    // ns) and up to three times near contact (66 against 200), though mpr_intersect won one
    // row of overlapping shapes by 22%. Prefer it for shapes with small or no radii.
    bool            mpr_intersect( const shape &a, const shape &b );
    penetration_res mpr_penetration( const shape &a, const shape &b );

    // Whether two shapes touch or overlap, radii included: the default intersection test. MPR
    // runs on the cores and adds the radii in one comparison, at the support point that shows
    // the origin outside the cores; when that doesn't prove the shapes apart (the cores within
    // the radii, flat cores, the origin on MPR's ray), GJK's intersect mode decides, started
    // from MPR's support points. Faster than gjk_intersect() in most cases and than
    // mpr_intersect() for shapes with large radii (the numbers are at mpr_intersect);
    // gjk_intersect() wins for overlapping shapes with large radii, where it stops as soon as
    // the cores come within the radii.
    bool intersect( const shape &a, const shape &b );
  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline bool mpr_intersect( const shape &a, const shape &b ) {
      return helpers::mpr_intersect( helpers::mpr_prepare( a ), helpers::mpr_prepare( b ) );
    }

    inline bool intersect( const shape &a, const shape &b ) {
      const helpers::gjk_shape    sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape    sb = helpers::gjk_prepare( b );
      const fp64                  r  = a.core.radius + b.core.radius;
      const helpers::mpr_core_run m  = helpers::mpr_core( sa, sb, r );
      if( m.end != helpers::mpr_core_near ) {
        return m.end == helpers::mpr_core_inside;
      }
      return helpers::gjk_seeded( sa, sb, m.seed, m.seeds, r, 0 ).intersect;
    }

    inline penetration_res mpr_penetration( const shape &a, const shape &b ) {
      const helpers::mpr_run r =
        helpers::mpr_penetration( helpers::mpr_prepare( a ), helpers::mpr_prepare( b ) );
      penetration_res p;
      p.intersect  = r.intersect;
      p.converged  = r.converged;
      p.iterations = r.iterations;
      p.distance   = -r.depth;
      p.point_a    = r.point_a;
      p.point_b    = r.point_b;
      p.normal     = r.normal;
      return p;
    }

  } // namespace geometric
} // namespace styx

namespace styx {
  namespace geometric {

    inline vec3 barycentric( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c ) {
      fp64 abc = 1 / dot( a, cross( b, c ) );
      fp64 bcp = dot( b, cross( c, p ) );
      fp64 cap = dot( c, cross( a, p ) );
      fp64 abp = dot( a, cross( b, p ) );
      fp64 u   = bcp * abc;
      fp64 v   = cap * abc;
      fp64 w   = abp * abc;
      return vec3( u, v, w );
    }

    inline vec3 maxsupport( const vec3 &dir, const vec3 &sup1, const vec3 &sup2 ) {
      return dot( dir, sup1 ) > dot( dir, sup2 ) ? sup1 : sup2;
    }

    // Result of line_triangle_test. point and barycentric are only meaningful when hit is true
    // (otherwise they are 0).
    struct line_triangle_res {
      bool hit;         // the line crosses the triangle
      vec3 point;       // the intersection point
      vec3 barycentric; // the point's barycentric coordinates for ( a, b, c )
    };

    // Intersection of the line through p with direction d and the triangle a, b, c.
    inline line_triangle_res line_triangle_test(
      const vec3 &p, const vec3 &d, const vec3 &a, const vec3 &b, const vec3 &c
    ) {
      line_triangle_res res;
      res.hit         = false;
      res.point       = vec3( 0, 0, 0 );
      res.barycentric = vec3( 0, 0, 0 );

      vec3 ab = b - a;
      vec3 ac = c - a;
      vec3 n  = cross( d, ac );
      fp64 g  = dot( ab, n );
      if( close( g, 0.0 ) ) {
        return res; // line parallel to the triangle
      }
      fp64 f = 1.0 / g;
      vec3 s = p - a;
      fp64 u = f * dot( s, n );
      if( u < 0.0 || u > 1.0 ) {
        return res;
      }
      vec3 q = cross( s, ab );
      fp64 v = f * dot( d, q );
      if( v < 0.0 || ( u + v ) > 1.0 ) {
        return res;
      }
      fp64 t          = f * dot( ac, q );
      res.hit         = true;
      res.point       = p + d * t;
      res.barycentric = vec3( 1 - u - v, u, v );
      return res;
    }
  } // namespace geometric
} // namespace styx

#if defined( STYX_GEOMETRIC_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_GEOMETRIC_CONTRACT_OFF
#endif

