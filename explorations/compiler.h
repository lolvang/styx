// compiler.h: the compiler hints the timing explorations use, for clang/gcc and MSVC.
//
//   NOINL               keep a function out of line
//   NO_VECTORIZE        on the line before a loop: no vectorising or interleaving across its
//                       iterations (clang; MSVC only has no-vectorise, it may still unroll)
//   MEMORY_BARRIER()    the compiler may not move memory accesses across it (no instruction)
//   keep_value( x )     the compiler must produce x (clang/gcc: an empty asm reading x in a
//                       register; MSVC has no x64 inline asm: a volatile copy of its bytes)
//   LIKELY( c )         c, with a hint that it is usually true
//   POPCOUNT( u )       bits set in the unsigned u
//   CTZ( u )            the index of the lowest set bit of the 64-bit u (u != 0)
//
// A NOINL function whose name starts with kit_ is marked for study: the benchmark kit keeps its
// asm (tools/kit/asm.py).
#pragma once

#if defined( _MSC_VER ) && !defined( __clang__ )
#include <cstddef>
#include <intrin.h>
#define NOINL            __declspec( noinline )
#define NO_VECTORIZE     __pragma( loop( no_vector ) )
#define MEMORY_BARRIER() _ReadWriteBarrier()
#define LIKELY( c )      ( c )
#define POPCOUNT( u )    ( (int)__popcnt( (unsigned)( u ) ) )
#define CTZ( u )         ctz_msvc( (unsigned long long)( u ) )
inline int ctz_msvc( unsigned long long u ) {
  unsigned long i;
  _BitScanForward64( &i, u );
  return (int)i;
}
// A latency loop's own variable must be a local: MSVC passes an __m128 / __m256d parameter by
// reference and keeps it in memory, which puts a store and a load on the dependency chain.
template <class T> NOINL void keep_value( T x ) {
  static volatile unsigned char sink[sizeof( T )];
  const unsigned char          *bytes = (const unsigned char *)&x;
  for( std::size_t i = 0; i < sizeof( T ); ++i ) {
    sink[i] = bytes[i];
  }
}
#else
#define NOINL            __attribute__( ( noinline ) )
#define NO_VECTORIZE     _Pragma( "clang loop vectorize(disable) interleave(disable)" )
#define MEMORY_BARRIER() __asm__ __volatile__( "" ::: "memory" )
#define LIKELY( c )      __builtin_expect( !!( c ), 1 )
#define POPCOUNT( u )    __builtin_popcount( (unsigned)( u ) )
#define CTZ( u )         __builtin_ctzll( (unsigned long long)( u ) )
// The register class a floating-point value or vector lives in: NEON's on ARM64, else SSE's.
#if defined( __aarch64__ )
#define KEEP_VALUE_REGISTER "w"
#else
#define KEEP_VALUE_REGISTER "x"
#endif
template <class T> inline void keep_value( T x ) {
  __asm__ __volatile__( "" ::KEEP_VALUE_REGISTER( x ) );
}
#endif
