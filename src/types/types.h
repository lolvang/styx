#pragma once
#include <cstdint>

// The number types every part of styx uses, in a layer of their own below all the others, so
// each part can include them without vecmath. USE_FAST_INTS makes the integers the fast types
// of at least their width instead of the exact ones.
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
} // namespace styx
