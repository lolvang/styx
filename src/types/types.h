#pragma once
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
