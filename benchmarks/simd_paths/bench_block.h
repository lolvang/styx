#pragma once
// One block of memory for all of a benchmark's buffers, 1 MB and aligned to 1 MB, handed out by
// a styx arena. Needs styx.h first.
//
// Where the heap puts buffers changes from run to run (ASLR), and on Zen 5 some placements are
// slower: in simd_paths, clang mat2f transpose and a*s took 15-25% longer in the runs where an
// input and the output lay in different 1 MB blocks, about 1 run in 3. In one aligned 1 MB block
// no two buffers are ever in different 1 MB blocks, and every run puts every buffer at the same
// address below 1 MB. The buffer arena aborts (STYX_MEM_FAIL) if the buffers need more than 1 MB.
#include <cstddef>

struct BenchBlock {
  static const std::size_t SIZE = std::size_t( 1 ) << 20;

  // 2 MB from the OS, so a 1 MB-aligned megabyte fits inside.
  styx::mem::fixed_arena  backing{ 2 * SIZE };
  styx::mem::buffer_arena arena{ backing.push_bytes( SIZE, SIZE ), SIZE };
};
