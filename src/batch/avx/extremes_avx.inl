#pragma once

// direction_extremes at the avx level and up (also v3 and v4, the same lanes) (namespace
// styx::batch::avx, not part of the API): from how many points the blocks with a search beat the
// one pass with index lanes, for 7 pairs on vec3 points (Quickhull's extremes) and for 13 pairs on
// separate x, y and z arrays (a hull's start table); and from how many points furthest_along's
// chains beat its max-then-search. Measured on Zen 5, clang, 2026-12-14, over distinct point sets
// with each call waiting on the last one's answer, as a build or a support query does. std::size_t(
// -1 ): never.

namespace styx {
  namespace batch {
    namespace avx {
      struct extremes_level {
        static constexpr std::size_t blocks_from_7  = 1600;
        static constexpr std::size_t blocks_from_13 = std::size_t( -1 );
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr std::size_t chains_from = 8;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. 8 floats a register: it loses at 80 points and
        // gains from 96, so the crossover between (clang and MSVC, 2026-12-19,
        // explorations/mixed_precision).
        static constexpr std::size_t filtered_from = 88;
        // furthest_along on vec3s: from 64 points at avx and v3 and at v4 with 8 points a register
        // (2026-12-18, the support_scan exploration).
        static constexpr std::size_t chains_aos_from = 64;
      };
    } // namespace avx

    namespace helpers {
      using extremes_level = avx::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
