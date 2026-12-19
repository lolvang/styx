#pragma once

// direction_extremes at v1 and v2 (namespace styx::batch::sse, not part of the API): from how many
// points the blocks with a search beat the one pass with index lanes, for 7 pairs on vec3 points
// (Quickhull's extremes) and for 13 pairs on separate x, y and z arrays (a hull's start table); and
// from how many points furthest_along's chains beat its max-then-search. Measured on Zen 5, clang,
// 2026-12-14, over distinct point sets with each call waiting on the last one's answer, as a build
// or a support query does. std::size_t( -1 ): never.

namespace styx {
  namespace batch {
    namespace sse {
      struct extremes_level {
        static constexpr std::size_t blocks_from_7  = 832;
        static constexpr std::size_t blocks_from_13 = 3072;
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr std::size_t chains_from = 8;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. 4 floats a register: it loses at 32 points and
        // gains from 48, so the crossover between (clang and MSVC, 2026-12-19,
        // explorations/mixed_precision).
        static constexpr std::size_t filtered_from = 40;
        // furthest_along on vec3s: never at v1 and v2: the search was faster up to 16,384 points
        // (2026-12-18, the support_scan exploration).
        static constexpr std::size_t chains_aos_from = std::size_t( -1 );
      };
    } // namespace sse

    namespace helpers {
      using extremes_level = sse::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
