#pragma once

// direction_extremes at the scalar build (namespace styx::batch::scalar, not part of the API): from
// how many points the blocks with a search beat the one pass with index lanes, for 7 pairs on vec3
// points (Quickhull's extremes) and for 13 pairs on separate x, y and z arrays (a hull's start
// table); and from how many points furthest_along's chains beat its max-then-search. Measured on
// Zen 5, clang, 2026-12-14, over distinct point sets with each call waiting on the last one's
// answer, as a build or a support query does. std::size_t( -1 ): never.

namespace styx {
  namespace batch {
    namespace scalar {
      struct extremes_level {
        static constexpr std::size_t blocks_from_7  = 1280;
        static constexpr std::size_t blocks_from_13 = 768;
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr std::size_t chains_from = 12;
        // furthest_along on fp32 arrays with a bound: from how many points the fp32 filter decided
        // in fp64 beats the widened scan on average. One float: it gains from 16 points with clang
        // and, averaged over clang and MSVC, from 16 too (2026-12-19,
        // explorations/mixed_precision).
        static constexpr std::size_t filtered_from = 16;
        // furthest_along on vec3s: not measured, as the arrays.
        static constexpr std::size_t chains_aos_from = 12;
      };
    } // namespace scalar

    namespace helpers {
      using extremes_level = scalar::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
