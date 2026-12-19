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
        // in fp64 beats the widened scan on average. Timed as a float hull's support in contact
        // queries, each support waiting on the last, one float: it gains from 128 points with
        // clang and at every size with MSVC (0.5 to 0.75 of the time), so averaged over both it
        // breaks even at 32 and gains from 48 (2026-12-19, explorations/hull_climb).
        static constexpr std::size_t filtered_from = 40;
        // furthest_along on vec3s: not measured, as the arrays.
        static constexpr std::size_t chains_aos_from = 12;
      };
    } // namespace scalar

    namespace helpers {
      using extremes_level = scalar::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
