#pragma once

// direction_extremes at the scalar build (namespace styx::batch::scalar, not part of the API): from
// how many points the blocks with a search beat the one pass with index lanes, for 7 and for 13
// pairs (measured on Zen 5, clang; std::size_t( -1 ): never).

namespace styx {
  namespace batch {
    namespace scalar {
      struct extremes_level {
        static constexpr std::size_t blocks_from_7  = std::size_t( -1 );
        static constexpr std::size_t blocks_from_13 = 768;
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr std::size_t chains_from = 8;
      };
    } // namespace scalar

    namespace helpers {
      using extremes_level = scalar::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
