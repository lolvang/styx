#pragma once

// direction_extremes at the avx level and up (also v3 and v4, the same lanes) (namespace
// styx::batch::avx, not part of the API): from how many points the blocks with a search beat the
// one pass with index lanes, for 7 and for 13 pairs (measured on Zen 5, clang; std::size_t( -1 ):
// never).

namespace styx {
  namespace batch {
    namespace avx {
      struct extremes_level {
        static constexpr std::size_t blocks_from_7  = 768;
        static constexpr std::size_t blocks_from_13 = std::size_t( -1 );
        // furthest_along: from how many points the chains beat the max-then-search.
        static constexpr std::size_t chains_from = 36;
      };
    } // namespace avx

    namespace helpers {
      using extremes_level = avx::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
