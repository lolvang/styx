#pragma once

// direction_extremes on ARM64 NEON (namespace styx::batch::neon, not part of the API):
// crossover thresholds between single-pass index-lane scans and block-max / search passes.
// NEON has 128-bit registers (2 doubles or 4 floats per register) with single-instruction bsl.

namespace styx {
  namespace batch {
    namespace neon {
      struct extremes_level {
        static constexpr usize blocks_from_7   = 2048;
        static constexpr usize blocks_from_13  = 512;
        static constexpr usize chains_from     = 8;
        static constexpr usize filtered_from   = 112;
        static constexpr usize chains_aos_from = 64;
      };
    } // namespace neon

    namespace helpers {
      using extremes_level = neon::extremes_level;
    } // namespace helpers
  } // namespace batch
} // namespace styx
