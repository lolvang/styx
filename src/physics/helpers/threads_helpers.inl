#pragma once

#include "../../threads/pool.h"

// How many threads a loop of a step is worth.

namespace styx {
  namespace physics {
    namespace helpers {
      // Loops of less than so many threads' worth are done by the caller alone: calling the others
      // and waiting for them costs more than they save.
      constexpr uint32 least_shares = 4;

      // At most the pool's, and no more than leaves each `least` things to do. 1 without a pool.
      inline uint32 threads_for( const thr::worker *me, uint32 count, uint32 least ) {
        const uint32 worth = count / least;
        const uint32 most  = me != nullptr ? me->of->threads : 1;
        return worth < least_shares || most < 2 ? 1 : worth < most ? worth : most;
      }

      // How many things a thread takes at a time: a part each.
      inline uint32 piece_for( uint32 count, uint32 threads ) {
        return ( count + threads - 1 ) / threads;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
