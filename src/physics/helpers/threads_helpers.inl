#pragma once

#include "../../threads/pool.h"

// How many threads a loop of a step is worth.

namespace styx {
  namespace physics {
    namespace helpers {
      // Loops of less than so many threads' worth are done by the caller alone: calling the others
      // and waiting for them costs more than they save.
      constexpr uint32 least_shares = 4;

      // How many bodies a thread should have at least in a short loop: some tenths of a microsecond
      // of work.
      constexpr uint32 least_bodies = 64;

      // How many new bodies: 0.15 us each at the least.
      constexpr uint32 least_added = 16;

      // How many pairs of bodies, where each only has its boxes compared.
      constexpr uint32 least_checks = 64;

      // At most the pool's, and no more than leaves each `least` things to do. 1 without a pool.
      inline uint32 threads_for( const thr::worker *me, uint32 count, uint32 least ) {
        const uint32 worth = count / least;
        const uint32 most  = me != nullptr ? me->of->threads : 1;
        if( worth < least_shares || most < 2 ) {
          return 1;
        }
        return worth < most ? worth : most;
      }

      // How many things a thread takes at a time: a part each.
      inline uint32 piece_for( uint32 count, uint32 threads ) {
        return ( count + threads - 1 ) / threads;
      }

      // A part of a solver's step: do_pass( work, pass, from, to ) for the things from `first` on.
      template <class W, class P> struct shared_part {
        const W *work;
        uint32   first;
        P        pass;
      };

      template <class W, class P>
      inline void do_part( void *data, uint32 from, uint32 to, thr::worker & ) {
        const shared_part<W, P> &p = *static_cast<const shared_part<W, P> *>( data );
        do_pass( *p.work, p.pass, p.first + from, p.first + to );
      }

      // A pass whose parts have nothing to do with each other, on so many threads.
      template <class W, class P>
      inline void run_on( uint32 threads, const W &s, P pass, uint32 from, uint32 to ) {
        if( threads < 2 ) {
          do_pass( s, pass, from, to );
          return;
        }
        const shared_part<W, P> part = { &s, from, pass };
        thr::run_pieces(
          *s.threads, do_part<W, P>, part, to - from, piece_for( to - from, threads ), threads
        );
      }

      // The same on as many as it is worth, each with `least` things to do or more.
      template <class W, class P>
      inline void run_pass( const W &s, P pass, uint32 from, uint32 to, uint32 least ) {
        run_on( threads_for( s.threads, to - from, least ), s, pass, from, to );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
