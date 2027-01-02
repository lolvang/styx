#pragma once

// The largest or smallest value a lane has seen with its index, and the lowest index among the
// lanes that hold the largest (namespace styx::batch::helpers, not part of the API). L is the
// level's lanes, or wide_lanes; take_more also takes lanes_f.

namespace styx {
  namespace batch {
    namespace helpers {

      // v and its index at in the lanes where v is more, or less, than the best so far. Not where
      // it is as large: the first point that reached it stays.
      template <class L>
      STYX_FORCE_INLINE void take_more(
        const typename L::reg &v, const typename L::reg &at, typename L::reg &best,
        typename L::reg &best_at
      ) {
        const typename L::mask up = L::gt( v, best );
        best                      = L::select( up, v, best );
        best_at                   = L::select( up, at, best_at );
      }
      template <class L>
      STYX_FORCE_INLINE void take_less(
        const typename L::reg &v, const typename L::reg &at, typename L::reg &best,
        typename L::reg &best_at
      ) {
        const typename L::mask down = L::lt( v, best );
        best                        = L::select( down, v, best );
        best_at                     = L::select( down, at, best_at );
      }

      // The largest over every lane of C registers, in all lanes.
      template <class L, usize C>
      STYX_FORCE_INLINE typename L::reg top_of( const typename L::reg ( &best )[C] ) {
        typename L::reg top = best[0];
        for( usize c = 1; c < C; ++c ) {
          top = L::emax( top, best[c] );
        }
        return L::hmax( top );
      }

      // The lowest index among the lanes of C registers that hold the value top: 0 if none does,
      // only with NaN. Without a branch: which lane holds the largest is random, so testing them
      // one after another mispredicted, up to a quarter of a small hull's build.
      template <class L, usize C>
      STYX_FORCE_INLINE uint32 lowest_at(
        const typename L::reg *best, const typename L::reg *best_at, const typename L::reg &top
      ) {
        const typename L::reg big = L::set1( 4294967296.0 );
        typename L::reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
        for( usize c = 1; c < C; ++c ) {
          low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
        }
        return uint32( int64( L::first( L::hmin( low ) ) ) ); // big becomes 0
      }

    } // namespace helpers
  } // namespace batch
} // namespace styx
