#pragma once

// Operations of points against planes (namespace styx::batch::helpers, not part of the API),
// written once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // A point's distance above plane k: ( nx x + ny y ) + nz z - no, unfused.
      STYX_FORCE_INLINE lanes::reg plane_distance(
        const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, fp64 nx, fp64 ny, fp64 nz,
        fp64 no
      ) {
        return lanes::sub(
          lanes::add(
            lanes::add( lanes::mul( lanes::set1( nx ), x ), lanes::mul( lanes::set1( ny ), y ) ),
            lanes::mul( lanes::set1( nz ), z )
          ),
          lanes::set1( no )
        );
      }

      // lanes::width points at a time against every plane in turn; each lane keeps its largest
      // distance and that plane's number (as a double) by compare and select, so the first plane
      // wins a tie, as a scalar loop with d > most does. With few_above, a first pass keeps only
      // the largest distance (emax), 8 planes at a time, and ends at the first 8 that a point is
      // above. The pass with the numbers starts there, so a group with no point above has none.
      STYX_FORCE_INLINE void furthest_planes(
        const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
        const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above
      ) {
        const lanes::reg one = lanes::set1( 1 ), none = lanes::set1( fp64( m ) ),
                         low = lanes::set1( floor );
        for( usize i = 0; i < n; i += lanes::width ) {
          const usize count = n - i < lanes::width ? n - i : lanes::width;
          lanes::reg  x, y, z;
          lanes::load_strided( xyz, stride, i, n, x, y, z );
          usize from = 0; // the planes before it have no point above
          while( few_above && from < m ) {
            const usize end = from + 8 < m ? from + 8 : m;
            lanes::reg  top = low;
            for( usize k = from; k < end; ++k ) {
              // the distance first: when it is NaN, emax gives the second
              top = lanes::emax( plane_distance( x, y, z, nx[k], ny[k], nz[k], no[k] ), top );
            }
            if( lanes::any( lanes::gt( top, low ) ) ) {
              break;
            }
            from = end;
          }
          lanes::reg most = low, best = none, k_lanes = lanes::set1( fp64( from ) );
          for( usize k = from; k < m; ++k ) {
            const lanes::reg  d      = plane_distance( x, y, z, nx[k], ny[k], nz[k], no[k] );
            const lanes::mask better = lanes::gt( d, most );
            most                     = lanes::select( better, d, most );
            best                     = lanes::select( better, k_lanes, best );
            k_lanes                  = lanes::add( k_lanes, one );
          }
          lanes::store( distance + i, count, most );
          lanes::store_u32( plane + i, count, best );
        }
      }
    } // namespace helpers
  } // namespace batch
} // namespace styx
