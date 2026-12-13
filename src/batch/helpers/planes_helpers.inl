#pragma once

// Operations of points against planes (namespace styx::batch::helpers, not part of the API),
// written once over the level's lanes.

namespace styx {
  namespace batch {
    namespace helpers {

      // lanes::width points at a time against every plane in turn; each lane keeps its largest
      // distance and that plane's number (as a double) by compare and select, so the first plane
      // wins a tie, as a scalar loop with d > most does.
      STYX_FORCE_INLINE void furthest_planes(
        const fp64 *xyz, std::size_t stride, std::size_t n, const fp64 *nx, const fp64 *ny,
        const fp64 *nz, const fp64 *no, std::size_t m, fp64 floor, uint32 *plane, fp64 *distance
      ) {
        const lanes::reg one = lanes::set1( 1 ), none = lanes::set1( fp64( m ) );
        for( std::size_t i = 0; i < n; i += lanes::width ) {
          const std::size_t count = n - i < lanes::width ? n - i : lanes::width;
          lanes::reg        x, y, z;
          lanes::load_strided( xyz, stride, i, n, x, y, z );
          lanes::reg most = lanes::set1( floor ), best = none, k_lanes = lanes::zero();
          for( std::size_t k = 0; k < m; ++k ) {
            const lanes::reg d = lanes::sub(
              lanes::add(
                lanes::add(
                  lanes::mul( lanes::set1( nx[k] ), x ), lanes::mul( lanes::set1( ny[k] ), y )
                ),
                lanes::mul( lanes::set1( nz[k] ), z )
              ),
              lanes::set1( no[k] )
            );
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
