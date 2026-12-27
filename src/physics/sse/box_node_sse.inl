#pragma once

// A box against a node's eight at v1 and v2 (helpers/box_tree_helpers.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const geometric::axis_boxf &b ) {
        uint32 bits = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          __m128 r = _mm_castsi128_ps( _mm_set1_epi32( -1 ) );
          for( uint32 k = 0; k < 3; ++k ) {
            const __m128 lower = _mm_load_ps( n.lower[k] + half );
            const __m128 upper = _mm_load_ps( n.upper[k] + half );
            r                  = _mm_and_ps( r, _mm_cmple_ps( lower, _mm_set1_ps( b.upper[k] ) ) );
            r                  = _mm_and_ps( r, _mm_cmpge_ps( upper, _mm_set1_ps( b.lower[k] ) ) );
          }
          bits |= uint32( _mm_movemask_ps( r ) ) << half;
        }
        return bits;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
