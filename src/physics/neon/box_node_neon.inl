#pragma once

// A box against a node's eight on ARM64 (helpers/box_tree_helpers.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const geometric::axis_boxf &b ) {
        const uint32     lane_bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t each         = vld1q_u32( lane_bits );
        uint32           bits         = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          uint32x4_t r = each;
          for( uint32 k = 0; k < 3; ++k ) {
            r = vandq_u32(
              r, vcleq_f32( vld1q_f32( n.lower[k] + half ), vdupq_n_f32( b.upper[k] ) )
            );
            r = vandq_u32(
              r, vcgeq_f32( vld1q_f32( n.upper[k] + half ), vdupq_n_f32( b.lower[k] ) )
            );
          }
          bits |= uint32( vaddvq_u32( r ) ) << half;
        }
        return bits;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
