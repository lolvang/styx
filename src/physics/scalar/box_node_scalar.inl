#pragma once

// A box against a node's eight without SIMD (helpers/box_tree_helpers.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const geometric::axis_boxf &b ) {
        uint32 bits = 0;
        for( uint32 i = 0; i < 8; ++i ) {
          bool meet = true;
          for( uint32 k = 0; k < 3; ++k ) {
            meet = meet & ( n.lower[k][i] <= b.upper[k] ) & ( n.upper[k][i] >= b.lower[k] );
          }
          bits |= meet ? 1u << i : 0;
        }
        return bits;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
