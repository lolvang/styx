#pragma once

// A box against a node's eight without SIMD (helpers/box_tree_helpers.inl).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const axis_boxf &b ) {
        uint32 bits = 0;
        for( uint32 i = 0; i < 8; ++i ) {
          bool meet = true;
          for( uint32 k = 0; k < 3; ++k ) {
            meet = meet & ( n.lower[k][i] <= b.upper.a[k] ) & ( n.upper[k][i] >= b.lower.a[k] );
          }
          bits |= meet ? 1u << i : 0;
        }
        return bits;
      }

      // Which of the node's boxes the path meets at `until` or before, as bits, and when.
      STYX_FORCE_INLINE uint32
        boxes_passed( const box_node &n, const box_path &p, fp32 until, fp32 *time ) {
        uint32 bits = boxes_met( n, p.over );
        for( uint32 i = 0; i < 8; ++i ) {
          fp32 enter = 0, leave = until;
          for( uint32 k = 0; k < 3; ++k ) {
            if( !p.goes[k] ) {
              continue;
            }
            const bool up    = p.to_enter[k] > 0;
            const fp32 first = up ? n.lower[k][i] : n.upper[k][i];
            const fp32 last  = up ? n.upper[k][i] : n.lower[k][i];
            const fp32 front = up ? p.from.upper.a[k] : p.from.lower.a[k];
            const fp32 back  = up ? p.from.lower.a[k] : p.from.upper.a[k];
            const fp32 in    = ( first - front ) * p.to_enter[k];
            const fp32 out   = ( last - back ) * p.to_leave[k];
            enter            = in > enter ? in : enter;
            leave            = out < leave ? out : leave;
          }
          time[i] = enter;
          bits &= enter <= leave ? ~0u : ~( 1u << i );
        }
        return bits;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
