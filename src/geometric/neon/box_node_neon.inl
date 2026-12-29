#pragma once

// A box against a node's eight on ARM64 (helpers/box_tree_helpers.inl).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const axis_boxf &b ) {
        const uint32     lane_bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t each         = vld1q_u32( lane_bits );
        uint32           bits         = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          uint32x4_t r = each;
          for( uint32 k = 0; k < 3; ++k ) {
            r = vandq_u32(
              r, vcleq_f32( vld1q_f32( n.lower[k] + half ), vdupq_n_f32( b.upper.a[k] ) )
            );
            r = vandq_u32(
              r, vcgeq_f32( vld1q_f32( n.upper[k] + half ), vdupq_n_f32( b.lower.a[k] ) )
            );
          }
          bits |= uint32( vaddvq_u32( r ) ) << half;
        }
        return bits;
      }

      // Which of the node's boxes the path meets at `until` or before, as bits, and when.
      STYX_FORCE_INLINE uint32
        boxes_passed( const box_node &n, const box_path &p, fp32 until, fp32 *time ) {
        const uint32     lane_bits[4] = { 1, 2, 4, 8 };
        const uint32x4_t each         = vld1q_u32( lane_bits );
        uint32           bits         = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          float32x4_t enter = vdupq_n_f32( 0 ), leave = vdupq_n_f32( until );
          for( uint32 k = 0; k < 3; ++k ) {
            if( !p.goes[k] ) {
              continue;
            }
            const bool  up    = p.to_enter[k] > 0;
            const fp32 *first = up ? n.lower[k] : n.upper[k], *last = up ? n.upper[k] : n.lower[k];
            const fp32  front    = up ? p.from.upper.a[k] : p.from.lower.a[k];
            const fp32  back     = up ? p.from.lower.a[k] : p.from.upper.a[k];
            const float32x4_t in = vmulq_f32(
              vsubq_f32( vld1q_f32( first + half ), vdupq_n_f32( front ) ),
              vdupq_n_f32( p.to_enter[k] )
            );
            const float32x4_t out = vmulq_f32(
              vsubq_f32( vld1q_f32( last + half ), vdupq_n_f32( back ) ),
              vdupq_n_f32( p.to_leave[k] )
            );
            enter = vmaxq_f32( in, enter );
            leave = vminq_f32( out, leave );
          }
          vst1q_f32( time + half, enter );
          bits |= uint32( vaddvq_u32( vandq_u32( each, vcleq_f32( enter, leave ) ) ) ) << half;
        }
        return bits & boxes_met( n, p.over );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
