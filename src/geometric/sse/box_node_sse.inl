#pragma once

// A box against a node's eight at v1 and v2 (helpers/box_tree_helpers.inl).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const axis_boxf &b ) {
        uint32 bits = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          __m128 r = _mm_castsi128_ps( _mm_set1_epi32( -1 ) );
          for( uint32 k = 0; k < 3; ++k ) {
            const __m128 lower = _mm_load_ps( n.lower[k] + half );
            const __m128 upper = _mm_load_ps( n.upper[k] + half );
            r = _mm_and_ps( r, _mm_cmple_ps( lower, _mm_set1_ps( b.upper.a[k] ) ) );
            r = _mm_and_ps( r, _mm_cmpge_ps( upper, _mm_set1_ps( b.lower.a[k] ) ) );
          }
          bits |= uint32( _mm_movemask_ps( r ) ) << half;
        }
        return bits;
      }

      // Which of the node's boxes the path meets at `until` or before, as bits, and when.
      STYX_FORCE_INLINE uint32
        boxes_passed( const box_node &n, const box_path &p, fp32 until, fp32 *time ) {
        uint32 bits = 0;
        for( uint32 half = 0; half < 8; half += 4 ) {
          __m128 enter = _mm_setzero_ps(), leave = _mm_set1_ps( until );
          for( uint32 k = 0; k < 3; ++k ) {
            if( !p.goes[k] ) {
              continue;
            }
            const bool   up    = p.to_enter[k] > 0;
            const fp32  *first = up ? n.lower[k] : n.upper[k], *last = up ? n.upper[k] : n.lower[k];
            const fp32   front = up ? p.from.upper.a[k] : p.from.lower.a[k];
            const fp32   back  = up ? p.from.lower.a[k] : p.from.upper.a[k];
            const __m128 in    = _mm_mul_ps(
              _mm_sub_ps( _mm_load_ps( first + half ), _mm_set1_ps( front ) ),
              _mm_set1_ps( p.to_enter[k] )
            );
            const __m128 out = _mm_mul_ps(
              _mm_sub_ps( _mm_load_ps( last + half ), _mm_set1_ps( back ) ),
              _mm_set1_ps( p.to_leave[k] )
            );
            enter = _mm_max_ps( in, enter );
            leave = _mm_min_ps( out, leave );
          }
          _mm_store_ps( time + half, enter );
          bits |= uint32( _mm_movemask_ps( _mm_cmple_ps( enter, leave ) ) ) << half;
        }
        return bits & boxes_met( n, p.over );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
