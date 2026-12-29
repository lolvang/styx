#pragma once

// A box against a node's eight from the avx level up (helpers/box_tree_helpers.inl).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Which of the node's boxes meet b, as bits. Never those of empty places.
      STYX_FORCE_INLINE uint32 boxes_met( const box_node &n, const axis_boxf &b ) {
        __m256 r = _mm256_castsi256_ps( _mm256_set1_epi32( -1 ) );
        for( uint32 k = 0; k < 3; ++k ) {
          const __m256 lower = _mm256_load_ps( n.lower[k] ), upper = _mm256_load_ps( n.upper[k] );
          r =
            _mm256_and_ps( r, _mm256_cmp_ps( lower, _mm256_set1_ps( b.upper.a[k] ), _CMP_LE_OQ ) );
          r =
            _mm256_and_ps( r, _mm256_cmp_ps( upper, _mm256_set1_ps( b.lower.a[k] ), _CMP_GE_OQ ) );
        }
        return uint32( _mm256_movemask_ps( r ) );
      }

      // Which of the node's boxes the path meets at `until` or before, as bits, and when.
      STYX_FORCE_INLINE uint32
        boxes_passed( const box_node &n, const box_path &p, fp32 until, fp32 *time ) {
        __m256 enter = _mm256_setzero_ps(), leave = _mm256_set1_ps( until );
        for( uint32 k = 0; k < 3; ++k ) {
          if( !p.goes[k] ) {
            continue;
          }
          const bool   up    = p.to_enter[k] > 0;
          const fp32  *first = up ? n.lower[k] : n.upper[k], *last = up ? n.upper[k] : n.lower[k];
          const fp32   front = up ? p.from.upper.a[k] : p.from.lower.a[k];
          const fp32   back  = up ? p.from.lower.a[k] : p.from.upper.a[k];
          const __m256 in    = _mm256_mul_ps(
            _mm256_sub_ps( _mm256_load_ps( first ), _mm256_set1_ps( front ) ),
            _mm256_set1_ps( p.to_enter[k] )
          );
          const __m256 out = _mm256_mul_ps(
            _mm256_sub_ps( _mm256_load_ps( last ), _mm256_set1_ps( back ) ),
            _mm256_set1_ps( p.to_leave[k] )
          );
          enter = _mm256_max_ps( in, enter );
          leave = _mm256_min_ps( out, leave );
        }
        _mm256_store_ps( time, enter );
        return boxes_met( n, p.over ) &
               uint32( _mm256_movemask_ps( _mm256_cmp_ps( enter, leave, _CMP_LE_OQ ) ) );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
