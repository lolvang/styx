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
    } // namespace helpers
  } // namespace geometric
} // namespace styx
