#pragma once

// vec2f and vec3f operations whose result keeps +0 in the lanes past the vector (z and w for N = 2,
// w for N = 3), for the avx code (namespace styx::avx, not part of the API).
//
// At v4 each is one operation under a zeroing write mask. Below v4 the padding is cleared with an
// and with the lane mask: on the scalar operand for sums and differences (bcast_keep), on the
// result for products, quotients and sgn. MSVC loads that mask constant inside the loops, so the
// and lands on the vector's chain; the write mask has no constant (explorations/avx_float, MSVC v4
// chained v * s 0.65 -> 0.27 ns, sgn 0.45 -> 0.19). An and after the op and then a masked move
// gains nothing: MSVC doesn't fold the move into the op. The bits are the same at every level.

namespace styx {
  namespace avx {

    template <int N> inline __m128 lanes_mask_ps() {
      static_assert( N == 2 || N == 3, "keep_ps: N is 2 (vec2f) or 3 (vec3f)" );
      if constexpr( N == 2 ) {
        return helpers::mask_xy_ps();
      } else {
        return helpers::mask_xyz_ps();
      }
    }

#if defined( VECMATH_HAS_AVX512 )
    template <int N> constexpr __mmask8 lanes_k = static_cast<__mmask8>( ( 1 << N ) - 1 );
#endif

    // o in the vector's lanes. Below v4 masked here, so the plain sum or difference keeps +0 in the
    // padding (0 + 0, 0 - 0); at v4 the masked op clears it.
    template <int N> inline __m128 bcast_keep( fp32 o ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_set1_ps( o );
#else
      return _mm_and_ps( _mm_set1_ps( o ), lanes_mask_ps<N>() );
#endif
    }

    // a + b and a - b, one of them from bcast_keep.
    template <int N> inline __m128 add_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_add_ps( lanes_k<N>, a, b );
#else
      return _mm_add_ps( a, b );
#endif
    }
    template <int N> inline __m128 sub_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_sub_ps( lanes_k<N>, a, b );
#else
      return _mm_sub_ps( a, b );
#endif
    }

    // a b and a / b: the padding would be 0 o (-0 or NaN), 0 / o or 0 / 0.
    template <int N> inline __m128 mul_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_mul_ps( lanes_k<N>, a, b );
#else
      return _mm_and_ps( _mm_mul_ps( a, b ), lanes_mask_ps<N>() );
#endif
    }
    template <int N> inline __m128 div_keep( const __m128 &a, const __m128 &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm_maskz_div_ps( lanes_k<N>, a, b );
#else
      return _mm_and_ps( _mm_div_ps( a, b ), lanes_mask_ps<N>() );
#endif
    }

    // ( a & signs ) | ones: 1 with a's sign in the vector's lanes, +0 past them. At v4 one ternary
    // logic op (imm 0xEA = ( A & B ) | C).
    template <int N> inline __m128 sgn_keep( const __m128 &a ) {
      __m128 signs;
      __m128 ones;
      if constexpr( N == 2 ) {
        signs = helpers::signs_xy_ps();
        ones  = helpers::ones_xy_ps();
      } else {
        signs = helpers::signs_xyz_ps();
        ones  = helpers::ones_xyz_ps();
      }
#if defined( VECMATH_HAS_AVX512 )
      return _mm_castsi128_ps( _mm_ternarylogic_epi32(
        _mm_castps_si128( a ), _mm_castps_si128( signs ), _mm_castps_si128( ones ), 0xEA
      ) );
#else
      return _mm_or_ps( _mm_and_ps( a, signs ), ones );
#endif
    }

  } // namespace avx
} // namespace styx
