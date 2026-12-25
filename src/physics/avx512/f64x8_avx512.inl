#pragma once

// The solvers' eight lanes at v4 (helpers/wide.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct f64x8 {
        static constexpr uint32 width = 8;
        using mask                    = __mmask8;
        __m512d v;

        f64x8() = default;
        f64x8( __m512d a ) : v( a ) {}
        f64x8( fp64 a ) : v( _mm512_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x8 operator+( f64x8 a, f64x8 b ) { return _mm512_add_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator-( f64x8 a, f64x8 b ) { return _mm512_sub_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator*( f64x8 a, f64x8 b ) { return _mm512_mul_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 operator/( f64x8 a, f64x8 b ) { return _mm512_div_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 lower( f64x8 a, f64x8 b ) { return _mm512_min_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 higher( f64x8 a, f64x8 b ) { return _mm512_max_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x8 root( f64x8 a ) { return _mm512_sqrt_pd( a.v ); }
      STYX_FORCE_INLINE f64x8 size_of( f64x8 a ) { return _mm512_abs_pd( a.v ); }
      STYX_FORCE_INLINE f64x8 mul_add( f64x8 a, f64x8 b, f64x8 c ) {
        return _mm512_fmadd_pd( a.v, b.v, c.v );
      }
      STYX_FORCE_INLINE f64x8 mul_take( f64x8 a, f64x8 b, f64x8 c ) {
        return _mm512_fnmadd_pd( a.v, b.v, c.v );
      }
      STYX_FORCE_INLINE __mmask8 above( f64x8 a, f64x8 b ) {
        return _mm512_cmp_pd_mask( a.v, b.v, _CMP_GT_OQ );
      }
      STYX_FORCE_INLINE __mmask8 both( __mmask8 a, __mmask8 b ) { return __mmask8( a & b ); }
      STYX_FORCE_INLINE __mmask8 either( __mmask8 a, __mmask8 b ) { return __mmask8( a | b ); }
      STYX_FORCE_INLINE __mmask8 only_not( __mmask8 a, __mmask8 b ) { return __mmask8( a & ~b ); }
      STYX_FORCE_INLINE uint32   bits_of( __mmask8 m ) { return m; }
      STYX_FORCE_INLINE f64x8    pick( __mmask8 m, f64x8 a, f64x8 b ) {
        return _mm512_mask_blend_pd( m, b.v, a.v );
      }
      STYX_FORCE_INLINE f64x8 only( __mmask8 m, f64x8 a ) { return _mm512_maskz_mov_pd( m, a.v ); }

      // Two vectors in one register: p[i], then p[i + 4].
      STYX_FORCE_INLINE __m512d two_of( const fp64 *const *p, int i ) {
        return _mm512_insertf64x4(
          _mm512_castpd256_pd512( _mm256_loadu_pd( p[i] ) ), _mm256_loadu_pd( p[i + 4] ), 1
        );
      }
      // The rows ( a b ) and ( c d ) of a 4 x 4 transpose in both halves at once.
      STYX_FORCE_INLINE __m512d join_low( __m512d a, __m512d b ) {
        return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 0, 1, 8, 9, 4, 5, 12, 13 ), b );
      }
      STYX_FORCE_INLINE __m512d join_high( __m512d a, __m512d b ) {
        return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 2, 3, 10, 11, 6, 7, 14, 15 ), b );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x8 &x, f64x8 &y, f64x8 &z, f64x8 &w ) {
        const __m512d a = two_of( p, 0 ), b = two_of( p, 1 ), c = two_of( p, 2 ),
                      d   = two_of( p, 3 );
        const __m512d ab0 = _mm512_unpacklo_pd( a, b ), ab1 = _mm512_unpackhi_pd( a, b );
        const __m512d cd0 = _mm512_unpacklo_pd( c, d ), cd1 = _mm512_unpackhi_pd( c, d );
        x.v = join_low( ab0, cd0 );
        y.v = join_low( ab1, cd1 );
        z.v = join_high( ab0, cd0 );
        w.v = join_high( ab1, cd1 );
      }
      STYX_FORCE_INLINE void give4( fp64 *const *p, f64x8 x, f64x8 y, f64x8 z, f64x8 w ) {
        const __m512d xy0 = _mm512_unpacklo_pd( x.v, y.v ), xy1 = _mm512_unpackhi_pd( x.v, y.v );
        const __m512d zw0 = _mm512_unpacklo_pd( z.v, w.v ), zw1 = _mm512_unpackhi_pd( z.v, w.v );
        const __m512d out[4] = {
          join_low( xy0, zw0 ), join_low( xy1, zw1 ), join_high( xy0, zw0 ), join_high( xy1, zw1 )
        };
        for( int i = 0; i < 4; ++i ) {
          _mm256_storeu_pd( p[i], _mm512_castpd512_pd256( out[i] ) );
          _mm256_storeu_pd( p[i + 4], _mm512_extractf64x4_pd( out[i], 1 ) );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
