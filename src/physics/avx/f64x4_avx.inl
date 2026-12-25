#pragma once

// The solvers' four lanes from the avx level up: one register (helpers/wide.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct f64x4 {
        static constexpr uint32 width = 4;
        using mask                    = __m256d;
        __m256d v;

        f64x4() = default;
        f64x4( __m256d a ) : v( a ) {}
        f64x4( fp64 a ) : v( _mm256_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( f64x4 a, f64x4 b ) { return _mm256_add_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator-( f64x4 a, f64x4 b ) { return _mm256_sub_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator*( f64x4 a, f64x4 b ) { return _mm256_mul_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 operator/( f64x4 a, f64x4 b ) { return _mm256_div_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 lower( f64x4 a, f64x4 b ) { return _mm256_min_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 higher( f64x4 a, f64x4 b ) { return _mm256_max_pd( a.v, b.v ); }
      STYX_FORCE_INLINE f64x4 root( f64x4 a ) { return _mm256_sqrt_pd( a.v ); }
      STYX_FORCE_INLINE f64x4 size_of( f64x4 a ) {
        return _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), a.v );
      }
      // a b + c and c - a b, fused where the level has it
      STYX_FORCE_INLINE f64x4 mul_add( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
        return _mm256_fmadd_pd( a.v, b.v, c.v );
#else
        return a * b + c;
#endif
      }
      STYX_FORCE_INLINE f64x4 mul_take( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
        return _mm256_fnmadd_pd( a.v, b.v, c.v );
#else
        return c - a * b;
#endif
      }
      STYX_FORCE_INLINE __m256d above( f64x4 a, f64x4 b ) {
        return _mm256_cmp_pd( a.v, b.v, _CMP_GT_OQ );
      }
      STYX_FORCE_INLINE __m256d both( __m256d a, __m256d b ) { return _mm256_and_pd( a, b ); }
      STYX_FORCE_INLINE __m256d either( __m256d a, __m256d b ) { return _mm256_or_pd( a, b ); }
      // a and not b
      STYX_FORCE_INLINE __m256d only_not( __m256d a, __m256d b ) {
        return _mm256_andnot_pd( b, a );
      }
      STYX_FORCE_INLINE uint32 bits_of( __m256d m ) { return uint32( _mm256_movemask_pd( m ) ); }
      STYX_FORCE_INLINE f64x4  pick( __m256d m, f64x4 a, f64x4 b ) {
        return _mm256_blendv_pd( b.v, a.v, m );
      }
      // a where the mask is set, else 0
      STYX_FORCE_INLINE f64x4 only( __m256d m, f64x4 a ) { return _mm256_and_pd( m, a.v ); }

      // Four doubles in a row, and the sum of the lanes.
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) { return _mm256_loadu_pd( p ); }
      STYX_FORCE_INLINE fp64  total_of( f64x4 a ) {
        const __m128d two =
          _mm_add_pd( _mm256_castpd256_pd128( a.v ), _mm256_extractf128_pd( a.v, 1 ) );
        return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
      }

      // The vectors at p[0..3], each as styx lays out a vec3 or a quat, turned into lanes.
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const __m256d a = _mm256_loadu_pd( p[0] ), b = _mm256_loadu_pd( p[1] );
        const __m256d c = _mm256_loadu_pd( p[2] ), d = _mm256_loadu_pd( p[3] );
        const __m256d ab0 = _mm256_unpacklo_pd( a, b ), ab1 = _mm256_unpackhi_pd( a, b );
        const __m256d cd0 = _mm256_unpacklo_pd( c, d ), cd1 = _mm256_unpackhi_pd( c, d );
        x.v = _mm256_permute2f128_pd( ab0, cd0, 0x20 );
        y.v = _mm256_permute2f128_pd( ab1, cd1, 0x20 );
        z.v = _mm256_permute2f128_pd( ab0, cd0, 0x31 );
        w.v = _mm256_permute2f128_pd( ab1, cd1, 0x31 );
      }
      // And back.
      STYX_FORCE_INLINE void give4( fp64 *const *p, f64x4 x, f64x4 y, f64x4 z, f64x4 w ) {
        const __m256d xy0 = _mm256_unpacklo_pd( x.v, y.v ), xy1 = _mm256_unpackhi_pd( x.v, y.v );
        const __m256d zw0 = _mm256_unpacklo_pd( z.v, w.v ), zw1 = _mm256_unpackhi_pd( z.v, w.v );
        _mm256_storeu_pd( p[0], _mm256_permute2f128_pd( xy0, zw0, 0x20 ) );
        _mm256_storeu_pd( p[1], _mm256_permute2f128_pd( xy1, zw1, 0x20 ) );
        _mm256_storeu_pd( p[2], _mm256_permute2f128_pd( xy0, zw0, 0x31 ) );
        _mm256_storeu_pd( p[3], _mm256_permute2f128_pd( xy1, zw1, 0x31 ) );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
