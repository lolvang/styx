#pragma once

// The solvers' four lanes at v1 and v2: two registers of two (helpers/wide.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          __m128d low, high;
        };
        __m128d low, high;

        f64x4() = default;
        f64x4( __m128d l, __m128d h ) : low( l ), high( h ) {}
        f64x4( fp64 a ) : low( _mm_set1_pd( a ) ), high( _mm_set1_pd( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_add_pd( a.low, b.low ), _mm_add_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_sub_pd( a.low, b.low ), _mm_sub_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_mul_pd( a.low, b.low ), _mm_mul_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_div_pd( a.low, b.low ), _mm_div_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_min_pd( a.low, b.low ), _mm_min_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        return f64x4( _mm_max_pd( a.low, b.low ), _mm_max_pd( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 root( const f64x4 &a ) {
        return f64x4( _mm_sqrt_pd( a.low ), _mm_sqrt_pd( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 size_of( const f64x4 &a ) {
        const __m128d sign = _mm_set1_pd( -0.0 );
        return f64x4( _mm_andnot_pd( sign, a.low ), _mm_andnot_pd( sign, a.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return a * b + c;
      }
      STYX_FORCE_INLINE f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return c - a * b;
      }
      STYX_FORCE_INLINE f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        return f64x4::mask{ _mm_cmpgt_pd( a.low, b.low ), _mm_cmpgt_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_and_pd( a.low, b.low ), _mm_and_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_or_pd( a.low, b.low ), _mm_or_pd( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ _mm_andnot_pd( b.low, a.low ), _mm_andnot_pd( b.high, a.high ) };
      }
      STYX_FORCE_INLINE uint32 bits_of( const f64x4::mask &m ) {
        return uint32( _mm_movemask_pd( m.low ) | _mm_movemask_pd( m.high ) << 2 );
      }
      STYX_FORCE_INLINE __m128d pick( __m128d m, __m128d a, __m128d b ) {
        return _mm_or_pd( _mm_and_pd( m, a ), _mm_andnot_pd( m, b ) );
      }
      STYX_FORCE_INLINE f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        return f64x4( pick( m.low, a.low, b.low ), pick( m.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        return f64x4( _mm_and_pd( m.low, a.low ), _mm_and_pd( m.high, a.high ) );
      }
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) {
        return f64x4( _mm_loadu_pd( p ), _mm_loadu_pd( p + 2 ) );
      }
      STYX_FORCE_INLINE fp64 total_of( const f64x4 &a ) {
        const __m128d two = _mm_add_pd( a.low, a.high );
        return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const __m128d a0 = _mm_loadu_pd( p[0] ), a1 = _mm_loadu_pd( p[0] + 2 );
        const __m128d b0 = _mm_loadu_pd( p[1] ), b1 = _mm_loadu_pd( p[1] + 2 );
        const __m128d c0 = _mm_loadu_pd( p[2] ), c1 = _mm_loadu_pd( p[2] + 2 );
        const __m128d d0 = _mm_loadu_pd( p[3] ), d1 = _mm_loadu_pd( p[3] + 2 );
        x = f64x4( _mm_unpacklo_pd( a0, b0 ), _mm_unpacklo_pd( c0, d0 ) );
        y = f64x4( _mm_unpackhi_pd( a0, b0 ), _mm_unpackhi_pd( c0, d0 ) );
        z = f64x4( _mm_unpacklo_pd( a1, b1 ), _mm_unpacklo_pd( c1, d1 ) );
        w = f64x4( _mm_unpackhi_pd( a1, b1 ), _mm_unpackhi_pd( c1, d1 ) );
      }
      STYX_FORCE_INLINE void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        _mm_storeu_pd( p[0], _mm_unpacklo_pd( x.low, y.low ) );
        _mm_storeu_pd( p[0] + 2, _mm_unpacklo_pd( z.low, w.low ) );
        _mm_storeu_pd( p[1], _mm_unpackhi_pd( x.low, y.low ) );
        _mm_storeu_pd( p[1] + 2, _mm_unpackhi_pd( z.low, w.low ) );
        _mm_storeu_pd( p[2], _mm_unpacklo_pd( x.high, y.high ) );
        _mm_storeu_pd( p[2] + 2, _mm_unpacklo_pd( z.high, w.high ) );
        _mm_storeu_pd( p[3], _mm_unpackhi_pd( x.high, y.high ) );
        _mm_storeu_pd( p[3] + 2, _mm_unpackhi_pd( z.high, w.high ) );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
