#pragma once

// The solvers' four lanes on ARM64 NEON: two registers of two (helpers/wide.inl).

namespace styx {
  namespace physics {
    namespace helpers {
      struct f64x4 {
        static constexpr uint32 width = 4;
        struct mask {
          uint64x2_t low, high;
        };
        float64x2_t low, high;

        f64x4() = default;
        f64x4( float64x2_t l, float64x2_t h ) : low( l ), high( h ) {}
        f64x4( fp64 a ) : low( vdupq_n_f64( a ) ), high( vdupq_n_f64( a ) ) {}
      };

      STYX_FORCE_INLINE f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vaddq_f64( a.low, b.low ), vaddq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vsubq_f64( a.low, b.low ), vsubq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vmulq_f64( a.low, b.low ), vmulq_f64( a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
        return f64x4( vdivq_f64( a.low, b.low ), vdivq_f64( a.high, b.high ) );
      }
      // Not vminq and vmaxq, so that zeros and NaN come out as on x86.
      STYX_FORCE_INLINE f64x4 lower( const f64x4 &a, const f64x4 &b ) {
        return f64x4(
          vbslq_f64( vcltq_f64( a.low, b.low ), a.low, b.low ),
          vbslq_f64( vcltq_f64( a.high, b.high ), a.high, b.high )
        );
      }
      STYX_FORCE_INLINE f64x4 higher( const f64x4 &a, const f64x4 &b ) {
        return f64x4(
          vbslq_f64( vcgtq_f64( a.low, b.low ), a.low, b.low ),
          vbslq_f64( vcgtq_f64( a.high, b.high ), a.high, b.high )
        );
      }
      STYX_FORCE_INLINE f64x4 root( const f64x4 &a ) {
        return f64x4( vsqrtq_f64( a.low ), vsqrtq_f64( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 size_of( const f64x4 &a ) {
        return f64x4( vabsq_f64( a.low ), vabsq_f64( a.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return f64x4( vfmaq_f64( c.low, a.low, b.low ), vfmaq_f64( c.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
        return f64x4( vfmsq_f64( c.low, a.low, b.low ), vfmsq_f64( c.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
        return f64x4::mask{ vcgtq_f64( a.low, b.low ), vcgtq_f64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vandq_u64( a.low, b.low ), vandq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vorrq_u64( a.low, b.low ), vorrq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
        return f64x4::mask{ vbicq_u64( a.low, b.low ), vbicq_u64( a.high, b.high ) };
      }
      STYX_FORCE_INLINE uint32 bits_of( const f64x4::mask &m ) {
        return uint32(
          ( vgetq_lane_u64( m.low, 0 ) & 1u ) | ( vgetq_lane_u64( m.low, 1 ) & 2u ) |
          ( vgetq_lane_u64( m.high, 0 ) & 4u ) | ( vgetq_lane_u64( m.high, 1 ) & 8u )
        );
      }
      STYX_FORCE_INLINE f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
        return f64x4( vbslq_f64( m.low, a.low, b.low ), vbslq_f64( m.high, a.high, b.high ) );
      }
      STYX_FORCE_INLINE f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
        return f64x4(
          vreinterpretq_f64_u64( vandq_u64( m.low, vreinterpretq_u64_f64( a.low ) ) ),
          vreinterpretq_f64_u64( vandq_u64( m.high, vreinterpretq_u64_f64( a.high ) ) )
        );
      }
      STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) {
        return f64x4( vld1q_f64( p ), vld1q_f64( p + 2 ) );
      }
      STYX_FORCE_INLINE fp64 total_of( const f64x4 &a ) {
        return vaddvq_f64( vaddq_f64( a.low, a.high ) );
      }
      STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
        const float64x2_t a0 = vld1q_f64( p[0] ), a1 = vld1q_f64( p[0] + 2 );
        const float64x2_t b0 = vld1q_f64( p[1] ), b1 = vld1q_f64( p[1] + 2 );
        const float64x2_t c0 = vld1q_f64( p[2] ), c1 = vld1q_f64( p[2] + 2 );
        const float64x2_t d0 = vld1q_f64( p[3] ), d1 = vld1q_f64( p[3] + 2 );
        x = f64x4( vzip1q_f64( a0, b0 ), vzip1q_f64( c0, d0 ) );
        y = f64x4( vzip2q_f64( a0, b0 ), vzip2q_f64( c0, d0 ) );
        z = f64x4( vzip1q_f64( a1, b1 ), vzip1q_f64( c1, d1 ) );
        w = f64x4( vzip2q_f64( a1, b1 ), vzip2q_f64( c1, d1 ) );
      }
      STYX_FORCE_INLINE void give4(
        fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
      ) {
        vst1q_f64( p[0], vzip1q_f64( x.low, y.low ) );
        vst1q_f64( p[0] + 2, vzip1q_f64( z.low, w.low ) );
        vst1q_f64( p[1], vzip2q_f64( x.low, y.low ) );
        vst1q_f64( p[1] + 2, vzip2q_f64( z.low, w.low ) );
        vst1q_f64( p[2], vzip1q_f64( x.high, y.high ) );
        vst1q_f64( p[2] + 2, vzip1q_f64( z.high, w.high ) );
        vst1q_f64( p[3], vzip2q_f64( x.high, y.high ) );
        vst1q_f64( p[3] + 2, vzip2q_f64( z.high, w.high ) );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
