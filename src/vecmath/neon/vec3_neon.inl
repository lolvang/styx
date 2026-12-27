#pragma once

namespace styx {

  namespace neon {
    inline vec3 vec3_raw( float64x2_t lo, float64x2_t hi ) {
      vec3 r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }
  } // namespace neon

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = neon::make_f64x2( z, 0.0 );
  }
  inline vec3::vec3( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = neon::make_f64x2( v, 0.0 );
  }
  inline vec3::vec3( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( d ) );
  }
  inline vec3::vec3( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = neon::zero_hi_f64( d.h[1] );
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec3 &vec3::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( o ) );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    h[0] = vaddq_f64( h[0], vdupq_n_f64( v ) );
    h[1] = vaddq_f64( h[1], neon::make_f64x2( v, 0.0 ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    h[0] = vsubq_f64( h[0], vdupq_n_f64( v ) );
    h[1] = vsubq_f64( h[1], neon::make_f64x2( v, 0.0 ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    h[1] = vmulq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) * o, 0.0 );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) / vgetq_lane_f64( o.h[1], 0 ), 0.0 );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    h[0] = vdivq_f64( h[0], vdupq_n_f64( o ) );
    h[1] = neon::make_f64x2( vgetq_lane_f64( h[1], 0 ) / o, 0.0 );
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    uint64x2_t eq0 = vceqq_f64( a.h[0], b.h[0] );
    uint64x2_t eq1 = vceqq_f64( a.h[1], b.h[1] );
    return ( vgetq_lane_u64( eq0, 0 ) & vgetq_lane_u64( eq0, 1 ) & vgetq_lane_u64( eq1, 0 ) ) ==
           0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const vec3 &a, const vec3 &b ) { return !( a == b ); }
  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return neon::vec3_raw( vnegq_f64( v.h[0] ), neon::xor_f64( v.h[1], neon::signs_lo_u64() ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vaddq_f64( v.h[0], vdupq_n_f64( s ) ), vaddq_f64( v.h[1], neon::make_f64x2( s, 0.0 ) )
    );
  }
  inline vec3 operator+( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vaddq_f64( vdupq_n_f64( s ), v.h[0] ), vaddq_f64( neon::make_f64x2( s, 0.0 ), v.h[1] )
    );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vsubq_f64( v.h[0], vdupq_n_f64( s ) ), vsubq_f64( v.h[1], neon::make_f64x2( s, 0.0 ) )
    );
  }
  inline vec3 operator-( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vsubq_f64( vdupq_n_f64( s ), v.h[0] ), vsubq_f64( neon::make_f64x2( s, 0.0 ), v.h[1] )
    );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( vmulq_f64( a.h[0], b.h[0] ), vmulq_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vmulq_n_f64( v.h[0], s ), neon::make_f64x2( vgetq_lane_f64( v.h[1], 0 ) * s, 0.0 )
    );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vmulq_n_f64( v.h[0], s ), neon::make_f64x2( s * vgetq_lane_f64( v.h[1], 0 ), 0.0 )
    );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw(
      vdivq_f64( a.h[0], b.h[0] ),
      neon::make_f64x2( vgetq_lane_f64( a.h[1], 0 ) / vgetq_lane_f64( b.h[1], 0 ), 0.0 )
    );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    return neon::vec3_raw(
      vdivq_f64( v.h[0], vdupq_n_f64( s ) ),
      neon::make_f64x2( vgetq_lane_f64( v.h[1], 0 ) / s, 0.0 )
    );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return neon::vec3_raw(
      vdivq_f64( vdupq_n_f64( s ), v.h[0] ),
      neon::make_f64x2( s / vgetq_lane_f64( v.h[1], 0 ), 0.0 )
    );
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return neon::dot3_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }

  // 3 independent scalar FMAs run in parallel across Apple Silicon's 4 FP pipes with zero shuffles.
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    fp64 ax = vgetq_lane_f64( a.h[0], 0 ), ay = vgetq_lane_f64( a.h[0], 1 ),
         az = vgetq_lane_f64( a.h[1], 0 );
    fp64 bx = vgetq_lane_f64( b.h[0], 0 ), by = vgetq_lane_f64( b.h[0], 1 ),
         bz = vgetq_lane_f64( b.h[1], 0 );
    return neon::vec3_raw(
      neon::make_f64x2(
        helpers::fmsub( ay, bz, az * by ), helpers::fmsub( az, bx, ax * bz )
      ),
      neon::make_f64x2( helpers::fmsub( ax, by, ay * bx ), 0.0 )
    );
  }

  inline fp64 len( const vec3 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }
  inline vec3 norm( const vec3 &a ) {
    fp64 l = std::sqrt( dot( a, a ) );
    return neon::vec3_raw(
      vdivq_f64( a.h[0], vdupq_n_f64( l ) ),
      neon::make_f64x2( vgetq_lane_f64( a.h[1], 0 ) / l, 0.0 )
    );
  }

  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return neon::vec3_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return neon::vec3_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_lo_u64() );
    return neon::vec3_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_lo_f64() ) ) )
    );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    const uint64x2_t in0 = vcleq_f64( a.h[0], b.h[0] ), in1 = vcleq_f64( a.h[1], b.h[1] );
    return ( vgetq_lane_u64( in0, 0 ) & vgetq_lane_u64( in0, 1 ) & vgetq_lane_u64( in1, 0 ) ) != 0;
  }
  inline vec3f float_below( const vec3 &x ) {
    const float32x2_t r0 = vcvt_f32_f64( x.h[0] ), r1 = vcvt_f32_f64( x.h[1] );
    const float32x4_t r     = vcombine_f32( r0, r1 );
    const uint32x4_t  which = vcombine_u32(
      vmovn_u64( vcgtq_f64( vcvt_f64_f32( r0 ), x.h[0] ) ),
      vmovn_u64( vcgtq_f64( vcvt_f64_f32( r1 ), x.h[1] ) )
    );
    const float32x4_t step = vaddq_f32(
      vmulq_f32( vabsq_f32( r ), vdupq_n_f32( helpers::float_step_ratio ) ),
      vdupq_n_f32( helpers::float_step_least )
    );
    return vec3f(
      vsubq_f32( r, vreinterpretq_f32_u32( vandq_u32( which, vreinterpretq_u32_f32( step ) ) ) )
    );
  }

} // namespace styx
