#pragma once

namespace styx {

  namespace neon {
    inline quat quat_raw( float64x2_t lo, float64x2_t hi ) {
      quat r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }

    // Quaternion product matching scalar FMA pairs bit for bit:
    //   i = fma( ar, bi,  ai*br ) + fma(  aj, bk, -ak*bj )
    //   j = fma( ar, bj, -ai*bk ) + fma(  aj, br,  ak*bi )
    //   k = fma( ar, bk,  ai*bj ) + fma( -aj, bi,  ak*br )
    //   r = fma( ar, br, -ai*bi ) + fma( -aj, bj, -ak*bk )
    inline quat quat_mul( const quat &a, const quat &b ) {
      float64x2_t b_lo = b.h[0]; // [ bi bj ]
      float64x2_t b_hi = b.h[1]; // [ bk br ]

      // Low half [ i j ]:
      float64x2_t b1_lo = xor_f64( swap_f64( b_hi ), signs_hi_u64() ); // [ br -bk ]
      float64x2_t b3_lo = xor_f64( swap_f64( b_lo ), signs_lo_u64() ); // [ -bj bi ]
      float64x2_t p0_lo = vfmaq_laneq_f64( vmulq_laneq_f64( b1_lo, a.h[0], 0 ), b_lo, a.h[1], 1 );
      float64x2_t p1_lo = vfmaq_laneq_f64( vmulq_laneq_f64( b3_lo, a.h[1], 0 ), b_hi, a.h[0], 1 );

      // High half [ k r ]:
      float64x2_t b1_hi = xor_f64( swap_f64( b_lo ), signs_hi_u64() ); // [ bj -bi ]
      float64x2_t b2_hi = vnegq_f64( b_lo );                           // [ -bi -bj ]
      float64x2_t b3_hi = xor_f64( swap_f64( b_hi ), signs_hi_u64() ); // [ br -bk ]
      float64x2_t p0_hi = vfmaq_laneq_f64( vmulq_laneq_f64( b1_hi, a.h[0], 0 ), b_hi, a.h[1], 1 );
      float64x2_t p1_hi = vfmaq_laneq_f64( vmulq_laneq_f64( b3_hi, a.h[1], 0 ), b2_hi, a.h[0], 1 );

      return quat_raw( vaddq_f64( p0_lo, p1_lo ), vaddq_f64( p0_hi, p1_hi ) );
    }
  } // namespace neon

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    h[0] = neon::make_f64x2( i, j );
    h[1] = neon::make_f64x2( k, r );
  }
  inline quat::quat( const vec3 &v, fp64 s ) {
    h[0] = v.h[0];
    h[1] = vsetq_lane_f64( s, v.h[1], 1 );
  }
  inline quat::quat( fp64 s ) {
    h[0] = vdupq_n_f64( s );
    h[1] = h[0];
  }
  inline quat::quat( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vcvt_high_f64_f32( d );
  }
  inline quat::quat( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline quat &quat::operator=( const quat &o ) {
    VECMATH_CHECK_ALIGN( quat );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline quat &quat::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vcvt_high_f64_f32( o );
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator*=( const quat &o ) {
    *this = neon::quat_mul( *this, o );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = vmulq_n_f64( h[1], o );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = vdivq_f64( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    h[0]           = vdivq_f64( h[0], oo );
    h[1]           = vdivq_f64( h[1], oo );
    return *this;
  }

  inline vec_union_f quat::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }

  inline quat quat::identity() { return quat( 0.0, 0.0, 0.0, 1.0 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return neon::quat_raw(
      vmulq_n_f64( unit_axel.h[0], sc.sin ),
      neon::make_f64x2( vgetq_lane_f64( unit_axel.h[1], 0 ) * sc.sin, sc.cos )
    );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0.0, 0.0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0.0, sc.sin, 0.0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0.0, 0.0, sc.sin, sc.cos );
  }

  inline bool operator==( const quat &a, const quat &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a.h[0], b.h[0] ), vceqq_f64( a.h[1], b.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const quat &a, const quat &b ) { return !( a == b ); }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  inline quat operator-( const quat &v ) {
    return neon::quat_raw( vnegq_f64( v.h[0] ), vnegq_f64( v.h[1] ) );
  }
  inline quat operator+( const quat &a, const quat &b ) {
    return neon::quat_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return neon::quat_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline quat operator*( const quat &a, const quat &b ) { return neon::quat_mul( a, b ); }
  inline quat operator*( const quat &a, fp64 b ) {
    return neon::quat_raw( vmulq_n_f64( a.h[0], b ), vmulq_n_f64( a.h[1], b ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return neon::quat_raw( vmulq_n_f64( b.h[0], a ), vmulq_n_f64( b.h[1], a ) );
  }
  inline quat operator/( const quat &a, fp64 b ) {
    float64x2_t bb = vdupq_n_f64( b );
    return neon::quat_raw( vdivq_f64( a.h[0], bb ), vdivq_f64( a.h[1], bb ) );
  }

  inline fp64 dot( const quat &a, const quat &b ) {
    return neon::dot4_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }
  inline fp64 len( const quat &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  inline quat norm( const quat &a ) {
    float64x2_t l = vdupq_n_f64( std::sqrt( dot( a, a ) ) );
    return neon::quat_raw( vdivq_f64( a.h[0], l ), vdivq_f64( a.h[1], l ) );
  }

  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return neon::quat_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline quat emin( const quat &a, const quat &b ) {
    return neon::quat_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline quat emax( const quat &a, const quat &b ) {
    return neon::quat_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline quat conj( const quat &a ) {
    return neon::quat_raw( vnegq_f64( a.h[0] ), neon::xor_f64( a.h[1], neon::signs_lo_u64() ) );
  }

  // 3-lane scalar FMA chains avoid 2-wide float64x2 shuffle overhead and run in parallel on M-series.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    fp64 ri = vgetq_lane_f64( r.h[0], 0 ), rj = vgetq_lane_f64( r.h[0], 1 );
    fp64 rk = vgetq_lane_f64( r.h[1], 0 ), rr = vgetq_lane_f64( r.h[1], 1 );
    fp64 vi = vgetq_lane_f64( v.h[0], 0 ), vj = vgetq_lane_f64( v.h[0], 1 );
    fp64 vk = vgetq_lane_f64( v.h[1], 0 );

    fp64 ti = helpers::fnmadd( rk, vj, helpers::fmadd( rr, vi, rj * vk ) );
    fp64 tj = helpers::fnmadd( ri, vk, helpers::fmadd( rr, vj, rk * vi ) );
    fp64 tk = helpers::fnmadd( rj, vi, helpers::fmadd( rr, vk, ri * vj ) );
    fp64 tr = -( helpers::fmadd( ri, vi, rj * vj ) + rk * vk );

    fp64 oi = helpers::fmadd( tk, rj, helpers::fnmadd( tj, rk, helpers::fmsub( ti, rr, tr * ri ) ) );
    fp64 oj = helpers::fmadd( ti, rk, helpers::fnmadd( tk, ri, helpers::fmsub( tj, rr, tr * rj ) ) );
    fp64 ok = helpers::fmadd( tj, ri, helpers::fnmadd( ti, rj, helpers::fmsub( tk, rr, tr * rk ) ) );
    return neon::vec3_raw( neon::make_f64x2( oi, oj ), neon::make_f64x2( ok, 0.0 ) );
  }

  inline vec3 rotate_fast( const vec3 &v, const quat &r ) {
    fp64 ri = vgetq_lane_f64( r.h[0], 0 ), rj = vgetq_lane_f64( r.h[0], 1 );
    fp64 rk = vgetq_lane_f64( r.h[1], 0 ), rr = vgetq_lane_f64( r.h[1], 1 );
    fp64 vi = vgetq_lane_f64( v.h[0], 0 ), vj = vgetq_lane_f64( v.h[0], 1 );
    fp64 vk = vgetq_lane_f64( v.h[1], 0 );
    fp64 tx = helpers::fmsub( rj, vk, rk * vj );
    fp64 ty = helpers::fmsub( rk, vi, ri * vk );
    fp64 tz = helpers::fmsub( ri, vj, rj * vi );
    tx += tx;
    ty += ty;
    tz += tz;
    fp64 cx = helpers::fmsub( rj, tz, rk * ty );
    fp64 cy = helpers::fmsub( rk, tx, ri * tz );
    fp64 cz = helpers::fmsub( ri, ty, rj * tx );
    return neon::vec3_raw(
      neon::make_f64x2( helpers::fmadd( rr, tx, vi ) + cx, helpers::fmadd( rr, ty, vj ) + cy ),
      neon::make_f64x2( helpers::fmadd( rr, tz, vk ) + cz, 0.0 )
    );
  }

  inline quat sgn( const quat &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_u64() );
    return neon::quat_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx
