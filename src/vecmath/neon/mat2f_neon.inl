#pragma once

namespace styx {

  namespace neon {
    inline mat2f mat2f_raw( float32x4_t m ) {
      mat2f r;
      r._m.s = m;
      return r;
    }

    // a * b: element (i, j) = fma( a[i][0], b[0][j], a[i][1] * b[1][j] )
    inline float32x4_t m2f_product( float32x4_t a, float32x4_t b ) {
      float32x4_t a0 = __builtin_shufflevector( a, a, 0, 0, 2, 2 );
      float32x4_t a1 = __builtin_shufflevector( a, a, 1, 1, 3, 3 );
      float32x4_t b0 = __builtin_shufflevector( b, b, 0, 1, 0, 1 );
      float32x4_t b1 = __builtin_shufflevector( b, b, 2, 3, 2, 3 );
      return vfmaq_f32( vmulq_f32( a1, b1 ), a0, b0 );
    }
  } // namespace neon

  inline mat2f::mat2f( fp32 s ) { _m.s = vdupq_n_f32( s ); }
  inline mat2f::mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 ) {
    _m.s = neon::make_f32x4( m00, m01, m10, m11 );
  }
  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
    _m.s = vcombine_f32( vget_low_f32( r0.s ), vget_low_f32( r1.s ) );
  }
  inline mat2f::mat2f( const float32x4_t &r0, const float32x4_t &r1 ) {
    _m.s = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r1 ) );
  }
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.s = vcombine_f32( vcvt_f32_f64( r0.h[0] ), vcvt_f32_f64( r1.h[0] ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _m.s = o._m.s;
    return *this;
  }
  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _m.s = vaddq_f32( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _m.s = vsubq_f32( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    _m.s = neon::m2f_product( _m.s, o._m.s );
    return *this;
  }
  inline mat2f &mat2f::operator*=( fp32 o ) {
    _m.s = vmulq_n_f32( _m.s, o );
    return *this;
  }
  inline mat2f &mat2f::operator/=( fp32 o ) {
    _m.s = vdivq_f32( _m.s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const {
    return neon::vec2f_raw(
      vcombine_f32( n == 0 ? vget_low_f32( _m.s ) : vget_high_f32( _m.s ), vdup_n_f32( 0.0f ) )
    );
  }
  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1.0f, 0.0f, 0.0f, 1.0f ); }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return neon::all_eq_f32( a._m.s, b._m.s );
  }
  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return !neon::all_eq_f32( a._m.s, b._m.s );
  }
  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2f operator-( const mat2f &m ) { return neon::mat2f_raw( vnegq_f32( m._m.s ) ); }
  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vaddq_f32( a._m.s, b._m.s ) );
  }
  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vsubq_f32( a._m.s, b._m.s ) );
  }
  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( neon::m2f_product( a._m.s, b._m.s ) );
  }
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    float32x2_t r = vfma_laneq_f32(
      vmul_laneq_f32( vget_high_f32( m._m.s ), v.s, 1 ), vget_low_f32( m._m.s ), v.s, 0
    );
    return neon::vec2f_raw( vcombine_f32( r, vdup_n_f32( 0.0f ) ) );
  }
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    float32x2_t c0 = vuzp1_f32( vget_low_f32( m._m.s ), vget_high_f32( m._m.s ) );
    float32x2_t c1 = vuzp2_f32( vget_low_f32( m._m.s ), vget_high_f32( m._m.s ) );
    float32x2_t r  = vfma_laneq_f32( vmul_laneq_f32( c1, v.s, 1 ), c0, v.s, 0 );
    return neon::vec2f_raw( vcombine_f32( r, vdup_n_f32( 0.0f ) ) );
  }
  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return neon::mat2f_raw( vmulq_n_f32( m._m.s, v ) );
  }
  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return neon::mat2f_raw( vmulq_n_f32( m._m.s, v ) );
  }
  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return neon::mat2f_raw( vdivq_f32( m._m.s, vdupq_n_f32( s ) ) );
  }

  inline mat2f transpose( const mat2f &m ) {
    return neon::mat2f_raw( __builtin_shufflevector( m._m.s, m._m.s, 0, 2, 1, 3 ) );
  }
  inline fp32 determinant( const mat2f &m ) {
    return helpers::fmsub(
      vgetq_lane_f32( m._m.s, 0 ), vgetq_lane_f32( m._m.s, 3 ),
      vgetq_lane_f32( m._m.s, 1 ) * vgetq_lane_f32( m._m.s, 2 )
    );
  }
  inline mat2f inverse( const mat2f &m ) {
    fp32             det  = determinant( m );
    const uint32x4_t flip = { 0u, 0x80000000u, 0x80000000u, 0u };
    float32x4_t      adj  = neon::xor_f32( __builtin_shufflevector( m._m.s, m._m.s, 3, 1, 2, 0 ), flip );
    return neon::mat2f_raw( vdivq_f32( adj, vdupq_n_f32( det ) ) );
  }
  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return neon::mat2f_raw( vmulq_f32( a._m.s, b._m.s ) );
  }

} // namespace styx
