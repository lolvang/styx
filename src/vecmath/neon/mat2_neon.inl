#pragma once

namespace styx {

  namespace neon {
    inline mat2 mat2_rows( float64x2_t r0, float64x2_t r1 ) {
      mat2 r;
      r._m.h[0] = r0;
      r._m.h[1] = r1;
      return r;
    }

    // row * mat2: fma( r[0], m[0], r[1] * m[1] )
    inline float64x2_t mat2_row_mul( float64x2_t row, const mat2 &m ) {
      return vfmaq_laneq_f64( vmulq_laneq_f64( m._m.h[1], row, 1 ), m._m.h[0], row, 0 );
    }
  } // namespace neon

  inline mat2::mat2( fp64 v ) {
    _m.h[0] = vdupq_n_f64( v );
    _m.h[1] = _m.h[0];
  }
  inline mat2::mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 ) {
    _m.h[0] = neon::make_f64x2( m00, m01 );
    _m.h[1] = neon::make_f64x2( m10, m11 );
  }
  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }
  inline mat2::mat2( const float32x4_t &r0, const float32x4_t &r1 ) {
    _m.h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _m.h[1] = vcvt_f64_f32( vget_low_f32( r1 ) );
  }
  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.h[0] = r0.h[0];
    _m.h[1] = r1.h[0];
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _m.h[0] = o._m.h[0];
    _m.h[1] = o._m.h[1];
    return *this;
  }
  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _m.h[0] = vaddq_f64( _m.h[0], o._m.h[0] );
    _m.h[1] = vaddq_f64( _m.h[1], o._m.h[1] );
    return *this;
  }
  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _m.h[0] = vsubq_f64( _m.h[0], o._m.h[0] );
    _m.h[1] = vsubq_f64( _m.h[1], o._m.h[1] );
    return *this;
  }
  inline mat2 &mat2::operator*=( const mat2 &o ) {
    float64x2_t r0 = neon::mat2_row_mul( _m.h[0], o );
    float64x2_t r1 = neon::mat2_row_mul( _m.h[1], o );
    _m.h[0]        = r0;
    _m.h[1]        = r1;
    return *this;
  }
  inline mat2 &mat2::operator*=( fp64 o ) {
    _m.h[0] = vmulq_n_f64( _m.h[0], o );
    _m.h[1] = vmulq_n_f64( _m.h[1], o );
    return *this;
  }
  inline mat2 &mat2::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    _m.h[0]        = vdivq_f64( _m.h[0], oo );
    _m.h[1]        = vdivq_f64( _m.h[1], oo );
    return *this;
  }

  inline vec2 mat2::operator()( uint32 n ) const { return neon::vec2_xy( _m.h[n] ); }
  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1.0, 0.0, 0.0, 1.0 ); }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a._m.h[0], b._m.h[0] ), vceqq_f64( a._m.h[1], b._m.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat2 &a, const mat2 &b ) { return !( a == b ); }
  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2 operator-( const mat2 &m ) {
    return neon::mat2_rows( vnegq_f64( m._m.h[0] ), vnegq_f64( m._m.h[1] ) );
  }
  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vaddq_f64( a._m.h[0], b._m.h[0] ), vaddq_f64( a._m.h[1], b._m.h[1] ) );
  }
  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vsubq_f64( a._m.h[0], b._m.h[0] ), vsubq_f64( a._m.h[1], b._m.h[1] ) );
  }
  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( neon::mat2_row_mul( a._m.h[0], b ), neon::mat2_row_mul( a._m.h[1], b ) );
  }
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    return neon::vec2_xy( neon::mat2_row_mul( v.h[0], m ) );
  }
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    float64x2_t c0 = vzip1q_f64( m._m.h[0], m._m.h[1] );
    float64x2_t c1 = vzip2q_f64( m._m.h[0], m._m.h[1] );
    return neon::vec2_xy( vfmaq_laneq_f64( vmulq_laneq_f64( c1, v.h[0], 1 ), c0, v.h[0], 0 ) );
  }
  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return neon::mat2_rows( vmulq_n_f64( m._m.h[0], v ), vmulq_n_f64( m._m.h[1], v ) );
  }
  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }
  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::mat2_rows( vdivq_f64( m._m.h[0], ss ), vdivq_f64( m._m.h[1], ss ) );
  }

  inline mat2 transpose( const mat2 &m ) {
    return neon::mat2_rows(
      vzip1q_f64( m._m.h[0], m._m.h[1] ), vzip2q_f64( m._m.h[0], m._m.h[1] )
    );
  }
  inline fp64 determinant( const mat2 &m ) {
    return helpers::fmsub(
      vgetq_lane_f64( m._m.h[0], 0 ), vgetq_lane_f64( m._m.h[1], 1 ),
      vgetq_lane_f64( m._m.h[0], 1 ) * vgetq_lane_f64( m._m.h[1], 0 )
    );
  }
  inline mat2 inverse( const mat2 &m ) {
    float64x2_t det = vdupq_n_f64( determinant( m ) );
    float64x2_t a0  = neon::xor_f64( vzip2q_f64( m._m.h[1], m._m.h[0] ), neon::signs_hi_u64() ); // [ m11 -m01 ]
    float64x2_t a1  = neon::xor_f64( vzip1q_f64( m._m.h[1], m._m.h[0] ), neon::signs_lo_u64() ); // [ -m10 m00 ]
    return neon::mat2_rows( vdivq_f64( a0, det ), vdivq_f64( a1, det ) );
  }
  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return neon::mat2_rows( vmulq_f64( a._m.h[0], b._m.h[0] ), vmulq_f64( a._m.h[1], b._m.h[1] ) );
  }

} // namespace styx
