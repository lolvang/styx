#pragma once

namespace styx {

  namespace neon {
    // Row * mat3f: fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ), matching scalar FMA order.
    inline float32x4_t mat3f_row( float32x4_t row, const mat3f &b ) {
      float32x4_t s = vmulq_laneq_f32( b._r[1].s, row, 1 );
      s             = vfmaq_laneq_f32( s, b._r[0].s, row, 0 );
      s             = vfmaq_laneq_f32( s, b._r[2].s, row, 2 );
      return keep_xyz_f32( s );
    }

    inline void transpose3_f32(
      float32x4_t r0, float32x4_t r1, float32x4_t r2,
      float32x4_t &c0, float32x4_t &c1, float32x4_t &c2
    ) {
      float32x4_t z    = vdupq_n_f32( 0.0f );
      float32x4_t t01l = vzip1q_f32( r0, r1 ); // [ m00 m10 m01 m11 ]
      float32x4_t t01h = vzip2q_f32( r0, r1 ); // [ m02 m12 0   0   ]
      float32x4_t t2l  = vzip1q_f32( r2, z );  // [ m20 0   m21 0   ]
      float32x4_t t2h  = vzip2q_f32( r2, z );  // [ m22 0   0   0   ]
      c0 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t2l ) ) );
      c1 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t2l ) ) );
      c2 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t2h ) ) );
    }
  } // namespace neon

  inline mat3f::mat3f( fp32 s ) {
    float32x4_t r = neon::make_f32x4( s, s, s, 0.0f );
    _r[0].s       = r;
    _r[1].s       = r;
    _r[2].s       = r;
  }

  // clang-format off
  inline mat3f::mat3f(
    fp32 m00, fp32 m01, fp32 m02,
    fp32 m10, fp32 m11, fp32 m12,
    fp32 m20, fp32 m21, fp32 m22
  ) {
    _r[0].s = neon::make_f32x4( m00, m01, m02, 0.0f );
    _r[1].s = neon::make_f32x4( m10, m11, m12, 0.0f );
    _r[2].s = neon::make_f32x4( m20, m21, m22, 0.0f );
  }
  // clang-format on

  inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
    _r[0].s = neon::keep_xyz_f32( r0.s );
    _r[1].s = neon::keep_xyz_f32( r1.s );
    _r[2].s = neon::keep_xyz_f32( r2.s );
  }
  inline mat3f::mat3f( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 ) {
    _r[0].s = neon::keep_xyz_f32( r0 );
    _r[1].s = neon::keep_xyz_f32( r1 );
    _r[2].s = neon::keep_xyz_f32( r2 );
  }
  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r0 ) );
    _r[1].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r1 ) );
    _r[2].s = neon::keep_xyz_f32( helpers::cvt_f32x4( r2 ) );
  }

  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
  }
  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    return *this;
  }

  inline mat3f &mat3f::operator+=( const mat3f &o ) {
    _r[0].s = vaddq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vaddq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vaddq_f32( _r[2].s, o._r[2].s );
    return *this;
  }
  inline mat3f &mat3f::operator-=( const mat3f &o ) {
    _r[0].s = vsubq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vsubq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vsubq_f32( _r[2].s, o._r[2].s );
    return *this;
  }
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    float32x4_t r0 = neon::mat3f_row( _r[0].s, o );
    float32x4_t r1 = neon::mat3f_row( _r[1].s, o );
    float32x4_t r2 = neon::mat3f_row( _r[2].s, o );
    _r[0].s        = r0;
    _r[1].s        = r1;
    _r[2].s        = r2;
    return *this;
  }
  inline mat3f &mat3f::operator*=( fp32 o ) {
    _r[0].s = neon::keep_xyz_f32( vmulq_n_f32( _r[0].s, o ) );
    _r[1].s = neon::keep_xyz_f32( vmulq_n_f32( _r[1].s, o ) );
    _r[2].s = neon::keep_xyz_f32( vmulq_n_f32( _r[2].s, o ) );
    return *this;
  }
  inline mat3f &mat3f::operator/=( fp32 o ) {
    float32x4_t s = vdupq_n_f32( o );
    _r[0].s       = neon::keep_xyz_f32( vdivq_f32( _r[0].s, s ) );
    _r[1].s       = neon::keep_xyz_f32( vdivq_f32( _r[1].s, s ) );
    _r[2].s       = neon::keep_xyz_f32( vdivq_f32( _r[2].s, s ) );
    return *this;
  }

  inline vec3f mat3f::operator()( uint32 n ) const { return neon::vec3f_raw( _r[n].s ); }
  inline void  mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r;
    r._r[0].s = neon::make_f32x4( 1.0f, 0.0f, 0.0f, 0.0f );
    r._r[1].s = neon::make_f32x4( 0.0f, 1.0f, 0.0f, 0.0f );
    r._r[2].s = neon::make_f32x4( 0.0f, 0.0f, 1.0f, 0.0f );
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    uint32x4_t e = vandq_u32(
      vandq_u32( vceqq_f32( a._r[0].s, b._r[0].s ), vceqq_f32( a._r[1].s, b._r[1].s ) ),
      vceqq_f32( a._r[2].s, b._r[2].s )
    );
    return vminvq_u32( e ) == 0xFFFFFFFFu;
  }
  inline bool operator!=( const mat3f &a, const mat3f &b ) { return !( a == b ); }
  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    uint32x4_t sign = neon::signs_xyz_u32();
    mat3f      r;
    r._r[0].s = neon::xor_f32( m._r[0].s, sign );
    r._r[1].s = neon::xor_f32( m._r[1].s, sign );
    r._r[2].s = neon::xor_f32( m._r[2].s, sign );
    return r;
  }
  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vaddq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vaddq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vaddq_f32( a._r[2].s, b._r[2].s );
    return r;
  }
  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vsubq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vsubq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vsubq_f32( a._r[2].s, b._r[2].s );
    return r;
  }
  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = neon::mat3f_row( a._r[0].s, b );
    r._r[1].s = neon::mat3f_row( a._r[1].s, b );
    r._r[2].s = neon::mat3f_row( a._r[2].s, b );
    return r;
  }
  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    return neon::vec3f_raw( neon::mat3f_row( v.s, m ) );
  }
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    float32x4_t c0, c1, c2;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, c0, c1, c2 );
    float32x4_t s = vmulq_laneq_f32( c1, v.s, 1 );
    s             = vfmaq_laneq_f32( s, c0, v.s, 0 );
    s             = vfmaq_laneq_f32( s, c2, v.s, 2 );
    return neon::vec3f_raw( neon::keep_xyz_f32( s ) );
  }
  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    mat3f r;
    r._r[0].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[0].s, v ) );
    r._r[1].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[1].s, v ) );
    r._r[2].s = neon::keep_xyz_f32( vmulq_n_f32( m._r[2].s, v ) );
    return r;
  }
  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }
  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = neon::keep_xyz_f32( vdivq_f32( a._r[0].s, b._r[0].s ) );
    r._r[1].s = neon::keep_xyz_f32( vdivq_f32( a._r[1].s, b._r[1].s ) );
    r._r[2].s = neon::keep_xyz_f32( vdivq_f32( a._r[2].s, b._r[2].s ) );
    return r;
  }
  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    float32x4_t sv = vdupq_n_f32( s );
    mat3f       r;
    r._r[0].s = neon::keep_xyz_f32( vdivq_f32( m._r[0].s, sv ) );
    r._r[1].s = neon::keep_xyz_f32( vdivq_f32( m._r[1].s, sv ) );
    r._r[2].s = neon::keep_xyz_f32( vdivq_f32( m._r[2].s, sv ) );
    return r;
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, r._r[0].s, r._r[1].s, r._r[2].s );
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
    fp32 a = m._r[0].x, b = m._r[0].y, c = m._r[0].z;
    fp32 d = m._r[1].x, e = m._r[1].y, f = m._r[1].z;
    fp32 g = m._r[2].x, h = m._r[2].y, i = m._r[2].z;
    fp32 s = helpers::fmadd( a * e, i, b * f * g );
    s      = helpers::fmadd( c * d, h, s );
    s      = helpers::fnmadd( c * e, g, s );
    s      = helpers::fnmadd( b * d, i, s );
    return helpers::fnmadd( a * f, h, s );
    // clang-format on
  }

  inline mat3f inverse( const mat3f &m ) {
    float32x4_t x0, x1, x2;
    neon::transpose3_f32( m._r[0].s, m._r[1].s, m._r[2].s, x0, x1, x2 );
    float32x4_t x0_r1 = neon::rot1_xyz_f32( x0 ), x0_r2 = neon::rot2_xyz_f32( x0 );
    float32x4_t x1_r1 = neon::rot1_xyz_f32( x1 ), x1_r2 = neon::rot2_xyz_f32( x1 );
    float32x4_t x2_r1 = neon::rot1_xyz_f32( x2 ), x2_r2 = neon::rot2_xyz_f32( x2 );
    float32x4_t c0    = vfmaq_f32( vmulq_f32( vnegq_f32( x1_r2 ), x2_r1 ), x1_r1, x2_r2 );
    float32x4_t c1    = vfmaq_f32( vmulq_f32( vnegq_f32( x2_r2 ), x0_r1 ), x2_r1, x0_r2 );
    float32x4_t c2    = vfmaq_f32( vmulq_f32( vnegq_f32( x0_r2 ), x1_r1 ), x0_r1, x1_r2 );
    float32x4_t det   = vdupq_n_f32( neon::dot3_f32( x0, c0 ) );
    mat3f       r;
    r._r[0].s = neon::keep_xyz_f32( vdivq_f32( c0, det ) );
    r._r[1].s = neon::keep_xyz_f32( vdivq_f32( c1, det ) );
    r._r[2].s = neon::keep_xyz_f32( vdivq_f32( c2, det ) );
    return r;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = vmulq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vmulq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vmulq_f32( a._r[2].s, b._r[2].s );
    return r;
  }

} // namespace styx
