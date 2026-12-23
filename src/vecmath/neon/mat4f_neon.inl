#pragma once

namespace styx {

  namespace neon {
    // Row * mat4f: fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ) )
    inline float32x4_t mat4f_row( float32x4_t row, const mat4f &b ) {
      float32x4_t s = vmulq_laneq_f32( b._r[1].s, row, 1 );
      s             = vfmaq_laneq_f32( s, b._r[0].s, row, 0 );
      s             = vfmaq_laneq_f32( s, b._r[2].s, row, 2 );
      s             = vfmaq_laneq_f32( s, b._r[3].s, row, 3 );
      return s;
    }

    inline void transpose4_f32(
      float32x4_t r0, float32x4_t r1, float32x4_t r2, float32x4_t r3,
      float32x4_t &c0, float32x4_t &c1, float32x4_t &c2, float32x4_t &c3
    ) {
      float32x4_t t01l = vzip1q_f32( r0, r1 ); // [ m00 m10 m01 m11 ]
      float32x4_t t01h = vzip2q_f32( r0, r1 ); // [ m02 m12 m03 m13 ]
      float32x4_t t23l = vzip1q_f32( r2, r3 ); // [ m20 m30 m21 m31 ]
      float32x4_t t23h = vzip2q_f32( r2, r3 ); // [ m22 m32 m23 m33 ]
      c0 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t23l ) ) );
      c1 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01l ), vreinterpretq_f64_f32( t23l ) ) );
      c2 = vreinterpretq_f32_f64( vzip1q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t23h ) ) );
      c3 = vreinterpretq_f32_f64( vzip2q_f64( vreinterpretq_f64_f32( t01h ), vreinterpretq_f64_f32( t23h ) ) );
    }
  } // namespace neon

  inline mat4f::mat4f( fp32 s ) {
    float32x4_t ss = vdupq_n_f32( s );
    _r[0].s        = ss;
    _r[1].s        = ss;
    _r[2].s        = ss;
    _r[3].s        = ss;
  }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    _r[0].s = neon::make_f32x4( m00, m01, m02, m03 );
    _r[1].s = neon::make_f32x4( m10, m11, m12, m13 );
    _r[2].s = neon::make_f32x4( m20, m21, m22, m23 );
    _r[3].s = neon::make_f32x4( m30, m31, m32, m33 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }
  inline mat4f::mat4f(
    const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
  ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0].s = helpers::cvt_f32x4( r0 );
    _r[1].s = helpers::cvt_f32x4( r1 );
    _r[2].s = helpers::cvt_f32x4( r2 );
    _r[3].s = helpers::cvt_f32x4( r3 );
  }

  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    _r[3].s = o._r[3].s;
  }
  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    _r[0].s = o._r[0].s;
    _r[1].s = o._r[1].s;
    _r[2].s = o._r[2].s;
    _r[3].s = o._r[3].s;
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = vaddq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vaddq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vaddq_f32( _r[2].s, o._r[2].s );
    _r[3].s = vaddq_f32( _r[3].s, o._r[3].s );
    return *this;
  }
  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = vsubq_f32( _r[0].s, o._r[0].s );
    _r[1].s = vsubq_f32( _r[1].s, o._r[1].s );
    _r[2].s = vsubq_f32( _r[2].s, o._r[2].s );
    _r[3].s = vsubq_f32( _r[3].s, o._r[3].s );
    return *this;
  }
  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    float32x4_t r0 = neon::mat4f_row( _r[0].s, o );
    float32x4_t r1 = neon::mat4f_row( _r[1].s, o );
    float32x4_t r2 = neon::mat4f_row( _r[2].s, o );
    float32x4_t r3 = neon::mat4f_row( _r[3].s, o );
    _r[0].s        = r0;
    _r[1].s        = r1;
    _r[2].s        = r2;
    _r[3].s        = r3;
    return *this;
  }
  inline mat4f &mat4f::operator*=( fp32 o ) {
    _r[0].s = vmulq_n_f32( _r[0].s, o );
    _r[1].s = vmulq_n_f32( _r[1].s, o );
    _r[2].s = vmulq_n_f32( _r[2].s, o );
    _r[3].s = vmulq_n_f32( _r[3].s, o );
    return *this;
  }
  inline mat4f &mat4f::operator/=( fp32 o ) {
    fp32 inv = 1.0f / o;
    _r[0].s  = vmulq_n_f32( _r[0].s, inv );
    _r[1].s  = vmulq_n_f32( _r[1].s, inv );
    _r[2].s  = vmulq_n_f32( _r[2].s, inv );
    _r[3].s  = vmulq_n_f32( _r[3].s, inv );
    return *this;
  }

  inline vec4f mat4f::operator()( uint32 n ) const { return vec4f( _r[n].s ); }
  inline void  mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = neon::make_f32x4( 1.0f, 0.0f, 0.0f, 0.0f );
    r._r[1].s = neon::make_f32x4( 0.0f, 1.0f, 0.0f, 0.0f );
    r._r[2].s = neon::make_f32x4( 0.0f, 0.0f, 1.0f, 0.0f );
    r._r[3].s = neon::make_f32x4( 0.0f, 0.0f, 0.0f, 1.0f );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    uint32x4_t e01 = vandq_u32( vceqq_f32( a._r[0].s, b._r[0].s ), vceqq_f32( a._r[1].s, b._r[1].s ) );
    uint32x4_t e23 = vandq_u32( vceqq_f32( a._r[2].s, b._r[2].s ), vceqq_f32( a._r[3].s, b._r[3].s ) );
    return vminvq_u32( vandq_u32( e01, e23 ) ) == 0xFFFFFFFFu;
  }
  inline bool operator!=( const mat4f &a, const mat4f &b ) { return !( a == b ); }
  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }
  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    r._r[0].s = vnegq_f32( m._r[0].s );
    r._r[1].s = vnegq_f32( m._r[1].s );
    r._r[2].s = vnegq_f32( m._r[2].s );
    r._r[3].s = vnegq_f32( m._r[3].s );
    return r;
  }
  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vaddq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vaddq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vaddq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vaddq_f32( a._r[3].s, b._r[3].s );
    return r;
  }
  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vsubq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vsubq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vsubq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vsubq_f32( a._r[3].s, b._r[3].s );
    return r;
  }
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = neon::mat4f_row( a._r[0].s, b );
    r._r[1].s = neon::mat4f_row( a._r[1].s, b );
    r._r[2].s = neon::mat4f_row( a._r[2].s, b );
    r._r[3].s = neon::mat4f_row( a._r[3].s, b );
    return r;
  }
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    return vec4f( neon::mat4f_row( v.s, m ) );
  }
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    float32x4_t c0, c1, c2, c3;
    neon::transpose4_f32( m._r[0].s, m._r[1].s, m._r[2].s, m._r[3].s, c0, c1, c2, c3 );
    float32x4_t s = vmulq_laneq_f32( c1, v.s, 1 );
    s             = vfmaq_laneq_f32( s, c0, v.s, 0 );
    s             = vfmaq_laneq_f32( s, c2, v.s, 2 );
    s             = vfmaq_laneq_f32( s, c3, v.s, 3 );
    return vec4f( s );
  }
  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f r;
    r._r[0].s = vmulq_n_f32( m._r[0].s, v );
    r._r[1].s = vmulq_n_f32( m._r[1].s, v );
    r._r[2].s = vmulq_n_f32( m._r[2].s, v );
    r._r[3].s = vmulq_n_f32( m._r[3].s, v );
    return r;
  }
  inline mat4f operator*( const fp32 v, const mat4f &m ) { return m * v; }
  inline mat4f operator/( const mat4f &m, const fp32 &s ) { return m * ( 1.0f / s ); }

  inline mat4f transpose( const mat4f &m ) {
    mat4f r;
    neon::transpose4_f32(
      m._r[0].s, m._r[1].s, m._r[2].s, m._r[3].s, r._r[0].s, r._r[1].s, r._r[2].s, r._r[3].s
    );
    return r;
  }

  // Exact Laplace expansion along rows 0 and 1, matching scalar FMA order bit for bit.
  inline fp32 determinant( const mat4f &M ) {
    float32x4_t r0 = M._r[0].s;
    float32x4_t r1 = M._r[1].s;
    float32x4_t r2 = M._r[2].s;
    float32x4_t r3 = M._r[3].s;

    float32x4_t r0_rot = vextq_f32( r0, r0, 1 ); // [ m01 m02 m03 m00 ]
    float32x4_t r1_rot = vextq_f32( r1, r1, 1 );
    float32x4_t r2_rot = vextq_f32( r2, r2, 1 );
    float32x4_t r3_rot = vextq_f32( r3, r3, 1 );
    float32x4_t a      = neon::mul_sub_f32( r0, r1_rot, vmulq_f32( r0_rot, r1 ) ); // [ a01 a12 a23 a30 ]
    float32x4_t b      = neon::mul_sub_f32( r2, r3_rot, vmulq_f32( r2_rot, r3 ) ); // [ b01 b12 b23 b30 ]

    float32x4_t r02_lo = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r2 ) );
    float32x4_t r02_hi = vcombine_f32( vget_high_f32( r0 ), vget_high_f32( r2 ) );
    float32x4_t r13_lo = vcombine_f32( vget_low_f32( r1 ), vget_low_f32( r3 ) );
    float32x4_t r13_hi = vcombine_f32( vget_high_f32( r1 ), vget_high_f32( r3 ) );
    float32x4_t c      = neon::mul_sub_f32( r02_lo, r13_hi, vmulq_f32( r02_hi, r13_lo ) ); // [ a02 a13 b02 b13 ]

    const uint32x4_t signs = { 0u, 0x80000000u, 0u, 0x80000000u };
    float32x4_t      b_rot = vextq_f32( b, b, 2 ); // [ b23 b30 b01 b12 ]
    float32x4_t      b_neg = neon::xor_f32( b_rot, signs ); // [ b23 -b30 b01 -b12 ]
    float32x4_t c_rev = vrev64q_f32( vextq_f32( c, c, 2 ) );
    float32x4_t cc    = vmulq_f32( c, c_rev ); // [ a02*b13 a13*b02 .. .. ]

    float32x2_t s = vfma_f32( vneg_f32( vget_low_f32( cc ) ), vget_low_f32( a ), vget_low_f32( b_neg ) );
    float32x2_t t = vfma_f32( s, vget_high_f32( a ), vget_high_f32( b_neg ) );
    return vget_lane_f32( t, 0 ) + vget_lane_f32( t, 1 );
  }

  // Exact 2x2 block inverse matching scalar FMA order bit for bit.
  inline mat4f inverse( const mat4f &M ) {
    float32x4_t r0 = M._r[0].s;
    float32x4_t r1 = M._r[1].s;
    float32x4_t r2 = M._r[2].s;
    float32x4_t r3 = M._r[3].s;

    // 2x2 blocks: A = [ r0.xy r1.xy ], B = [ r0.zw r1.zw ], C = [ r2.xy r3.xy ], D = [ r2.zw r3.zw ]
    float32x4_t A = vcombine_f32( vget_low_f32( r0 ), vget_low_f32( r1 ) );
    float32x4_t B = vcombine_f32( vget_high_f32( r0 ), vget_high_f32( r1 ) );
    float32x4_t C = vcombine_f32( vget_low_f32( r2 ), vget_low_f32( r3 ) );
    float32x4_t D = vcombine_f32( vget_high_f32( r2 ), vget_high_f32( r3 ) );

    // Block determinants [ det_a det_b det_c det_d ] using single-instruction vuzp1/vuzp2.
    float32x4_t x0   = vuzp1q_f32( r0, r2 ); // [ a0 b0 c0 d0 ]
    float32x4_t x1   = vuzp2q_f32( r0, r2 ); // [ a1 b1 c1 d1 ]
    float32x4_t x2   = vuzp1q_f32( r1, r3 ); // [ a2 b2 c2 d2 ]
    float32x4_t x3   = vuzp2q_f32( r1, r3 ); // [ a3 b3 c3 d3 ]
    float32x4_t dets = vfmaq_f32( vmulq_f32( vnegq_f32( x1 ), x2 ), x0, x3 );

    float32x4_t DC = neon::mat2_adj_mul_f32( D, C );
    float32x4_t AB = neon::mat2_adj_mul_f32( A, B );

    float32x4_t X = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_f32( B, DC ) ), A, dets, 3 );
    float32x4_t Y = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_adj_f32( D, AB ) ), C, dets, 1 );
    float32x4_t Z = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_adj_f32( A, DC ) ), B, dets, 2 );
    float32x4_t W = vfmaq_laneq_f32( vnegq_f32( neon::mat2_mul_f32( C, AB ) ), D, dets, 0 );

    // |M| = fmsub( a0, x3, a1 * x2 ) + fmsub( b0, z3, b1 * z2 )
    float32x2_t a0b0 = vuzp1_f32( vget_low_f32( r0 ), vget_high_f32( r0 ) ); // [ a0 b0 ]
    float32x2_t a1b1 = vuzp2_f32( vget_low_f32( r0 ), vget_high_f32( r0 ) ); // [ a1 b1 ]
    float32x2_t x2z2 = vuzp1_f32( vget_high_f32( X ), vget_high_f32( Z ) );  // [ x2 z2 ]
    float32x2_t x3z3 = vuzp2_f32( vget_high_f32( X ), vget_high_f32( Z ) );  // [ x3 z3 ]
    float32x2_t dm   = vfma_f32( vmul_f32( vneg_f32( a1b1 ), x2z2 ), a0b0, x3z3 );
    fp32        inv  = 1.0f / ( vget_lane_f32( dm, 0 ) + vget_lane_f32( dm, 1 ) );

    const uint32x4_t sign_odd  = { 0u, 0x80000000u, 0u, 0x80000000u };
    const uint32x4_t sign_even = { 0x80000000u, 0u, 0x80000000u, 0u };
    const uint8x16_t idx3175   = { 12, 13, 14, 15, 4, 5, 6, 7, 28, 29, 30, 31, 20, 21, 22, 23 };
    const uint8x16_t idx2064   = { 8, 9, 10, 11, 0, 1, 2, 3, 24, 25, 26, 27, 16, 17, 18, 19 };
    float32x4_t      out0      = neon::xor_f32( neon::tbl2_f32( X, Y, idx3175 ), sign_odd );
    float32x4_t      out1      = neon::xor_f32( neon::tbl2_f32( X, Y, idx2064 ), sign_even );
    float32x4_t      out2      = neon::xor_f32( neon::tbl2_f32( Z, W, idx3175 ), sign_odd );
    float32x4_t      out3      = neon::xor_f32( neon::tbl2_f32( Z, W, idx2064 ), sign_even );

    mat4f r;
    r._r[0].s = vmulq_n_f32( out0, inv );
    r._r[1].s = vmulq_n_f32( out1, inv );
    r._r[2].s = vmulq_n_f32( out2, inv );
    r._r[3].s = vmulq_n_f32( out3, inv );
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = vmulq_f32( a._r[0].s, b._r[0].s );
    r._r[1].s = vmulq_f32( a._r[1].s, b._r[1].s );
    r._r[2].s = vmulq_f32( a._r[2].s, b._r[2].s );
    r._r[3].s = vmulq_f32( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx
