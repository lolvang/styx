#pragma once

namespace styx {

  namespace neon {
    // Row * mat4: fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) ) )
    inline vec_union mat4_row_mul( float64x2_t r0, float64x2_t r1, const mat4 &b ) {
      vec_union out;
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        float64x2_t s = vmulq_laneq_f64( b._r[1].h[k], r0, 1 );
        s             = vfmaq_laneq_f64( s, b._r[0].h[k], r0, 0 );
        s             = vfmaq_laneq_f64( s, b._r[2].h[k], r1, 0 );
        out.h[k]      = vfmaq_laneq_f64( s, b._r[3].h[k], r1, 1 );
      }
      return out;
    }

    // 2x2 double block stored as two rows [ x0 x1 ], [ x2 x3 ].
    struct m2d {
      float64x2_t r0, r1;
    };

    // adjugate(a) * b = [ fmsub(a3, b0, a1*b2)  fmsub(a3, b1, a1*b3) ;
    //                     fmsub(a0, b2, a2*b0)  fmsub(a0, b3, a2*b1) ]
    inline m2d m2d_adj_mul( m2d a, m2d b ) {
      m2d o;
      o.r0 = vfmaq_laneq_f64( vmulq_laneq_f64( vnegq_f64( b.r1 ), a.r0, 1 ), b.r0, a.r1, 1 );
      o.r1 = vfmaq_laneq_f64( vmulq_laneq_f64( vnegq_f64( b.r0 ), a.r1, 0 ), b.r1, a.r0, 0 );
      return o;
    }

    // a * b = [ fma(a0, b0, a1*b2)  fma(a1, b3, a0*b1) ;
    //           fma(a2, b0, a3*b2)  fma(a3, b3, a2*b1) ]
    inline m2d m2d_mul( m2d a, m2d b ) {
      float64x2_t b03 = vzip1q_f64( b.r0, swap_f64( b.r1 ) ); // [ b0 b3 ]
      float64x2_t b21 = vzip1q_f64( b.r1, swap_f64( b.r0 ) ); // [ b2 b1 ]
      m2d         o;
      o.r0 = vfmaq_f64( vmulq_f64( swap_f64( a.r0 ), b21 ), a.r0, b03 );
      o.r1 = vfmaq_f64( vmulq_f64( swap_f64( a.r1 ), b21 ), a.r1, b03 );
      return o;
    }

    // a * adjugate(b) = [ fmsub(a0, b3, a1*b2)  fmsub(a1, b0, a0*b1) ;
    //                     fmsub(a2, b3, a3*b2)  fmsub(a3, b0, a2*b1) ]
    inline m2d m2d_mul_adj( m2d a, m2d b ) {
      float64x2_t b30 = vzip2q_f64( b.r1, swap_f64( b.r0 ) );             // [ b3 b0 ]
      float64x2_t b21 = vnegq_f64( vzip1q_f64( b.r1, swap_f64( b.r0 ) ) ); // [ -b2 -b1 ]
      m2d         o;
      o.r0 = vfmaq_f64( vmulq_f64( swap_f64( a.r0 ), b21 ), a.r0, b30 );
      o.r1 = vfmaq_f64( vmulq_f64( swap_f64( a.r1 ), b21 ), a.r1, b30 );
      return o;
    }
  } // namespace neon

  inline mat4::mat4( fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = ss;
    }
  }

  // clang-format off
  inline mat4::mat4(
    fp64 m00, fp64 m01, fp64 m02, fp64 m03,
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23,
    fp64 m30, fp64 m31, fp64 m32, fp64 m33
  ) {
    _r[0].h[0] = neon::make_f64x2( m00, m01 ); _r[0].h[1] = neon::make_f64x2( m02, m03 );
    _r[1].h[0] = neon::make_f64x2( m10, m11 ); _r[1].h[1] = neon::make_f64x2( m12, m13 );
    _r[2].h[0] = neon::make_f64x2( m20, m21 ); _r[2].h[1] = neon::make_f64x2( m22, m23 );
    _r[3].h[0] = neon::make_f64x2( m30, m31 ); _r[3].h[1] = neon::make_f64x2( m32, m33 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  inline mat4::mat4(
    const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
  ) {
    _r[0].h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _r[0].h[1] = vcvt_high_f64_f32( r0 );
    _r[1].h[0] = vcvt_f64_f32( vget_low_f32( r1 ) );
    _r[1].h[1] = vcvt_high_f64_f32( r1 );
    _r[2].h[0] = vcvt_f64_f32( vget_low_f32( r2 ) );
    _r[2].h[1] = vcvt_high_f64_f32( r2 );
    _r[3].h[0] = vcvt_f64_f32( vget_low_f32( r3 ) );
    _r[3].h[1] = vcvt_high_f64_f32( r3 );
  }
  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
    return *this;
  }
  inline mat4 &mat4::operator+=( const mat4 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vaddq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vaddq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat4 &mat4::operator-=( const mat4 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vsubq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vsubq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat4 &mat4::operator*=( const mat4 &o ) {
    vec_union r0 = neon::mat4_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = neon::mat4_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = neon::mat4_row_mul( _r[2].h[0], _r[2].h[1], o );
    vec_union r3 = neon::mat4_row_mul( _r[3].h[0], _r[3].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    _r[3]        = r3;
    return *this;
  }
  inline mat4 &mat4::operator*=( fp64 o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], o );
      _r[i].h[1] = vmulq_n_f64( _r[i].h[1], o );
    }
    return *this;
  }
  inline mat4 &mat4::operator/=( fp64 o ) {
    fp64 inv = 1.0 / o;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], inv );
      _r[i].h[1] = vmulq_n_f64( _r[i].h[1], inv );
    }
    return *this;
  }

  inline vec4 mat4::operator()( uint32 n ) const { return neon::vec4_raw( _r[n].h[0], _r[n].h[1] ); }
  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    // clang-format off
    return mat4(
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1
    );
    // clang-format on
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    uint64x2_t eq = vdupq_n_u64( 0xFFFFFFFFFFFFFFFFull );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[0], b._r[i].h[0] ) );
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat4 &a, const mat4 &b ) { return !( a == b ); }
  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }
  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vnegq_f64( m._r[i].h[0] );
      r._r[i].h[1] = vnegq_f64( m._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vaddq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vaddq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vsubq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vsubq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i] = neon::mat4_row_mul( a._r[i].h[0], a._r[i].h[1], b );
    }
    return r;
  }
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec_union u = neon::mat4_row_mul( v.h[0], v.h[1], m );
    return neon::vec4_raw( u.h[0], u.h[1] );
  }
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    float64x2_t c0_01 = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    float64x2_t c1_01 = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    float64x2_t c2_01 = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    float64x2_t c3_01 = vzip2q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m03 m13 ]
    float64x2_t lo    = vmulq_laneq_f64( c1_01, v.h[0], 1 );
    lo                = vfmaq_laneq_f64( lo, c0_01, v.h[0], 0 );
    lo                = vfmaq_laneq_f64( lo, c2_01, v.h[1], 0 );
    lo                = vfmaq_laneq_f64( lo, c3_01, v.h[1], 1 );

    float64x2_t c0_23 = vzip1q_f64( m._r[2].h[0], m._r[3].h[0] ); // [ m20 m30 ]
    float64x2_t c1_23 = vzip2q_f64( m._r[2].h[0], m._r[3].h[0] ); // [ m21 m31 ]
    float64x2_t c2_23 = vzip1q_f64( m._r[2].h[1], m._r[3].h[1] ); // [ m22 m32 ]
    float64x2_t c3_23 = vzip2q_f64( m._r[2].h[1], m._r[3].h[1] ); // [ m23 m33 ]
    float64x2_t hi    = vmulq_laneq_f64( c1_23, v.h[0], 1 );
    hi                = vfmaq_laneq_f64( hi, c0_23, v.h[0], 0 );
    hi                = vfmaq_laneq_f64( hi, c2_23, v.h[1], 0 );
    hi                = vfmaq_laneq_f64( hi, c3_23, v.h[1], 1 );
    return neon::vec4_raw( lo, hi );
  }
  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vmulq_n_f64( m._r[i].h[0], v );
      r._r[i].h[1] = vmulq_n_f64( m._r[i].h[1], v );
    }
    return r;
  }
  inline mat4 operator*( const fp64 v, const mat4 &m ) { return m * v; }
  inline mat4 operator/( const mat4 &m, const fp64 &s ) { return m * ( 1.0 / s ); }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 k = 0; k < 2; ++k ) {
      r._r[2 * k].h[0]     = vzip1q_f64( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k].h[1]     = vzip1q_f64( m._r[2].h[k], m._r[3].h[k] );
      r._r[2 * k + 1].h[0] = vzip2q_f64( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k + 1].h[1] = vzip2q_f64( m._r[2].h[k], m._r[3].h[k] );
    }
    return r;
  }

  // Exact Laplace expansion along rows 0 and 1, matching scalar FMA order bit for bit.
  inline fp64 determinant( const mat4 &m ) {
    const float64x2_t r0l = m._r[0].h[0], r0h = m._r[0].h[1];
    const float64x2_t r1l = m._r[1].h[0], r1h = m._r[1].h[1];
    const float64x2_t r2l = m._r[2].h[0], r2h = m._r[2].h[1];
    const float64x2_t r3l = m._r[3].h[0], r3h = m._r[3].h[1];

    float64x2_t r0rl = vextq_f64( r0l, r0h, 1 ), r0rh = vextq_f64( r0h, r0l, 1 );
    float64x2_t r1rl = vextq_f64( r1l, r1h, 1 ), r1rh = vextq_f64( r1h, r1l, 1 );
    float64x2_t r2rl = vextq_f64( r2l, r2h, 1 ), r2rh = vextq_f64( r2h, r2l, 1 );
    float64x2_t r3rl = vextq_f64( r3l, r3h, 1 ), r3rh = vextq_f64( r3h, r3l, 1 );

    float64x2_t al = neon::mul_sub_f64( r0l, r1rl, vmulq_f64( r0rl, r1l ) ); // [ a01 a12 ]
    float64x2_t ah = neon::mul_sub_f64( r0h, r1rh, vmulq_f64( r0rh, r1h ) ); // [ a23 a30 ]
    float64x2_t bl = neon::mul_sub_f64( r2l, r3rl, vmulq_f64( r2rl, r3l ) ); // [ b01 b12 ]
    float64x2_t bh = neon::mul_sub_f64( r2h, r3rh, vmulq_f64( r2rh, r3h ) ); // [ b23 b30 ]
    float64x2_t ca = neon::mul_sub_f64( r0l, r1h, vmulq_f64( r0h, r1l ) );   // [ a02 a13 ]
    float64x2_t cb = neon::mul_sub_f64( r2l, r3h, vmulq_f64( r2h, r3l ) );   // [ b02 b13 ]

    float64x2_t bh_neg = neon::xor_f64( bh, neon::signs_hi_u64() ); // [ b23 -b30 ]
    float64x2_t bl_neg = neon::xor_f64( bl, neon::signs_hi_u64() ); // [ b01 -b12 ]
    float64x2_t cc     = vmulq_f64( ca, neon::swap_f64( cb ) );     // [ a02*b13 a13*b02 ]
    float64x2_t s      = neon::mul_sub_f64( al, bh_neg, cc );       // [ s0 s1 ]
    float64x2_t t      = vfmaq_f64( s, ah, bl_neg );                // [ s02 s13 ]
    return vgetq_lane_f64( t, 0 ) + vgetq_lane_f64( t, 1 );
  }

  // Exact 2x2 block inverse matching scalar FMA order bit for bit.
  inline mat4 inverse( const mat4 &m ) {
    const neon::m2d A = { m._r[0].h[0], m._r[1].h[0] };
    const neon::m2d B = { m._r[0].h[1], m._r[1].h[1] };
    const neon::m2d C = { m._r[2].h[0], m._r[3].h[0] };
    const neon::m2d D = { m._r[2].h[1], m._r[3].h[1] };

    float64x2_t det_ab = neon::mul_sub_f64(
      vzip1q_f64( A.r0, B.r0 ), vzip2q_f64( A.r1, B.r1 ),
      vmulq_f64( vzip2q_f64( A.r0, B.r0 ), vzip1q_f64( A.r1, B.r1 ) )
    ); // [ |A| |B| ]
    float64x2_t det_cd = neon::mul_sub_f64(
      vzip1q_f64( C.r0, D.r0 ), vzip2q_f64( C.r1, D.r1 ),
      vmulq_f64( vzip2q_f64( C.r0, D.r0 ), vzip1q_f64( C.r1, D.r1 ) )
    ); // [ |C| |D| ]

    neon::m2d DC  = neon::m2d_adj_mul( D, C );
    neon::m2d AB  = neon::m2d_adj_mul( A, B );
    neon::m2d BDC = neon::m2d_mul( B, DC );
    neon::m2d DAB = neon::m2d_mul_adj( D, AB );
    neon::m2d ADC = neon::m2d_mul_adj( A, DC );
    neon::m2d CAB = neon::m2d_mul( C, AB );

    neon::m2d X = {
      vfmaq_laneq_f64( vnegq_f64( BDC.r0 ), A.r0, det_cd, 1 ),
      vfmaq_laneq_f64( vnegq_f64( BDC.r1 ), A.r1, det_cd, 1 )
    };
    neon::m2d Y = {
      vfmaq_laneq_f64( vnegq_f64( DAB.r0 ), C.r0, det_ab, 1 ),
      vfmaq_laneq_f64( vnegq_f64( DAB.r1 ), C.r1, det_ab, 1 )
    };
    neon::m2d Z = {
      vfmaq_laneq_f64( vnegq_f64( ADC.r0 ), B.r0, det_cd, 0 ),
      vfmaq_laneq_f64( vnegq_f64( ADC.r1 ), B.r1, det_cd, 0 )
    };
    neon::m2d W = {
      vfmaq_laneq_f64( vnegq_f64( CAB.r0 ), D.r0, det_ab, 0 ),
      vfmaq_laneq_f64( vnegq_f64( CAB.r1 ), D.r1, det_ab, 0 )
    };

    // |M| = fmsub( a0, x3, a1 * x2 ) + fmsub( b0, z3, b1 * z2 )
    float64x2_t a0b0 = vzip1q_f64( A.r0, B.r0 );
    float64x2_t a1b1 = vzip2q_f64( A.r0, B.r0 );
    float64x2_t x2z2 = vzip1q_f64( X.r1, Z.r1 );
    float64x2_t x3z3 = vzip2q_f64( X.r1, Z.r1 );
    float64x2_t dm   = neon::mul_sub_f64( a0b0, x3z3, vmulq_f64( a1b1, x2z2 ) );
    fp64        inv  = 1.0 / ( vgetq_lane_f64( dm, 0 ) + vgetq_lane_f64( dm, 1 ) );

    mat4 r;
    r._r[0].h[0] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( X.r1, X.r0 ), neon::signs_hi_u64() ), inv );
    r._r[0].h[1] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( Y.r1, Y.r0 ), neon::signs_hi_u64() ), inv );
    r._r[1].h[0] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( X.r1, X.r0 ), neon::signs_lo_u64() ), inv );
    r._r[1].h[1] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( Y.r1, Y.r0 ), neon::signs_lo_u64() ), inv );
    r._r[2].h[0] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( Z.r1, Z.r0 ), neon::signs_hi_u64() ), inv );
    r._r[2].h[1] = vmulq_n_f64( neon::xor_f64( vzip2q_f64( W.r1, W.r0 ), neon::signs_hi_u64() ), inv );
    r._r[3].h[0] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( Z.r1, Z.r0 ), neon::signs_lo_u64() ), inv );
    r._r[3].h[1] = vmulq_n_f64( neon::xor_f64( vzip1q_f64( W.r1, W.r0 ), neon::signs_lo_u64() ), inv );
    return r;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i].h[0] = vmulq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vmulq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }

} // namespace styx
