#pragma once

namespace styx {

  namespace neon {
    // Row * mat3: fma( a2, b[2], fma( a0, b[0], a1 * b[1] ) )
    inline vec_union mat3_row_mul( float64x2_t r0, float64x2_t r1, const mat3 &b ) {
      vec_union out;
      float64x2_t s0 = vmulq_laneq_f64( b._r[1].h[0], r0, 1 );
      s0             = vfmaq_laneq_f64( s0, b._r[0].h[0], r0, 0 );
      out.h[0]       = vfmaq_laneq_f64( s0, b._r[2].h[0], r1, 0 );

      fp64 z = helpers::fmadd(
        vgetq_lane_f64( r1, 0 ), vgetq_lane_f64( b._r[2].h[1], 0 ),
        helpers::fmadd(
          vgetq_lane_f64( r0, 0 ), vgetq_lane_f64( b._r[0].h[1], 0 ),
          vgetq_lane_f64( r0, 1 ) * vgetq_lane_f64( b._r[1].h[1], 0 )
        )
      );
      out.h[1] = make_f64x2( z, 0.0 );
      return out;
    }
  } // namespace neon

  inline mat3::mat3( fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    float64x2_t s0 = neon::make_f64x2( s, 0.0 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = s0;
    }
  }

  // clang-format off
  inline mat3::mat3(
    fp64 m00, fp64 m01, fp64 m02,
    fp64 m10, fp64 m11, fp64 m12,
    fp64 m20, fp64 m21, fp64 m22
  ) {
    _r[0].h[0] = neon::make_f64x2( m00, m01 ); _r[0].h[1] = neon::make_f64x2( m02, 0.0 );
    _r[1].h[0] = neon::make_f64x2( m10, m11 ); _r[1].h[1] = neon::make_f64x2( m12, 0.0 );
    _r[2].h[0] = neon::make_f64x2( m20, m21 ); _r[2].h[1] = neon::make_f64x2( m22, 0.0 );
  }
  // clang-format on

  inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = r0.h[1];
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = r1.h[1];
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = r2.h[1];
  }
  inline mat3::mat3( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 ) {
    _r[0].h[0] = vcvt_f64_f32( vget_low_f32( r0 ) );
    _r[0].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r0 ) );
    _r[1].h[0] = vcvt_f64_f32( vget_low_f32( r1 ) );
    _r[1].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r1 ) );
    _r[2].h[0] = vcvt_f64_f32( vget_low_f32( r2 ) );
    _r[2].h[1] = neon::zero_hi_f64( vcvt_high_f64_f32( r2 ) );
  }
  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = neon::zero_hi_f64( r0.h[1] );
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = neon::zero_hi_f64( r1.h[1] );
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = neon::zero_hi_f64( r2.h[1] );
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    VECMATH_CHECK_ALIGN( mat3 );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = o._r[i].h[0];
      _r[i].h[1] = o._r[i].h[1];
    }
    return *this;
  }
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vaddq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vaddq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat3 &mat3::operator-=( const mat3 &o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vsubq_f64( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = vsubq_f64( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }
  inline mat3 &mat3::operator*=( const mat3 &o ) {
    vec_union r0 = neon::mat3_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = neon::mat3_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = neon::mat3_row_mul( _r[2].h[0], _r[2].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    return *this;
  }
  inline mat3 &mat3::operator*=( fp64 o ) {
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vmulq_n_f64( _r[i].h[0], o );
      _r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( _r[i].h[1], 0 ) * o, 0.0 );
    }
    return *this;
  }
  inline mat3 &mat3::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = vdivq_f64( _r[i].h[0], oo );
      _r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( _r[i].h[1], 0 ) / o, 0.0 );
    }
    return *this;
  }

  inline vec3 mat3::operator()( uint32 n ) const { return neon::vec3_raw( _r[n].h[0], _r[n].h[1] ); }
  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3 mat3::identity() { return mat3( 1, 0, 0, 0, 1, 0, 0, 0, 1 ); }

  inline bool operator==( const mat3 &a, const mat3 &b ) {
    uint64x2_t eq = vdupq_n_u64( 0xFFFFFFFFFFFFFFFFull );
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[0], b._r[i].h[0] ) );
      eq = vandq_u64( eq, vceqq_f64( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const mat3 &a, const mat3 &b ) { return !( a == b ); }
  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vnegq_f64( m._r[i].h[0] );
      r._r[i].h[1] = neon::xor_f64( m._r[i].h[1], neon::signs_lo_u64() );
    }
    return r;
  }
  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vaddq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vaddq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vsubq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vsubq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }
  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0] = neon::mat3_row_mul( a._r[0].h[0], a._r[0].h[1], b );
    r._r[1] = neon::mat3_row_mul( a._r[1].h[0], a._r[1].h[1], b );
    r._r[2] = neon::mat3_row_mul( a._r[2].h[0], a._r[2].h[1], b );
    return r;
  }
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec_union u = neon::mat3_row_mul( v.h[0], v.h[1], m );
    return neon::vec3_raw( u.h[0], u.h[1] );
  }
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    float64x2_t c0_01 = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    float64x2_t c1_01 = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    float64x2_t c2_01 = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    float64x2_t xy    = vmulq_laneq_f64( c1_01, v.h[0], 1 );
    xy                = vfmaq_laneq_f64( xy, c0_01, v.h[0], 0 );
    xy                = vfmaq_laneq_f64( xy, c2_01, v.h[1], 0 );
    fp64 z            = helpers::fmadd(
      vgetq_lane_f64( m._r[2].h[1], 0 ), vgetq_lane_f64( v.h[1], 0 ),
      helpers::fmadd(
        vgetq_lane_f64( m._r[2].h[0], 0 ), vgetq_lane_f64( v.h[0], 0 ),
        vgetq_lane_f64( m._r[2].h[0], 1 ) * vgetq_lane_f64( v.h[0], 1 )
      )
    );
    return neon::vec3_raw( xy, neon::make_f64x2( z, 0.0 ) );
  }
  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vmulq_n_f64( m._r[i].h[0], v );
      r._r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( m._r[i].h[1], 0 ) * v, 0.0 );
    }
    return r;
  }
  inline mat3 operator*( const fp64 v, const mat3 &m ) { return m * v; }
  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vdivq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = neon::make_f64x2(
        vgetq_lane_f64( a._r[i].h[1], 0 ) / vgetq_lane_f64( b._r[i].h[1], 0 ), 0.0
      );
    }
    return r;
  }
  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    float64x2_t ss = vdupq_n_f64( s );
    mat3        r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vdivq_f64( m._r[i].h[0], ss );
      r._r[i].h[1] = neon::make_f64x2( vgetq_lane_f64( m._r[i].h[1], 0 ) / s, 0.0 );
    }
    return r;
  }

  inline mat3 transpose( const mat3 &m ) {
    float64x2_t z = vdupq_n_f64( 0.0 );
    mat3        r;
    r._r[0].h[0] = vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    r._r[0].h[1] = neon::zero_hi_f64( m._r[2].h[0] );        // [ m20 0   ]
    r._r[1].h[0] = vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    r._r[1].h[1] = vzip2q_f64( m._r[2].h[0], z );            // [ m21 0   ]
    r._r[2].h[0] = vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    r._r[2].h[1] = m._r[2].h[1];                             // [ m22 0   ]
    return r;
  }

  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
    fp64 a = m._r[0].x, b = m._r[0].y, c = m._r[0].z;
    fp64 d = m._r[1].x, e = m._r[1].y, f = m._r[1].z;
    fp64 g = m._r[2].x, h = m._r[2].y, i = m._r[2].z;
    fp64 s = helpers::fmadd( a * e, i, b * f * g );
    s      = helpers::fmadd( c * d, h, s );
    s      = helpers::fnmadd( c * e, g, s );
    s      = helpers::fnmadd( b * d, i, s );
    return helpers::fnmadd( a * f, h, s );
    // clang-format on
  }

  inline mat3 inverse( const mat3 &m ) {
    float64x2_t z    = vdupq_n_f64( 0.0 );
    vec3        x0   = neon::vec3_raw( vzip1q_f64( m._r[0].h[0], m._r[1].h[0] ), neon::zero_hi_f64( m._r[2].h[0] ) );
    vec3        x1   = neon::vec3_raw( vzip2q_f64( m._r[0].h[0], m._r[1].h[0] ), vzip2q_f64( m._r[2].h[0], z ) );
    vec3        x2   = neon::vec3_raw( vzip1q_f64( m._r[0].h[1], m._r[1].h[1] ), m._r[2].h[1] );
    vec3        c0   = cross( x1, x2 );
    vec3        c1   = cross( x2, x0 );
    vec3        c2   = cross( x0, x1 );
    fp64        d    = dot( x0, c0 );
    float64x2_t det  = vdupq_n_f64( d );
    mat3        r;
    r._r[0].h[0] = vdivq_f64( c0.h[0], det );
    r._r[0].h[1] = neon::make_f64x2( vgetq_lane_f64( c0.h[1], 0 ) / d, 0.0 );
    r._r[1].h[0] = vdivq_f64( c1.h[0], det );
    r._r[1].h[1] = neon::make_f64x2( vgetq_lane_f64( c1.h[1], 0 ) / d, 0.0 );
    r._r[2].h[0] = vdivq_f64( c2.h[0], det );
    r._r[2].h[1] = neon::make_f64x2( vgetq_lane_f64( c2.h[1], 0 ) / d, 0.0 );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = vmulq_f64( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = vmulq_f64( a._r[i].h[1], b._r[i].h[1] );
    }
    return r;
  }

} // namespace styx
