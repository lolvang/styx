#pragma once

namespace styx {

  namespace neon {
    inline vec3f vec3f_raw( float32x4_t d ) {
      vec3f r;
      r.s = d;
      return r;
    }
  } // namespace neon

  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) { s = neon::make_f32x4( x, y, z, 0.0f ); }
  inline vec3f::vec3f( fp32 o ) { s = neon::make_f32x4( o, o, o, 0.0f ); }
  inline vec3f::vec3f( const float32x4_t &d ) { s = neon::keep_xyz_f32( d ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = neon::keep_xyz_f32( helpers::cvt_f32x4( d ) );
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const float32x4_t &o ) {
    s = neon::keep_xyz_f32( o );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, neon::make_f32x4( o, o, o, 0.0f ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, neon::make_f32x4( o, o, o, 0.0f ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s = neon::keep_xyz_f32( vmulq_n_f32( s, o ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = neon::keep_xyz_f32( vdivq_f32( s, o.s ) );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = neon::keep_xyz_f32( vdivq_f32( s, vdupq_n_f32( o ) ) );
    return *this;
  }

  inline vec_union_f vec3f::to128() const { return *this; }
  inline vec_union   vec3f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    return neon::all_eq_xyz_f32( a.s, b.s );
  }
  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    return !neon::all_eq_xyz_f32( a.s, b.s );
  }
  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3f operator-( const vec3f &v ) {
    return neon::vec3f_raw( neon::xor_f32( v.s, neon::signs_xyz_u32() ) );
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vaddq_f32( a.s, b.s ) );
  }
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( vaddq_f32( v.s, neon::make_f32x4( o, o, o, 0.0f ) ) );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( vaddq_f32( neon::make_f32x4( o, o, o, 0.0f ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vsubq_f32( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( vsubq_f32( v.s, neon::make_f32x4( o, o, o, 0.0f ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( vsubq_f32( neon::make_f32x4( o, o, o, 0.0f ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( vmulq_f32( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vmulq_n_f32( v.s, o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vmulq_n_f32( v.s, o ) ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( a.s, b.s ) ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( v.s, vdupq_n_f32( o ) ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( vdupq_n_f32( o ), v.s ) ) );
  }

  inline fp32 dot( const vec3f &a, const vec3f &b ) { return neon::dot3_f32( a.s, b.s ); }

  // fma( a_rot1, b_rot2, -(a_rot2 * b_rot1) ), matching scalar fmsub( ay, bz, az * by ) etc.
  // rot1/rot2 zero lane 3 via tbl, so lane 3 is 0*0 - 0*0 = +0 (except Inf/NaN -> keep_xyz).
  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    float32x4_t a1 = neon::rot1_xyz_f32( a.s ); // [ ay az ax 0 ]
    float32x4_t b1 = neon::rot1_xyz_f32( b.s ); // [ by bz bx 0 ]
    float32x4_t a2 = neon::rot2_xyz_f32( a.s ); // [ az ax ay 0 ]
    float32x4_t b2 = neon::rot2_xyz_f32( b.s ); // [ bz bx by 0 ]
    return neon::vec3f_raw( vfmaq_f32( vmulq_f32( vnegq_f32( a2 ), b1 ), a1, b2 ) );
  }

  inline fp32  len( const vec3f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec3f &a ) { return dot( a, a ); }
  inline vec3f norm( const vec3f &a ) {
    fp32 l = std::sqrt( dot( a, a ) );
    return neon::vec3f_raw( neon::keep_xyz_f32( vdivq_f32( a.s, vdupq_n_f32( l ) ) ) );
  }

  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return neon::vec3f_raw( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::emin_f32( a.s, b.s ) );
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    return neon::vec3f_raw( neon::emax_f32( a.s, b.s ) );
  }
  inline vec3f sgn( const vec3f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_xyz_u32() );
    return neon::vec3f_raw(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_xyz_f32() ) ) )
    );
  }
  inline bool all_at_most( const vec3f &a, const vec3f &b ) {
    uint32x4_t in = vcleq_f32( a.s, b.s );
    return ( vgetq_lane_u32( in, 0 ) & vgetq_lane_u32( in, 1 ) & vgetq_lane_u32( in, 2 ) ) != 0;
  }

} // namespace styx
