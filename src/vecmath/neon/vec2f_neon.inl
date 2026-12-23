#pragma once

namespace styx {

  namespace neon {
    inline vec2f vec2f_raw( float32x4_t d ) {
      vec2f r;
      r.s = d;
      return r;
    }
  } // namespace neon

  inline vec2f::vec2f( fp32 x, fp32 y ) { s = neon::make_f32x4( x, y, 0.0f, 0.0f ); }
  inline vec2f::vec2f( fp32 o ) { s = neon::make_f32x4( o, o, 0.0f, 0.0f ); }
  inline vec2f::vec2f( const float32x4_t &d ) { s = neon::keep_xy_f32( d ); }
  inline vec2f::vec2f( const vec_union &d ) {
    s = vcombine_f32( vcvt_f32_f64( d.h[0] ), vdup_n_f32( 0.0f ) );
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const float32x4_t &o ) {
    s = neon::keep_xy_f32( o );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, neon::make_f32x4( o, o, 0.0f, 0.0f ) );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, neon::make_f32x4( o, o, 0.0f, 0.0f ) );
    return *this;
  }
  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = neon::keep_xy_f32( vmulq_n_f32( s, o ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = neon::keep_xy_f32( vdivq_f32( s, o.s ) );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = neon::keep_xy_f32( vdivq_f32( s, vdupq_n_f32( o ) ) );
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    return neon::all_eq_xy_f32( a.s, b.s );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    return !neon::all_eq_xy_f32( a.s, b.s );
  }
  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) {
    return neon::vec2f_raw( neon::xor_f32( v.s, neon::signs_xy_u32() ) );
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vaddq_f32( a.s, b.s ) );
  }
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( vaddq_f32( v.s, neon::make_f32x4( o, o, 0.0f, 0.0f ) ) );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( vaddq_f32( neon::make_f32x4( o, o, 0.0f, 0.0f ), v.s ) );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vsubq_f32( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( vsubq_f32( v.s, neon::make_f32x4( o, o, 0.0f, 0.0f ) ) );
  }
  inline vec2f operator-( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( vsubq_f32( neon::make_f32x4( o, o, 0.0f, 0.0f ), v.s ) );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( vmulq_f32( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vmulq_n_f32( v.s, o ) ) );
  }
  inline vec2f operator*( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vmulq_n_f32( v.s, o ) ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( a.s, b.s ) ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 o ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( v.s, vdupq_n_f32( o ) ) ) );
  }
  inline vec2f operator/( const fp32 o, const vec2f &v ) {
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( vdupq_n_f32( o ), v.s ) ) );
  }

  inline fp32  dot( const vec2f &a, const vec2f &b ) { return neon::dot2_f32( a.s, b.s ); }
  inline fp32  len( const vec2f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec2f &a ) { return dot( a, a ); }
  inline vec2f norm( const vec2f &a ) {
    fp32 l = std::sqrt( dot( a, a ) );
    return neon::vec2f_raw( neon::keep_xy_f32( vdivq_f32( a.s, vdupq_n_f32( l ) ) ) );
  }

  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return neon::vec2f_raw( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::emin_f32( a.s, b.s ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return neon::vec2f_raw( neon::emax_f32( a.s, b.s ) );
  }
  inline vec2f rot_90( const vec2f &a ) {
    float32x4_t yx = __builtin_shufflevector( a.s, a.s, 1, 0, 2, 3 );
    const uint32x4_t flip = { 0x80000000u, 0u, 0u, 0u };
    return neon::vec2f_raw( neon::xor_f32( yx, flip ) );
  }
  inline vec2f rot_n90( const vec2f &a ) {
    float32x4_t yx = __builtin_shufflevector( a.s, a.s, 1, 0, 2, 3 );
    const uint32x4_t flip = { 0u, 0x80000000u, 0u, 0u };
    return neon::vec2f_raw( neon::xor_f32( yx, flip ) );
  }
  inline vec2f sgn( const vec2f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_xy_u32() );
    return neon::vec2f_raw(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_xy_f32() ) ) )
    );
  }

} // namespace styx
