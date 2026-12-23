#pragma once

namespace styx {

  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) { s = neon::make_f32x4( x, y, z, w ); }
  inline vec4f::vec4f( const vec3f &v, fp32 w ) { s = vsetq_lane_f32( w, v.s, 3 ); }
  inline vec4f::vec4f( fp32 o ) { s = vdupq_n_f32( o ); }
  inline vec4f::vec4f( const float32x4_t &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = helpers::cvt_f32x4( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const float32x4_t &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = vaddq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = vsubq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = vmulq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = vmulq_n_f32( s, o );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = vdivq_f32( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = vdivq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return neon::all_eq_f32( a.s, b.s );
  }
  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return !neon::all_eq_f32( a.s, b.s );
  }
  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) { return vec4f( vnegq_f32( v.s ) ); }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) { return vec4f( vaddq_f32( a.s, b.s ) ); }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    return vec4f( vaddq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    return vec4f( vaddq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) { return vec4f( vsubq_f32( a.s, b.s ) ); }
  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    return vec4f( vsubq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    return vec4f( vsubq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) { return vec4f( vmulq_f32( a.s, b.s ) ); }
  inline vec4f operator*( const vec4f &v, const fp32 o ) { return vec4f( vmulq_n_f32( v.s, o ) ); }
  inline vec4f operator*( const fp32 o, const vec4f &v ) { return vec4f( vmulq_n_f32( v.s, o ) ); }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) { return vec4f( vdivq_f32( a.s, b.s ) ); }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    return vec4f( vdivq_f32( v.s, vdupq_n_f32( o ) ) );
  }
  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    return vec4f( vdivq_f32( vdupq_n_f32( o ), v.s ) );
  }

  inline fp32  dot( const vec4f &a, const vec4f &b ) { return neon::dot4_f32( a.s, b.s ); }
  inline fp32  len( const vec4f &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    return vec4f( vdivq_f32( a.s, vdupq_n_f32( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( neon::emin_f32( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( neon::emax_f32( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_u32() );
    return vec4f(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_f32() ) ) )
    );
  }

} // namespace styx
