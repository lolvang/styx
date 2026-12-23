#pragma once

namespace styx {

  namespace neon {
    inline vec2 vec2_xy( float64x2_t xy ) {
      vec2 r;
      r.h[0] = xy;
      r.h[1] = vdupq_n_f64( 0.0 );
      return r;
    }
  } // namespace neon

  inline vec2::vec2( fp64 x, fp64 y ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vdupq_n_f64( 0.0 );
  }
  inline vec2::vec2( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = vdupq_n_f64( 0.0 );
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec2 &vec2::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vdupq_n_f64( 0.0 );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    h[0] = vaddq_f64( h[0], vdupq_n_f64( v ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    h[0] = vsubq_f64( h[0], vdupq_n_f64( v ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    h[0] = vdivq_f64( h[0], vdupq_n_f64( o ) );
    return *this;
  }

  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( vcombine_f32( vcvt_f32_f64( h[0] ), vdup_n_f32( 0.0f ) ) );
  }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    return neon::all_eq_f64( a.h[0], b.h[0] );
  }
  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    return !neon::all_eq_f64( a.h[0], b.h[0] );
  }
  inline bool close( const vec2 &a, const vec2 &b ) { return close( a.x, b.x ) && close( a.y, b.y ); }

  inline vec2 operator-( const vec2 &v ) { return neon::vec2_xy( vnegq_f64( v.h[0] ) ); }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vaddq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vaddq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vaddq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vsubq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vsubq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vsubq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vmulq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vmulq_n_f64( v.h[0], s ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vmulq_n_f64( v.h[0], s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( vdivq_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return neon::vec2_xy( vdivq_f64( v.h[0], vdupq_n_f64( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return neon::vec2_xy( vdivq_f64( vdupq_n_f64( s ), v.h[0] ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) { return neon::dot2_f64( a.h[0], b.h[0] ); }
  inline fp64 len( const vec2 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }
  inline vec2 norm( const vec2 &a ) {
    return neon::vec2_xy( vdivq_f64( a.h[0], vdupq_n_f64( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return neon::vec2_xy( neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( neon::emin_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return neon::vec2_xy( neon::emax_f64( a.h[0], b.h[0] ) );
  }
  inline vec2 rot_90( const vec2 &a ) {
    return neon::vec2_xy( neon::xor_f64( neon::swap_f64( a.h[0] ), neon::signs_lo_u64() ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    return neon::vec2_xy( neon::xor_f64( neon::swap_f64( a.h[0] ), neon::signs_hi_u64() ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    uint64x2_t sign_bits = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    return neon::vec2_xy(
      vreinterpretq_f64_u64( vorrq_u64( sign_bits, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx
