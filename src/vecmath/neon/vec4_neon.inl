#pragma once

namespace styx {

  namespace neon {
    inline vec4 vec4_raw( float64x2_t lo, float64x2_t hi ) {
      vec4 r;
      r.h[0] = lo;
      r.h[1] = hi;
      return r;
    }
  } // namespace neon

  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    h[0] = neon::make_f64x2( x, y );
    h[1] = neon::make_f64x2( z, w );
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    h[0] = v.h[0];
    h[1] = vsetq_lane_f64( w, v.h[1], 1 );
  }
  inline vec4::vec4( fp64 v ) {
    h[0] = vdupq_n_f64( v );
    h[1] = h[0];
  }
  inline vec4::vec4( const float32x4_t &d ) {
    h[0] = vcvt_f64_f32( vget_low_f32( d ) );
    h[1] = vcvt_high_f64_f32( d );
  }
  inline vec4::vec4( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec4 &vec4::operator=( const float32x4_t &o ) {
    h[0] = vcvt_f64_f32( vget_low_f32( o ) );
    h[1] = vcvt_high_f64_f32( o );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    h[0] = vaddq_f64( h[0], o.h[0] );
    h[1] = vaddq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    float64x2_t vv = vdupq_n_f64( v );
    h[0]           = vaddq_f64( h[0], vv );
    h[1]           = vaddq_f64( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    h[0] = vsubq_f64( h[0], o.h[0] );
    h[1] = vsubq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    float64x2_t vv = vdupq_n_f64( v );
    h[0]           = vsubq_f64( h[0], vv );
    h[1]           = vsubq_f64( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    h[0] = vmulq_f64( h[0], o.h[0] );
    h[1] = vmulq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    h[0] = vmulq_n_f64( h[0], o );
    h[1] = vmulq_n_f64( h[1], o );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    h[0] = vdivq_f64( h[0], o.h[0] );
    h[1] = vdivq_f64( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    float64x2_t oo = vdupq_n_f64( o );
    h[0]           = vdivq_f64( h[0], oo );
    h[1]           = vdivq_f64( h[1], oo );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( helpers::cvt_f32x4( *this ) );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    uint64x2_t eq = vandq_u64( vceqq_f64( a.h[0], b.h[0] ), vceqq_f64( a.h[1], b.h[1] ) );
    return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
  }
  inline bool operator!=( const vec4 &a, const vec4 &b ) { return !( a == b ); }
  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    return neon::vec4_raw( vnegq_f64( v.h[0] ), vnegq_f64( v.h[1] ) );
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vaddq_f64( a.h[0], b.h[0] ), vaddq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vaddq_f64( v.h[0], ss ), vaddq_f64( v.h[1], ss ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vaddq_f64( ss, v.h[0] ), vaddq_f64( ss, v.h[1] ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vsubq_f64( a.h[0], b.h[0] ), vsubq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vsubq_f64( v.h[0], ss ), vsubq_f64( v.h[1], ss ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vsubq_f64( ss, v.h[0] ), vsubq_f64( ss, v.h[1] ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vmulq_f64( a.h[0], b.h[0] ), vmulq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return neon::vec4_raw( vmulq_n_f64( v.h[0], s ), vmulq_n_f64( v.h[1], s ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return neon::vec4_raw( vmulq_n_f64( v.h[0], s ), vmulq_n_f64( v.h[1], s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( vdivq_f64( a.h[0], b.h[0] ), vdivq_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vdivq_f64( v.h[0], ss ), vdivq_f64( v.h[1], ss ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    float64x2_t ss = vdupq_n_f64( s );
    return neon::vec4_raw( vdivq_f64( ss, v.h[0] ), vdivq_f64( ss, v.h[1] ) );
  }

  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return neon::dot4_f64( a.h[0], a.h[1], b.h[0], b.h[1] );
  }
  inline fp64 len( const vec4 &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
  inline vec4 norm( const vec4 &a ) {
    float64x2_t l = vdupq_n_f64( std::sqrt( dot( a, a ) ) );
    return neon::vec4_raw( vdivq_f64( a.h[0], l ), vdivq_f64( a.h[1], l ) );
  }

  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return neon::vec4_raw(
      neon::emin_f64( neon::emax_f64( min.h[0], a.h[0] ), max.h[0] ),
      neon::emin_f64( neon::emax_f64( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( neon::emin_f64( a.h[0], b.h[0] ), neon::emin_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    return neon::vec4_raw( neon::emax_f64( a.h[0], b.h[0] ), neon::emax_f64( a.h[1], b.h[1] ) );
  }
  inline vec4 sgn( const vec4 &a ) {
    uint64x2_t s0 = vandq_u64( vreinterpretq_u64_f64( a.h[0] ), neon::signs_u64() );
    uint64x2_t s1 = vandq_u64( vreinterpretq_u64_f64( a.h[1] ), neon::signs_u64() );
    return neon::vec4_raw(
      vreinterpretq_f64_u64( vorrq_u64( s0, vreinterpretq_u64_f64( neon::ones_f64() ) ) ),
      vreinterpretq_f64_u64( vorrq_u64( s1, vreinterpretq_u64_f64( neon::ones_f64() ) ) )
    );
  }

} // namespace styx
