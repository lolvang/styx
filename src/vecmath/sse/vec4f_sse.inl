#pragma once

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) { s = _mm_setr_ps( x, y, z, w ); }
  // v's lanes and w in a register: one blend, or two shuffles without SSE4. Built from the elements
  // ( vec4f( v.x, v.y, v.z, w ) ) it takes three inserts.
  inline vec4f::vec4f( const vec3f &v, fp32 w ) {
#if defined( VECMATH_HAS_SSE4 )
    s = _mm_blend_ps( v.s, _mm_set1_ps( w ), 8 );
#else
    __m128 wz = _mm_shuffle_ps( _mm_set_ss( w ), v.s, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ w w z z ]
    s         = _mm_shuffle_ps( v.s, wz, _MM_SHUFFLE( 0, 2, 1, 0 ) );              // [ x y z w ]
#endif
  }
  inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
  inline vec4f::vec4f( const __m128 &d ) { s = d; }
  inline vec4f::vec4f( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    s = o.s;
    return *this;
  }
  inline vec4f &vec4f::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) {
    return vec4f( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_add_ps( a.s, b.s ) );
  }
  inline vec4f operator+( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_add_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator+( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_add_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec4f operator-( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator-( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_sub_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec4f operator*( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator*( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec4f operator/( const vec4f &v, const fp32 s ) {
    return vec4f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec4f operator/( const fp32 s, const vec4f &v ) {
    return vec4f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

  // Each in the scalar version's order, with VECMATH_HAS_FMA fused as there (dot4_ss).
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    return _mm_cvtss_f32( helpers::dot4_ss( a.s, b.s ) );
  }
  inline fp32 len( const vec4f &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ss( helpers::dot4_ss( a.s, a.s ) ) );
  }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    return vec4f( _mm_div_ps( a.s, helpers::sqrt_all_ps( helpers::dot4_ss( a.s, a.s ) ) ) );
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx
