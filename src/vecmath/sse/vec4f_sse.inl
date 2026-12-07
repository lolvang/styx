#pragma once

#include "helpers/fast_norm.inl"
#include "helpers/sums.inl"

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

  inline __m128    vec4f::to128() const { return s; }
  inline vec_union vec4f::to256d() const { return helpers::cvt_vec_union( s ); }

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

#if defined( VECMATH_HAS_SSE4 )
  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version.
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
  }
  inline fp32 len( const vec4f &a ) {
    // The sum of dot( a, a ); _mm_dp_ps adds in the same order, but its speed varies from loop
    // to loop (see norm).
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
    return _mm_cvtss_f32( _mm_sqrt_ss( s ) );
  }
  inline fp32  len_sqr( const vec4f &a ) { return dot( a, a ); }
  inline vec4f norm( const vec4f &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
#if defined( VECMATH_FAST_NORM_ON )
    if( sse::fast_norm_ok( s ) ) {
      __m128 r = sse::fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return vec4f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec4f( _mm_div_ps( a.s, b ) );
  }
#else
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }
  inline fp32 len( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // B   A   AB DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline vec4f norm( const vec4f &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
#if defined( VECMATH_FAST_NORM_ON )
    if( sse::fast_norm_ok( sums ) ) {
      __m128 r = sse::fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return vec4f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    // sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it, slower
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(DCBA) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec4f( _mm_div_ps( a.s, b ) );
  }
#endif
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
  inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
  inline vec4f sgn( const vec4f &a ) {
    return vec4f( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx
