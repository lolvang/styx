#pragma once

#include "helpers/dots.inl"
#include "helpers/fast_norm.inl"

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) { s = _mm_setr_ps( x, y, z, 0 ); }
  inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xyz_ps() ); }
  inline vec3f::vec3f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xyz_ps() );
  }

  inline vec3f &vec3f::operator=( const vec3f &o ) {
    VECMATH_CHECK_ALIGN( vec3f );
    s = o.s;
    return *this;
  }
  inline vec3f &vec3f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xyz_ps() );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const vec3f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const vec3f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) );
    return *this;
  }
  inline vec3f &vec3f::operator*=( const vec3f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec3f &vec3f::operator*=( fp32 o ) {
    s =
      _mm_and_ps( _mm_mul_ps( s, _mm_set_ps1( o ) ), helpers::mask_xyz_ps() ); // w: 0 o = -0 or NaN
    return *this;
  }
  inline vec3f &vec3f::operator/=( const vec3f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), helpers::mask_xyz_ps() );
    return *this;
  }
  inline vec3f &vec3f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), helpers::mask_xyz_ps() );
    return *this;
  }

  inline __m128    vec3f::to128() const { return s; }
  inline vec_union vec3f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec3f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }

  inline bool operator!=( const vec3f &a, const vec3f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  namespace avx {
    // A vec3f from a register whose w lane is already 0, for the ops that keep the padding at 0 (as
    // avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's chains.
    inline vec3f vec3f_no_mask( const __m128 &d ) {
      vec3f r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec3f operator-( const vec3f &v ) {
    return avx::vec3f_no_mask( _mm_xor_ps( v.s, helpers::signs_xyz_ps() ) ); // w stays +0
  }

  inline vec3f operator+( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  inline vec3f operator+( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) ) );
  }
  inline vec3f operator+( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ), v.s ) );
  }

  inline vec3f operator-( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec3f operator-( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ) ) );
  }
  inline vec3f operator-( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ), v.s ) );
  }

  inline vec3f operator*( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec3f operator*( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator*( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
  }

  inline vec3f operator/( const vec3f &a, const vec3f &b ) {
    return vec3f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec3f operator/( const vec3f &v, const fp32 o ) {
    return vec3f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
  }
  inline vec3f operator/( const fp32 o, const vec3f &v ) {
    return vec3f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xyz_ps() ), v.s ) );
  }

  // ( p0 + p1 ) + p2, the scalar version's order (with VECMATH_HAS_FMA its
  // fmadd( ax, bx, ay by ) + az bz). Not ( p0 + p1 ) + ( p2 + p3 ): p2 + p3 turns a -0 p2 into +0.
  inline fp32 dot( const vec3f &a, const vec3f &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot3_ss( a.s, b.s ) );
#else
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ss( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. .. .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( p, p ) ); // [ ( p0+p1 )+p2 .. .. .. ]
    return _mm_cvtss_f32( s );
#endif
  }

  inline vec3f cross( const vec3f &a, const vec3f &b ) {
    __m128 t1 = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m128 t2 = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
#if defined( VECMATH_HAS_FMA )
    // fmsub( a, t2, b t1 ): the scalar version's fmsub( ay, bz, az by ) and so on.
    __m128 result = _mm_fmsub_ps( a.s, t2, _mm_mul_ps( b.s, t1 ) );
#else
    __m128 result = _mm_sub_ps(
      _mm_mul_ps( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm_mul_ps( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
#endif
    return avx::vec3f_no_mask( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }

  inline fp32 len( const vec3f &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot3_ss( a.s, a.s ) ) );
#else
    return _mm_cvtss_f32( _mm_sqrt_ss( _mm_set_ss( dot( a, a ) ) ) );
#endif
  }
  inline fp32  len_sqr( const vec3f &a ) { return dot( a, a ); }
  inline vec3f norm( const vec3f &a ) {
#if defined( VECMATH_FAST_NORM_ON ) || defined( VECMATH_HAS_FMA )
#if defined( VECMATH_HAS_FMA )
    __m128 s = avx::dot3_ss( a.s, a.s ); // [ s .. .. .. ], as dot( a, a )
#else
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
#endif
#if defined( VECMATH_FAST_NORM_ON )
    if( avx::fast_norm_ok( s ) ) {
      __m128 r = avx::fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return vec3f( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    // sqrt_ss before the broadcast, as in vec4f's norm.
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec3f( _mm_div_ps( a.s, b ) );
#else
    // dpps puts the sum in every lane, so no broadcast; here it is faster than the sum above
    // (simd_paths v2 and avx, clang and MSVC: 1.25 against 1.32 ns).
    return vec3f( _mm_div_ps( a.s, _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) ) );
#endif
  }
  inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
    return avx::vec3f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec3f emin( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec3f emax( const vec3f &a, const vec3f &b ) {
    return avx::vec3f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec3f sgn( const vec3f &a ) {
    return avx::vec3f_no_mask(
      _mm_or_ps( _mm_and_ps( a.s, helpers::signs_xyz_ps() ), helpers::ones_xyz_ps() )
    );
  }

} // namespace styx
