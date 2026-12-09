#pragma once

#include "helpers/dots.inl"

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec2f::vec2f( fp32 x, fp32 y ) { s = _mm_setr_ps( x, y, 0, 0 ); }
  inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ); }
  inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, helpers::mask_xy_ps() ); }

  inline vec2f::vec2f( const vec_union &d ) {
    s = _mm_and_ps( helpers::cvt_m128( d ), helpers::mask_xy_ps() );
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    s = o.s;
    return *this;
  }
  inline vec2f &vec2f::operator=( const __m128 &o ) {
    s = _mm_and_ps( o, helpers::mask_xy_ps() );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator+=( const fp32 o ) {
    s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) );
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator-=( const fp32 o ) {
    s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) );
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    s = _mm_mul_ps( s, o.s );
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    s = _mm_and_ps( _mm_mul_ps( s, _mm_set_ps1( o ) ), helpers::mask_xy_ps() ); // z, w: 0 o = -0 or
                                                                                // NaN
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    s = _mm_and_ps( _mm_div_ps( s, o.s ), helpers::mask_xy_ps() );
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), helpers::mask_xy_ps() );
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
  }
  inline bool operator!=( const vec2f &a, const vec2f &b ) {
    __m128 t = _mm_cmpeq_ps( a.s, b.s );
    return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
  }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  namespace avx {
    // A vec2f from a register whose z and w lanes are already 0, for the ops that keep the padding
    // at 0 (as avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's
    // chains.
    inline vec2f vec2f_no_mask( const __m128 &d ) {
      vec2f r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec2f operator-( const vec2f &v ) {
    return avx::vec2f_no_mask( _mm_xor_ps( v.s, helpers::signs_xy_ps() ) ); // z, w stay +0
  }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_add_ps( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its z and w lanes are +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec2f operator+( const vec2f &v, const fp32 o ) {
    return avx::vec2f_no_mask(
      _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ) )
    );
  }
  inline vec2f operator+( const fp32 o, const vec2f &v ) {
    return avx::vec2f_no_mask(
      _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), helpers::mask_xy_ps() ), v.s )
    );
  }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_sub_ps( a.s, b.s ) );
  }
  inline vec2f operator-( const vec2f &v, const fp32 s ) {
    return avx::vec2f_no_mask(
      _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), helpers::mask_xy_ps() ) )
    );
  }
  inline vec2f operator-( const fp32 s, const vec2f &v ) {
    return avx::vec2f_no_mask(
      _mm_sub_ps( _mm_and_ps( _mm_set_ps1( s ), helpers::mask_xy_ps() ), v.s )
    );
  }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_mul_ps( a.s, b.s ) );
  }
  inline vec2f operator*( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator*( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
  }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) {
    return vec2f( _mm_div_ps( a.s, b.s ) );
  }
  inline vec2f operator/( const vec2f &v, const fp32 s ) {
    return vec2f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
  }
  inline vec2f operator/( const fp32 s, const vec2f &v ) {
    return vec2f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
  }

  // ax bx + ay by, fused with VECMATH_HAS_FMA as the scalar version is.
  inline fp32 dot( const vec2f &a, const vec2f &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( avx::dot2_ss( a.s, b.s ) );
#else
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    return _mm_cvtss_f32( sums );
#endif
  }

  inline fp32 len( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( avx::dot2_ss( a.s, a.s ) ) );
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( _mm_sqrt_ss( sums ) );                         // sqrt(AB)
#endif
  }

  inline fp32 len_sqr( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    return dot( a, a );
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    return _mm_cvtss_f32( sums );                                        // DCBA
#endif
  }

  inline vec2f norm( const vec2f &a ) {
#if defined( VECMATH_HAS_FMA )
    __m128 sums = avx::dot2_ss( a.s, a.s ); // [ dot( a, a ) .. .. .. ]
#else
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
#endif
    // sqrt_ss before the broadcast, as in vec4f's norm: clang turns a broadcast of sqrt_ps into a
    // sqrt of all four lanes after the broadcast, which is slower.
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(AB) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return vec2f( _mm_div_ps( a.s, b ) );
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return avx::vec2f_no_mask( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_min_ps( a.s, b.s ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return avx::vec2f_no_mask( _mm_max_ps( a.s, b.s ) );
  }
  inline vec2f rot_90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) ); // 0   0   x
                                                                                        // -y
  }
  inline vec2f rot_n90( const vec2f &a ) {
    __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2f_no_mask( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) ); // 0   0  -x
                                                                                        // y
  }
  inline vec2f sgn( const vec2f &a ) {
    return avx::vec2f_no_mask(
      _mm_or_ps( _mm_and_ps( a.s, helpers::signs_xy_ps() ), helpers::ones_xy_ps() )
    );
  }

} // namespace styx
