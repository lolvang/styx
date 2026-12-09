#pragma once

#include "helpers/dots.inl"
#include "helpers/lanes.inl"

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec2::vec2( fp64 x, fp64 y ) { s = _mm256_setr_pd( x, y, 0, 0 ); }
  inline vec2::vec2( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ); }
  inline vec2::vec2( const __m128 &d ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( d ), avx::mask_xy_pd() );
  }
  inline vec2::vec2( const __m256d &d ) { s = _mm256_and_pd( d, avx::mask_xy_pd() ); }
  inline vec2::vec2( const vec_union &d ) : vec2( d.s ) {}

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    s = o.s;
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xy_pd() ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    // z, w: 0 o = -0 or NaN
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), avx::mask_xy_pd() );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), avx::mask_xy_pd() );
    return *this;
  }

  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union vec2::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  namespace avx {
    // A vec2 from a register whose z and w lanes are already 0, for the ops that keep the padding
    // at 0 (as avx::vec3_no_mask): the register constructor's mask after every op lands on MSVC's
    // chains.
    inline vec2 vec2_no_mask( const __m256d &d ) {
      vec2 r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec2 operator-( const vec2 &v ) {
    return avx::vec2_no_mask( _mm256_xor_pd( v.s, avx::signs_xy_pd() ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_add_pd( a.s, b.s ) );
  }
  // With a scalar, the scalar is masked instead of the result: its z and w lanes are +0, so the
  // padding stays +0 (0 + 0, 0 - 0) and no mask follows the op on the vector's chain. A product
  // keeps its mask after the op: masking the scalar puts the mask on the scalar's chain, and clang
  // drops a mask after the op when the padding is never read (chains damped spring, float: 7%
  // slower masked before). Dividing by the vector masks the result too (0 / 0 is NaN).
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return avx::vec2_no_mask(
      _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ) )
    );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return avx::vec2_no_mask(
      _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ), v.s )
    );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return avx::vec2_no_mask(
      _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ) )
    );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return avx::vec2_no_mask(
      _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xy_pd() ), v.s )
    );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  // The scalar formula's sum on the low halves (dot2_sd), fused with VECMATH_HAS_FMA.
  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    return _mm_cvtsd_f64(
      avx::dot2_sd( _mm256_castpd256_pd128( a.s ), _mm256_castpd256_pd128( b.s ) )
    );
  }

  inline fp64 len( const vec2 &a ) {
    __m128d lo = _mm256_castpd256_pd128( a.s );
    __m128d s  = avx::dot2_sd( lo, lo );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec2 norm( const vec2 &a ) {
    __m128d lo = _mm256_castpd256_pd128( a.s );
    __m128d s  = avx::dot2_sd( lo, lo );
    return vec2( _mm256_div_pd( a.s, _mm256_set1_pd( _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) ) ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return avx::vec2_no_mask( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_min_pd( a.s, b.s ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return avx::vec2_no_mask( _mm256_max_pd( a.s, b.s ) );
  }
#if defined( VECMATH_HAS_AVX2 )
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#else
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return avx::vec2_no_mask( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#endif
  inline vec2 sgn( const vec2 &a ) {
    return avx::vec2_no_mask(
      _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_xy_pd() ), avx::ones_xy_pd() )
    );
  }

} // namespace styx
