#pragma once

#include "helpers/dots.inl"
#include "helpers/lanes.inl"

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) { s = _mm256_setr_pd( x, y, z, w ); }
  // v's lanes and w in a register with one blend; built from the elements ( vec4( v.x, v.y, v.z,
  // w ) ) it takes a shuffle per element.
  inline vec4::vec4( const vec3 &v, fp64 w ) { s = _mm256_blend_pd( v.s, _mm256_set1_pd( w ), 8 ); }
  inline vec4::vec4( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline vec4::vec4( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline vec4::vec4( const __m256d &d ) { s = d; }
  inline vec4::vec4( const vec_union &d ) : vec4( d.s ) {}

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    s = o.s;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline vec4 &vec4::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_set1_pd( v ) );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( _mm256_cvtpd_ps( s ) );
  }
  inline vec_union vec4::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) { return vec4( _mm256_xor_pd( v.s, avx::signs_pd() ) ); }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_add_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_add_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_sub_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_sub_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    return vec4( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    return vec4( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    return vec4( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
  }

  // The sum of the products in the scalar version's order and fusion (dot4_sd), so the results
  // are bit for bit the scalar ones.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return _mm_cvtsd_f64( avx::dot4_sd( a.s, b.s ) );
  }
  inline fp64 len( const vec4 &a ) {
    __m128d s = avx::dot4_sd( a.s, a.s );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
#if defined( VECMATH_HAS_AVX2 )
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m256d ll = _mm256_broadcastsd_pd( _mm_sqrt_sd( s, s ) ); // [ l l l l ]
    return vec4( _mm256_div_pd( a.s, ll ) );
  }
#else
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s  = avx::dot4_sd( a.s, a.s );
    __m128d l  = _mm_movedup_pd( _mm_sqrt_sd( s, s ) );                     // [ l l ]
    __m256d ll = _mm256_insertf128_pd( _mm256_castpd128_pd256( l ), l, 1 ); // [ l l l l ]
    return vec4( _mm256_div_pd( a.s, ll ) );
  }
#endif
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    return vec4( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) { return vec4( _mm256_min_pd( a.s, b.s ) ); }
  inline vec4 emax( const vec4 &a, const vec4 &b ) { return vec4( _mm256_max_pd( a.s, b.s ) ); }
  inline vec4 sgn( const vec4 &a ) {
    return vec4( _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_pd() ), avx::ones_pd() ) );
  }
} // namespace styx
