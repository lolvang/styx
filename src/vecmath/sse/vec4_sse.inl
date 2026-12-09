#pragma once

// vec4 (double) for the levels with SSE2 but without AVX: each operation on the two 128-bit
// halves, h[0] = [ x y ] and h[1] = [ z w ].

#include "helpers/sums.inl"

namespace styx {

  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setr_pd( z, w );
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    h[0] = v.h[0];
    h[1] = _mm_move_sd( _mm_set1_pd( w ), v.h[1] ); // [ z w ]
  }
  inline vec4::vec4( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = h[0];
  }
  inline vec4::vec4( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( d, d ) );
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
  inline vec4 &vec4::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( o, o ) );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_add_pd( h[0], vv );
    h[1]       = _mm_add_pd( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_sub_pd( h[0], vv );
    h[1]       = _mm_sub_pd( h[1], vv );
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    h[1] = _mm_mul_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_pd( h[1], oo );
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_pd( h[1], o.h[1] );
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_pd( h[1], oo );
    return *this;
  }

  inline vec_union_f vec4::to128() const {
    return helpers::make_vec_union_f( _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) ) );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    vec4 r;
    r.h[0] = _mm_xor_pd( v.h[0], helpers::signs_pd() );
    r.h[1] = _mm_xor_pd( v.h[1], helpers::signs_pd() );
    return r;
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_add_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_add_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_add_pd( v.h[0], ss );
    r.h[1] = _mm_add_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_add_pd( ss, v.h[0] );
    r.h[1] = _mm_add_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_sub_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_sub_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_sub_pd( v.h[0], ss );
    r.h[1] = _mm_sub_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_sub_pd( ss, v.h[0] );
    r.h[1] = _mm_sub_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_mul_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_mul_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_mul_pd( v.h[0], ss );
    r.h[1] = _mm_mul_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_mul_pd( ss, v.h[0] );
    r.h[1] = _mm_mul_pd( ss, v.h[1] );
    return r;
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_div_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_div_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_div_pd( v.h[0], ss );
    r.h[1] = _mm_div_pd( v.h[1], ss );
    return r;
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    __m128d ss = _mm_set1_pd( s );
    vec4    r;
    r.h[0] = _mm_div_pd( ss, v.h[0] );
    r.h[1] = _mm_div_pd( ss, v.h[1] );
    return r;
  }

  // The sum of the products in the scalar version's order (sum4_sd), so the results are bit for
  // bit the scalar ones.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    return _mm_cvtsd_f64(
      sse::sum4_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_pd( a.h[1], b.h[1] ) )
    );
  }
  inline fp64 len( const vec4 &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec4 norm( const vec4 &a ) {
    __m128d s = sse::sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    __m128d l = _mm_unpacklo_pd( s, s ); // [ l l ]
    vec4    r;
    r.h[0] = _mm_div_pd( a.h[0], l );
    r.h[1] = _mm_div_pd( a.h[1], l );
    return r;
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    vec4 r;
    r.h[0] = _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] );
    r.h[1] = _mm_min_pd( _mm_max_pd( min.h[1], a.h[1] ), max.h[1] );
    return r;
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_min_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_min_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.h[0] = _mm_max_pd( a.h[0], b.h[0] );
    r.h[1] = _mm_max_pd( a.h[1], b.h[1] );
    return r;
  }
  inline vec4 sgn( const vec4 &a ) {
    vec4 r;
    r.h[0] = _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() );
    r.h[1] = _mm_or_pd( _mm_and_pd( a.h[1], helpers::signs_pd() ), helpers::ones_pd() );
    return r;
  }
} // namespace styx
