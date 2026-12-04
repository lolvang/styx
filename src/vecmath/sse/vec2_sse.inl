#pragma once

// vec2 (double) for the levels with SSE2 but without AVX: x and y in the low half,
// h[0] = [ x y ]; the high half h[1] = [ z w ] stays +0.

namespace styx {

  inline __m128d vec2_signbits() { return _mm_set1_pd( -0.0 ); }
  inline __m128d vec2_onebits() { return _mm_set1_pd( 1.0 ); }

  // A vec2 with h[0] = xy and z = w = +0.
  inline vec2 vec2_xy( const __m128d &xy ) {
    vec2 r;
    r.h[0] = xy;
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  inline vec2::vec2( fp64 x, fp64 y ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_setzero_pd();
  }
  inline vec2::vec2( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = _mm_setzero_pd();
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_setzero_pd();
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    h[0] = _mm_add_pd( h[0], _mm_set1_pd( v ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    h[0] = _mm_sub_pd( h[0], _mm_set1_pd( v ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    h[0] = _mm_mul_pd( h[0], _mm_set1_pd( o ) );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    h[0] = _mm_div_pd( h[0], _mm_set1_pd( o ) );
    return *this;
  }

  inline __m128    vec2::to128() const { return _mm_cvtpd_ps( h[0] ); }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) {
    return _mm_movemask_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ) ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    return _mm_movemask_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ) ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    return vec2_xy( _mm_xor_pd( v.h[0], vec2_signbits() ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_add_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return vec2_xy( _mm_add_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return vec2_xy( _mm_add_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_sub_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return vec2_xy( _mm_sub_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return vec2_xy( _mm_sub_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_mul_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2_xy( _mm_mul_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2_xy( _mm_mul_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_div_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2_xy( _mm_div_pd( v.h[0], _mm_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2_xy( _mm_div_pd( _mm_set1_pd( s ), v.h[0] ) );
  }

  // Lane 0: p0 + p1 of p = [ p0 p1 ], the scalar version's sum.
  inline __m128d vec2_sum_sd( const __m128d &p ) {
    return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    return _mm_cvtsd_f64( vec2_sum_sd( _mm_mul_pd( a.h[0], b.h[0] ) ) );
  }

  inline fp64 len( const vec2 &a ) {
    __m128d s = vec2_sum_sd( _mm_mul_pd( a.h[0], a.h[0] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec2 norm( const vec2 &a ) {
    __m128d s = vec2_sum_sd( _mm_mul_pd( a.h[0], a.h[0] ) );
    s         = _mm_sqrt_sd( s, s );
    return vec2_xy( _mm_div_pd( a.h[0], _mm_unpacklo_pd( s, s ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return vec2_xy( _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_min_pd( a.h[0], b.h[0] ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return vec2_xy( _mm_max_pd( a.h[0], b.h[0] ) );
  }
  // ( -y, x ) and ( y, -x ): swap the lanes, then flip the sign of one.
  inline vec2 rot_90( const vec2 &a ) {
    __m128d yx = _mm_shuffle_pd( a.h[0], a.h[0], 1 );
    return vec2_xy( _mm_xor_pd( yx, _mm_setr_pd( -0.0, 0.0 ) ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m128d yx = _mm_shuffle_pd( a.h[0], a.h[0], 1 );
    return vec2_xy( _mm_xor_pd( yx, _mm_setr_pd( 0.0, -0.0 ) ) );
  }
  inline vec2 sgn( const vec2 &a ) {
    return vec2_xy( _mm_or_pd( _mm_and_pd( a.h[0], vec2_signbits() ), vec2_onebits() ) );
  }

} // namespace styx
