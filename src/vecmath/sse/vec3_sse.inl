#pragma once

// vec3 (double) for the levels with SSE2 but without AVX: h[0] = [ x y ], h[1] = [ z w ] with w
// +0. Operations whose w lane could become something else (-0, NaN) put +0 back with vec3_zw.

namespace styx {

  inline __m128d vec3_signbits() { return _mm_set1_pd( -0.0 ); }
  inline __m128d vec3_onebits() { return _mm_set1_pd( 1.0 ); }

  // [ v0 +0 ]: the high half of a vec3 from lane 0 of v.
  inline __m128d vec3_zw( const __m128d &v ) { return _mm_move_sd( _mm_setzero_pd(), v ); }

  inline vec3 vec3_halves( const __m128d &xy, const __m128d &zw ) {
    vec3 r;
    r.h[0] = xy;
    r.h[1] = zw;
    return r;
  }

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setr_pd( z, 0 );
  }
  inline vec3::vec3( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = vec3_zw( h[0] );
  }
  inline vec3::vec3( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = vec3_zw( _mm_cvtps_pd( _mm_movehl_ps( d, d ) ) );
  }
  inline vec3::vec3( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = vec3_zw( d.h[1] );
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = vec3_zw( _mm_cvtps_pd( _mm_movehl_ps( o, o ) ) );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_add_pd( h[0], vv );
    h[1]       = _mm_add_sd( h[1], vv );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    h[0]       = _mm_sub_pd( h[0], vv );
    h[1]       = _mm_sub_sd( h[1], vv );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    h[0] = _mm_mul_pd( h[0], o.h[0] );
    h[1] = _mm_mul_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_sd( h[1], oo );
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_sd( h[1], o.h[1] );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_sd( h[1], oo );
    return *this;
  }

  inline __m128 vec3::to128() const {
    return _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return vec3_halves(
      _mm_xor_pd( v.h[0], vec3_signbits() ), vec3_zw( _mm_xor_pd( v.h[1], vec3_signbits() ) )
    );
  }

  // The _sd forms on the high half leave w as it is (+0) in the first operand; where the scalar
  // comes first, vec3_zw puts +0 in w.
  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_add_pd( a.h[0], b.h[0] ), _mm_add_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_add_pd( v.h[0], ss ), _mm_add_sd( v.h[1], ss ) );
  }
  inline vec3 operator+( const fp64 s, const vec3 &v ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_add_pd( ss, v.h[0] ), vec3_zw( _mm_add_sd( ss, v.h[1] ) ) );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_sub_pd( a.h[0], b.h[0] ), _mm_sub_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_sub_pd( v.h[0], ss ), _mm_sub_sd( v.h[1], ss ) );
  }
  inline vec3 operator-( const fp64 s, const vec3 &v ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_sub_pd( ss, v.h[0] ), vec3_zw( _mm_sub_sd( ss, v.h[1] ) ) );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_mul_pd( v.h[0], ss ), _mm_mul_sd( v.h[1], ss ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_mul_pd( ss, v.h[0] ), vec3_zw( _mm_mul_sd( ss, v.h[1] ) ) );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_div_pd( a.h[0], b.h[0] ), _mm_div_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_div_pd( v.h[0], ss ), _mm_div_sd( v.h[1], ss ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    __m128d ss = _mm_set1_pd( s );
    return vec3_halves( _mm_div_pd( ss, v.h[0] ), vec3_zw( _mm_div_sd( ss, v.h[1] ) ) );
  }

  // Lane 0: ( p0 + p1 ) + p2 of lo = [ p0 p1 ], hi = [ p2 .. ], the scalar version's order.
  inline __m128d vec3_sum_sd( const __m128d &lo, const __m128d &hi ) {
    return _mm_add_sd( _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ), hi );
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return _mm_cvtsd_f64(
      vec3_sum_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) )
    );
  }

  // The scalar formula: clang builds it with two shuffles, reading [ y z ] with one unaligned load,
  // and ran it in 0.46 ns at v1 against 0.64 for the best SSE version (MSVC: 0.64 against 0.60).
  // The products are their own statements, so clang doesn't fuse them when the CPU has FMA (this
  // code has none: v1 and v2).
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    fp64 yz = a.y * b.z, zx = a.z * b.x, xy = a.x * b.y;
    fp64 zy = a.z * b.y, xz = a.x * b.z, yx = a.y * b.x;
    vec3 r;
    r.x = yz - zy;
    r.y = zx - xz;
    r.z = xy - yx;
    r.w = 0;
    return r;
  }

  inline fp64 len( const vec3 &a ) {
    __m128d s = vec3_sum_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec3 norm( const vec3 &a ) {
    __m128d s = vec3_sum_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    return vec3_halves( _mm_div_pd( a.h[0], _mm_unpacklo_pd( s, s ) ), _mm_div_sd( a.h[1], s ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return vec3_halves(
      _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] ),
      _mm_min_sd( _mm_max_sd( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_min_pd( a.h[0], b.h[0] ), _mm_min_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return vec3_halves( _mm_max_pd( a.h[0], b.h[0] ), _mm_max_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    return vec3_halves(
      _mm_or_pd( _mm_and_pd( a.h[0], vec3_signbits() ), vec3_onebits() ),
      vec3_zw( _mm_or_pd( _mm_and_pd( a.h[1], vec3_signbits() ), vec3_onebits() ) )
    );
  }

} // namespace styx
