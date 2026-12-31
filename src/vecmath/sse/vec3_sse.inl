#pragma once

// vec3 (double) for the levels with SSE2 but without AVX: h[0] = [ x y ], h[1] = [ z w ] with w
// +0. Operations whose w lane could become something else (-0, NaN) put +0 back with
// helpers::zero_hi_pd.

#include "helpers/sums.inl"
#include "helpers/vec3_sse_helpers.inl"

namespace styx {

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    h[0] = _mm_setr_pd( x, y );
    h[1] = _mm_setr_pd( z, 0 );
  }
  inline vec3::vec3( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = helpers::zero_hi_pd( h[0] );
  }
  inline vec3::vec3( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( d, d ) ) );
  }
  inline vec3::vec3( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = helpers::zero_hi_pd( d.h[1] );
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = helpers::zero_hi_pd( _mm_cvtps_pd( _mm_movehl_ps( o, o ) ) );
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

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) ) );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  // The compares of one lane keep a's w above it, which must not count.
  inline bool operator==( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    const __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), z );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpneq_sd( a.h[1], b.h[1] ) );
    const __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), z );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    return sse::vec3_halves(
      _mm_xor_pd( v.h[0], helpers::signs_pd() ),
      helpers::zero_hi_pd( _mm_xor_pd( v.h[1], helpers::signs_pd() ) )
    );
  }

  // The _sd forms on the high half leave w as it is (+0) in the first operand; where the scalar
  // comes first, helpers::zero_hi_pd puts +0 in w.
  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_add_pd( a.h[0], b.h[0] ), _mm_add_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_add_pd( v.h[0], ss ), _mm_add_sd( v.h[1], ss ) );
  }
  // s op v: the scalar half starts from [ s 0 ], so op_sd leaves w at +0 without zeroing it after
  // the op, on the vector's chain.
  inline vec3 operator+( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_add_pd( _mm_set1_pd( s ), v.h[0] ), _mm_add_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_sub_pd( a.h[0], b.h[0] ), _mm_sub_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_sub_pd( v.h[0], ss ), _mm_sub_sd( v.h[1], ss ) );
  }
  inline vec3 operator-( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_sub_pd( _mm_set1_pd( s ), v.h[0] ), _mm_sub_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_mul_pd( v.h[0], ss ), _mm_mul_sd( v.h[1], ss ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_mul_pd( _mm_set1_pd( s ), v.h[0] ), _mm_mul_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_div_pd( a.h[0], b.h[0] ), _mm_div_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    return sse::vec3_halves( _mm_div_pd( v.h[0], ss ), _mm_div_sd( v.h[1], ss ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return sse::vec3_halves(
      _mm_div_pd( _mm_set1_pd( s ), v.h[0] ), _mm_div_sd( _mm_set_sd( s ), v.h[1] )
    );
  }

  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return _mm_cvtsd_f64(
      sse::sum3_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_sd( a.h[1], b.h[1] ) )
    );
  }

  // a.yzx b.zxy - a.zxy b.yzx on the halves: [ x y ] from [ ay az ] [ az ax ] and b's, z from
  // [ ax ay ] times [ by bx ]. The same products and differences as the scalar formula, so the same
  // bits; w is +0. The scalar formula left the loads to the compiler: gcc read [ y z ] with one
  // 16-byte load at offset 8, which straddles the two stores that wrote the vector, so store
  // forwarding failed (gcc v1 op throughput 2.92 ns against clang's 0.33).
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m128d a_yz = _mm_shuffle_pd( a.h[0], a.h[1], 0x1 );            // [ ay az ]
    __m128d a_zx = _mm_shuffle_pd( a.h[1], a.h[0], 0x0 );            // [ az ax ]
    __m128d b_yz = _mm_shuffle_pd( b.h[0], b.h[1], 0x1 );            // [ by bz ]
    __m128d b_zx = _mm_shuffle_pd( b.h[1], b.h[0], 0x0 );            // [ bz bx ]
    __m128d t    = _mm_mul_pd( a.h[0], helpers::swap_pd( b.h[0] ) ); // [ ax by, ay bx ]
    vec3    r;
    r.h[0] = _mm_sub_pd( _mm_mul_pd( a_yz, b_zx ), _mm_mul_pd( a_zx, b_yz ) );
    r.h[1] = helpers::zero_hi_pd( _mm_sub_sd( t, _mm_unpackhi_pd( t, t ) ) );
    return r;
  }

  inline fp64 len( const vec3 &a ) {
    __m128d s = sse::sum3_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec3 norm( const vec3 &a ) {
    __m128d s = sse::sum3_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_sd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    return sse::vec3_halves(
      _mm_div_pd( a.h[0], _mm_unpacklo_pd( s, s ) ), _mm_div_sd( a.h[1], s )
    );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return sse::vec3_halves(
      _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] ),
      _mm_min_sd( _mm_max_sd( min.h[1], a.h[1] ), max.h[1] )
    );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_min_pd( a.h[0], b.h[0] ), _mm_min_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return sse::vec3_halves( _mm_max_pd( a.h[0], b.h[0] ), _mm_max_sd( a.h[1], b.h[1] ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    return sse::vec3_halves(
      _mm_or_pd( _mm_and_pd( a.h[0], helpers::signs_pd() ), helpers::ones_pd() ),
      helpers::zero_hi_pd(
        _mm_or_pd( _mm_and_pd( a.h[1], helpers::signs_pd() ), helpers::ones_pd() )
      )
    );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    const __m128d z = helpers::zero_hi_pd( _mm_cmpnle_sd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( _mm_or_pd( _mm_cmpnle_pd( a.h[0], b.h[0] ), z ) ) == 0;
  }
  inline vec3f float_below( const vec3 &x ) {
    const __m128  r0 = _mm_cvtpd_ps( x.h[0] ), r1 = _mm_cvtpd_ps( x.h[1] );
    const __m128  r      = _mm_movelh_ps( r0, r1 );
    const __m128d above0 = _mm_cmpgt_pd( _mm_cvtps_pd( r0 ), x.h[0] );
    const __m128d above1 = _mm_cmpgt_pd( _mm_cvtps_pd( r1 ), x.h[1] );
    const __m128  which =
      _mm_shuffle_ps( _mm_castpd_ps( above0 ), _mm_castpd_ps( above1 ), _MM_SHUFFLE( 2, 0, 2, 0 ) );
    const __m128 size = _mm_andnot_ps( _mm_set1_ps( -0.0f ), r );
    const __m128 step = _mm_add_ps(
      _mm_mul_ps( size, _mm_set1_ps( helpers::float_step_ratio ) ),
      _mm_set1_ps( helpers::float_step_least )
    );
    return vec3f( _mm_sub_ps( r, _mm_and_ps( which, step ) ) );
  }

} // namespace styx
