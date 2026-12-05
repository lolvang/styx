#pragma once

#include "helpers/mat2f_sse_helpers.inl"

namespace styx {

  // clang-format off
    inline mat2f::mat2f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f(
      fp32 m00, fp32 m01,
      fp32 m10, fp32 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    _r[0].s = r0;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // Whole rows: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    return *this;
  }

  // Row i of a * b is row i of a times b (sse::mat2f_row); both rows are computed before either is
  // stored, so a *= a works.
  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    __m128 r0 = sse::mat2f_row( _r[0].s, o );
    __m128 r1 = sse::mat2f_row( _r[1].s, o );
    _r[0].s   = r0;
    _r[1].s   = r1;
    return *this;
  }

  // Whole rows times or over s, z and w cleared to +0 (helpers::keep_xy_ps).
  inline mat2f &mat2f::operator*=( fp32 o ) {
    __m128 s = _mm_set1_ps( o );
    _r[0].s  = helpers::keep_xy_ps( _mm_mul_ps( _r[0].s, s ) );
    _r[1].s  = helpers::keep_xy_ps( _mm_mul_ps( _r[1].s, s ) );
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    __m128 s = _mm_set1_ps( o );
    _r[0].s  = helpers::keep_xy_ps( _mm_div_ps( _r[0].s, s ) );
    _r[1].s  = helpers::keep_xy_ps( _mm_div_ps( _r[1].s, s ) );
    return *this;
  }

  inline vec2f &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    mat2f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  // x and y of both rows in one register each; NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2f &a, const mat2f &b ) {
    __m128 ea = _mm_movelh_ps( a._r[0].s, a._r[1].s ); // [ a00 a01 a10 a11 ]
    __m128 eb = _mm_movelh_ps( b._r[0].s, b._r[1].s ); // [ b00 b01 b10 b11 ]
    return _mm_movemask_ps( _mm_cmpeq_ps( ea, eb ) ) == 0xF;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    __m128 ea = _mm_movelh_ps( a._r[0].s, a._r[1].s );
    __m128 eb = _mm_movelh_ps( b._r[0].s, b._r[1].s );
    return _mm_movemask_ps( _mm_cmpneq_ps( ea, eb ) ) != 0;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x and y only: z and w stay +0.
  inline mat2f operator-( const mat2f &m ) {
    __m128 sign = helpers::signs_xy_ps();
    mat2f  r;
    r._r[0].s = _mm_xor_ps( m._r[0].s, sign );
    r._r[1].s = _mm_xor_ps( m._r[1].s, sign );
    return r;
  }

  // Whole rows: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._r[0].s = sse::mat2f_row( a._r[0].s, b );
    r._r[1].s = sse::mat2f_row( a._r[1].s, b );
    return r;
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    vec2f r;
    r.s = sse::mat2f_row( v.s, m );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].x, v.x, m[i].y v.y ), as in the scalar version: both rows in
  // one register times [ v0 v1 v0 v1 ], each odd product moved under the even element before it and
  // added to that element's fused product; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                         // [ v0 v1 v0 v1 ]
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );             // [ m00 m01 m10 m11 ]
    __m128 p    = _mm_mul_ps( rows, vv );                            // [ p00 p01 p10 p11 ]
    __m128 odd  = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 3, 3, 1, 1 ) ); // [ p01 p01 p11 p11 ]
    __m128 s    = _mm_fmadd_ps( rows, vv, odd );                     // [ r0 .. r1 .. ]
    vec2f  r;
    r.s = _mm_shuffle_ps( s, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ r0 r1 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i].x v.x + m[i].y v.y: both rows in one register, multiplied by
  // [ v0 v1 v0 v1 ], then the even and odd products added, as in the scalar version; z and w are
  // +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );                // [ m00 m01 m10 m11 ]
    __m128 p    = _mm_mul_ps( rows, vv );                               // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }
#endif

  // Whole rows times or over s (each element m s, as in the scalar version), z and w cleared.
  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    __m128 s = _mm_set1_ps( v );
    mat2f  r;
    r._r[0].s = helpers::keep_xy_ps( _mm_mul_ps( m._r[0].s, s ) );
    r._r[1].s = helpers::keep_xy_ps( _mm_mul_ps( m._r[1].s, s ) );
    return r;
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    __m128 sv = _mm_set1_ps( s );
    mat2f  r;
    r._r[0].s = helpers::keep_xy_ps( _mm_div_ps( m._r[0].s, sv ) );
    r._r[1].s = helpers::keep_xy_ps( _mm_div_ps( m._r[1].s, sv ) );
    return r;
  }

  inline mat2f transpose( const mat2f &m ) {
    __m128 zero = _mm_setzero_ps();
    __m128 t    = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    mat2f  r;
    r._r[0].s = _mm_movelh_ps( t, zero ); // [ m00 m10 0 0 ]
    r._r[1].s = _mm_movehl_ps( zero, t ); // [ m01 m11 0 0 ]
    return r;
  }

  inline fp32 determinant( const mat2f &m ) { return _mm_cvtss_f32( sse::mat2f_det( m ) ); }

  // [ m11 -m01 ] [ -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2f inverse( const mat2f &m ) {
    __m128 det  = sse::mat2f_det( m );
    det         = _mm_shuffle_ps( det, det, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );                   // [ m00 m01 m10 m11 ]
    __m128 adj  = _mm_shuffle_ps( rows, rows, _MM_SHUFFLE( 0, 2, 1, 3 ) ); // [ m11 m01 m10 m00 ]
    adj      = _mm_xor_ps( adj, _mm_setr_ps( 0.0f, -0.0f, -0.0f, 0.0f ) ); // [ m11 -m01 -m10 m00 ]
    __m128 q = _mm_div_ps( adj, det );
    __m128 zero = _mm_setzero_ps();
    mat2f  r;
    r._r[0].s = _mm_movelh_ps( q, zero );
    r._r[1].s = _mm_movehl_ps( zero, q );
    return r;
  }

  // Whole rows: z and w are +0 in both, and +0 +0 = +0.
  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    return r;
  }

} // namespace styx
