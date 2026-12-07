#pragma once

// mat2f from the avx level up: the whole matrix in one xmm, [ m00 m01 m10 m11 ], as at the sse
// levels (a 2x2 fills one xmm, so there is no width to gain). The same code as sse/mat2f_sse.inl,
// with FMA where the level has it, as the scalar version on an FMA build.

namespace styx {

  inline mat2f::mat2f( fp32 v ) { _m.s = _mm_set1_ps( v ); }

  // clang-format off
  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    _m.s = _mm_setr_ps( m00, m01, m10, m11 );
  }
  // clang-format on

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) { _m.s = _mm_movelh_ps( r0.s, r1.s ); }

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) { _m.s = _mm_movelh_ps( r0, r1 ); }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.s = _mm_movelh_ps( helpers::cvt_m128( r0 ), helpers::cvt_m128( r1 ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    _m.s = o._m.s;
    return *this;
  }

  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    _m.s = _mm_add_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    _m.s = _mm_sub_ps( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    _m.s = helpers::m2f_product( _m.s, o._m.s );
    return *this;
  }

  inline mat2f &mat2f::operator*=( fp32 o ) {
    _m.s = _mm_mul_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    _m.s = _mm_div_ps( _m.s, _mm_set1_ps( o ) );
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const {
    vec2f r;
    r.s = helpers::m2f_row( _m.s, n );
    return r;
  }

  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }

  // NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpeq_ps( a._m.s, b._m.s ) ) == 0xF;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return _mm_movemask_ps( _mm_cmpneq_ps( a._m.s, b._m.s ) ) != 0;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0).
  inline mat2f operator-( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_xor_ps( m._m.s, _mm_set1_ps( -0.0f ) );
    return r;
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_add_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_sub_ps( a._m.s, b._m.s );
    return r;
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = helpers::m2f_product( a._m.s, b._m.s );
    return r;
  }

  // Element j of v * m is v0 m[0][j] + v1 m[1][j], as in the scalar version (with FMA
  // fmadd( v0, m[0][j], v1 m[1][j] )): v0 and v1 broadcast, times the rows [ m00 m01 0 0 ] and
  // [ m10 m11 0 0 ], loaded as 8 bytes each (they only need the matrix, so a chain through v waits
  // for one shuffle, the products and the sum, and the rows take no shuffle). z and w are v0 0 + v1
  // 0, -0 or NaN for negative or infinite elements, so they are cleared to +0.
  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    __m128 m0 = helpers::m2f_row_load( m._m.a, 0 );                    // [ m00 m01 0 0 ]
    __m128 m1 = helpers::m2f_row_load( m._m.a, 1 );                    // [ m10 m11 0 0 ]
    __m128 x0 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 x1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
#if defined( VECMATH_HAS_FMA )
    __m128 sum = _mm_fmadd_ps( x0, m0, _mm_mul_ps( x1, m1 ) );
#else
    __m128 sum = _mm_add_ps( _mm_mul_ps( x0, m0 ), _mm_mul_ps( x1, m1 ) );
#endif
    vec2f r;
    r.s = helpers::keep_xy_ps( sum );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i][0], v0, m[i][1] v1 ), as in the scalar version: the matrix
  // times [ v0 v1 v0 v1 ], each odd product moved under the even element before it and added to
  // that element's fused product; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 vv  = _mm_movelh_ps( v.s, v.s );                         // [ v0 v1 v0 v1 ]
    __m128 p   = _mm_mul_ps( m._m.s, vv );                          // [ p00 p01 p10 p11 ]
    __m128 odd = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 3, 3, 1, 1 ) ); // [ p01 p01 p11 p11 ]
    __m128 sum = _mm_fmadd_ps( m._m.s, vv, odd );                   // [ r0 .. r1 .. ]
    vec2f  r;
    r.s = _mm_shuffle_ps( sum, _mm_setzero_ps(), _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ r0 r1 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i][0] v0 + m[i][1] v1: the matrix times [ v0 v1 v0 v1 ], then the
  // even and odd products added, as in the scalar version; z and w are +0.
  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 vv   = _mm_movelh_ps( v.s, v.s );                            // [ v0 v1 v0 v1 ]
    __m128 p    = _mm_mul_ps( m._m.s, vv );                             // [ p00 p01 p10 p11 ]
    __m128 even = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 2, 0 ) ); // [ p00 p10 0 0 ]
    __m128 odd  = _mm_shuffle_ps( p, zero, _MM_SHUFFLE( 0, 0, 3, 1 ) ); // [ p01 p11 0 0 ]
    vec2f  r;
    r.s = _mm_add_ps( even, odd );
    return r;
  }
#endif

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    mat2f r;
    r._m.s = _mm_mul_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &v ) {
    mat2f r;
    r._m.s = _mm_div_ps( m._m.s, _mm_set1_ps( v ) );
    return r;
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r;
    r._m.s = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 3, 1, 2, 0 ) ); // [ m00 m10 m01 m11 ]
    return r;
  }

  inline fp32 determinant( const mat2f &m ) { return _mm_cvtss_f32( helpers::m2f_det( m._m.s ) ); }

  // [ m11 -m01 ; -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2f inverse( const mat2f &m ) {
    __m128 det = helpers::m2f_det( m._m.s );
    det        = _mm_shuffle_ps( det, det, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 adj = _mm_shuffle_ps( m._m.s, m._m.s, _MM_SHUFFLE( 0, 2, 1, 3 ) ); // [ m11 m01 m10 m00 ]
    adj        = _mm_xor_ps( adj, _mm_setr_ps( 0.0f, -0.0f, -0.0f, 0.0f ) );
    mat2f r;
    r._m.s = _mm_div_ps( adj, det );
    return r;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    mat2f r;
    r._m.s = _mm_mul_ps( a._m.s, b._m.s );
    return r;
  }

} // namespace styx
