#pragma once

// mat2f from the avx level up: the whole matrix in one ymm, [ r0 | r1 ], z and w +0 in both
// halves. Every operation that writes a matrix writes it whole with one 32-byte store
// (avx/helpers/mat2f_avx_helpers.inl says why); determinant, m * v, v * m and inverse read rows
// with 16-byte loads inside it. Same bits as sse/mat2f_sse.inl.

#include "helpers/mat2f_avx_helpers.inl"

namespace styx {

  inline mat2f::mat2f( fp32 s ) {
    avx::m2f_store( *this, _mm256_setr_ps( s, s, 0, 0, s, s, 0, 0 ) );
  }

  // clang-format off
  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    avx::m2f_store( *this, _mm256_setr_ps(
      m00, m01, 0, 0,
      m10, m11, 0, 0
    ) );
  }
  // clang-format on

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
    avx::m2f_store(
      *this, avx::m2f_from_rows( helpers::keep_xy_ps( r0.s ), helpers::keep_xy_ps( r1.s ) )
    );
  }

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    avx::m2f_store( *this, _mm256_and_ps( avx::m2f_from_rows( r0, r1 ), avx::m2f_mask_xy() ) );
  }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    __m256 r = avx::m2f_from_rows( _mm256_cvtpd_ps( r0.s ), _mm256_cvtpd_ps( r1.s ) );
    avx::m2f_store( *this, _mm256_and_ps( r, avx::m2f_mask_xy() ) );
  }

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    avx::m2f_store( *this, avx::m2f_load( o ) );
    return *this;
  }

  // Whole matrix: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    avx::m2f_store( *this, _mm256_add_ps( avx::m2f_load( *this ), avx::m2f_load( o ) ) );
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    avx::m2f_store( *this, _mm256_sub_ps( avx::m2f_load( *this ), avx::m2f_load( o ) ) );
    return *this;
  }

  // The product is computed before it is stored, so a *= a works.
  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    avx::m2f_store( *this, avx::m2f_product( *this, o ) );
    return *this;
  }

  // Whole matrix times or over s, z and w cleared to +0.
  inline mat2f &mat2f::operator*=( fp32 o ) {
    __m256 r = _mm256_mul_ps( avx::m2f_load( *this ), _mm256_set1_ps( o ) );
    avx::m2f_store( *this, _mm256_and_ps( r, avx::m2f_mask_xy() ) );
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    __m256 r = _mm256_div_ps( avx::m2f_load( *this ), _mm256_set1_ps( o ) );
    avx::m2f_store( *this, _mm256_and_ps( r, avx::m2f_mask_xy() ) );
    return *this;
  }

  inline vec2f       &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }
  inline const vec2f &mat2f::operator()( uint32 n ) const { return *( (const vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }
  inline fp32  mat2f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    return avx::m2f_result( _mm256_setr_ps( 1, 0, 0, 0, 0, 1, 0, 0 ) );
  }

  // x and y of both rows (mask 0x33); NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2f &a, const mat2f &b ) {
    __m256 eq = _mm256_cmp_ps( avx::m2f_load( a ), avx::m2f_load( b ), _CMP_EQ_OQ );
    return ( _mm256_movemask_ps( eq ) & 0x33 ) == 0x33;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    __m256 ne = _mm256_cmp_ps( avx::m2f_load( a ), avx::m2f_load( b ), _CMP_NEQ_UQ );
    return ( _mm256_movemask_ps( ne ) & 0x33 ) != 0;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x and y only: z and w stay +0.
  inline mat2f operator-( const mat2f &m ) {
    __m256 sign = _mm256_setr_ps( -0.f, -0.f, 0.f, 0.f, -0.f, -0.f, 0.f, 0.f );
    return avx::m2f_result( _mm256_xor_ps( avx::m2f_load( m ), sign ) );
  }

  // Whole matrix: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    return avx::m2f_result( _mm256_add_ps( avx::m2f_load( a ), avx::m2f_load( b ) ) );
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    return avx::m2f_result( _mm256_sub_ps( avx::m2f_load( a ), avx::m2f_load( b ) ) );
  }

  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    return avx::m2f_result( avx::m2f_product( a, b ) );
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    vec2f r;
    r.s = avx::mat2f_row( v.s, m );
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

  // Whole matrix times or over s (each element m s, as in the scalar version), z and w cleared.
  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    __m256 r = _mm256_mul_ps( avx::m2f_load( m ), _mm256_set1_ps( v ) );
    return avx::m2f_result( _mm256_and_ps( r, avx::m2f_mask_xy() ) );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    __m256 r = _mm256_div_ps( avx::m2f_load( m ), _mm256_set1_ps( s ) );
    return avx::m2f_result( _mm256_and_ps( r, avx::m2f_mask_xy() ) );
  }

#if defined( VECMATH_HAS_AVX2 )
  // One lane permute of the whole matrix, z and w cleared (whatever they hold).
  inline mat2f transpose( const mat2f &m ) {
    __m256i idx = _mm256_setr_epi32( 0, 4, 0, 0, 1, 5, 0, 0 ); // [ m00 m10 .. .. | m01 m11 .. .. ]
    __m256  t   = _mm256_permutevar8x32_ps( avx::m2f_load( m ), idx );
    return avx::m2f_result( _mm256_and_ps( t, avx::m2f_mask_xy() ) );
  }
#else
  inline mat2f transpose( const mat2f &m ) {
    __m128 zero = _mm_setzero_ps();
    __m128 t    = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    return avx::m2f_result(
      avx::m2f_from_rows(
        _mm_movelh_ps( t, zero ), // [ m00 m10 0 0 ]
        _mm_movehl_ps( zero, t )  // [ m01 m11 0 0 ]
      )
    );
  }
#endif

  inline fp32 determinant( const mat2f &m ) { return _mm_cvtss_f32( avx::mat2f_det( m ) ); }

  // [ m11 -m01 ] [ -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2f inverse( const mat2f &m ) {
    __m128 det  = avx::mat2f_det( m );
    det         = _mm_shuffle_ps( det, det, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m128 rows = _mm_movelh_ps( m._r[0].s, m._r[1].s );                   // [ m00 m01 m10 m11 ]
    __m128 adj  = _mm_shuffle_ps( rows, rows, _MM_SHUFFLE( 0, 2, 1, 3 ) ); // [ m11 m01 m10 m00 ]
    adj      = _mm_xor_ps( adj, _mm_setr_ps( 0.0f, -0.0f, -0.0f, 0.0f ) ); // [ m11 -m01 -m10 m00 ]
    __m128 q = _mm_div_ps( adj, det );
#if defined( VECMATH_HAS_AVX2 )
    __m256i idx = _mm256_setr_epi32( 0, 1, 0, 0, 2, 3, 0, 0 ); // [ q0 q1 .. .. | q2 q3 .. .. ]
    __m256  r   = _mm256_permutevar8x32_ps( _mm256_castps128_ps256( q ), idx );
    return avx::m2f_result( _mm256_and_ps( r, avx::m2f_mask_xy() ) );
#else
    __m128 zero = _mm_setzero_ps();
    return avx::m2f_result(
      avx::m2f_from_rows( _mm_movelh_ps( q, zero ), _mm_movehl_ps( zero, q ) )
    );
#endif
  }

  // Whole matrix: z and w are +0 in both, and +0 +0 = +0.
  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return avx::m2f_result( _mm256_mul_ps( avx::m2f_load( a ), avx::m2f_load( b ) ) );
  }

} // namespace styx
