#pragma once

// mat2 (double) from the avx level up: the whole matrix in one ymm, [ m00 m01 m10 m11 ]. The
// element-wise operations work on it whole; the products, determinant and inverse read the rows
// as its 128-bit halves. Every operation that writes a matrix builds it in a register and stores
// it whole, so a later 32-byte load takes it straight from the store.

#include "helpers/lanes.inl"
#include "helpers/mat2_avx_helpers.inl"

namespace styx {

  inline mat2::mat2( fp64 v ) { _m.s = _mm256_set1_pd( v ); }

  // clang-format off
  inline mat2::mat2(
    fp64 m00, fp64 m01,
    fp64 m10, fp64 m11
  ) {
    _m.s = _mm256_setr_pd( m00, m01, m10, m11 );
  }
  // clang-format on

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.s = avx::mat2_from_rows( avx::low_pd( r0.s ), avx::low_pd( r1.s ) );
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _m.s = _mm256_cvtps_pd( _mm_movelh_ps( r0, r1 ) );
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.s = avx::mat2_from_rows( avx::low_pd( r0.s ), avx::low_pd( r1.s ) );
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _m.s = o._m.s;
    return *this;
  }

  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _m.s = _mm256_add_pd( _m.s, o._m.s );
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _m.s = _mm256_sub_pd( _m.s, o._m.s );
    return *this;
  }

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    _m.s = avx::mat2_product( *this, o );
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    _m.s = _mm256_mul_pd( _m.s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    _m.s = _mm256_div_pd( _m.s, _mm256_set1_pd( o ) );
    return *this;
  }

  // Row n as a vec2, [ mn0 mn1 0 0 ].
  inline vec2 mat2::operator()( uint32 n ) const {
    vec2 r;
    r.s = _mm256_zextpd128_pd256( _m.h[n] );
    return r;
  }

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }

  // NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return _mm256_movemask_pd( _mm256_cmp_pd( a._m.s, b._m.s, _CMP_EQ_OQ ) ) == 0xF;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return _mm256_movemask_pd( _mm256_cmp_pd( a._m.s, b._m.s, _CMP_NEQ_UQ ) ) != 0;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0).
  inline mat2 operator-( const mat2 &m ) {
    mat2 r;
    r._m.s = _mm256_xor_pd( m._m.s, _mm256_set1_pd( -0.0 ) );
    return r;
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_add_pd( a._m.s, b._m.s );
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_sub_pd( a._m.s, b._m.s );
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = avx::mat2_product( a, b );
    return r;
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.s = _mm256_zextpd128_pd256( avx::mat2_row_mul( avx::low_pd( v.s ), m ) );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].x, v.x, m[i].y v.y ), as in the scalar version: column 0 of
  // m (unpacked) times the broadcast v.x, plus the products m[i].y v.y taken from the rows times
  // v (an FMA needs its factors in the transposed layout, the plain product can be transposed
  // after the multiply); z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = avx::low_pd( v.s );          // [ v0 v1 ]
    __m128d r0  = m._m.h[0];                   // [ m00 m01 ]
    __m128d r1  = m._m.h[1];                   // [ m10 m11 ]
    __m128d p0  = _mm_mul_pd( r0, v01 );       // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( r1, v01 );       // [ p10 p11 ]
    __m128d c0  = _mm_unpacklo_pd( r0, r1 );   // [ m00 m10 ]
    __m128d x   = _mm_unpacklo_pd( v01, v01 ); // [ v0 v0 ]
    __m128d sum = _mm_fmadd_pd( c0, x, _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = avx::low_pd( v.s );           // [ v0 v1 ]
    __m128d p0  = _mm_mul_pd( m._m.h[0], v01 ); // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( m._m.h[1], v01 ); // [ p10 p11 ]
    __m128d sum = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ p00+p01 p10+p11 0 0 ]
    return r;
  }
#endif

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    mat2 r;
    r._m.s = _mm256_mul_pd( m._m.s, _mm256_set1_pd( v ) );
    return r;
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &v ) {
    mat2 r;
    r._m.s = _mm256_div_pd( m._m.s, _mm256_set1_pd( v ) );
    return r;
  }

#if defined( VECMATH_HAS_AVX2 )
  inline mat2 transpose( const mat2 &m ) {
    mat2 r;
    r._m.s = _mm256_permute4x64_pd( m._m.s, _MM_SHUFFLE( 3, 1, 2, 0 ) ); // [ m00 m10 m01 m11 ]
    return r;
  }
#else
  // The halves swapped, then [ m00 m10 | . . ] and [ . . | m01 m11 ] unpacked and blended, all in
  // registers.
  inline mat2 transpose( const mat2 &m ) {
    __m256d sw = _mm256_permute2f128_pd( m._m.s, m._m.s, 0x01 ); // [ m10 m11 m00 m01 ]
    __m256d lo = _mm256_unpacklo_pd( m._m.s, sw );               // [ m00 m10 m10 m00 ]
    __m256d hi = _mm256_unpackhi_pd( sw, m._m.s );               // [ m11 m01 m01 m11 ]
    mat2    r;
    r._m.s = _mm256_blend_pd( lo, hi, 0xC ); // [ m00 m10 m01 m11 ]
    return r;
  }
#endif

  inline fp64 determinant( const mat2 &m ) { return _mm_cvtsd_f64( avx::mat2_det( m ) ); }

  // [ m11 -m01 ; -m10 m00 ] / det, each element divided as in the scalar version; the determinant
  // is computed in every lane (avx::mat2_det4), so it needs no broadcast.
  inline mat2 inverse( const mat2 &m ) {
    __m256d adj = _mm256_xor_pd(
      avx::mat2_adj_unsigned( m._m.s ), _mm256_setr_pd( 0.0, -0.0, -0.0, 0.0 )
    ); // [ m11 -m01 -m10 m00 ]
    mat2 r;
    r._m.s = _mm256_div_pd( adj, avx::mat2_det4( m._m.s ) );
    return r;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._m.s = _mm256_mul_pd( a._m.s, b._m.s );
    return r;
  }

} // namespace styx
