#pragma once

#include "helpers/lanes.inl"
#include "helpers/mat2_avx_helpers.inl"

namespace styx {

  // Every constructor builds its rows in registers: element stores followed by a row load stall
  // store forwarding.
  inline mat2::mat2( fp64 s ) {
    __m256d r = _mm256_setr_pd( s, s, 0, 0 );
    _r[0].s   = r;
    _r[1].s   = r;
  }

  // clang-format off
  inline mat2::mat2(
    fp64 m00, fp64 m01,
    fp64 m10, fp64 m11
  ) {
    _r[0].s = _mm256_setr_pd( m00, m01, 0, 0 );
    _r[1].s = _mm256_setr_pd( m10, m11, 0, 0 );
  }
  // clang-format on

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _r[0].s = _mm256_and_pd( r0.s, avx::mask_xy_pd() );
    _r[1].s = _mm256_and_pd( r1.s, avx::mask_xy_pd() );
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].s = _mm256_and_pd( _mm256_cvtps_pd( r0 ), avx::mask_xy_pd() );
    _r[1].s = _mm256_and_pd( _mm256_cvtps_pd( r1 ), avx::mask_xy_pd() );
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0].s = _mm256_and_pd( r0.s, avx::mask_xy_pd() );
    _r[1].s = _mm256_and_pd( r1.s, avx::mask_xy_pd() );
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // Whole rows: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2 &mat2::operator+=( const mat2 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    return *this;
  }

  // Row i of a * b is row i of a times b (avx::mat2_avx_row); both rows are computed before either
  // is stored, so a *= a works.
  inline mat2 &mat2::operator*=( const mat2 &o ) {
    __m256d r0 = avx::mat2_avx_row( _r[0].a, o );
    __m256d r1 = avx::mat2_avx_row( _r[1].a, o );
    _r[0].s    = r0;
    _r[1].s    = r1;
    return *this;
  }

  // x and y times or over s, z and w +0 (the low half, zero-extended).
  inline mat2 &mat2::operator*=( fp64 o ) {
    __m128d s = _mm_set1_pd( o );
    _r[0].s   = _mm256_zextpd128_pd256( _mm_mul_pd( avx::low_pd( _r[0].s ), s ) );
    _r[1].s   = _mm256_zextpd128_pd256( _mm_mul_pd( avx::low_pd( _r[1].s ), s ) );
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    __m128d s = _mm_set1_pd( o );
    _r[0].s   = _mm256_zextpd128_pd256( _mm_div_pd( avx::low_pd( _r[0].s ), s ) );
    _r[1].s   = _mm256_zextpd128_pd256( _mm_div_pd( avx::low_pd( _r[1].s ), s ) );
    return *this;
  }

  inline vec2       &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }
  inline const vec2 &mat2::operator()( uint32 n ) const { return *( (const vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }
  inline fp64  mat2::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat2 mat2::identity() {
    mat2 r;
    r._r[0].s = _mm256_setr_pd( 1, 0, 0, 0 );
    r._r[1].s = _mm256_setr_pd( 0, 1, 0, 0 );
    return r;
  }

  // x and y of both rows in one register each; NaN compares unequal, as in the scalar version.
  inline bool operator==( const mat2 &a, const mat2 &b ) {
    __m256d ea =
      _mm256_insertf128_pd( a._r[0].s, avx::low_pd( a._r[1].s ), 1 ); // [ a00 a01 a10 a11 ]
    __m256d eb = _mm256_insertf128_pd( b._r[0].s, avx::low_pd( b._r[1].s ), 1 );
    return _mm256_movemask_pd( _mm256_cmp_pd( ea, eb, _CMP_EQ_OQ ) ) == 0xF;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    __m256d ea = _mm256_insertf128_pd( a._r[0].s, avx::low_pd( a._r[1].s ), 1 );
    __m256d eb = _mm256_insertf128_pd( b._r[0].s, avx::low_pd( b._r[1].s ), 1 );
    return _mm256_movemask_pd( _mm256_cmp_pd( ea, eb, _CMP_NEQ_UQ ) ) != 0;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x and y only: z and w stay +0.
  inline mat2 operator-( const mat2 &m ) {
    __m256d sign = avx::signs_xy_pd();
    mat2    r;
    r._r[0].s = _mm256_xor_pd( m._r[0].s, sign );
    r._r[1].s = _mm256_xor_pd( m._r[1].s, sign );
    return r;
  }

  // Whole rows: z and w are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._r[0].s = avx::mat2_avx_row( a._r[0].a, b );
    r._r[1].s = avx::mat2_avx_row( a._r[1].a, b );
    return r;
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.s = avx::mat2_avx_row( v.a, m );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].x, v.x, m[i].y v.y ), as in the scalar version: column 0 of
  // m (unpacked) times the broadcast v.x, plus the products m[i].y v.y taken from the rows times
  // v (an FMA needs its factors in the transposed layout, the plain product can be transposed
  // after the multiply); z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = _mm256_castpd256_pd128( v.s );       // [ v0 v1 ]
    __m128d r0  = _mm256_castpd256_pd128( m._r[0].s ); // [ m00 m01 ]
    __m128d r1  = _mm256_castpd256_pd128( m._r[1].s ); // [ m10 m11 ]
    __m128d p0  = _mm_mul_pd( r0, v01 );               // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( r1, v01 );               // [ p10 p11 ]
    __m128d c0  = _mm_unpacklo_pd( r0, r1 );           // [ m00 m10 ]
    __m128d x   = _mm_unpacklo_pd( v01, v01 );         // [ v0 v0 ]
    __m128d sum = _mm_fmadd_pd( c0, x, _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
    return r;
  }
#else
  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d v01 = _mm256_castpd256_pd128( v.s );                          // [ v0 v1 ]
    __m128d p0  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[0].s ), v01 ); // [ p00 p01 ]
    __m128d p1  = _mm_mul_pd( _mm256_castpd256_pd128( m._r[1].s ), v01 ); // [ p10 p11 ]
    __m128d sum = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    vec2    r;
    r.s = _mm256_zextpd128_pd256( sum ); // [ p00+p01 p10+p11 0 0 ]
    return r;
  }
#endif

  // x and y times or over s (each element m s, as in the scalar version), z and w +0.
  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    __m128d s = _mm_set1_pd( v );
    mat2    r;
    r._r[0].s = _mm256_zextpd128_pd256( _mm_mul_pd( avx::low_pd( m._r[0].s ), s ) );
    r._r[1].s = _mm256_zextpd128_pd256( _mm_mul_pd( avx::low_pd( m._r[1].s ), s ) );
    return r;
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    __m128d sv = _mm_set1_pd( s );
    mat2    r;
    r._r[0].s = _mm256_zextpd128_pd256( _mm_div_pd( avx::low_pd( m._r[0].s ), sv ) );
    r._r[1].s = _mm256_zextpd128_pd256( _mm_div_pd( avx::low_pd( m._r[1].s ), sv ) );
    return r;
  }

  inline mat2 transpose( const mat2 &m ) {
    __m128d x0 = avx::low_pd( m._r[0].s );
    __m128d x1 = avx::low_pd( m._r[1].s );
    mat2    r;
    r._r[0].s = _mm256_zextpd128_pd256( _mm_unpacklo_pd( x0, x1 ) ); // [ m00 m10 0 0 ]
    r._r[1].s = _mm256_zextpd128_pd256( _mm_unpackhi_pd( x0, x1 ) ); // [ m01 m11 0 0 ]
    return r;
  }

  inline fp64 determinant( const mat2 &m ) { return _mm_cvtsd_f64( avx::mat2_det( m ) ); }

  // [ m11 -m01 ] [ -m10 m00 ] / det, each element divided as in the scalar version.
  inline mat2 inverse( const mat2 &m ) {
    __m128d det = _mm_movedup_pd( avx::mat2_det( m ) );
    __m128d x0  = avx::low_pd( m._r[0].s );
    __m128d x1  = avx::low_pd( m._r[1].s );
    __m128d a0  = _mm_shuffle_pd( x1, x0, 3 ); // [ m11 m01 ]
    __m128d a1  = _mm_shuffle_pd( x1, x0, 0 ); // [ m10 m00 ]
    a0          = _mm_xor_pd( a0, helpers::signs_hi_pd() );
    a1          = _mm_xor_pd( a1, helpers::signs_lo_pd() );
    mat2 r;
    r._r[0].s = _mm256_zextpd128_pd256( _mm_div_pd( a0, det ) );
    r._r[1].s = _mm256_zextpd128_pd256( _mm_div_pd( a1, det ) );
    return r;
  }

  // Whole rows: z and w are +0 in both, and +0 +0 = +0.
  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    mat2 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    return r;
  }

} // namespace styx
