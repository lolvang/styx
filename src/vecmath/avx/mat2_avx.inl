#pragma once

// TODO: whole file uses fp64 implementation, implement avx version
namespace styx {

  // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] on the 128-bit halves (a
  // mat2 row is [ bk0 bk1 0 0 ]), added as in the scalar version, with FMA
  // fmadd( x0, b[0], x1 b[1] ); z and w are +0.
  inline __m256d mat2_avx_row( const fp64 *x, const mat2 &b ) {
    __m128d x0 = _mm_loaddup_pd( &x[0] );             // [ x0 x0 ]
    __m128d x1 = _mm_loaddup_pd( &x[1] );             // [ x1 x1 ]
    __m128d b0 = _mm256_castpd256_pd128( b._r[0].s ); // [ b00 b01 ]
    __m128d b1 = _mm256_castpd256_pd128( b._r[1].s ); // [ b10 b11 ]
#if defined( VECMATH_HAS_FMA )
    __m128d sum = _mm_fmadd_pd( x0, b0, _mm_mul_pd( x1, b1 ) );
#else
    __m128d sum = _mm_add_pd( _mm_mul_pd( x0, b0 ), _mm_mul_pd( x1, b1 ) );
#endif
    return _mm256_zextpd128_pd256( sum ); // [ .. .. 0 0 ]
  }

  // clang-format off
    inline mat2::mat2( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2(
      fp64 m00, fp64 m01,
      fp64 m10, fp64 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
  // clang-format on

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = 0;
    _r[1].w = 0;
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0].s = r0.s;
    _r[0].z = 0;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[1].z = 0;
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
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

  // Row i of a * b is row i of a times b (mat2_avx_row); both rows are computed before either
  // is stored, so a *= a works.
  inline mat2 &mat2::operator*=( const mat2 &o ) {
    __m256d r0 = mat2_avx_row( _r[0].a, o );
    __m256d r1 = mat2_avx_row( _r[1].a, o );
    _r[0].s    = r0;
    _r[1].s    = r1;
    return *this;
  }

  // clang-format off
    inline mat2 & mat2::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2 & mat2::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2 mat2::identity() {
    mat2 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2 operator-( const mat2 &m ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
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
    r._r[0].s = mat2_avx_row( a._r[0].a, b );
    r._r[1].s = mat2_avx_row( a._r[1].a, b );
    return r;
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.s = mat2_avx_row( v.a, m );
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

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) {
    return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    mat2 r    = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp64 determinant( const mat2 &m ) {
    return fmsub( m._r[0].x, m._r[1].y, m._r[0].y * m._r[1].x );
  }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = fmsub( m._r[0].x, m._r[1].y, m._r[0].y * m._r[1].x );
    return mat2( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x, a._r[1].y * b._r[1].y
    );
  }

} // namespace styx
