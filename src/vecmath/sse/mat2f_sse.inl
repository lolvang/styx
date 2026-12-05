#pragma once

// TODO: whole file uses fp32 implementation, implement sse version
namespace styx {

  // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] with x = [ x0 x1 .. .. ],
  // each element broadcast and multiplied by a whole row of b, added as in the scalar version (with
  // FMA fmadd( x0, b[0], x1 b[1] )). z and w are x0 0 + x1 0, -0 or NaN for negative or infinite
  // elements, so they are cleared to +0.
  // Lanes below: row k of b is b[k] = [ bk0 bk1 0 0 ].
  inline __m128 mat2f_row( const __m128 &x, const mat2f &b ) {
    __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
    __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
#if defined( VECMATH_HAS_FMA )
    __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
#else
    __m128 sum = _mm_add_ps( _mm_mul_ps( x0, b._r[0].s ), _mm_mul_ps( x1, b._r[1].s ) );
#endif
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    return _mm_and_ps( sum, mask ); // [ .. .. 0 0 ]
  }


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

  // Row i of a * b is row i of a times b (mat2f_row); both rows are computed before either is
  // stored, so a *= a works.
  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    __m128 r0 = mat2f_row( _r[0].s, o );
    __m128 r1 = mat2f_row( _r[1].s, o );
    _r[0].s   = r0;
    _r[1].s   = r1;
    return *this;
  }

  // clang-format off
    inline mat2f & mat2f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2f & mat2f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
  // clang-format on

  inline vec2f &mat2f::operator()( uint32 n ) { return *( (vec2f *)&_r[n] ); }

  inline fp32 &mat2f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat2f mat2f::identity() {
    mat2f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    return r;
  }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
           a._r[1].y == b._r[1].y;
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
           a._r[1].y != b._r[1].y;
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2f operator-( const mat2f &m ) {
    mat2f r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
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
    r._r[0].s = mat2f_row( a._r[0].s, b );
    r._r[1].s = mat2f_row( a._r[1].s, b );
    return r;
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    vec2f r;
    r.s = mat2f_row( v.s, m );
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

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) {
    return mat2f( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
  }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    mat2f r   = m; // the diagonal and the zeroed z and w stay
    r._r[0].y = m._r[1].x;
    r._r[1].x = m._r[0].y;
    return r;
  }

  inline fp32 determinant( const mat2f &m ) {
    return fmsub( m._r[0].x, m._r[1].y, m._r[0].y * m._r[1].x );
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = fmsub( m._r[0].x, m._r[1].y, m._r[0].y * m._r[1].x );
    return mat2f( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x, a._r[1].y * b._r[1].y
    );
  }

} // namespace styx
