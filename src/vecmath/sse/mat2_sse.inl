#pragma once

// mat2 (double) for the levels with SSE2 but without AVX: a row is [ mk0 mk1 0 0 ], so each
// operation works on the low halves, h[0], and the high halves, h[1], stay +0. Every operation
// gives the scalar formula's bits.

namespace styx {

  inline mat2 mat2_rows( const __m128d &r0, const __m128d &r1 ) {
    mat2 r;
    r._r[0].h[0] = r0;
    r._r[0].h[1] = _mm_setzero_pd();
    r._r[1].h[0] = r1;
    r._r[1].h[1] = _mm_setzero_pd();
    return r;
  }

  // Row r of a * b: r0 b[0] + r1 b[1], as in the scalar version.
  inline __m128d mat2_row_mul( const __m128d &r, const mat2 &b ) {
    __m128d x = _mm_unpacklo_pd( r, r ); // [ r0 r0 ]
    __m128d y = _mm_unpackhi_pd( r, r ); // [ r1 r1 ]
    return _mm_add_pd( _mm_mul_pd( x, b._r[0].h[0] ), _mm_mul_pd( y, b._r[1].h[0] ) );
  }

  inline mat2::mat2( fp64 s ) {
    _r[0].h[0] = _mm_set1_pd( s );
    _r[0].h[1] = _mm_setzero_pd();
    _r[1].h[0] = _r[0].h[0];
    _r[1].h[1] = _mm_setzero_pd();
  }

  inline mat2::mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 ) {
    _r[0].h[0] = _mm_setr_pd( m00, m01 );
    _r[0].h[1] = _mm_setzero_pd();
    _r[1].h[0] = _mm_setr_pd( m10, m11 );
    _r[1].h[1] = _mm_setzero_pd();
  }

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = _mm_setzero_pd();
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = _mm_setzero_pd();
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _r[0].h[0] = _mm_cvtps_pd( r0 );
    _r[0].h[1] = _mm_setzero_pd();
    _r[1].h[0] = _mm_cvtps_pd( r1 );
    _r[1].h[1] = _mm_setzero_pd();
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = _mm_setzero_pd();
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = _mm_setzero_pd();
  }

  inline mat2 &mat2::operator=( const mat2 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    return *this;
  }

  // The add and subtract keep the scalar formulas: the SSE versions were no faster on either
  // compiler (a + b: clang 0.96x, MSVC 0.99x).
  // clang-format off
    inline mat2 &mat2::operator+=( const mat2 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2 &mat2::operator-=( const mat2 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
  // clang-format on

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    __m128d r0 = mat2_row_mul( _r[0].h[0], o );
    __m128d r1 = mat2_row_mul( _r[1].h[0], o );
    _r[0].h[0] = r0;
    _r[1].h[0] = r1;
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    _r[0].h[0] = _mm_mul_pd( _r[0].h[0], oo );
    _r[1].h[0] = _mm_mul_pd( _r[1].h[0], oo );
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    _r[0].h[0] = _mm_div_pd( _r[0].h[0], oo );
    _r[1].h[0] = _mm_div_pd( _r[1].h[0], oo );
    return *this;
  }

  inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

  inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  // clang-format off
  inline mat2 mat2::identity() {
    return mat2(
      1, 0,
      0, 1
    );
  }
  // clang-format on

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat2 &a, const mat2 &b ) {
    __m128d t = _mm_or_pd(
      _mm_cmpneq_pd( a._r[0].h[0], b._r[0].h[0] ), _mm_cmpneq_pd( a._r[1].h[0], b._r[1].h[0] )
    );
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    __m128d t = _mm_or_pd(
      _mm_cmpneq_pd( a._r[0].h[0], b._r[0].h[0] ), _mm_cmpneq_pd( a._r[1].h[0], b._r[1].h[0] )
    );
    return _mm_movemask_pd( t ) != 0;
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
  }

  inline mat2 operator-( const mat2 &m ) {
    __m128d sign = _mm_set1_pd( -0.0 );
    return mat2_rows( _mm_xor_pd( m._r[0].h[0], sign ), _mm_xor_pd( m._r[1].h[0], sign ) );
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    mat2 r( 0 );
    for( uint32 i = 0; i < 2; ++i ) {
      for( uint32 j = 0; j < 2; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    return mat2_rows( mat2_row_mul( a._r[0].h[0], b ), mat2_row_mul( a._r[1].h[0], b ) );
  }

  // v * m = v.x * m[0] + v.y * m[1], added as in the scalar version; z and w are +0.
  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    vec2 r;
    r.h[0] = mat2_row_mul( v.h[0], m );
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  // Element i of m * v is m[i].x v.x + m[i].y v.y: multiply both rows by v, then add the products
  // of each row (unpack instead of a horizontal add), as in the scalar version; z and w are +0.
  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    __m128d p0 = _mm_mul_pd( m._r[0].h[0], v.h[0] ); // [ p00 p01 ]
    __m128d p1 = _mm_mul_pd( m._r[1].h[0], v.h[0] ); // [ p10 p11 ]
    vec2    r;
    r.h[0] = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    r.h[1] = _mm_setzero_pd();
    return r;
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    __m128d vv = _mm_set1_pd( v );
    return mat2_rows( _mm_mul_pd( m._r[0].h[0], vv ), _mm_mul_pd( m._r[1].h[0], vv ) );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    __m128d ss = _mm_set1_pd( s );
    return mat2_rows( _mm_div_pd( m._r[0].h[0], ss ), _mm_div_pd( m._r[1].h[0], ss ) );
  }

  inline mat2 transpose( const mat2 &m ) {
    return mat2_rows(
      _mm_unpacklo_pd( m._r[0].h[0], m._r[1].h[0] ), _mm_unpackhi_pd( m._r[0].h[0], m._r[1].h[0] )
    );
  }

  // The scalar formula, as on every level: two products and a subtraction gain nothing in SSE.
  inline fp64 determinant( const mat2 &m ) {
    return fmsub( m._r[0].x, m._r[1].y, m._r[0].y * m._r[1].x );
  }

  // [ m11 -m01 ] and [ -m10 m00 ] divided by det = m00 m11 - m01 m10, as in the scalar version.
  inline mat2 inverse( const mat2 &m ) {
    __m128d r0  = m._r[0].h[0];                                // [ m00 m01 ]
    __m128d r1  = m._r[1].h[0];                                // [ m10 m11 ]
    __m128d p   = _mm_mul_sd( r0, _mm_unpackhi_pd( r1, r1 ) ); // m00 m11
    __m128d q   = _mm_mul_sd( _mm_unpackhi_pd( r0, r0 ), r1 ); // m01 m10
    __m128d d   = _mm_sub_sd( p, q );                          // det
    __m128d det = _mm_unpacklo_pd( d, d );                     // [ det det ]
    __m128d a0  = _mm_shuffle_pd( r1, r0, 0x3 );               // [ m11 m01 ]
    __m128d a1  = _mm_shuffle_pd( r1, r0, 0x0 );               // [ m10 m00 ]
    a0          = _mm_xor_pd( a0, _mm_setr_pd( 0.0, -0.0 ) );  // [ m11 -m01 ]
    a1          = _mm_xor_pd( a1, _mm_setr_pd( -0.0, 0.0 ) );  // [ -m10 m00 ]
    return mat2_rows( _mm_div_pd( a0, det ), _mm_div_pd( a1, det ) );
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2_rows(
      _mm_mul_pd( a._r[0].h[0], b._r[0].h[0] ), _mm_mul_pd( a._r[1].h[0], b._r[1].h[0] )
    );
  }

} // namespace styx
