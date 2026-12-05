#pragma once

// mat3 (double) for the levels with SSE2 but without AVX: a row is h[0] = [ mk0 mk1 ] and
// h[1] = [ mk2 0 ]. The high halves use the _sd forms (which keep the +0 in lane 1) wherever a
// lane-1 result could be anything else (-0, NaN). Every operation gives the scalar formula's bits.

namespace styx {

  // [ v0 +0 ]: the high half of a row from lane 0 of v.
  inline __m128d mat3_z0( const __m128d &v ) { return _mm_move_sd( _mm_setzero_pd(), v ); }

  // Row r of a * b: ( r0 b[0] + r1 b[1] ) + r2 b[2], as in the scalar version. lo and hi are the
  // halves of r; the high half uses the _sd forms, which keep its +0.
  inline vec_union mat3_row_mul( const __m128d &lo, const __m128d &hi, const mat3 &b ) {
    __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
    __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
    __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
    vec_union r;
    r.h[0] = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[0] ), _mm_mul_pd( y, b._r[1].h[0] ) );
    r.h[0] = _mm_add_pd( r.h[0], _mm_mul_pd( z, b._r[2].h[0] ) );
    r.h[1] = _mm_add_sd( _mm_mul_sd( b._r[0].h[1], x ), _mm_mul_sd( b._r[1].h[1], y ) );
    r.h[1] = _mm_add_sd( r.h[1], _mm_mul_sd( b._r[2].h[1], z ) ); // [ .. 0 ]
    return r;
  }

  // m with every element multiplied (OP _mm_mul) or divided (_mm_div) by s; w stays +0.
  inline mat3 mat3_mul_s( const mat3 &m, fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    mat3    r;
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_mul_pd( m._r[i].h[0], ss );
      r._r[i].h[1] = _mm_mul_sd( m._r[i].h[1], ss );
    }
    return r;
  }
  inline mat3 mat3_div_s( const mat3 &m, fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    mat3    r;
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_div_pd( m._r[i].h[0], ss );
      r._r[i].h[1] = _mm_div_sd( m._r[i].h[1], ss );
    }
    return r;
  }

  inline mat3::mat3( fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    __m128d s0 = _mm_set_sd( s ); // [ s 0 ]
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = s0;
    }
  }

  // clang-format off
    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].h[0] = _mm_setr_pd( m00, m01 ); _r[0].h[1] = _mm_set_sd( m02 );
      _r[1].h[0] = _mm_setr_pd( m10, m11 ); _r[1].h[1] = _mm_set_sd( m12 );
      _r[2].h[0] = _mm_setr_pd( m20, m21 ); _r[2].h[1] = _mm_set_sd( m22 );
    }
  // clang-format on

  inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
    _r[0] = r0; // a vec3's w is +0
    _r[1] = r1;
    _r[2] = r2;
  }

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].h[0] = _mm_cvtps_pd( r0 );
    _r[0].h[1] = mat3_z0( _mm_cvtps_pd( _mm_movehl_ps( r0, r0 ) ) );
    _r[1].h[0] = _mm_cvtps_pd( r1 );
    _r[1].h[1] = mat3_z0( _mm_cvtps_pd( _mm_movehl_ps( r1, r1 ) ) );
    _r[2].h[0] = _mm_cvtps_pd( r2 );
    _r[2].h[1] = mat3_z0( _mm_cvtps_pd( _mm_movehl_ps( r2, r2 ) ) );
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].h[0] = r0.h[0];
    _r[0].h[1] = mat3_z0( r0.h[1] );
    _r[1].h[0] = r1.h[0];
    _r[1].h[1] = mat3_z0( r1.h[1] );
    _r[2].h[0] = r2.h[0];
    _r[2].h[1] = mat3_z0( r2.h[1] );
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = _mm_add_pd( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = _mm_add_pd( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }

  inline mat3 &mat3::operator-=( const mat3 &o ) {
    for( uint32 i = 0; i < 3; ++i ) {
      _r[i].h[0] = _mm_sub_pd( _r[i].h[0], o._r[i].h[0] );
      _r[i].h[1] = _mm_sub_pd( _r[i].h[1], o._r[i].h[1] );
    }
    return *this;
  }

  inline mat3 &mat3::operator*=( const mat3 &o ) {
    vec_union r0 = mat3_row_mul( _r[0].h[0], _r[0].h[1], o );
    vec_union r1 = mat3_row_mul( _r[1].h[0], _r[1].h[1], o );
    vec_union r2 = mat3_row_mul( _r[2].h[0], _r[2].h[1], o );
    _r[0]        = r0;
    _r[1]        = r1;
    _r[2]        = r2;
    return *this;
  }

  inline mat3 &mat3::operator*=( fp64 o ) {
    *this = mat3_mul_s( *this, o );
    return *this;
  }

  inline mat3 &mat3::operator/=( fp64 o ) {
    *this = mat3_div_s( *this, o );
    return *this;
  }

  inline vec3 &mat3::operator()( uint32 n ) { return *( (vec3 *)&_r[n] ); }

  inline fp64 &mat3::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  // clang-format off
  inline mat3 mat3::identity() {
    return mat3(
      1, 0, 0,
      0, 1, 0,
      0, 0, 1
    );
  }
  // clang-format on

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat3 &a, const mat3 &b ) {
    __m128d t = _mm_setzero_pd();
    for( uint32 i = 0; i < 3; ++i ) {
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[0], b._r[i].h[0] ) );
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) { return !( a == b ); }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3 operator-( const mat3 &m ) {
    __m128d sign    = _mm_set1_pd( -0.0 );
    __m128d sign_z0 = _mm_set_sd( -0.0 ); // [ -0 +0 ]: w stays +0
    mat3    r;
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_xor_pd( m._r[i].h[0], sign );
      r._r[i].h[1] = _mm_xor_pd( m._r[i].h[1], sign_z0 );
    }
    return r;
  }

  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r = a;
    r += b;
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r = a;
    r -= b;
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0] = mat3_row_mul( a._r[0].h[0], a._r[0].h[1], b );
    r._r[1] = mat3_row_mul( a._r[1].h[0], a._r[1].h[1], b );
    r._r[2] = mat3_row_mul( a._r[2].h[0], a._r[2].h[1], b );
    return r;
  }

  // v * m = ( v.x * m[0] + v.y * m[1] ) + v.z * m[2], added as in the scalar version. Unlike
  // a * b, the high half takes the same broadcasts at full width (its lane 1 could be -0 or NaN)
  // and then gets its +0 back: with the _sd forms clang reloaded the elements of v at v2 (1.07
  // against 0.90 ns), while for a * b the _sd forms are faster (MSVC 2.52 against 2.79 ns).
  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    __m128d x = _mm_unpacklo_pd( v.h[0], v.h[0] ); // [ v0 v0 ]
    __m128d y = _mm_unpackhi_pd( v.h[0], v.h[0] ); // [ v1 v1 ]
    __m128d z = _mm_unpacklo_pd( v.h[1], v.h[1] ); // [ v2 v2 ]
    vec3    r;
    r.h[0] = _mm_add_pd( _mm_mul_pd( x, m._r[0].h[0] ), _mm_mul_pd( y, m._r[1].h[0] ) );
    r.h[0] = _mm_add_pd( r.h[0], _mm_mul_pd( z, m._r[2].h[0] ) );
    r.h[1] = _mm_add_pd( _mm_mul_pd( x, m._r[0].h[1] ), _mm_mul_pd( y, m._r[1].h[1] ) );
    r.h[1] = mat3_z0( _mm_add_pd( r.h[1], _mm_mul_pd( z, m._r[2].h[1] ) ) );
    return r;
  }

  // Element i of m * v is ( m[i].x v.x + m[i].y v.y ) + m[i].z v.z: multiply every row by v, then
  // add the products of rows 0 and 1 transposed ( [ p0x p1x ] + [ p0y p1y ] + [ p0z p1z ] ), and
  // those of row 2 on the high half, as in the scalar version; w is +0.
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m128d zero = _mm_setzero_pd();
    __m128d p0   = _mm_mul_pd( m._r[0].h[0], v.h[0] ); // [ p0x p0y ]
    __m128d p1   = _mm_mul_pd( m._r[1].h[0], v.h[0] ); // [ p1x p1y ]
    __m128d p2   = _mm_mul_pd( m._r[2].h[0], v.h[0] ); // [ p2x p2y ]
    __m128d q0   = _mm_mul_pd( m._r[0].h[1], v.h[1] ); // [ p0z 0 ]
    __m128d q1   = _mm_mul_pd( m._r[1].h[1], v.h[1] ); // [ p1z 0 ]
    __m128d q2   = _mm_mul_pd( m._r[2].h[1], v.h[1] ); // [ p2z 0 ]
    vec3    r;
    r.h[0] = _mm_add_pd( _mm_unpacklo_pd( p0, p1 ), _mm_unpackhi_pd( p0, p1 ) );
    r.h[0] = _mm_add_pd( r.h[0], _mm_unpacklo_pd( q0, q1 ) );
    r.h[1] = _mm_add_pd( _mm_unpacklo_pd( p2, zero ), _mm_unpackhi_pd( p2, zero ) );
    r.h[1] = _mm_add_pd( r.h[1], q2 ); // [ .. +0 ]
    return r;
  }

  inline mat3 operator*( const mat3 &m, const fp64 v ) { return mat3_mul_s( m, v ); }

  inline mat3 operator*( const fp64 v, const mat3 &m ) { return mat3_mul_s( m, v ); }

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r;
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_div_pd( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = _mm_div_sd( a._r[i].h[1], b._r[i].h[1] ); // 0 / 0 stays out of w
    }
    return r;
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) { return mat3_div_s( m, s ); }

  inline mat3 transpose( const mat3 &m ) {
    __m128d zero = _mm_setzero_pd();
    mat3    r;
    r._r[0].h[0] = _mm_unpacklo_pd( m._r[0].h[0], m._r[1].h[0] ); // [ m00 m10 ]
    r._r[0].h[1] = mat3_z0( m._r[2].h[0] );                       // [ m20 0 ]
    r._r[1].h[0] = _mm_unpackhi_pd( m._r[0].h[0], m._r[1].h[0] ); // [ m01 m11 ]
    r._r[1].h[1] = _mm_unpackhi_pd( m._r[2].h[0], zero );         // [ m21 0 ]
    r._r[2].h[0] = _mm_unpacklo_pd( m._r[0].h[1], m._r[1].h[1] ); // [ m02 m12 ]
    r._r[2].h[1] = m._r[2].h[1];                                  // [ m22 0 ]
    return r;
  }

  // The scalar formula, as on every level: a chain of products and sums gains nothing in SSE.
  inline fp64 determinant( const mat3 &m ) {
    // clang-format off
      fp64 a = m._r[0].x; fp64 b = m._r[0].y; fp64 c = m._r[0].z;
      fp64 d = m._r[1].x; fp64 e = m._r[1].y; fp64 f = m._r[1].z;
      fp64 g = m._r[2].x; fp64 h = m._r[2].y; fp64 i = m._r[2].z;
      fp64 s = fmadd( a*e, i, b*f*g );
      s = fmadd( c*d, h, s );
      s = fnmadd( c*e, g, s );
      s = fnmadd( b*d, i, s );
      return fnmadd( a*f, h, s );
    // clang-format on
  }

  // Column j of the inverse times det is the cross of the two other rows: d0 = cross( r1, r2 ),
  // d1 = cross( r2, r0 ), d2 = cross( r0, r1 ), with cross( a, b ) = [ ay bz - az by,
  // az bx - ax bz, ax by - ay bx ]. det = ( m00 d0x + m10 d1x ) + m20 d2x. The rows of the
  // inverse are the transposed crosses divided by det: the scalar version's products, sums and
  // divisions in its order.
  inline mat3 inverse( const mat3 &m ) {
    __m128d zero = _mm_setzero_pd();
    __m128d yz0  = _mm_shuffle_pd( m._r[0].h[0], m._r[0].h[1], 0x1 ); // [ m01 m02 ]
    __m128d zx0  = _mm_shuffle_pd( m._r[0].h[1], m._r[0].h[0], 0x0 ); // [ m02 m00 ]
    __m128d yz1  = _mm_shuffle_pd( m._r[1].h[0], m._r[1].h[1], 0x1 ); // [ m11 m12 ]
    __m128d zx1  = _mm_shuffle_pd( m._r[1].h[1], m._r[1].h[0], 0x0 ); // [ m12 m10 ]
    __m128d yz2  = _mm_shuffle_pd( m._r[2].h[0], m._r[2].h[1], 0x1 ); // [ m21 m22 ]
    __m128d zx2  = _mm_shuffle_pd( m._r[2].h[1], m._r[2].h[0], 0x0 ); // [ m22 m20 ]

    // [ x y ] of each cross, and z with the _sd forms ( ax by - ay bx )
    __m128d d0 = _mm_sub_pd( _mm_mul_pd( yz1, zx2 ), _mm_mul_pd( zx1, yz2 ) );
    __m128d d1 = _mm_sub_pd( _mm_mul_pd( yz2, zx0 ), _mm_mul_pd( zx2, yz0 ) );
    __m128d d2 = _mm_sub_pd( _mm_mul_pd( yz0, zx1 ), _mm_mul_pd( zx0, yz1 ) );
    __m128d e0 = _mm_sub_sd( _mm_mul_sd( m._r[1].h[0], yz2 ), _mm_mul_sd( yz1, m._r[2].h[0] ) );
    __m128d e1 = _mm_sub_sd( _mm_mul_sd( m._r[2].h[0], yz0 ), _mm_mul_sd( yz2, m._r[0].h[0] ) );
    __m128d e2 = _mm_sub_sd( _mm_mul_sd( m._r[0].h[0], yz1 ), _mm_mul_sd( yz0, m._r[1].h[0] ) );

    // the transpose: a0 = [ d0x d1x | d2x 0 ], a1 = [ d0y d1y | d2y 0 ], a2 = [ e0 e1 | e2 0 ]
    __m128d a0l = _mm_unpacklo_pd( d0, d1 );
    __m128d a0h = mat3_z0( d2 );
    __m128d a1l = _mm_unpackhi_pd( d0, d1 );
    __m128d a1h = _mm_unpackhi_pd( d2, zero );
    __m128d a2l = _mm_unpacklo_pd( e0, e1 );
    __m128d a2h = mat3_z0( e2 );

    __m128d q   = _mm_add_sd( _mm_mul_sd( m._r[0].h[0], a0l ), _mm_mul_sd( m._r[1].h[0], d1 ) );
    q           = _mm_add_sd( q, _mm_mul_sd( m._r[2].h[0], d2 ) );
    __m128d det = _mm_unpacklo_pd( q, q ); // [ det det ]
    mat3    r;
    r._r[0].h[0] = _mm_div_pd( a0l, det );
    r._r[0].h[1] = _mm_div_sd( a0h, det );
    r._r[1].h[0] = _mm_div_pd( a1l, det );
    r._r[1].h[1] = _mm_div_sd( a1h, det );
    r._r[2].h[0] = _mm_div_pd( a2l, det );
    r._r[2].h[1] = _mm_div_sd( a2h, det );
    return r;
  }

  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    for( uint32 i = 0; i < 3; ++i ) {
      r._r[i].h[0] = _mm_mul_pd( a._r[i].h[0], b._r[i].h[0] );
      r._r[i].h[1] = _mm_mul_pd( a._r[i].h[1], b._r[i].h[1] ); // +0 * +0 = +0
    }
    return r;
  }

} // namespace styx
