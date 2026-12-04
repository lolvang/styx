#pragma once

// mat4 (double) for the levels with SSE2 but without AVX: each row on its two 128-bit halves,
// h[0] = [ mk0 mk1 ] and h[1] = [ mk2 mk3 ]. Every operation gives the scalar formula's bits.

namespace styx {

  // [ x1 x0 ]
  inline __m128d mat4_swap( const __m128d &x ) { return _mm_shuffle_pd( x, x, 0x1 ); }

  // Row r of a * b (or the vector r times b): ( ( r0 b[0] + r1 b[1] ) + r2 b[2] ) + r3 b[3], as in
  // the scalar version. lo and hi are the halves of r.
  inline vec_union mat4_row_mul( const __m128d &lo, const __m128d &hi, const mat4 &b ) {
    __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
    __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
    __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
    __m128d   w = _mm_unpackhi_pd( hi, hi ); // [ r3 r3 ]
    vec_union r;
    for( uint32 k = 0; k < 2; ++k ) {
      __m128d s = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[k] ), _mm_mul_pd( y, b._r[1].h[k] ) );
      s         = _mm_add_pd( s, _mm_mul_pd( z, b._r[2].h[k] ) );
      r.h[k]    = _mm_add_pd( s, _mm_mul_pd( w, b._r[3].h[k] ) );
    }
    return r;
  }

  inline mat4::mat4( fp64 s ) {
    __m128d ss = _mm_set1_pd( s );
    for( uint32 i = 0; i < 4; ++i ) {
      _r[i].h[0] = ss;
      _r[i].h[1] = ss;
    }
  }

  // clang-format off
  inline mat4::mat4(
    fp64 m00, fp64 m01, fp64 m02, fp64 m03,
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23,
    fp64 m30, fp64 m31, fp64 m32, fp64 m33
  ) {
    _r[0].h[0] = _mm_setr_pd( m00, m01 ); _r[0].h[1] = _mm_setr_pd( m02, m03 );
    _r[1].h[0] = _mm_setr_pd( m10, m11 ); _r[1].h[1] = _mm_setr_pd( m12, m13 );
    _r[2].h[0] = _mm_setr_pd( m20, m21 ); _r[2].h[1] = _mm_setr_pd( m22, m23 );
    _r[3].h[0] = _mm_setr_pd( m30, m31 ); _r[3].h[1] = _mm_setr_pd( m32, m33 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].h[0] = _mm_cvtps_pd( r0 );
    _r[0].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r0, r0 ) );
    _r[1].h[0] = _mm_cvtps_pd( r1 );
    _r[1].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r1, r1 ) );
    _r[2].h[0] = _mm_cvtps_pd( r2 );
    _r[2].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r2, r2 ) );
    _r[3].h[0] = _mm_cvtps_pd( r3 );
    _r[3].h[1] = _mm_cvtps_pd( _mm_movehl_ps( r3, r3 ) );
  }

  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // The element-wise operations keep the scalar formulas: clang's scalar build ran the same
  // instructions faster (a + b 1.46 against 1.75 ns, a * s 0.93 against 1.12; the avx code shows
  // the same at v3 and v4), and MSVC gained 1.01-1.06x.
  // clang-format off
    inline mat4 & mat4::operator += (const mat4 &o) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4 & mat4::operator -= (const mat4 &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
  // clang-format on

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4 & mat4::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4 & mat4::operator/=(fp64 o) {
      fp64 s = 1/o;
      _r[0].x *= s; _r[0].y *= s; _r[0].z *= s; _r[0].w *= s;
      _r[1].x *= s; _r[1].y *= s; _r[1].z *= s; _r[1].w *= s;
      _r[2].x *= s; _r[2].y *= s; _r[2].z *= s; _r[2].w *= s;
      _r[3].x *= s; _r[3].y *= s; _r[3].z *= s; _r[3].w *= s;
      return *this;
    }
  // clang-format on

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)&_r[n] ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  // clang-format off
  inline mat4 mat4::identity() {
    return mat4(
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1
    );
  }
  // clang-format on

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m128d t = _mm_setzero_pd();
    for( uint32 i = 0; i < 4; ++i ) {
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[0], b._r[i].h[0] ) );
      t = _mm_or_pd( t, _mm_cmpneq_pd( a._r[i].h[1], b._r[i].h[1] ) );
    }
    return _mm_movemask_pd( t ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) { return !( a == b ); }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      r._r[i] = mat4_row_mul( a._r[i].h[0], a._r[i].h[1], b );
    }
    return r;
  }

  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec4 r;
    r.vec_union::operator=( mat4_row_mul( v.h[0], v.h[1], m ) );
    return r;
  }

  // Element i of m * v is ( ( pix + piy ) + piz ) + piw: multiply every row by v and add the
  // products transposed, rows 0 and 1 on the low half, rows 2 and 3 on the high half, as in the
  // scalar version.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4 r;
    for( uint32 k = 0; k < 2; ++k ) {
      const vec_union &ra = m._r[2 * k], &rb = m._r[2 * k + 1];
      __m128d          pa_lo = _mm_mul_pd( ra.h[0], v.h[0] ); // [ pax pay ]
      __m128d          pa_hi = _mm_mul_pd( ra.h[1], v.h[1] ); // [ paz paw ]
      __m128d          pb_lo = _mm_mul_pd( rb.h[0], v.h[0] ); // [ pbx pby ]
      __m128d          pb_hi = _mm_mul_pd( rb.h[1], v.h[1] ); // [ pbz pbw ]
      __m128d s = _mm_add_pd( _mm_unpacklo_pd( pa_lo, pb_lo ), _mm_unpackhi_pd( pa_lo, pb_lo ) );
      s         = _mm_add_pd( s, _mm_unpacklo_pd( pa_hi, pb_hi ) );
      r.h[k]    = _mm_add_pd( s, _mm_unpackhi_pd( pa_hi, pb_hi ) );
    }
    return r;
  }

  // Element by element, as the scalar code: through the 16-value constructor (setr pairs here)
  // MSVC took 1.82 ns against 1.15 for its scalar build.
  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[i].a[j] * v;
      }
    }
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) { return m * v; }

  // Multiplies by 1 / s, as the scalar version does.
  inline mat4 operator/( const mat4 &m, const fp64 &s ) { return m * ( 1 / s ); }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    for( uint32 k = 0; k < 2; ++k ) {
      r._r[2 * k].h[0]     = _mm_unpacklo_pd( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k].h[1]     = _mm_unpacklo_pd( m._r[2].h[k], m._r[3].h[k] );
      r._r[2 * k + 1].h[0] = _mm_unpackhi_pd( m._r[0].h[k], m._r[1].h[k] );
      r._r[2 * k + 1].h[1] = _mm_unpackhi_pd( m._r[2].h[k], m._r[3].h[k] );
    }
    return r;
  }

  // The scalar version's terms, two per register. With the rows [ a e | i m ], [ b f | j n ],
  // [ c g | k o ], [ d h | l p ] (h[0] | h[1]):
  //   [ t0 t1 ] = [ k o ][ d h ] - [ c g ][ l p ]
  //   [ t2 t3 ] = [ b f ][ k o ] - [ j n ][ c g ]
  //   [ t4 t5 ] = [ j n ][ d h ] - [ b f ][ l p ]
  //   [ dx dy ] = ( [ j n ][ t1 t0 ] - [ l p ][ t3 t2 ] ) - [ k o ][ t5 t4 ]
  //   [ dz dw ] = ( [ d h ][ t3 t2 ] + [ c g ][ t5 t4 ] ) - [ b f ][ t1 t0 ]
  //   det       = ( ( a dx + e dy ) + i dz ) + m dw
  struct mat4_cofactors {
    __m128d t01_sw, t23_sw, t45_sw; // [ t1 t0 ], [ t3 t2 ], [ t5 t4 ]
    __m128d dxy, dzw;               // [ dx dy ], [ dz dw ]
  };
  inline mat4_cofactors mat4_first_cofactors( const mat4 &m ) {
    const __m128d &bf = m._r[1].h[0], &jn = m._r[1].h[1];
    const __m128d &cg = m._r[2].h[0], &ko = m._r[2].h[1];
    const __m128d &dh = m._r[3].h[0], &lp = m._r[3].h[1];
    __m128d        t01 = _mm_sub_pd( _mm_mul_pd( ko, dh ), _mm_mul_pd( cg, lp ) );
    __m128d        t23 = _mm_sub_pd( _mm_mul_pd( bf, ko ), _mm_mul_pd( jn, cg ) );
    __m128d        t45 = _mm_sub_pd( _mm_mul_pd( jn, dh ), _mm_mul_pd( bf, lp ) );
    mat4_cofactors c;
    c.t01_sw = mat4_swap( t01 );
    c.t23_sw = mat4_swap( t23 );
    c.t45_sw = mat4_swap( t45 );
    c.dxy    = _mm_sub_pd( _mm_mul_pd( jn, c.t01_sw ), _mm_mul_pd( lp, c.t23_sw ) );
    c.dxy    = _mm_sub_pd( c.dxy, _mm_mul_pd( ko, c.t45_sw ) );
    c.dzw    = _mm_add_pd( _mm_mul_pd( dh, c.t23_sw ), _mm_mul_pd( cg, c.t45_sw ) );
    c.dzw    = _mm_sub_pd( c.dzw, _mm_mul_pd( bf, c.t01_sw ) );
    return c;
  }

  inline fp64 determinant( const mat4 &m ) {
    mat4_cofactors c = mat4_first_cofactors( m );
    return _mm_cvtsd_f64(
      sum4_sd( _mm_mul_pd( m._r[0].h[0], c.dxy ), _mm_mul_pd( m._r[0].h[1], c.dzw ) )
    );
  }

  // The scalar version's cofactors, two per register (names as in determinant; c0 = d):
  //   [ c1x c1y ] = [ i m ][ t1 t0 ], [ c1z c1w ] = [ a e ][ t1 t0 ], c2 with [ t5 t4 ],
  //   c3 with [ t3 t2 ]; then with
  //   [ u0 u1 ] = [ i m ][ b f ] - [ a e ][ j n ]
  //   [ u2 u3 ] = [ i m ][ d h ] - [ a e ][ l p ]
  //   [ u4 u5 ] = [ i m ][ c g ] - [ a e ][ k o ]
  //   c2xy = ( [ l p ][ u1 u0 ] - [ j n ][ u3 u2 ] ) + c2xy,
  //   c2zw = ( [ b f ][ u3 u2 ] - [ d h ][ u1 u0 ] ) - c2zw, and so on for c3 and c1.
  // Row k of the inverse is [ c0k c1k c2k c3k ] times 1 / det.
  inline mat4 inverse( const mat4 &m ) {
    const __m128d &ae = m._r[0].h[0], &im = m._r[0].h[1];
    const __m128d &bf = m._r[1].h[0], &jn = m._r[1].h[1];
    const __m128d &cg = m._r[2].h[0], &ko = m._r[2].h[1];
    const __m128d &dh = m._r[3].h[0], &lp = m._r[3].h[1];
    mat4_cofactors c = mat4_first_cofactors( m );
    __m128d        d = sum4_sd( _mm_mul_pd( ae, c.dxy ), _mm_mul_pd( im, c.dzw ) );
    d                = _mm_div_sd( _mm_set_sd( 1.0 ), d );
    __m128d di       = _mm_unpacklo_pd( d, d ); // [ 1/det 1/det ]

    __m128d u01_sw = mat4_swap( _mm_sub_pd( _mm_mul_pd( im, bf ), _mm_mul_pd( ae, jn ) ) );
    __m128d u23_sw = mat4_swap( _mm_sub_pd( _mm_mul_pd( im, dh ), _mm_mul_pd( ae, lp ) ) );
    __m128d u45_sw = mat4_swap( _mm_sub_pd( _mm_mul_pd( im, cg ), _mm_mul_pd( ae, ko ) ) );

    __m128d c2xy = _mm_sub_pd( _mm_mul_pd( lp, u01_sw ), _mm_mul_pd( jn, u23_sw ) );
    c2xy         = _mm_add_pd( c2xy, _mm_mul_pd( im, c.t45_sw ) );
    __m128d c2zw = _mm_sub_pd( _mm_mul_pd( bf, u23_sw ), _mm_mul_pd( dh, u01_sw ) );
    c2zw         = _mm_sub_pd( c2zw, _mm_mul_pd( ae, c.t45_sw ) );
    __m128d c3xy = _mm_sub_pd( _mm_mul_pd( jn, u45_sw ), _mm_mul_pd( ko, u01_sw ) );
    c3xy         = _mm_add_pd( c3xy, _mm_mul_pd( im, c.t23_sw ) );
    __m128d c3zw = _mm_sub_pd( _mm_mul_pd( cg, u01_sw ), _mm_mul_pd( bf, u45_sw ) );
    c3zw         = _mm_sub_pd( c3zw, _mm_mul_pd( ae, c.t23_sw ) );
    __m128d c1xy = _mm_sub_pd( _mm_mul_pd( ko, u23_sw ), _mm_mul_pd( lp, u45_sw ) );
    c1xy         = _mm_sub_pd( c1xy, _mm_mul_pd( im, c.t01_sw ) );
    __m128d c1zw = _mm_sub_pd( _mm_mul_pd( dh, u45_sw ), _mm_mul_pd( cg, u23_sw ) );
    c1zw         = _mm_add_pd( c1zw, _mm_mul_pd( ae, c.t01_sw ) );

    mat4 r;
    r._r[0].h[0] = _mm_mul_pd( _mm_unpacklo_pd( c.dxy, c1xy ), di ); // [ c0x c1x ]
    r._r[0].h[1] = _mm_mul_pd( _mm_unpacklo_pd( c2xy, c3xy ), di );  // [ c2x c3x ]
    r._r[1].h[0] = _mm_mul_pd( _mm_unpackhi_pd( c.dxy, c1xy ), di ); // [ c0y c1y ]
    r._r[1].h[1] = _mm_mul_pd( _mm_unpackhi_pd( c2xy, c3xy ), di );  // [ c2y c3y ]
    r._r[2].h[0] = _mm_mul_pd( _mm_unpacklo_pd( c.dzw, c1zw ), di ); // [ c0z c1z ]
    r._r[2].h[1] = _mm_mul_pd( _mm_unpacklo_pd( c2zw, c3zw ), di );  // [ c2z c3z ]
    r._r[3].h[0] = _mm_mul_pd( _mm_unpackhi_pd( c.dzw, c1zw ), di ); // [ c0w c1w ]
    r._r[3].h[1] = _mm_mul_pd( _mm_unpackhi_pd( c2zw, c3zw ), di );  // [ c2w c3w ]
    return r;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
      }
    }
    return r;
  }

} // namespace styx
