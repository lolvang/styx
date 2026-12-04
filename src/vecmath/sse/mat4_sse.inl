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

#if defined( VECMATH_FAST_SIMD_ON )
  // VECMATH_FAST_SIMD: the cofactor formulas (expansion along row 0 with shared 2x2 subfactors)
  // paired in registers, faster at v1 and v2 than the block method the other levels use (inverse
  // 5.7-6.0 against 6.6-6.8 ns, determinant 1.70 against 1.78-1.93), but with other bits in the
  // last places. Same accuracy (explorations/mat4_avx_paired).
  //
  // The cofactor terms, two per register. With the rows [ a e | i m ], [ b f | j n ],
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

  // The cofactors, two per register (names as in determinant; c0 = d):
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
#else
  // Laplace expansion along rows 0 and 1, as the scalar version: with aij the 2x2 minor of rows
  // 0, 1 in columns i, j and bij the same for rows 2, 3,
  //   |M| = ( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 ).
  // a = [ a01 a12 | a23 a30 ] comes from each row and the row rotated by one (a03 = -a30 and
  // b03 = -b30, as the scalar version writes them); c = [ a02 a13 | b02 b13 ] from the halves.
  inline fp64 determinant( const mat4 &m ) {
    const __m128d &r0l = m._r[0].h[0], &r0h = m._r[0].h[1];
    const __m128d &r1l = m._r[1].h[0], &r1h = m._r[1].h[1];
    const __m128d &r2l = m._r[2].h[0], &r2h = m._r[2].h[1];
    const __m128d &r3l = m._r[3].h[0], &r3h = m._r[3].h[1];
    // [ x1 x2 | x3 x0 ] of a row [ x0 x1 | x2 x3 ]
    __m128d r0rl = _mm_shuffle_pd( r0l, r0h, 0x1 ), r0rh = _mm_shuffle_pd( r0h, r0l, 0x1 );
    __m128d r1rl = _mm_shuffle_pd( r1l, r1h, 0x1 ), r1rh = _mm_shuffle_pd( r1h, r1l, 0x1 );
    __m128d r2rl = _mm_shuffle_pd( r2l, r2h, 0x1 ), r2rh = _mm_shuffle_pd( r2h, r2l, 0x1 );
    __m128d r3rl = _mm_shuffle_pd( r3l, r3h, 0x1 ), r3rh = _mm_shuffle_pd( r3h, r3l, 0x1 );
    __m128d al     = _mm_sub_pd( _mm_mul_pd( r0l, r1rl ), _mm_mul_pd( r0rl, r1l ) ); // [ a01 a12 ]
    __m128d ah     = _mm_sub_pd( _mm_mul_pd( r0h, r1rh ), _mm_mul_pd( r0rh, r1h ) ); // [ a23 a30 ]
    __m128d bl     = _mm_sub_pd( _mm_mul_pd( r2l, r3rl ), _mm_mul_pd( r2rl, r3l ) ); // [ b01 b12 ]
    __m128d bh     = _mm_sub_pd( _mm_mul_pd( r2h, r3rh ), _mm_mul_pd( r2rh, r3h ) ); // [ b23 b30 ]
    __m128d ca     = _mm_sub_pd( _mm_mul_pd( r0l, r1h ), _mm_mul_pd( r0h, r1l ) );   // [ a02 a13 ]
    __m128d cb     = _mm_sub_pd( _mm_mul_pd( r2l, r3h ), _mm_mul_pd( r2h, r3l ) );   // [ b02 b13 ]
    __m128d neg_hi = _mm_set_pd( -0.0, 0.0 );
    __m128d pl     = _mm_mul_pd( al, _mm_xor_pd( bh, neg_hi ) ); // [ a01 b23, a12 b03 ]
    __m128d ph     = _mm_mul_pd( ah, _mm_xor_pd( bl, neg_hi ) ); // [ a23 b01, a03 b12 ]
    __m128d q      = _mm_mul_pd( ca, mat4_swap( cb ) );          // [ a02 b13, a13 b02 ]
    __m128d t      = _mm_add_pd( _mm_sub_pd( pl, q ), ph );      // [ s0 + s2, s1 + s3 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, _mm_unpackhi_pd( t, t ) ) );
  }

  // Inverse by the 2x2 block method, as the scalar version (see there): with M = [ A B ; C D ],
  //   M^-1 = 1/|M| [ X# Y# ; Z# W# ] / |M|,  X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,
  //                                           Z = |C|B - A(D#C)#,  W = |A|D - C(A#B).
  // Swapping A with D and B with C turns X into W, Y into Z and D#C into A#B, so each register
  // holds an element of two blocks, [ x_k w_k ] or [ z_k y_k ], computed by the same formula in
  // both lanes: no broadcasts. A block X = [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &m ) {
    const __m128d &At = m._r[0].h[0], &Ab = m._r[1].h[0];
    const __m128d &Bt = m._r[0].h[1], &Bb = m._r[1].h[1];
    const __m128d &Ct = m._r[2].h[0], &Cb = m._r[3].h[0];
    const __m128d &Dt = m._r[2].h[1], &Db = m._r[3].h[1];
    // [ a_k d_k ], [ b_k c_k ], [ c_k b_k ] and [ d_k a_k ]
    __m128d ad0 = _mm_unpacklo_pd( At, Dt ), ad1 = _mm_unpackhi_pd( At, Dt );
    __m128d ad2 = _mm_unpacklo_pd( Ab, Db ), ad3 = _mm_unpackhi_pd( Ab, Db );
    __m128d bc0 = _mm_unpacklo_pd( Bt, Ct ), bc1 = _mm_unpackhi_pd( Bt, Ct );
    __m128d bc2 = _mm_unpacklo_pd( Bb, Cb ), bc3 = _mm_unpackhi_pd( Bb, Cb );

    // [ |A| |D| ] and [ |B| |C| ]
    __m128d det_ad = _mm_sub_pd( _mm_mul_pd( ad0, ad3 ), _mm_mul_pd( ad1, ad2 ) );
    __m128d det_bc = _mm_sub_pd( _mm_mul_pd( bc0, bc3 ), _mm_mul_pd( bc1, bc2 ) );

    // [ ab_k dc_k ] of A#B = [ a3b0-a1b2  a3b1-a1b3 ; a0b2-a2b0  a0b3-a2b1 ] and D#C likewise
    __m128d e0 = _mm_sub_pd( _mm_mul_pd( ad3, bc0 ), _mm_mul_pd( ad1, bc2 ) );
    __m128d e1 = _mm_sub_pd( _mm_mul_pd( ad3, bc1 ), _mm_mul_pd( ad1, bc3 ) );
    __m128d e2 = _mm_sub_pd( _mm_mul_pd( ad0, bc2 ), _mm_mul_pd( ad2, bc0 ) );
    __m128d e3 = _mm_sub_pd( _mm_mul_pd( ad0, bc3 ), _mm_mul_pd( ad2, bc1 ) );

    // [ x_k w_k ]: x0 = |D|a0 - ( b0 dc0 + b1 dc2 ), x1 = |D|a1 - ( b0 dc1 + b1 dc3 ),
    // x2 = |D|a2 - ( b2 dc0 + b3 dc2 ), x3 = |D|a3 - ( b2 dc1 + b3 dc3 )
    __m128d det_da = mat4_swap( det_ad );
    __m128d f0 = mat4_swap( e0 ), f1 = mat4_swap( e1 ); // [ dc_k ab_k ]
    __m128d f2 = mat4_swap( e2 ), f3 = mat4_swap( e3 );
    __m128d xw0 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad0 ), _mm_add_pd( _mm_mul_pd( bc0, f0 ), _mm_mul_pd( bc1, f2 ) )
    );
    __m128d xw1 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad1 ), _mm_add_pd( _mm_mul_pd( bc0, f1 ), _mm_mul_pd( bc1, f3 ) )
    );
    __m128d xw2 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad2 ), _mm_add_pd( _mm_mul_pd( bc2, f0 ), _mm_mul_pd( bc3, f2 ) )
    );
    __m128d xw3 = _mm_sub_pd(
      _mm_mul_pd( det_da, ad3 ), _mm_add_pd( _mm_mul_pd( bc2, f1 ), _mm_mul_pd( bc3, f3 ) )
    );

    // [ z_k y_k ]: z0 = |C|b0 - ( a0 dc3 - a1 dc2 ), z1 = |C|b1 - ( a1 dc0 - a0 dc1 ),
    // z2 = |C|b2 - ( a2 dc3 - a3 dc2 ), z3 = |C|b3 - ( a3 dc0 - a2 dc1 ); this lane order needs
    // only the registers X and W use
    __m128d det_cb = mat4_swap( det_bc );
    __m128d zy0    = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc0 ), _mm_sub_pd( _mm_mul_pd( ad0, f3 ), _mm_mul_pd( ad1, f2 ) )
    );
    __m128d zy1 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc1 ), _mm_sub_pd( _mm_mul_pd( ad1, f0 ), _mm_mul_pd( ad0, f1 ) )
    );
    __m128d zy2 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc2 ), _mm_sub_pd( _mm_mul_pd( ad2, f3 ), _mm_mul_pd( ad3, f2 ) )
    );
    __m128d zy3 = _mm_sub_pd(
      _mm_mul_pd( det_cb, bc3 ), _mm_sub_pd( _mm_mul_pd( ad3, f0 ), _mm_mul_pd( ad2, f1 ) )
    );

    // |M| = ( a0 x3 - a1 x2 ) + ( b0 z3 - b1 z2 ), row 0 . the adjugate's column 0
    __m128d ux  = _mm_sub_pd( _mm_mul_pd( ad0, xw3 ), _mm_mul_pd( ad1, xw2 ) );
    __m128d uz  = _mm_sub_pd( _mm_mul_pd( bc0, zy3 ), _mm_mul_pd( bc1, zy2 ) );
    __m128d det = _mm_add_sd( ux, uz );
    det         = _mm_unpacklo_pd( det, det ); // [ |M| |M| ]

    // The adjugates' signs with 1 / |M| ( -1 / |M| is -( 1 / |M| ) exactly).
    __m128d r  = _mm_div_pd( _mm_set1_pd( 1.0 ), det );
    __m128d rt = _mm_xor_pd( r, _mm_set_pd( -0.0, 0.0 ) ); // [ 1 -1 ] / |M|
    __m128d rb = _mm_xor_pd( r, _mm_set_pd( 0.0, -0.0 ) ); // [ -1 1 ] / |M|
    mat4    o;
    o._r[0].h[0] = _mm_mul_pd( _mm_unpacklo_pd( xw3, xw1 ), rt ); // [ x3 -x1 ]
    o._r[0].h[1] = _mm_mul_pd( _mm_unpackhi_pd( zy3, zy1 ), rt ); // [ y3 -y1 ]
    o._r[1].h[0] = _mm_mul_pd( _mm_unpacklo_pd( xw2, xw0 ), rb ); // [ -x2 x0 ]
    o._r[1].h[1] = _mm_mul_pd( _mm_unpackhi_pd( zy2, zy0 ), rb ); // [ -y2 y0 ]
    o._r[2].h[0] = _mm_mul_pd( _mm_unpacklo_pd( zy3, zy1 ), rt ); // [ z3 -z1 ]
    o._r[2].h[1] = _mm_mul_pd( _mm_unpackhi_pd( xw3, xw1 ), rt ); // [ w3 -w1 ]
    o._r[3].h[0] = _mm_mul_pd( _mm_unpacklo_pd( zy2, zy0 ), rb ); // [ -z2 z0 ]
    o._r[3].h[1] = _mm_mul_pd( _mm_unpackhi_pd( xw2, xw0 ), rb ); // [ -w2 w0 ]
    return o;
  }
#endif // VECMATH_FAST_SIMD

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
