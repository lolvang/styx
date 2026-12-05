#pragma once

// TODO: whole file uses fp32 implementation, implement sse version
namespace styx {

  // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element of
  // x broadcast and multiplied by a whole row of b, added in the same order as the scalar version
  // (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN for
  // negative or infinite elements, so it is cleared to +0.
  // Lanes below: x is [ x0 x1 x2 .. ], row k of b is b[k] = [ bk0 bk1 bk2 0 ].
  inline __m128 mat3f_row( const __m128 &x, const mat3f &b ) {
    __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
    __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
    __m128 x2 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ x2 x2 x2 x2 ]
#if defined( VECMATH_HAS_FMA )
    __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
    sum        = _mm_fmadd_ps( x2, b._r[2].s, sum );
#else
    __m128 sum = _mm_mul_ps( x0, b._r[0].s );                    // x0 * b[0]
    sum        = _mm_add_ps( sum, _mm_mul_ps( x1, b._r[1].s ) ); // + x1 * b[1]
    sum        = _mm_add_ps( sum, _mm_mul_ps( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    return _mm_and_ps( sum, mask ); // w = +0
  }


  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = r0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[2].s = r2;
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  // Row i of a * b is row i of a times b (mat3f_row); every row is computed before any is stored,
  // so a *= a works.
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    __m128 r0 = mat3f_row( _r[0].s, o );
    __m128 r1 = mat3f_row( _r[1].s, o );
    __m128 r2 = mat3f_row( _r[2].s, o );
    _r[0].s   = r0;
    _r[1].s   = r1;
    _r[2].s   = r2;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f &mat3f::operator()( uint32 n ) { return *( (vec3f *)&_r[n] ); }

  inline fp32 &mat3f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].s = mat3f_row( a._r[0].s, b );
    r._r[1].s = mat3f_row( a._r[1].s, b );
    r._r[2].s = mat3f_row( a._r[2].s, b );
    return r;
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.s = mat3f_row( v.s, m );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].z, v.z, fmadd( m[i].x, v.x, m[i].y v.y ) ), as in the scalar
  // version: transpose m (with a zero fourth row) and multiply-add its columns by the elements of v
  // broadcast from memory (the FMA levels have AVX), the same shuffles as transposing the products.
  // w is 0 * v.x .., -0 or NaN for negative or infinite elements, so it is cleared to +0.
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    __m128 c0   = _mm_movelh_ps( m01l, m2l );              // [ m00 m10 m20 0 ]
    __m128 c1   = _mm_movehl_ps( m2l, m01l );              // [ m01 m11 m21 0 ]
    __m128 c2   = _mm_movelh_ps( m01h, m2h );              // [ m02 m12 m22 0 ]
    __m128 x    = _mm_broadcast_ss( &v.a[0] );             // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_broadcast_ss( &v.a[1] );             // [ v1 v1 v1 v1 ]
    __m128 z    = _mm_broadcast_ss( &v.a[2] );             // [ v2 v2 v2 v2 ]
    __m128 sum  = _mm_fmadd_ps( c0, x, _mm_mul_ps( c1, y ) );
    sum         = _mm_fmadd_ps( c2, z, sum );
    __m128 mask = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  r;
    r.s = _mm_and_ps( sum, mask ); // w = +0
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }
#endif

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      fp32 s = fmadd( a*e, i, b*f*g );
      s = fmadd( c*d, h, s );
      s = fnmadd( c*e, g, s );
      s = fnmadd( b*d, i, s );
      return fnmadd( a*f, h, s );
    // clang-format on
  }

#if defined( VECMATH_HAS_SSE4 )
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version, with FMA fused as its dot and cross (det = fmadd( c0x, m00, c1x m10 ) +
  // c2x m20, rot2( a ) b - a rot2( b ) = fmsub( rot2( a ), b, a rot2( b ) )). With
  // rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

#if defined( VECMATH_HAS_FMA )
    __m128 d0 = _mm_fmsub_ps( r1_rot2, r2, _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_fmsub_ps( r2_rot2, r0, _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_fmsub_ps( r0_rot2, r1, _mm_mul_ps( r0, r1_rot2 ) );
#else
    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
#endif
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

#if defined( VECMATH_HAS_FMA )
    __m128 q01 = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
#else
    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
#endif
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );           // [ det .. .. .. ]
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ det det det det ]
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );      // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }
#else
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

    __m128 q01  = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
    __m128 q    = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );              // [ det .. .. .. ]
    __m128 det1 = _mm_unpacklo_ps( q, _mm_set1_ps( 1.f ) );             // [ det 1 .. 1 ]
    __m128 det  = _mm_shuffle_ps( q, det1, _MM_SHUFFLE( 1, 0, 0, 0 ) ); // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    mat3f  r;
    r._r[0].s = _mm_div_ps( a0, det );
    r._r[1].s = _mm_div_ps( a1, det );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }
#endif

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx
