#pragma once

namespace styx {

  // clang-format off
    inline mat4::mat4(fp64 s){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4::mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4::mat4(const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
    }
  // clang-format on
  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].x = (fp64)lane( r0, 0 );
    _r[0].y = (fp64)lane( r0, 1 );
    _r[0].z = (fp64)lane( r0, 2 );
    _r[0].w = (fp64)lane( r0, 3 );
    _r[1].x = (fp64)lane( r1, 0 );
    _r[1].y = (fp64)lane( r1, 1 );
    _r[1].z = (fp64)lane( r1, 2 );
    _r[1].w = (fp64)lane( r1, 3 );
    _r[2].x = (fp64)lane( r2, 0 );
    _r[2].y = (fp64)lane( r2, 1 );
    _r[2].z = (fp64)lane( r2, 2 );
    _r[2].w = (fp64)lane( r2, 3 );
    _r[3].x = (fp64)lane( r3, 0 );
    _r[3].y = (fp64)lane( r3, 1 );
    _r[3].z = (fp64)lane( r3, 2 );
    _r[3].w = (fp64)lane( r3, 3 );
  }

  // clang-format off
  inline mat4::mat4(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
    _r[0] = r0;
    _r[1] = r1;
    _r[2] = r2;
    _r[3] = r3;
  }
  // clang-format on

  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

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

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }

  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    r._r[3].w = 1;
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
           a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
           a._r[3].w == b._r[3].w;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
           a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
           a._r[3].w != b._r[3].w;
  }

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

  // Element ( i, j ) is fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ) with ak = a( i, k ) and
  // bk = b( k, j ), the form the SIMD code fuses in, as mat4f. Without FMA it is
  // ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3.
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        fp64 s       = helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] );
        s            = helpers::fmadd( a._r[i].a[2], b._r[2].a[j], s );
        r._r[i].a[j] = helpers::fmadd( a._r[i].a[3], b._r[3].a[j], s );
      }
    }
    return r;
  }

  // Element j of v * m is fma( v3, m3j, fma( v2, m2j, fma( v0, m0j, v1 m1j ) ) ), the form of
  // a * b; without FMA ( ( v0 m0j + v1 m1j ) + v2 m2j ) + v3 m3j.
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    vec4 r;
    for( uint32 j = 0; j < 4; ++j ) {
      fp64 s = helpers::fmadd( v.x, m._r[0].a[j], v.y * m._r[1].a[j] );
      s      = helpers::fmadd( v.z, m._r[2].a[j], s );
      r.a[j] = helpers::fmadd( v.w, m._r[3].a[j], s );
    }
    return r;
  }

  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ), the same form.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      fp64 s = helpers::fmadd( m._r[i].x, v.x, m._r[i].y * v.y );
      s      = helpers::fmadd( m._r[i].z, v.z, s );
      r.a[i] = helpers::fmadd( m._r[i].w, v.w, s );
    }
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    // clang-format off
      return mat4(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    // clang-format off
      return mat4(
        m._r[0].x*v, m._r[0].y*v, m._r[0].z*v, m._r[0].w*v,
        m._r[1].x*v, m._r[1].y*v, m._r[1].z*v, m._r[1].w*v,
        m._r[2].x*v, m._r[2].y*v, m._r[2].z*v, m._r[2].w*v,
        m._r[3].x*v, m._r[3].y*v, m._r[3].z*v, m._r[3].w*v
      );
    // clang-format on
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    // clang-format off
      fp64 n = 1/s;
      return mat4(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
    // clang-format on
  }

  inline mat4 transpose( const mat4 &m ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      for( uint32 j = 0; j < 4; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  // Laplace expansion along rows 0 and 1: with aij the 2x2 minor of rows 0, 1 in columns i, j and
  // bij the same for rows 2, 3,
  //   |M| = ( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 )
  // in the order the SIMD code adds them. With FMA each minor is fmsub( m0i, m1j, m0j m1i ), and
  // the two halves are fma( a23, b01, fmsub( a01, b23, a02 b13 ) ) and the same for the second
  // (more accurate than fusing less, explorations/fma).
  // a03 and b03 are written as -a30 and -b30, as the SIMD code gets them from the rows rotated by
  // one: the same value, but a minor that is exactly 0 is +0 both ways, so the sign of a zero
  // determinant would differ.
  inline fp64 determinant( const mat4 &m ) {
    // clang-format off
    fp64 m00 = m._r[0].x, m01 = m._r[0].y, m02 = m._r[0].z, m03 = m._r[0].w;
    fp64 m10 = m._r[1].x, m11 = m._r[1].y, m12 = m._r[1].z, m13 = m._r[1].w;
    fp64 m20 = m._r[2].x, m21 = m._r[2].y, m22 = m._r[2].z, m23 = m._r[2].w;
    fp64 m30 = m._r[3].x, m31 = m._r[3].y, m32 = m._r[3].z, m33 = m._r[3].w;
    // clang-format on
    fp64 a01 = helpers::fmsub( m00, m11, m01 * m10 );
    fp64 a12 = helpers::fmsub( m01, m12, m02 * m11 );
    fp64 a23 = helpers::fmsub( m02, m13, m03 * m12 );
    fp64 a30 = helpers::fmsub( m03, m10, m00 * m13 );
    fp64 a02 = helpers::fmsub( m00, m12, m02 * m10 );
    fp64 a13 = helpers::fmsub( m01, m13, m03 * m11 );
    fp64 b01 = helpers::fmsub( m20, m31, m21 * m30 );
    fp64 b12 = helpers::fmsub( m21, m32, m22 * m31 );
    fp64 b23 = helpers::fmsub( m22, m33, m23 * m32 );
    fp64 b30 = helpers::fmsub( m23, m30, m20 * m33 );
    fp64 b02 = helpers::fmsub( m20, m32, m22 * m30 );
    fp64 b13 = helpers::fmsub( m21, m33, m23 * m31 );
    fp64 s0  = helpers::fmsub( a01, b23, a02 * b13 );
    fp64 s1  = helpers::fmsub( a12, -b30, a13 * b02 );
    return helpers::fmadd( a23, b01, s0 ) + helpers::fmadd( a30, -b12, s1 );
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019), the formula every level computes: with M = [ A B ; C D ] in 2x2 blocks,
  // # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // A 2x2 block X is [ x0 x1 ; x2 x3 ] and X# = [ x3 -x1 ; -x2 x0 ]. |M| is the expansion along
  // row 0 with the adjugate's first column: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) )
  // rounds to exactly 0 far more often for nearly singular float matrices
  // (explorations/mat4_inverse).
  // With FMA every a b - c d and a b + c d fuses its first product, in the order of the SIMD
  // lanes (x1 = |D| a1 - ( b1 dc3 + b0 dc1 ), so b1 dc3 is fused), and each block element
  // |D| a0 - ( .. ) is fmsub( |D|, a0, .. ).
  inline mat4 inverse( const mat4 &m ) {
    // clang-format off
    fp64 a0 = m._r[0].x, a1 = m._r[0].y, b0 = m._r[0].z, b1 = m._r[0].w;
    fp64 a2 = m._r[1].x, a3 = m._r[1].y, b2 = m._r[1].z, b3 = m._r[1].w;
    fp64 c0 = m._r[2].x, c1 = m._r[2].y, d0 = m._r[2].z, d1 = m._r[2].w;
    fp64 c2 = m._r[3].x, c3 = m._r[3].y, d2 = m._r[3].z, d3 = m._r[3].w;
    // clang-format on
    fp64 det_a = helpers::fmsub( a0, a3, a1 * a2 );
    fp64 det_b = helpers::fmsub( b0, b3, b1 * b2 );
    fp64 det_c = helpers::fmsub( c0, c3, c1 * c2 );
    fp64 det_d = helpers::fmsub( d0, d3, d1 * d2 );
    // D#C and A#B
    fp64 dc0 = helpers::fmsub( d3, c0, d1 * c2 );
    fp64 dc1 = helpers::fmsub( d3, c1, d1 * c3 );
    fp64 dc2 = helpers::fmsub( d0, c2, d2 * c0 );
    fp64 dc3 = helpers::fmsub( d0, c3, d2 * c1 );
    fp64 ab0 = helpers::fmsub( a3, b0, a1 * b2 );
    fp64 ab1 = helpers::fmsub( a3, b1, a1 * b3 );
    fp64 ab2 = helpers::fmsub( a0, b2, a2 * b0 );
    fp64 ab3 = helpers::fmsub( a0, b3, a2 * b1 );
    // X = |D|A - B(D#C), Y = |B|C - D(A#B)#, Z = |C|B - A(D#C)#, W = |A|D - C(A#B)
    fp64 x0 = helpers::fmsub( det_d, a0, helpers::fmadd( b0, dc0, b1 * dc2 ) );
    fp64 x1 = helpers::fmsub( det_d, a1, helpers::fmadd( b1, dc3, b0 * dc1 ) );
    fp64 x2 = helpers::fmsub( det_d, a2, helpers::fmadd( b2, dc0, b3 * dc2 ) );
    fp64 x3 = helpers::fmsub( det_d, a3, helpers::fmadd( b3, dc3, b2 * dc1 ) );
    fp64 y0 = helpers::fmsub( det_b, c0, helpers::fmsub( d0, ab3, d1 * ab2 ) );
    fp64 y1 = helpers::fmsub( det_b, c1, helpers::fmsub( d1, ab0, d0 * ab1 ) );
    fp64 y2 = helpers::fmsub( det_b, c2, helpers::fmsub( d2, ab3, d3 * ab2 ) );
    fp64 y3 = helpers::fmsub( det_b, c3, helpers::fmsub( d3, ab0, d2 * ab1 ) );
    fp64 z0 = helpers::fmsub( det_c, b0, helpers::fmsub( a0, dc3, a1 * dc2 ) );
    fp64 z1 = helpers::fmsub( det_c, b1, helpers::fmsub( a1, dc0, a0 * dc1 ) );
    fp64 z2 = helpers::fmsub( det_c, b2, helpers::fmsub( a2, dc3, a3 * dc2 ) );
    fp64 z3 = helpers::fmsub( det_c, b3, helpers::fmsub( a3, dc0, a2 * dc1 ) );
    fp64 w0 = helpers::fmsub( det_a, d0, helpers::fmadd( c0, ab0, c1 * ab2 ) );
    fp64 w1 = helpers::fmsub( det_a, d1, helpers::fmadd( c1, ab3, c0 * ab1 ) );
    fp64 w2 = helpers::fmsub( det_a, d2, helpers::fmadd( c2, ab0, c3 * ab2 ) );
    fp64 w3 = helpers::fmsub( det_a, d3, helpers::fmadd( c3, ab3, c2 * ab1 ) );
    // |M| = row 0 . the adjugate's column 0, which is [ x3 -x2 z3 -z2 ]
    fp64 r = 1.0 / ( helpers::fmsub( a0, x3, a1 * x2 ) + helpers::fmsub( b0, z3, b1 * z2 ) );
    // clang-format off
    return mat4(
       x3 * r, -x1 * r,  y3 * r, -y1 * r,
      -x2 * r,  x0 * r, -y2 * r,  y0 * r,
       z3 * r, -z1 * r,  w3 * r, -w1 * r,
      -z2 * r,  z0 * r, -w2 * r,  w0 * r
    );
    // clang-format on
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
