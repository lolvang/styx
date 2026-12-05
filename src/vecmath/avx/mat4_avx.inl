#pragma once

namespace styx {
  inline mat4::mat4( fp64 s ) {
    __m256d ss = _mm256_set1_pd( s );
    _r[0].s    = ss;
    _r[1].s    = ss;
    _r[2].s    = ss;
    _r[3].s    = ss;
  }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    _r[0].s = _mm256_set_pd( m03, m02, m01, m00 );
    _r[1].s = _mm256_set_pd( m13, m12, m11, m10 );
    _r[2].s = _mm256_set_pd( m23, m22, m21, m20 );
    _r[3].s = _mm256_set_pd( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = _mm256_cvtps_pd( r0 );
    _r[1].s = _mm256_cvtps_pd( r1 );
    _r[2].s = _mm256_cvtps_pd( r2 );
    _r[3].s = _mm256_cvtps_pd( r3 );
  }

  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_add_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_sub_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    __m256d os = _mm256_set1_pd( o );
    _r[0].s    = _mm256_mul_pd( _r[0].s, os );
    _r[1].s    = _mm256_mul_pd( _r[1].s, os );
    _r[2].s    = _mm256_mul_pd( _r[2].s, os );
    _r[3].s    = _mm256_mul_pd( _r[3].s, os );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    __m256d n = _mm256_set1_pd( 1 / o );
    _r[0].s   = _mm256_mul_pd( _r[0].s, n );
    _r[1].s   = _mm256_mul_pd( _r[1].s, n );
    _r[2].s   = _mm256_mul_pd( _r[2].s, n );
    _r[3].s   = _mm256_mul_pd( _r[3].s, n );
    return *this;
  }

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)&_r[n] ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r;
    r._r[0].s = _mm256_set_pd( 0, 0, 0, 1 );
    r._r[1].s = _mm256_set_pd( 0, 0, 1, 0 );
    r._r[2].s = _mm256_set_pd( 0, 1, 0, 0 );
    r._r[3].s = _mm256_set_pd( 1, 0, 0, 0 );
    return r;
  }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_UQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_UQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_UQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_UQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_UQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_UQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_UQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_UQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) != 0;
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
    r._r[0].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[0].s );
    r._r[1].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[1].s );
    r._r[2].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[2].s );
    r._r[3].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[3].s );
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_add_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_sub_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version, with FMA
  // fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 b[1] ) ) ).
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m256d x = _mm256_broadcast_sd( &a._r[i].a[0] ); // [ a0 a0 a0 a0 ]
      __m256d y = _mm256_broadcast_sd( &a._r[i].a[1] ); // [ a1 a1 a1 a1 ]
      __m256d z = _mm256_broadcast_sd( &a._r[i].a[2] ); // [ a2 a2 a2 a2 ]
      __m256d w = _mm256_broadcast_sd( &a._r[i].a[3] ); // [ a3 a3 a3 a3 ]
#if defined( VECMATH_HAS_FMA )
      __m256d sum = _mm256_fmadd_pd( x, b._r[0].s, _mm256_mul_pd( y, b._r[1].s ) );
      sum         = _mm256_fmadd_pd( z, b._r[2].s, sum );
      sum         = _mm256_fmadd_pd( w, b._r[3].s, sum );
#else
      __m256d sum = _mm256_mul_pd( x, b._r[0].s );                       // a0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, b._r[1].s ) ); // + a1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, b._r[2].s ) ); // + a2 * b[2]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, b._r[3].s ) ); // + a3 * b[3]
#endif
      r._r[i].s = sum;
    }
    return r;
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: broadcast each element of v and
  // multiply-add whole rows, added in the same order as the scalar version, with FMA
  // fma( v3, m[3], fma( v2, m[2], fma( v0, m[0], v1 m[1] ) ) ).
  // Lanes below: v is [ v0 v1 v2 v3 ], row k of m is m[k].
  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    __m256d x = _mm256_broadcast_sd( &v.a[0] ); // [ v0 v0 v0 v0 ]
    __m256d y = _mm256_broadcast_sd( &v.a[1] ); // [ v1 v1 v1 v1 ]
    __m256d z = _mm256_broadcast_sd( &v.a[2] ); // [ v2 v2 v2 v2 ]
    __m256d w = _mm256_broadcast_sd( &v.a[3] ); // [ v3 v3 v3 v3 ]
#if defined( VECMATH_HAS_FMA )
    __m256d sum = _mm256_fmadd_pd( x, m._r[0].s, _mm256_mul_pd( y, m._r[1].s ) );
    sum         = _mm256_fmadd_pd( z, m._r[2].s, sum );
    sum         = _mm256_fmadd_pd( w, m._r[3].s, sum );
#else
    __m256d sum = _mm256_mul_pd( x, m._r[0].s );                       // v0 * m[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, m._r[1].s ) ); // + v1 * m[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, m._r[2].s ) ); // + v2 * m[2]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, m._r[3].s ) ); // + v3 * m[3]
#endif
    vec4 r;
    r.s = sum;
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ) as in the scalar
  // version: an FMA needs its factors in the transposed layout, so m is transposed (instead of the
  // products, as without FMA, with the same shuffles) and its columns are multiply-added with the
  // broadcast elements of v.
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m01h = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s ); // [ m01 m11 m03 m13 ]
    __m256d m23l = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s ); // [ m20 m30 m22 m32 ]
    __m256d m23h = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s ); // [ m21 m31 m23 m33 ]
    __m256d c0   = _mm256_permute2f128_pd( m01l, m23l, 0x20 ); // [ m00 m10 m20 m30 ]
    __m256d c1   = _mm256_permute2f128_pd( m01h, m23h, 0x20 ); // [ m01 m11 m21 m31 ]
    __m256d c2   = _mm256_permute2f128_pd( m01l, m23l, 0x31 ); // [ m02 m12 m22 m32 ]
    __m256d c3   = _mm256_permute2f128_pd( m01h, m23h, 0x31 ); // [ m03 m13 m23 m33 ]
    __m256d sum  = _mm256_mul_pd( c1, _mm256_broadcast_sd( &v.a[1] ) );
    sum          = _mm256_fmadd_pd( c0, _mm256_broadcast_sd( &v.a[0] ), sum );
    sum          = _mm256_fmadd_pd( c2, _mm256_broadcast_sd( &v.a[2] ), sum );
    sum          = _mm256_fmadd_pd( c3, _mm256_broadcast_sd( &v.a[3] ), sum );
    vec4 r;
    r.s = sum;
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the four products and
  // add the transposed rows, so each element is ( ( pix + piy ) + piz ) + piw as in the scalar
  // version. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz piw ].
  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z p0w ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z p1w ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z p2w ]
    __m256d p3   = _mm256_mul_pd( m._r[3].s, v.s );            // [ p3x p3y p3z p3w ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );               // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y p0w p1w ]
    __m256d p23l = _mm256_unpacklo_pd( p2, p3 );               // [ p2x p3x p2z p3z ]
    __m256d p23h = _mm256_unpackhi_pd( p2, p3 );               // [ p2y p3y p2w p3w ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p23l, 0x20 ); // [ p0x p1x p2x p3x ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p23h, 0x20 ); // [ p0y p1y p2y p3y ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p23l, 0x31 ); // [ p0z p1z p2z p3z ]
    __m256d w    = _mm256_permute2f128_pd( p01h, p23h, 0x31 ); // [ p0w p1w p2w p3w ]
    __m256d sum  = _mm256_add_pd( x, y );                      // x + y
    sum          = _mm256_add_pd( sum, z );                    // + z
    sum          = _mm256_add_pd( sum, w );                    // + w
    vec4 r;
    r.s = sum;
    return r;
  }
#endif

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( m._r[0].s, vs );
    r._r[1].s  = _mm256_mul_pd( m._r[1].s, vs );
    r._r[2].s  = _mm256_mul_pd( m._r[2].s, vs );
    r._r[3].s  = _mm256_mul_pd( m._r[3].s, vs );
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( vs, m._r[0].s );
    r._r[1].s  = _mm256_mul_pd( vs, m._r[1].s );
    r._r[2].s  = _mm256_mul_pd( vs, m._r[2].s );
    r._r[3].s  = _mm256_mul_pd( vs, m._r[3].s );
    return r;
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    mat4    r;
    __m256d n = _mm256_set1_pd( 1 / s );
    r._r[0].s = _mm256_mul_pd( m._r[0].s, n );
    r._r[1].s = _mm256_mul_pd( m._r[1].s, n );
    r._r[2].s = _mm256_mul_pd( m._r[2].s, n );
    r._r[3].s = _mm256_mul_pd( m._r[3].s, n );
    return r;
  }

  inline mat4 transpose( const mat4 &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    mat4    r;
    __m256d t0 = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s );   // A E B F
    __m256d t1 = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s );   // I M J N
    __m256d t2 = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s );   // C G D H
    __m256d t3 = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s );   // K O L P
    r._r[0].s  = _mm256_permute2f128_pd( t0, t1, 0b00100000 ); // A E I M
    r._r[1].s  = _mm256_permute2f128_pd( t2, t3, 0b00100000 ); // B F J N
    r._r[2].s  = _mm256_permute2f128_pd( t0, t1, 0b00110001 ); // C G K O
    r._r[3].s  = _mm256_permute2f128_pd( t2, t3, 0b00110001 ); // D H L P
    return r;
  }

#if defined( VECMATH_HAS_AVX2 )
  // The AVX2 levels (v3, v4) always have FMA: the determinant and the inverse below fuse as the
  // scalar version does with FMA, the AVX versions after #else don't.

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Every minor fuses, fmsub( m0i, m1j, m0j m1i ), and the two halves are
  // fma( a23, b01, fmsub( a01, b23, a02 b13 ) ) and the same for the second, as in the scalar
  // version. Accuracy measured against the scalar version: explorations/mat4_determinant; plain
  // against fused: explorations/fma.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m256d r0_rot = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_permute4x64_pd( r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_fmsub_pd( r0, r1_rot, _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_fmsub_pd( r2, r3_rot, _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c      = _mm256_fmsub_pd( r02_lo, r13_hi, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );                         // [ b23 b03 b01 -b12 ]
    __m256d c_rev = _mm256_permute4x64_pd( c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]

    // |M| = fma( a23, b01, s0 ) + fma( a03, b12, s1 ), s0 = fmsub( a01, b23, a02 b13 ) and s1 the
    // same: lanes 2 and 3 of a and b_neg are multiply-added into lanes 0 and 1.
    __m256d s     = _mm256_fmsub_pd( a, b_neg, cc );                         // [ s0 s1 .. .. ]
    __m128d a_hi  = _mm256_extractf128_pd( a, 1 );                           // [ a23 a30 ]
    __m128d b_hi  = _mm256_extractf128_pd( b_neg, 1 );                       // [ b01 -b12 ]
    __m128d t     = _mm_fmadd_pd( a_hi, b_hi, _mm256_castpd256_pd128( s ) ); // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );                                 // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) );                          // s02 + s13
  }
  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ]. Each lane fuses its first product.

    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b0303 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmadd_pd( a, b0303, _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a3300 = _mm256_permute4x64_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );                           // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 );                  // [ b2 b3 b0 b1 ]
      return _mm256_fmsub_pd( a3300, b, _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b3030 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );                           // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_permute4x64_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm256_fmsub_pd( a, b3030, _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace detail
  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse. Every a b - c d, a b + c d and block element fuses
  // as in the scalar version.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    // [ |A| |C| |B| |D| ]
    __m256d det_sub = _mm256_fmsub_pd( r02_even, r13_odd, _mm256_mul_pd( r02_odd, r13_even ) );
    __m256d det_a   = _mm256_permute4x64_pd( det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m256d det_c   = _mm256_permute4x64_pd( det_sub, 0x55 ); // [ |C| |C| |C| |C| ]
    __m256d det_b   = _mm256_permute4x64_pd( det_sub, 0xAA ); // [ |B| |B| |B| |B| ]
    __m256d det_d   = _mm256_permute4x64_pd( det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d d_c = detail::mat2_adj_mul( D, C );
    __m256d a_b = detail::mat2_adj_mul( A, B );
    __m256d x   = _mm256_fmsub_pd( det_d, A, detail::mat2_mul( B, d_c ) );
    __m256d y   = _mm256_fmsub_pd( det_b, C, detail::mat2_mul_adj( D, a_b ) );
    __m256d z   = _mm256_fmsub_pd( det_c, B, detail::mat2_mul_adj( A, d_c ) );
    __m256d w   = _mm256_fmsub_pd( det_a, D, detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m256d xz_hi    = _mm256_permute2f128_pd( x, z, 0x31 );   // [ x2 x3 z2 z3 ]
    __m256d x3x2z3z2 = _mm256_permute_pd( xz_hi, 0x5 );        // [ x3 x2 z3 z2 ]
    __m256d signs    = _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ); // [ 1 -1 1 -1 ]
    __m256d col0     = _mm256_mul_pd( x3x2z3z2, signs );       // [ x3 -x2 z3 -z2 ]
    __m256d t        = _mm256_mul_pd( r0, col0 );              // [ t0 t1 t2 t3 ]
    __m256d t_pairs  = _mm256_permute_pd( t, 0x5 );            // [ t1 t0 t3 t2 ]
    // fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ): lanes 0 and 2 fuse t0 and t2
    __m256d u      = _mm256_fmadd_pd( r0, col0, t_pairs );           // [ t01 .. t23 .. ]
    __m256d u_even = _mm256_permute_pd( u, 0x0 );                    // [ t01 t01 t23 t23 ]
    __m256d u_swap = _mm256_permute2f128_pd( u_even, u_even, 0x01 ); // [ t23 t23 t01 t01 ]
    __m256d det_m  = _mm256_add_pd( u_even, u_swap );                // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m256d adj_signs = _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ); // [ 1 -1 -1 1 ]
    __m256d rdet      = _mm256_div_pd( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                 = _mm256_mul_pd( x, rdet );
    y                 = _mm256_mul_pd( y, rdet );
    z                 = _mm256_mul_pd( z, rdet );
    w                 = _mm256_mul_pd( w, rdet );
    __m256d xy_hi     = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo     = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi     = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo     = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    mat4    r;
    r._r[0].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ); // [ z2 z0 w2 w0 ]
    return r;
  }
#else
  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp64 determinant( const mat4 &M ) {
    __m256d r0 = M._r[0].s; // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s; // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s; // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s; // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    // [ x1 x2 x3 x0 ]: swap the halves, then take x1 x3 from x and x2 x0 from the swap
    __m256d r0_sw  = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 m03 m00 m01 ]
    __m256d r1_sw  = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 m13 m10 m11 ]
    __m256d r2_sw  = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 m23 m20 m21 ]
    __m256d r3_sw  = _mm256_permute2f128_pd( r3, r3, 0x01 ); // [ m32 m33 m30 m31 ]
    __m256d r0_rot = _mm256_shuffle_pd( r0, r0_sw, 0x5 );    // [ m01 m02 m03 m00 ]
    __m256d r1_rot = _mm256_shuffle_pd( r1, r1_sw, 0x5 );    // [ m11 m12 m13 m10 ]
    __m256d r2_rot = _mm256_shuffle_pd( r2, r2_sw, 0x5 );    // [ m21 m22 m23 m20 ]
    __m256d r3_rot = _mm256_shuffle_pd( r3, r3_sw, 0x5 );    // [ m31 m32 m33 m30 ]
    __m256d a      = _mm256_sub_pd( _mm256_mul_pd( r0, r1_rot ), _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_sub_pd( _mm256_mul_pd( r2, r3_rot ), _mm256_mul_pd( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 ); // [ m00 m01 m20 m21 ]
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 ); // [ m02 m03 m22 m23 ]
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ m10 m11 m30 m31 ]
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ m12 m13 m32 m33 ]
    __m256d c_lr   = _mm256_mul_pd( r02_lo, r13_hi );
    __m256d c      = _mm256_sub_pd( c_lr, _mm256_mul_pd( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b23 b30 b01 b12 ]
    __m256d b_neg = _mm256_xor_pd( b_rot, signs );        // [ b23 b03 b01 -b12 ]
    __m256d p     = _mm256_mul_pd( a, b_neg );            // [ a01b23 a12b03 a23b01 a03b12 ]
    __m256d c_sw  = _mm256_permute2f128_pd( c, c, 0x01 ); // [ b02 b13 a02 a13 ]
    __m256d c_rev = _mm256_permute_pd( c_sw, 0x5 );       // [ b13 b02 a13 a02 ]
    __m256d cc    = _mm256_mul_pd( c, c_rev );            // [ a02b13 a13b02 b02a13 b13a02 ]
    __m256d q     = _mm256_blend_pd( cc, _mm256_setzero_pd(), 0xC ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m256d s     = _mm256_sub_pd( p, q );          // [ s0 s1 s2 s3 ]
    __m128d s_lo  = _mm256_castpd256_pd128( s );    // [ s0 s1 ]
    __m128d s_hi  = _mm256_extractf128_pd( s, 1 );  // [ s2 s3 ]
    __m128d t     = _mm_add_pd( s_lo, s_hi );       // [ s02 s13 ]
    __m128d t_odd = _mm_unpackhi_pd( t, t );        // [ s13 s13 ]
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) ); // s02 + s13
  }
  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m256d mat2_mul( __m256d a, __m256d b ) {
      __m256d b_lo  = _mm256_permute2f128_pd( b, b, 0x00 ); // [ b0 b1 b0 b1 ]
      __m256d b_hi  = _mm256_permute2f128_pd( b, b, 0x11 ); // [ b2 b3 b2 b3 ]
      __m256d b0303 = _mm256_blend_pd( b_lo, b_hi, 0xA );   // [ b0 b3 b0 b3 ]
      __m256d a1032 = _mm256_permute_pd( a, 0x5 );          // [ a1 a0 a3 a2 ]
      __m256d b2121 = _mm256_blend_pd( b_hi, b_lo, 0xA );   // [ b2 b1 b2 b1 ]
      return _mm256_add_pd( _mm256_mul_pd( a, b0303 ), _mm256_mul_pd( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
      __m256d a2301 = _mm256_permute2f128_pd( a, a, 0x01 ); // [ a2 a3 a0 a1 ]
      __m256d a3300 = _mm256_permute_pd( a2301, 0x3 );      // [ a3 a3 a0 a0 ]
      __m256d a1122 = _mm256_permute_pd( a, 0x3 );          // [ a1 a1 a2 a2 ]
      __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 ); // [ b2 b3 b0 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a3300, b ), _mm256_mul_pd( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
      __m256d b1032    = _mm256_permute_pd( b, 0x5 );                  // [ b1 b0 b3 b2 ]
      __m256d b1032_lo = _mm256_permute2f128_pd( b1032, b1032, 0x00 ); // [ b1 b0 b1 b0 ]
      __m256d b1032_hi = _mm256_permute2f128_pd( b1032, b1032, 0x11 ); // [ b3 b2 b3 b2 ]
      __m256d b3030    = _mm256_blend_pd( b1032_hi, b1032_lo, 0xA );   // [ b3 b0 b3 b0 ]
      __m256d a1032    = _mm256_permute_pd( a, 0x5 );                  // [ a1 a0 a3 a2 ]
      __m256d b_lo     = _mm256_permute2f128_pd( b, b, 0x00 );         // [ b0 b1 b0 b1 ]
      __m256d b_hi     = _mm256_permute2f128_pd( b, b, 0x11 );         // [ b2 b3 b2 b3 ]
      __m256d b2121    = _mm256_blend_pd( b_hi, b_lo, 0xA );           // [ b2 b1 b2 b1 ]
      return _mm256_sub_pd( _mm256_mul_pd( a, b3030 ), _mm256_mul_pd( a1032, b2121 ) );
    }
  } // namespace detail
  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4 inverse( const mat4 &M ) {
    __m256d r0 = M._r[0].s;                              // [ m00 m01 m02 m03 ]
    __m256d r1 = M._r[1].s;                              // [ m10 m11 m12 m13 ]
    __m256d r2 = M._r[2].s;                              // [ m20 m21 m22 m23 ]
    __m256d r3 = M._r[3].s;                              // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    // [ |A| |C| |B| |D| ]
    __m256d det_sub =
      _mm256_sub_pd( _mm256_mul_pd( r02_even, r13_odd ), _mm256_mul_pd( r02_odd, r13_even ) );
    __m256d det_lo = _mm256_permute2f128_pd( det_sub, det_sub, 0x00 ); // [ |A| |C| |A| |C| ]
    __m256d det_hi = _mm256_permute2f128_pd( det_sub, det_sub, 0x11 ); // [ |B| |D| |B| |D| ]
    __m256d det_a  = _mm256_permute_pd( det_lo, 0x0 );                 // [ |A| |A| |A| |A| ]
    __m256d det_c  = _mm256_permute_pd( det_lo, 0xF );                 // [ |C| |C| |C| |C| ]
    __m256d det_b  = _mm256_permute_pd( det_hi, 0x0 );                 // [ |B| |B| |B| |B| ]
    __m256d det_d  = _mm256_permute_pd( det_hi, 0xF );                 // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d d_c = detail::mat2_adj_mul( D, C );
    __m256d a_b = detail::mat2_adj_mul( A, B );
    __m256d x   = _mm256_sub_pd( _mm256_mul_pd( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m256d y   = _mm256_sub_pd( _mm256_mul_pd( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m256d z   = _mm256_sub_pd( _mm256_mul_pd( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m256d w   = _mm256_sub_pd( _mm256_mul_pd( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m256d xz_hi    = _mm256_permute2f128_pd( x, z, 0x31 );                  // [ x2 x3 z2 z3 ]
    __m256d x3x2z3z2 = _mm256_permute_pd( xz_hi, 0x5 );                       // [ x3 x2 z3 z2 ]
    __m256d signs    = _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 );                // [ 1 -1 1 -1 ]
    __m256d t        = _mm256_mul_pd( r0, _mm256_mul_pd( x3x2z3z2, signs ) ); // [ t0 t1 t2 t3 ]
    t                = _mm256_hadd_pd( t, t );                                // [ t01 t01 t23 t23 ]
    __m256d t_halves = _mm256_permute2f128_pd( t, t, 0x01 );                  // [ t23 t23 t01 t01 ]
    __m256d det_m    = _mm256_add_pd( t, t_halves );                          // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m256d adj_signs = _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ); // [ 1 -1 -1 1 ]
    __m256d rdet      = _mm256_div_pd( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                 = _mm256_mul_pd( x, rdet );
    y                 = _mm256_mul_pd( y, rdet );
    z                 = _mm256_mul_pd( z, rdet );
    w                 = _mm256_mul_pd( w, rdet );
    __m256d xy_hi     = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo     = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi     = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo     = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    mat4    r;
    r._r[0].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ); // [ z2 z0 w2 w0 ]
    return r;
  }
#endif

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_mul_pd( a._r[3].s, b._r[3].s );
    return r;
  }
} // namespace styx
