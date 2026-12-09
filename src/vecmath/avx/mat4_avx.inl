#pragma once

#include "helpers/mat2_blocks.inl"
#include "helpers/mat4_avx_helpers.inl"

namespace styx {
  inline mat4::mat4( fp64 s ) { avx::m4_store( *this, avx::m4_set1( s ) ); }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    avx::m4_store( *this, avx::m4_from_rows(
      _mm256_setr_pd( m00, m01, m02, m03 ),
      _mm256_setr_pd( m10, m11, m12, m13 ),
      _mm256_setr_pd( m20, m21, m22, m23 ),
      _mm256_setr_pd( m30, m31, m32, m33 )
    ) );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    avx::m4_store(
      *this,
      avx::m4_from_rows(
        _mm256_cvtps_pd( r0 ), _mm256_cvtps_pd( r1 ), _mm256_cvtps_pd( r2 ), _mm256_cvtps_pd( r3 )
      )
    );
  }

  inline mat4::mat4(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  // Copies are written as every other mat4: the implicit copy constructor copies row by row
  // (MSVC: 32-byte moves even at v4), and the next whole-matrix load waits on the pieces.
  inline mat4::mat4( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    avx::m4_store( *this, avx::m4_load( o ) );
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    VECMATH_CHECK_ALIGN( mat4 );
    avx::m4_store( *this, avx::m4_load( o ) );
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    avx::m4_store( *this, avx::m4_add( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    avx::m4_store( *this, avx::m4_sub( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( o ) ) );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( 1 / o ) ) );
    return *this;
  }

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }

  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_setr_pd( 1, 0, 0, 0 ),
      _mm256_setr_pd( 0, 1, 0, 0 ),
      _mm256_setr_pd( 0, 0, 1, 0 ),
      _mm256_setr_pd( 0, 0, 0, 1 )
    ) );
    // clang-format on
  }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const mat4 &a, const mat4 &b ) {
    return !avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    return avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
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
    return avx::m4_result( avx::m4_neg( avx::m4_load( m ) ) );
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_add( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_sub( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version, with FMA
  // fma( a3, b[3], fma( a2, b[2], fma( a0, b[0], a1 b[1] ) ) ).
  // At v4 two rows per zmm (avx::m4_product). Below v4 one row at a time, written straight into the
  // result: through the helpers' four-register struct, MSVC's avx level took 3.0 ns instead of 2.0.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
#if defined( VECMATH_HAS_AVX512 )
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_product( a, b ) );
  }
#else
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    VECMATH_UNROLL
    for( uint32 i = 0; i < 4; ++i ) {
#if defined( __clang__ )
      // clang: broadcast from the row in a register. From memory, in a chain of products clang
      // spills the previous product and reloads it with loads that span two stores, which stalls
      // store forwarding (benchmarks/chains bone chain, v3 double: 26.8 -> 17.1 ns). MSVC keeps
      // the matrices in memory, where a broadcast is one load and the shuffles cost more
      // (simd_paths a*b, avx double: 2.0 ns from memory, 2.7 from registers).
      __m256d row = a._r[i].s;
#if defined( VECMATH_HAS_AVX2 )
      __m256d x = _mm256_permute4x64_pd( row, 0x00 ); // [ a0 a0 a0 a0 ]
      __m256d y = _mm256_permute4x64_pd( row, 0x55 ); // [ a1 a1 a1 a1 ]
      __m256d z = _mm256_permute4x64_pd( row, 0xAA ); // [ a2 a2 a2 a2 ]
      __m256d w = _mm256_permute4x64_pd( row, 0xFF ); // [ a3 a3 a3 a3 ]
#else
      __m256d lo = _mm256_permute2f128_pd( row, row, 0x00 ); // [ a0 a1 a0 a1 ]
      __m256d hi = _mm256_permute2f128_pd( row, row, 0x11 ); // [ a2 a3 a2 a3 ]
      __m256d x  = _mm256_permute_pd( lo, 0x0 );             // [ a0 a0 a0 a0 ]
      __m256d y  = _mm256_permute_pd( lo, 0xF );             // [ a1 a1 a1 a1 ]
      __m256d z  = _mm256_permute_pd( hi, 0x0 );             // [ a2 a2 a2 a2 ]
      __m256d w  = _mm256_permute_pd( hi, 0xF );             // [ a3 a3 a3 a3 ]
#endif
#else
      __m256d x = _mm256_broadcast_sd( &a._r[i].a[0] ); // [ a0 a0 a0 a0 ]
      __m256d y = _mm256_broadcast_sd( &a._r[i].a[1] ); // [ a1 a1 a1 a1 ]
      __m256d z = _mm256_broadcast_sd( &a._r[i].a[2] ); // [ a2 a2 a2 a2 ]
      __m256d w = _mm256_broadcast_sd( &a._r[i].a[3] ); // [ a3 a3 a3 a3 ]
#endif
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
#endif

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
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( v ) ) );
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    return avx::m4_result( avx::m4_mul( avx::m4_set1( v ), avx::m4_load( m ) ) );
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( 1 / s ) ) );
  }

  inline mat4 transpose( const mat4 &m ) {
    return avx::m4_result( avx::m4_transpose( avx::m4_load( m ) ) );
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
#if defined( VECMATH_HAS_AVX512 )
  // At v4 two blocks sit in each zmm, one per 256-bit half, paired so that one instruction makes
  // two of the four products: X with W and Z with Y. Lane-crossing permutes take about 3 cycles,
  // so they are kept off the critical path: the shuffled inputs of D#C and A#B come straight from
  // M's rows, Z and Y are made as [ Z | Y ] so D#C and A#B need no swap of halves, |M| takes x2
  // x3 and z2 z3 in the lanes they are in, and the rows are formed while 1 / |M| is computed.
  // The same bits as the version after #else, with 1.3x its throughput and about its latency
  // (explorations/mat4_inverse_zmm, the "short" form, and explorations/mat4_inverse_path).
  // In a two-register permute of M's zmm pair [ r0 | r1 ], [ r2 | r3 ], A is lanes 0 1 4 5, B
  // 2 3 6 7, C 8 9 12 13 and D 10 11 14 15.
  inline mat4 inverse( const mat4 &M ) {
    avx::mat4_regs m = avx::m4_load( M );
    // clang-format off
    __m512d AD = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 0, 1, 4, 5,  10, 11, 14, 15 ), m.z1 );
    __m512d BC = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 2, 3, 6, 7,  8, 9, 12, 13 ), m.z1 );
    __m512d CB = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 8, 9, 12, 13,  2, 3, 6, 7 ), m.z1 );
    __m512d DA = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 10, 11, 14, 15,  0, 1, 4, 5 ), m.z1 );
    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ] per half, as the avx2
    // version: its shuffles of DA and CB, [ a3 a3 a0 a0 ], [ a1 a1 a2 a2 ] and [ b2 b3 b0 b1 ]
    __m512d da_3300 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 15, 15, 10, 10,  5, 5, 0, 0 ), m.z1 );
    __m512d da_1122 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 11, 11, 14, 14,  1, 1, 4, 4 ), m.z1 );
    __m512d cb_2301 = _mm512_permutex2var_pd( m.z0, _mm512_setr_epi64( 12, 13, 8, 9,  6, 7, 2, 3 ), m.z1 );
    // clang-format on

    // The blocks' determinants
    __m512d det_da = avx512::mat2_dets( DA ); // [ |D| x4 | |A| x4 ]
    __m512d det_cb = avx512::mat2_dets( CB ); // [ |C| x4 | |B| x4 ]

    // [ X | W ] = [ |D|A - B(D#C) | |A|D - C(A#B) ]
    // [ Z | Y ] = [ |C|B - A(D#C)# | |B|C - D(A#B)# ]
    __m512d dc_ab =
      _mm512_fmsub_pd( da_3300, CB, _mm512_mul_pd( da_1122, cb_2301 ) ); // [ D#C | A#B ]
    __m512d xw = _mm512_fmsub_pd( det_da, AD, avx512::mat2_mul( BC, dc_ab ) );
    __m512d zy = _mm512_fmsub_pd( det_cb, BC, avx512::mat2_mul_adj( AD, dc_ab ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // fused as in the version after #else: in lane 3, with row 0 shuffled beforehand to
    // [ . . -m01 m00 ] for xw and [ . . -m03 m02 ] for zy, then broadcast
    // clang-format off
    __m512d signs = _mm512_setr_pd( 1.0, 1.0, -1.0, 1.0,  1.0, 1.0, 1.0, 1.0 );
    __m512d r0_x  = _mm512_mul_pd( _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 1, 0,  0, 0, 0, 0 ), m.z0 ), signs );
    __m512d r0_z  = _mm512_mul_pd( _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 3, 2,  0, 0, 0, 0 ), m.z0 ), signs );
    // clang-format on
    __m512d t_x   = _mm512_mul_pd( r0_x, xw );                                   // lane 2: -m01 x2
    __m512d t_z   = _mm512_mul_pd( r0_z, zy );                                   // lane 2: -m03 z2
    __m512d u_x   = _mm512_fmadd_pd( r0_x, xw, _mm512_permute_pd( t_x, 0x55 ) ); // lane 3
    __m512d u_z   = _mm512_fmadd_pd( r0_z, zy, _mm512_permute_pd( t_z, 0x55 ) ); // lane 3
    __m512d det_m = _mm512_permutexvar_pd( _mm512_set1_epi64( 3 ), _mm512_add_pd( u_x, u_z ) );

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 ] and [ z3 z1 w3 w1 | z2 z0 w2 w0 ], which swap x0 and
    // x3 and so on, then each element times its adjugate sign / |M|
    // clang-format off
    __m512d row01     = _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 3, 1, 15, 13,  2, 0, 14, 12 ), zy );
    __m512d row23     = _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 11, 9, 7, 5,  10, 8, 6, 4 ), zy );
    __m512d adj_signs = _mm512_setr_pd( 1.0, -1.0, 1.0, -1.0,  -1.0, 1.0, -1.0, 1.0 );
    // clang-format on
    __m512d        rdet = _mm512_div_pd( adj_signs, det_m );
    avx::mat4_regs r;
    r.z0 = _mm512_mul_pd( row01, rdet );
    r.z1 = _mm512_mul_pd( row23, rdet );
    return avx::m4_result( r );
  }
#else
  // Lane-crossing shuffles take about 3 cycles, so the critical path avoids them where it can: the
  // shuffled inputs of D#C and A#B come from the rows' halves, |M| takes x2 x3 and z2 z3 in the
  // lanes they are in, and the rows are formed while 1 / |M| is computed. The same bits as the
  // straightforward order, 0.83x its latency (explorations/mat4_inverse_path).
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

    // D#C and A#B as avx2::mat2_adj_mul( D, C ) and ( A, B ), fmsub( a3300, b, a1122 b2301 ), with
    // a3300 and b2301 from the rows' halves
    // clang-format off
    __m256d d3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r2, r3, 0x13 ), 0x3 ); // [ m33 m33 m22 m22 ]
    __m256d c2301 = _mm256_permute2f128_pd( r2, r3, 0x02 );                           // [ m30 m31 m20 m21 ]
    __m256d a3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r0, r1, 0x02 ), 0x3 ); // [ m11 m11 m00 m00 ]
    __m256d b2301 = _mm256_permute2f128_pd( r0, r1, 0x13 );                           // [ m12 m13 m02 m03 ]
    // clang-format on
    __m256d d_c = _mm256_fmsub_pd( d3300, C, _mm256_mul_pd( _mm256_permute_pd( D, 0x3 ), c2301 ) );
    __m256d a_b = _mm256_fmsub_pd( a3300, B, _mm256_mul_pd( _mm256_permute_pd( A, 0x3 ), b2301 ) );

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m256d x = _mm256_fmsub_pd( det_d, A, avx2::mat2_mul( B, d_c ) );
    __m256d y = _mm256_fmsub_pd( det_b, C, avx2::mat2_mul_adj( D, a_b ) );
    __m256d z = _mm256_fmsub_pd( det_c, B, avx2::mat2_mul_adj( A, d_c ) );
    __m256d w = _mm256_fmsub_pd( det_a, D, avx2::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // in lane 3, with row 0 shuffled beforehand to [ . . -m01 m00 ] for x and [ . . -m03 m02 ]
    // for z, then broadcast
    __m256d signs = _mm256_setr_pd( 1.0, 1.0, -1.0, 1.0 );
    __m256d r0_lo = _mm256_permute2f128_pd( r0, r0, 0x00 );                  // [ m00 m01 m00 m01 ]
    __m256d r0_x  = _mm256_mul_pd( _mm256_permute_pd( r0_lo, 0x4 ), signs ); // [ . . -m01 m00 ]
    __m256d r0_z  = _mm256_mul_pd( _mm256_permute_pd( r0, 0x4 ), signs );    // [ . . -m03 m02 ]
    __m256d t_x   = _mm256_mul_pd( r0_x, x );                                // lane 2: -m01 x2
    __m256d t_z   = _mm256_mul_pd( r0_z, z );                                // lane 2: -m03 z2
    __m256d u_x   = _mm256_fmadd_pd( r0_x, x, _mm256_permute_pd( t_x, 0x5 ) );
    __m256d u_z   = _mm256_fmadd_pd( r0_z, z, _mm256_permute_pd( t_z, 0x5 ) );
    __m256d det_m = _mm256_permute4x64_pd( _mm256_add_pd( u_x, u_z ), 0xFF ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    __m256d rdet_odd = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ), det_m );
    __m256d rdet_evn = _mm256_permute_pd( rdet_odd, 0x5 ); // [ -1 1 -1 1 ] / |M|
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif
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
  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lane-crossing shuffles take about 3 cycles, so the critical path avoids them where it can:
  // D#C and A#B are made straight in the two shuffles the block products take, from the rows'
  // halves in both halves of a register (twice their arithmetic, but no crossing between them
  // and the blocks), |M| takes x2 x3 and z2 z3 in the lanes they are in, and the rows are formed
  // while 1 / |M| is computed. The same bits as the straightforward order, 0.8x its latency and
  // 1.05x its throughput (explorations/mat4_inverse_path).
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

    // Each row's halves in both halves: rk_lo = [ mk0 mk1 mk0 mk1 ], rk_hi = [ mk2 mk3 mk2 mk3 ]
    __m256d r0_lo = _mm256_permute2f128_pd( r0, r0, 0x00 );
    __m256d r0_hi = _mm256_permute2f128_pd( r0, r0, 0x11 );
    __m256d r1_lo = _mm256_permute2f128_pd( r1, r1, 0x00 );
    __m256d r1_hi = _mm256_permute2f128_pd( r1, r1, 0x11 );
    __m256d r2_lo = _mm256_permute2f128_pd( r2, r2, 0x00 );
    __m256d r2_hi = _mm256_permute2f128_pd( r2, r2, 0x11 );
    __m256d r3_lo = _mm256_permute2f128_pd( r3, r3, 0x00 );
    __m256d r3_hi = _mm256_permute2f128_pd( r3, r3, 0x11 );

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

    // D#C (D's rows are the high halves of rows 2 and 3, C's the low ones) and A#B, each as
    // [ p0 p3 p0 p3 ] and [ p2 p1 p2 p1 ]; [ p3 p0 p3 p0 ] is one in-lane swap of the first
    avx::mat2_adj_mul_forms dc     = avx::mat2_adj_mul_shuffled( r2_hi, r3_hi, r2_lo, r3_lo );
    avx::mat2_adj_mul_forms ab     = avx::mat2_adj_mul_shuffled( r0_lo, r1_lo, r0_hi, r1_hi );
    __m256d                 dc3030 = _mm256_permute_pd( dc.p0303, 0x5 );
    __m256d                 ab3030 = _mm256_permute_pd( ab.p0303, 0x5 );

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B), with
    // a * p = a p0303 + a1032 p2121 and a * adjugate( p ) = a p3030 - a1032 p2121
    __m256d A1032 = _mm256_permute_pd( A, 0x5 ); // [ m01 m00 m11 m10 ]
    __m256d B1032 = _mm256_permute_pd( B, 0x5 ); // [ m03 m02 m13 m12 ]
    __m256d C1032 = _mm256_permute_pd( C, 0x5 ); // [ m21 m20 m31 m30 ]
    __m256d D1032 = _mm256_permute_pd( D, 0x5 ); // [ m23 m22 m33 m32 ]
    __m256d x     = _mm256_sub_pd(
      _mm256_mul_pd( det_d, A ),
      _mm256_add_pd( _mm256_mul_pd( B, dc.p0303 ), _mm256_mul_pd( B1032, dc.p2121 ) )
    );
    __m256d y = _mm256_sub_pd(
      _mm256_mul_pd( det_b, C ),
      _mm256_sub_pd( _mm256_mul_pd( D, ab3030 ), _mm256_mul_pd( D1032, ab.p2121 ) )
    );
    __m256d z = _mm256_sub_pd(
      _mm256_mul_pd( det_c, B ),
      _mm256_sub_pd( _mm256_mul_pd( A, dc3030 ), _mm256_mul_pd( A1032, dc.p2121 ) )
    );
    __m256d w = _mm256_sub_pd(
      _mm256_mul_pd( det_a, D ),
      _mm256_add_pd( _mm256_mul_pd( C, ab.p0303 ), _mm256_mul_pd( C1032, ab.p2121 ) )
    );

    // |M| = row 0 . column 0 of the adjugate = ( m00 x3 - m01 x2 ) + ( m02 z3 - m03 z2 ), with
    // row 0 shuffled beforehand to [ . . -m01 m00 ] for x and [ . . -m03 m02 ] for z: each pair's
    // sum lands in lanes 2 and 3, and one swap of halves broadcasts |M|
    __m256d signs = _mm256_setr_pd( 1.0, 1.0, -1.0, 1.0 );
    __m256d r0_x  = _mm256_mul_pd( _mm256_permute_pd( r0_lo, 0x4 ), signs ); // [ . . -m01 m00 ]
    __m256d r0_z  = _mm256_mul_pd( _mm256_permute_pd( r0, 0x4 ), signs );    // [ . . -m03 m02 ]
    __m256d t_x   = _mm256_mul_pd( r0_x, x );                                // lane 2: -m01 x2
    __m256d t_z   = _mm256_mul_pd( r0_z, z );                                // lane 2: -m03 z2
    __m256d u_x   = _mm256_add_pd( t_x, _mm256_permute_pd( t_x, 0x5 ) );
    __m256d u_z   = _mm256_add_pd( t_z, _mm256_permute_pd( t_z, 0x5 ) );
    __m256d s     = _mm256_add_pd( u_x, u_z );            // [ . . |M| |M| ]
    __m256d det_m = _mm256_permute2f128_pd( s, s, 0x11 ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    __m256d rdet_odd = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ), det_m );
    __m256d rdet_evn = _mm256_permute_pd( rdet_odd, 0x5 ); // [ -1 1 -1 1 ] / |M|
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( a ), avx::m4_load( b ) ) );
  }
} // namespace styx
