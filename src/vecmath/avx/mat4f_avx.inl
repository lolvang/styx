#pragma once

// mat4f from the avx level up. AVX is the baseline here; AVX2 (with FMA) and AVX-512 change only
// the helpers in avx/mat4f_avx_detail.inl, never the operations.
//
// Every operation reads and writes a matrix whole, in the widest registers the level has: two ymm
// (two rows each) below v4, one zmm at v4. A load takes its data straight from a pending store
// only when the store wrote all of it in one piece: a 64-byte load of a matrix just written by
// four 16-byte stores, or a 16-byte load of one just written by one 64-byte store, waits about
// 6 ns until the stores reach the cache (explorations/mat4f_avx). Operations that work on rows
// take them out of the registers.
#include "mat4f_avx_detail.inl"

namespace styx {

  inline mat4f::mat4f( fp32 s ) { detail::m4_store( *this, detail::m4_set1( s ) ); }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    detail::m4_store( *this, detail::m4_from_rows(
      _mm_setr_ps( m00, m01, m02, m03 ),
      _mm_setr_ps( m10, m11, m12, m13 ),
      _mm_setr_ps( m20, m21, m22, m23 ),
      _mm_setr_ps( m30, m31, m32, m33 )
    ) );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    detail::m4_store( *this, detail::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    detail::m4_store( *this, detail::m4_from_rows( r0, r1, r2, r3 ) );
  }

  // Each row rounded from double, as ( fp32 ) does.
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    // clang-format off
    detail::m4_store( *this, detail::m4_from_rows(
      _mm256_cvtpd_ps( r0.s ),
      _mm256_cvtpd_ps( r1.s ),
      _mm256_cvtpd_ps( r2.s ),
      _mm256_cvtpd_ps( r3.s )
    ) );
    // clang-format on
  }

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    detail::m4_store( *this, detail::m4_load( o ) );
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    detail::m4_store( *this, detail::m4_add( detail::m4_load( *this ), detail::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    detail::m4_store( *this, detail::m4_sub( detail::m4_load( *this ), detail::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4f &mat4f::operator*=( fp32 o ) {
    detail::m4_store( *this, detail::m4_mul( detail::m4_load( *this ), detail::m4_set1( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator/=( fp32 o ) {
    detail::m4_store( *this, detail::m4_mul( detail::m4_load( *this ), detail::m4_set1( 1 / o ) ) );
    return *this;
  }

  inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

  inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    // clang-format off
    return detail::m4_result( detail::m4_from_rows(
      _mm_setr_ps( 1, 0, 0, 0 ),
      _mm_setr_ps( 0, 1, 0, 0 ),
      _mm_setr_ps( 0, 0, 1, 0 ),
      _mm_setr_ps( 0, 0, 0, 1 )
    ) );
    // clang-format on
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return detail::m4_all_equal( detail::m4_load( a ), detail::m4_load( b ) );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return detail::m4_any_not_equal( detail::m4_load( a ), detail::m4_load( b ) );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    return detail::m4_result( detail::m4_sub( detail::m4_set1( 0 ), detail::m4_load( m ) ) );
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    return detail::m4_result( detail::m4_add( detail::m4_load( a ), detail::m4_load( b ) ) );
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    return detail::m4_result( detail::m4_sub( detail::m4_load( a ), detail::m4_load( b ) ) );
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3], for
  // all rows at once: each element of a broadcast within its row, times the matching row of b in
  // every row. Summed as ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3 below AVX2, as the scalar version;
  // from AVX2 fused as fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ), the order clang fuses
  // the scalar version in on an FMA CPU (explorations/mat4f_avx).
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    detail::mat4f_regs ra  = detail::m4_load( a );
    detail::mat4f_regs rb  = detail::m4_load( b );
    detail::mat4f_regs a1  = detail::m4_splat<1>( ra );          // ai1 in row i
    detail::mat4f_regs b1  = detail::m4_row_everywhere<1>( rb ); // b[1] in every row
    detail::mat4f_regs sum = detail::m4_mul( a1, b1 );           // ai1 * b[1]
    // clang-format off
    sum = detail::m4_mul_add( detail::m4_splat<0>( ra ), detail::m4_row_everywhere<0>( rb ), sum );
    sum = detail::m4_mul_add( detail::m4_splat<2>( ra ), detail::m4_row_everywhere<2>( rb ), sum );
    sum = detail::m4_mul_add( detail::m4_splat<3>( ra ), detail::m4_row_everywhere<3>( rb ), sum );
    // clang-format on
    return detail::m4_result( sum );
  }

  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: row k of m times v.k, all rows in
  // one product, then the rows added in the same order as the scalar version.
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    detail::mat4f_regs p   = detail::m4_mul( detail::m4_load( m ), detail::m4_vec_spread( v.s ) );
    __m128             sum = _mm_add_ps( detail::m4_row<0>( p ), detail::m4_row<1>( p ) );
    sum                    = _mm_add_ps( sum, detail::m4_row<2>( p ) );
    sum                    = _mm_add_ps( sum, detail::m4_row<3>( p ) );
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): every row times v in one product, then each row's sum,
  // ( ( pix + piy ) + piz ) + piw as in the scalar version.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    detail::mat4f_regs p = detail::m4_mul( detail::m4_load( m ), detail::m4_vec_everywhere( v.s ) );
    vec4f              r;
    r.s = detail::m4_row_sums( p );
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    return detail::m4_result( detail::m4_mul( detail::m4_load( m ), detail::m4_set1( v ) ) );
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    return detail::m4_result( detail::m4_mul( detail::m4_set1( v ), detail::m4_load( m ) ) );
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    return detail::m4_result( detail::m4_mul( detail::m4_load( m ), detail::m4_set1( 1 / s ) ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    return detail::m4_result( detail::m4_transpose( detail::m4_load( m ) ) );
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // Accuracy measured against the scalar version: explorations/mat4_determinant.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    detail::mat4f_regs m  = detail::m4_load( M );
    __m128             r0 = detail::m4_row<0>( m ); // [ m00 m01 m02 m03 ]
    __m128             r1 = detail::m4_row<1>( m ); // [ m10 m11 m12 m13 ]
    __m128             r2 = detail::m4_row<2>( m ); // [ m20 m21 m22 m23 ]
    __m128             r3 = detail::m4_row<3>( m ); // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = _mm_sub_ps( _mm_mul_ps( r0, r1_rot ), _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = _mm_sub_ps( _mm_mul_ps( r2, r3_rot ), _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = _mm_sub_ps( _mm_mul_ps( r02_lo, r13_hi ), _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 p     = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
    __m128 low2  = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) );
    __m128 q     = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
  }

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
  inline mat4f inverse( const mat4f &M ) {
    detail::mat4f_regs m  = detail::m4_load( M );
    __m128             r0 = detail::m4_row<0>( m );  // [ m00 m01 m02 m03 ]
    __m128             r1 = detail::m4_row<1>( m );  // [ m10 m11 m12 m13 ]
    __m128             r2 = detail::m4_row<2>( m );  // [ m20 m21 m22 m23 ]
    __m128             r3 = detail::m4_row<3>( m );  // [ m30 m31 m32 m33 ]
    __m128             A  = _mm_movelh_ps( r0, r1 ); // [ m00 m01 m10 m11 ]
    __m128             B  = _mm_movehl_ps( r1, r0 ); // [ m02 m03 m12 m13 ]
    __m128             C  = _mm_movelh_ps( r2, r3 ); // [ m20 m21 m30 m31 ]
    __m128             D  = _mm_movehl_ps( r3, r2 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    // [ |A| |B| |C| |D| ]
    __m128 det_sub = _mm_sub_ps( _mm_mul_ps( r02_even, r13_odd ), _mm_mul_ps( r02_odd, r13_even ) );
    __m128 det_a   = _mm_shuffle_ps( det_sub, det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m128 det_b   = _mm_shuffle_ps( det_sub, det_sub, 0x55 ); // [ |B| |B| |B| |B| ]
    __m128 det_c   = _mm_shuffle_ps( det_sub, det_sub, 0xAA ); // [ |C| |C| |C| |C| ]
    __m128 det_d   = _mm_shuffle_ps( det_sub, det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = detail::mat2_adj_mul( D, C );
    __m128 a_b = detail::mat2_adj_mul( A, B );
    __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m128 x3x2z3z2 = _mm_shuffle_ps( x, z, _MM_SHUFFLE( 2, 3, 2, 3 ) ); // [ x3 x2 z3 z2 ]
    __m128 signs    = _mm_setr_ps( 1.f, -1.f, 1.f, -1.f );               // [ 1 -1 1 -1 ]
    __m128 t        = _mm_mul_ps( r0, _mm_mul_ps( x3x2z3z2, signs ) );   // [ t0 t1 t2 t3 ]
    __m128 t_pairs  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ t1 t0 t3 t2 ]
    t               = _mm_add_ps( t, t_pairs );                          // [ t01 t01 t23 t23 ]
    __m128 t_halves = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ t23 t23 t01 t01 ]
    __m128 det_m    = _mm_add_ps( t, t_halves );                         // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m128 adj_signs = _mm_setr_ps( 1.f, -1.f, -1.f, 1.f ); // [ 1 -1 -1 1 ]
    __m128 rdet      = _mm_div_ps( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                = _mm_mul_ps( x, rdet );
    y                = _mm_mul_ps( y, rdet );
    z                = _mm_mul_ps( z, rdet );
    w                = _mm_mul_ps( w, rdet );
    // clang-format off
    return detail::m4_result( detail::m4_from_rows(
      _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ), // [ x3 x1 y3 y1 ]
      _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ), // [ x2 x0 y2 y0 ]
      _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ), // [ z3 z1 w3 w1 ]
      _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    return detail::m4_result( detail::m4_mul( detail::m4_load( a ), detail::m4_load( b ) ) );
  }

} // namespace styx
