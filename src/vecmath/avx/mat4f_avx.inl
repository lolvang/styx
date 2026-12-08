#pragma once

// mat4f from the avx level up. AVX is the baseline here; AVX2 (with FMA) and AVX-512 change only
// the helpers in avx/helpers/mat4f_avx_helpers.inl, never the operations.
//
// Every operation writes a matrix whole, in the widest registers the level has: two ymm (two rows
// each) below v4, one zmm at v4, and reads it the same way. A load takes its data straight from a
// pending store only when one store wrote all of it: a 64-byte load of a matrix just written by
// four 16-byte stores waits about 6 ns until the stores reach the cache (explorations/mat4f_avx).
// determinant, which works on rows, reads them with four 16-byte loads instead: each lies inside
// the whole-matrix store, which never crosses a cache line (mat4f is 64-byte aligned), so it
// doesn't wait, and taking rows out of a zmm costs more (v4: determinant 1.5 -> 1.2 ns). inverse
// does the same below v4; at v4 it works on all four 2x2 blocks in one zmm and reads M whole
// (explorations/mat4_inverse_zmm).

#include "helpers/mat4f_avx_helpers.inl"

namespace styx {

  inline mat4f::mat4f( fp32 s ) { avx::m4_store( *this, avx::m4_set1( s ) ); }

  // clang-format off
  inline mat4f::mat4f(
    fp32 m00, fp32 m01, fp32 m02, fp32 m03,
    fp32 m10, fp32 m11, fp32 m12, fp32 m13,
    fp32 m20, fp32 m21, fp32 m22, fp32 m23,
    fp32 m30, fp32 m31, fp32 m32, fp32 m33
  ) {
    avx::m4_store( *this, avx::m4_from_rows(
      _mm_setr_ps( m00, m01, m02, m03 ),
      _mm_setr_ps( m10, m11, m12, m13 ),
      _mm_setr_ps( m20, m21, m22, m23 ),
      _mm_setr_ps( m30, m31, m32, m33 )
    ) );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0.s, r1.s, r2.s, r3.s ) );
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    avx::m4_store( *this, avx::m4_from_rows( r0, r1, r2, r3 ) );
  }

  // Each row rounded from double, as ( fp32 ) does.
  inline mat4f::mat4f(
    const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
  ) {
    // clang-format off
    avx::m4_store( *this, avx::m4_from_rows(
      _mm256_cvtpd_ps( r0.s ),
      _mm256_cvtpd_ps( r1.s ),
      _mm256_cvtpd_ps( r2.s ),
      _mm256_cvtpd_ps( r3.s )
    ) );
    // clang-format on
  }

  // Copies are written as every other mat4f: the implicit copy constructor copies row by row
  // (MSVC: 32-byte moves even at v4), and the next whole-matrix load waits on the pieces.
  inline mat4f::mat4f( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    avx::m4_store( *this, avx::m4_load( o ) );
  }

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    VECMATH_CHECK_ALIGN( mat4f );
    avx::m4_store( *this, avx::m4_load( o ) );
    return *this;
  }

  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    avx::m4_store( *this, avx::m4_add( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    avx::m4_store( *this, avx::m4_sub( avx::m4_load( *this ), avx::m4_load( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4f &mat4f::operator*=( fp32 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( o ) ) );
    return *this;
  }

  inline mat4f &mat4f::operator/=( fp32 o ) {
    avx::m4_store( *this, avx::m4_mul( avx::m4_load( *this ), avx::m4_set1( 1 / o ) ) );
    return *this;
  }

  inline vec4f mat4f::operator()( uint32 n ) const { return *( (const vec4f *)&_r[n] ); }

  inline void mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm_setr_ps( 1, 0, 0, 0 ),
      _mm_setr_ps( 0, 1, 0, 0 ),
      _mm_setr_ps( 0, 0, 1, 0 ),
      _mm_setr_ps( 0, 0, 0, 1 )
    ) );
    // clang-format on
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return avx::m4_all_equal( avx::m4_load( a ), avx::m4_load( b ) );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return avx::m4_any_not_equal( avx::m4_load( a ), avx::m4_load( b ) );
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
    return avx::m4_result( avx::m4_neg( avx::m4_load( m ) ) );
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_add( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_sub( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3], for
  // all rows at once: each element of a broadcast within its row, times the matching row of b in
  // every row. Summed as ( ( a0 b0 + a1 b1 ) + a2 b2 ) + a3 b3 below AVX2; from AVX2 fused as
  // fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 b1 ) ) ), as the scalar version with FMA
  // (explorations/mat4f_avx).
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    avx::mat4f_regs ra  = avx::m4_load( a );
    avx::mat4f_regs rb  = avx::m4_load( b );
    avx::mat4f_regs a1  = avx::m4_splat<1>( ra );          // ai1 in row i
    avx::mat4f_regs b1  = avx::m4_row_everywhere<1>( rb ); // b[1] in every row
    avx::mat4f_regs sum = avx::m4_mul( a1, b1 );           // ai1 * b[1]
    // clang-format off
    sum = avx::m4_mul_add( avx::m4_splat<0>( ra ), avx::m4_row_everywhere<0>( rb ), sum );
    sum = avx::m4_mul_add( avx::m4_splat<2>( ra ), avx::m4_row_everywhere<2>( rb ), sum );
    sum = avx::m4_mul_add( avx::m4_splat<3>( ra ), avx::m4_row_everywhere<3>( rb ), sum );
    // clang-format on
    return avx::m4_result( sum );
  }

#if defined( VECMATH_HAS_FMA )
  // v * m = fma( v3, m[3], fma( v2, m[2], fma( v0, m[0], v1 m[1] ) ) ) as in the scalar version:
  // each element of v broadcast and multiply-added with a whole row of m. clang turns the shuffles
  // into broadcasts from memory, 8 loads with the rows: slower than without FMA when m comes from
  // memory each call (0.54 -> 0.73 ns at v3); MSVC keeps them (0.53 -> 0.46 ns, broadcasts from
  // memory 0.73).
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    __m128 x   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_fmadd_ps( x, m._r[0].s, _mm_mul_ps( y, m._r[1].s ) );
    sum        = _mm_fmadd_ps( z, m._r[2].s, sum );
    sum        = _mm_fmadd_ps( w, m._r[3].s, sum );
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is fma( mi3, v3, fma( mi2, v2, fma( mi0, v0, mi1 v1 ) ) ) as in the scalar
  // version: an FMA needs its factors in the transposed layout, so m is transposed (instead of the
  // products, as without FMA) and its columns are multiply-added with the elements of v broadcast
  // from memory.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    avx::mat4f_regs mm = avx::m4_load( m );
#if defined( VECMATH_HAS_AVX512 )
    avx::mat4f_regs t  = avx::m4_transpose( mm ); // column k in row k
    __m128          c0 = avx::m4_row<0>( t );     // [ m00 m10 m20 m30 ]
    __m128          c1 = avx::m4_row<1>( t );     // [ m01 m11 m21 m31 ]
    __m128          c2 = avx::m4_row<2>( t );     // [ m02 m12 m22 m32 ]
    __m128          c3 = avx::m4_row<3>( t );     // [ m03 m13 m23 m33 ]
#else
    // Lanes below: m is [ m0 | m1 ], [ m2 | m3 ], mi = [ mi0 mi1 mi2 mi3 ].
    __m256 t0 = _mm256_unpacklo_ps( mm.lo, mm.hi ); // m00 m20 m01 m21 | m10 m30 m11 m31
    __m256 t1 = _mm256_unpackhi_ps( mm.lo, mm.hi ); // m02 m22 m03 m23 | m12 m32 m13 m33
    __m128 u0 = _mm256_castps256_ps128( t0 );       // m00 m20 m01 m21
    __m128 u1 = _mm256_extractf128_ps( t0, 1 );     // m10 m30 m11 m31
    __m128 w0 = _mm256_castps256_ps128( t1 );       // m02 m22 m03 m23
    __m128 w1 = _mm256_extractf128_ps( t1, 1 );     // m12 m32 m13 m33
    __m128 c0 = _mm_unpacklo_ps( u0, u1 );          // m00 m10 m20 m30
    __m128 c1 = _mm_unpackhi_ps( u0, u1 );          // m01 m11 m21 m31
    __m128 c2 = _mm_unpacklo_ps( w0, w1 );          // m02 m12 m22 m32
    __m128 c3 = _mm_unpackhi_ps( w0, w1 );          // m03 m13 m23 m33
#endif
    __m128 x   = _mm_broadcast_ss( &v.a[0] ); // [ v0 v0 v0 v0 ]
    __m128 y   = _mm_broadcast_ss( &v.a[1] ); // [ v1 v1 v1 v1 ]
    __m128 z   = _mm_broadcast_ss( &v.a[2] ); // [ v2 v2 v2 v2 ]
    __m128 w   = _mm_broadcast_ss( &v.a[3] ); // [ v3 v3 v3 v3 ]
    __m128 sum = _mm_mul_ps( c1, y );
    sum        = _mm_fmadd_ps( c0, x, sum );
    sum        = _mm_fmadd_ps( c2, z, sum );
    sum        = _mm_fmadd_ps( c3, w, sum );
    vec4f r;
    r.s = sum;
    return r;
  }
#else
  // v * m = v.x * m[0] + v.y * m[1] + v.z * m[2] + v.w * m[3]: row k of m times v.k, all rows in
  // one product, then the rows added in the same order as the scalar version.
  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    avx::mat4f_regs p   = avx::m4_mul( avx::m4_load( m ), avx::m4_vec_spread( v.s ) );
    __m128          sum = _mm_add_ps( avx::m4_row<0>( p ), avx::m4_row<1>( p ) );
    sum                 = _mm_add_ps( sum, avx::m4_row<2>( p ) );
    sum                 = _mm_add_ps( sum, avx::m4_row<3>( p ) );
    vec4f r;
    r.s = sum;
    return r;
  }

  // Element i of m * v is dot( m[i], v ): every row times v in one product, then each row's sum,
  // ( ( pix + piy ) + piz ) + piw as in the scalar version.
  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    avx::mat4f_regs p = avx::m4_mul( avx::m4_load( m ), avx::m4_vec_everywhere( v.s ) );
    vec4f           r;
    r.s = avx::m4_row_sums( p );
    return r;
  }
#endif

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( v ) ) );
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    return avx::m4_result( avx::m4_mul( avx::m4_set1( v ), avx::m4_load( m ) ) );
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( m ), avx::m4_set1( 1 / s ) ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    return avx::m4_result( avx::m4_transpose( avx::m4_load( m ) ) );
  }

  // Laplace expansion along rows 0 and 1: with aij = the 2x2 minor of rows 0, 1 in columns i, j
  // and bij the same for rows 2, 3,
  //   |M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01.
  // The six minors of each row pair take two shuffled products, no horizontal sums until the end.
  // With FMA every minor and product pair fuses as in the scalar version. Accuracy measured
  // against the scalar version: explorations/mat4_determinant; plain against fused:
  // explorations/fma.
  // Lanes below: M's elements are mRC (row R, column C).
  inline fp32 determinant( const mat4f &M ) {
    __m128 r0 = _mm_loadu_ps( M._r[0].a ); // [ m00 m01 m02 m03 ]
    __m128 r1 = _mm_loadu_ps( M._r[1].a ); // [ m10 m11 m12 m13 ]
    __m128 r2 = _mm_loadu_ps( M._r[2].a ); // [ m20 m21 m22 m23 ]
    __m128 r3 = _mm_loadu_ps( M._r[3].a ); // [ m30 m31 m32 m33 ]

    // Minors of neighbouring columns: aij = m0i m1j - m0j m1i, bij = m2i m3j - m2j m3i, so
    // a = [ a01 a12 a23 a30 ] and b = [ b01 b12 b23 b30 ]
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m01 m02 m03 m00 ]
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m11 m12 m13 m10 ]
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m21 m22 m23 m20 ]
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) ); // [ m31 m32 m33 m30 ]
    __m128 a      = helpers::mul_sub_ps( r0, r1_rot, _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = helpers::mul_sub_ps( r2, r3_rot, _mm_mul_ps( r2_rot, r3 ) );

    // Minors of columns 0, 2 and 1, 3 of both row pairs at once: c = [ a02 a13 b02 b13 ]
    __m128 r02_lo = _mm_movelh_ps( r0, r2 ); // [ m00 m01 m20 m21 ]
    __m128 r02_hi = _mm_movehl_ps( r2, r0 ); // [ m02 m03 m22 m23 ]
    __m128 r13_lo = _mm_movelh_ps( r1, r3 ); // [ m10 m11 m30 m31 ]
    __m128 r13_hi = _mm_movehl_ps( r3, r1 ); // [ m12 m13 m32 m33 ]
    __m128 c      = helpers::mul_sub_ps( r02_lo, r13_hi, _mm_mul_ps( r02_hi, r13_lo ) );

    // The six products; a30 = -a03 and b30 = -b03
    __m128 signs = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b23 b30 b01 b12 ]
    __m128 b_neg = _mm_xor_ps( b_rot, signs );                        // [ b23 b03 b01 -b12 ]
    __m128 c_rev = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ b13 b02 a13 a02 ]
    __m128 cc    = _mm_mul_ps( c, c_rev ); // [ a02b13 a13b02 b02a13 b13a02 ]
#if defined( VECMATH_HAS_FMA )
    // |M| = fma( a23, b01, s0 ) + fma( a03, b12, s1 ), s0 = fmsub( a01, b23, a02 b13 ) and s1 the
    // same: lanes 2 and 3 of a and b_neg are multiply-added into lanes 0 and 1.
    __m128 s     = _mm_fmsub_ps( a, b_neg, cc );                      // [ s0 s1 .. .. ]
    __m128 a_hi  = _mm_movehl_ps( a, a );                             // [ a23 a30 .. .. ]
    __m128 b_hi  = _mm_movehl_ps( b_neg, b_neg );                     // [ b01 -b12 .. .. ]
    __m128 t     = _mm_fmadd_ps( a_hi, b_hi, s );                     // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
#else
    __m128 p    = _mm_mul_ps( a, b_neg ); // [ a01b23 a12b03 a23b01 a03b12 ]
    __m128 low2 = helpers::mask_xy_ps();
    __m128 q    = _mm_and_ps( cc, low2 ); // [ a02b13 a13b02 0 0 ]

    // |M| = the sum of p - q
    __m128 s     = _mm_sub_ps( p, q );                                // [ s0 s1 s2 s3 ]
    __m128 s_hi  = _mm_movehl_ps( s, s );                             // [ s2 s3 s2 s3 ]
    __m128 t     = _mm_add_ps( s, s_hi );                             // [ s02 s13 .. .. ]
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ s13 s13 s13 s13 ]
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );                   // s02 + s13
#endif
  }

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse. With FMA every a b - c d, a b + c d and block
  // element fuses as in the scalar version. |M| is formed where x and z already hold x2 x3 and
  // z2 z3, and the rows before 1 / |M| is ready, which keeps shuffles off the critical path
  // (explorations/mat4_inverse_path).
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
#if defined( VECMATH_HAS_AVX512 )
  // At v4 all four blocks sit in one zmm, one per 128-bit lane, so each step below works on four
  // blocks at once: 1.6-1.7x the throughput of the version after #else with the same bits
  // (explorations/mat4_inverse_zmm). It reads M whole, as the other operations do at v4. The
  // lane-crossing permutes (about 3 cycles) are kept off the critical path where they can be: the
  // shuffled inputs of D#C and A#B come from m, |M| takes x2 x3 and z2 z3 in the lanes they are
  // in, and the rows are formed while 1 / |M| is computed (explorations/mat4_inverse_path).
  inline mat4f inverse( const mat4f &M ) {
    __m512 m = avx::m4_load( M ).z; // [ r0 | r1 | r2 | r3 ]

    // The blocks in the orders the steps below need, each from m in one permute. In m, A is
    // elements 0 1 4 5, B 2 3 6 7, C 8 9 12 13 and D 10 11 14 15.
    // clang-format off
    __m512 abcd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  2, 3, 6, 7,  8, 9, 12, 13,  10, 11, 14, 15 ), m );
    __m512 cbcb = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 8, 9, 12, 13,  2, 3, 6, 7,  8, 9, 12, 13,  2, 3, 6, 7 ), m );
    __m512 bdac = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 2, 3, 6, 7,  10, 11, 14, 15,  0, 1, 4, 5,  8, 9, 12, 13 ), m );
    __m512 acbd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  8, 9, 12, 13,  2, 3, 6, 7,  10, 11, 14, 15 ), m );
    // [ D | A | D | A ] shuffled by 3 3 0 0 and 1 1 2 2, and cbcb by 2 3 0 1, for D#C and A#B
    __m512 a3300 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 15, 15, 10, 10,  5, 5, 0, 0,  15, 15, 10, 10,  5, 5, 0, 0 ), m );
    __m512 a1122 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 11, 11, 14, 14,  1, 1, 4, 4,  11, 11, 14, 14,  1, 1, 4, 4 ), m );
    __m512 b2301 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 12, 13, 8, 9,  6, 7, 2, 3,  12, 13, 8, 9,  6, 7, 2, 3 ), m );
    // clang-format on

    // The blocks' determinants x0 x3 - x1 x2: [ |A| x4 | |B| x4 | |C| x4 | |D| x4 ]
    __m512 x3210 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ x3 x2 x1 x0 ]
    __m512 x1032 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ x1 x0 x3 x2 ]
    __m512 x2301 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ x2 x3 x0 x1 ]
    __m512 dets  = _mm512_fmsub_ps( abcd, x3210, _mm512_mul_ps( x1032, x2301 ) );
    dets         = _mm512_permute_ps( dets, 0x00 );

    // [ D#C | A#B | D#C | A#B ], adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    __m512 adj = _mm512_fmsub_ps( a3300, cbcb, _mm512_mul_ps( a1122, b2301 ) );

    // The four products [ B(D#C) | D(A#B)# | A(D#C)# | C(A#B) ]. With b = adj's lane,
    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ] and
    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]: they differ only in the
    // first factor's b shuffle and in the sign, and a b - p = a b + ( -p ) to the bit, so the
    // middle lanes take [ b3 b0 b3 b0 ] where the others take [ b0 b3 b0 b3 ], and negate p.
    // clang-format off
    __m512i b_sel  = _mm512_setr_epi32( 0, 3, 0, 3,  3, 0, 3, 0,  3, 0, 3, 0,  0, 3, 0, 3 );
    __m512  neg    = _mm512_setr_ps(
      0.f, 0.f, 0.f, 0.f,  -0.f, -0.f, -0.f, -0.f,  -0.f, -0.f, -0.f, -0.f,  0.f, 0.f, 0.f, 0.f );
    // clang-format on
    __m512 a1032    = _mm512_permute_ps( bdac, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 b2121    = _mm512_permute_ps( adj, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    __m512 b_first  = _mm512_permutevar_ps( adj, b_sel );
    __m512 p        = _mm512_xor_ps( _mm512_mul_ps( a1032, b2121 ), neg );
    __m512 products = _mm512_fmadd_ps( bdac, b_first, p );

    // [ X | Y | Z | W ] = [ |D|A | |B|C | |C|B | |A|D ] - the products
    __m512 det_dbca = _mm512_shuffle_f32x4( dets, dets, _MM_SHUFFLE( 0, 2, 1, 3 ) );
    __m512 xyzw     = _mm512_fmsub_ps( det_dbca, acbd, products );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ),
    // fused as in the version after #else: the halves in lanes 3 and 11, with row 0 shuffled
    // beforehand to [ . . -m01 m00 ] in X's lane and [ . . -m03 m02 ] in Z's
    // clang-format off
    __m512 r0_xz = _mm512_mul_ps(
      _mm512_permutexvar_ps( _mm512_setr_epi32( 0, 0, 1, 0,  0, 0, 0, 0,  0, 0, 3, 2,  0, 0, 0, 0 ), m ),
      _mm512_setr_ps( 1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f,  1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f ) );
    // clang-format on
    __m512 t = _mm512_mul_ps( r0_xz, xyzw ); // lanes 2 and 10: -m01 x2, -m03 z2
    __m512 u = _mm512_fmadd_ps( r0_xz, xyzw, _mm512_permute_ps( t, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m512 det_m = _mm512_add_ps(
      _mm512_permutexvar_ps( _mm512_set1_epi32( 3 ), u ),
      _mm512_permutexvar_ps( _mm512_set1_epi32( 11 ), u )
    ); // |M| everywhere

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 | z3 z1 w3 w1 | z2 z0 w2 w0 ], which swap x0 and x3 and
    // so on, then each element times its adjugate sign / |M| (X's signs are [ 1 -1 -1 1 ])
    // clang-format off
    __m512i rows      = _mm512_setr_epi32( 3, 1, 7, 5,  2, 0, 6, 4,  11, 9, 15, 13,  10, 8, 14, 12 );
    __m512  adj_signs = _mm512_setr_ps(
      1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f,  1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f );
    // clang-format on
    avx::mat4f_regs r;
    r.z = _mm512_mul_ps( _mm512_permutexvar_ps( rows, xyzw ), _mm512_div_ps( adj_signs, det_m ) );
    return avx::m4_result( r );
  }
#else
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = _mm_loadu_ps( M._r[0].a ); // [ m00 m01 m02 m03 ]
    __m128 r1 = _mm_loadu_ps( M._r[1].a ); // [ m10 m11 m12 m13 ]
    __m128 r2 = _mm_loadu_ps( M._r[2].a ); // [ m20 m21 m22 m23 ]
    __m128 r3 = _mm_loadu_ps( M._r[3].a ); // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 );   // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 );   // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 );   // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 );   // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    // [ |A| |B| |C| |D| ]
    __m128 det_sub = helpers::mul_sub_ps( r02_even, r13_odd, _mm_mul_ps( r02_odd, r13_even ) );
    __m128 det_a   = _mm_shuffle_ps( det_sub, det_sub, 0x00 ); // [ |A| |A| |A| |A| ]
    __m128 det_b   = _mm_shuffle_ps( det_sub, det_sub, 0x55 ); // [ |B| |B| |B| |B| ]
    __m128 det_c   = _mm_shuffle_ps( det_sub, det_sub, 0xAA ); // [ |C| |C| |C| |C| ]
    __m128 det_d   = _mm_shuffle_ps( det_sub, det_sub, 0xFF ); // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = helpers::mat2_adj_mul( D, C );
    __m128 a_b = helpers::mat2_adj_mul( A, B );
    __m128 x   = helpers::mul_sub_ps( det_d, A, helpers::mat2_mul( B, d_c ) );
    __m128 y   = helpers::mul_sub_ps( det_b, C, helpers::mat2_mul_adj( D, a_b ) );
    __m128 z   = helpers::mul_sub_ps( det_c, B, helpers::mat2_mul_adj( A, d_c ) );
    __m128 w   = helpers::mul_sub_ps( det_a, D, helpers::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 )
    // (without FMA m00 x3 + -m01 x2 and so on), in lane 3, with row 0 shuffled beforehand to
    // [ . . -m01 m00 ] for x and [ . . -m03 m02 ] for z, then broadcast
    __m128 signs = _mm_setr_ps( 1.f, 1.f, -1.f, 1.f );
    __m128 r0_x  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 1, 0, 0 ) ), signs );
    __m128 r0_z  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 3, 0, 0 ) ), signs );
    __m128 t_x   = _mm_mul_ps( r0_x, x ); // lane 2: -m01 x2
    __m128 t_z   = _mm_mul_ps( r0_z, z ); // lane 2: -m03 z2
    __m128 u_x =
      helpers::mul_add_ps( r0_x, x, _mm_shuffle_ps( t_x, t_x, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 u_z =
      helpers::mul_add_ps( r0_z, z, _mm_shuffle_ps( t_z, t_z, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m128 s     = _mm_add_ps( u_x, u_z );
    __m128 det_m = _mm_shuffle_ps( s, s, 0xFF ); // [ |M| |M| |M| |M| ]

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], which swap x0
    // and x3 and so on, then each element times its adjugate sign / |M|: X's signs are
    // [ 1 -1 -1 1 ], so [ 1 -1 1 -1 ] in rows 0 and 2 and [ -1 1 -1 1 ] in rows 1 and 3
    __m128 rdet_odd = _mm_div_ps( _mm_setr_ps( 1.f, -1.f, 1.f, -1.f ), det_m );
    __m128 rdet_evn = _mm_shuffle_ps( rdet_odd, rdet_odd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    // clang-format off
    return avx::m4_result( avx::m4_from_rows(
      _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ), // [ x3 x1 y3 y1 ]
      _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn ), // [ x2 x0 y2 y0 ]
      _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ), // [ z3 z1 w3 w1 ]
      _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn )  // [ z2 z0 w2 w0 ]
    ) );
    // clang-format on
  }
#endif

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    return avx::m4_result( avx::m4_mul( avx::m4_load( a ), avx::m4_load( b ) ) );
  }

} // namespace styx
