// Wider-register versions of matrix operations that were ruled out before the matrices had their
// present alignment (mat2f 32 bytes, mat2, mat3f and mat3 64 bytes, all from 2026-12-07), or that
// take rows out of a wide register. Each gives the library's bits: the same products and sums in
// the same order, only the registers, loads and stores differ. See README.md.
#pragma once

#include "../../src/styx.h"

#if !defined( VECMATH_HAS_AVX )
#error "wide_aligned needs level avx or higher"
#endif

namespace cand {
  using namespace styx;

  // --- mat4f determinant: rows taken out of the whole-matrix registers -------------------------
  //
  // The library reads the four rows with 16-byte loads. Here the matrix is loaded whole, as every
  // other mat4f operation does (two ymm below v4, one zmm at v4), and the rows are extracted.

  inline fp32 det4f_rows( __m128 r0, __m128 r1, __m128 r2, __m128 r3 ) {
    __m128 r0_rot = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m128 r1_rot = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m128 r2_rot = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m128 r3_rot = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m128 a      = helpers::mul_sub_ps( r0, r1_rot, _mm_mul_ps( r0_rot, r1 ) );
    __m128 b      = helpers::mul_sub_ps( r2, r3_rot, _mm_mul_ps( r2_rot, r3 ) );
    __m128 r02_lo = _mm_movelh_ps( r0, r2 );
    __m128 r02_hi = _mm_movehl_ps( r2, r0 );
    __m128 r13_lo = _mm_movelh_ps( r1, r3 );
    __m128 r13_hi = _mm_movehl_ps( r3, r1 );
    __m128 c      = helpers::mul_sub_ps( r02_lo, r13_hi, _mm_mul_ps( r02_hi, r13_lo ) );
    __m128 signs  = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 b_rot  = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m128 b_neg  = _mm_xor_ps( b_rot, signs );
    __m128 c_rev  = _mm_shuffle_ps( c, c, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    __m128 cc     = _mm_mul_ps( c, c_rev );
#if defined( VECMATH_HAS_FMA )
    __m128 s     = _mm_fmsub_ps( a, b_neg, cc );
    __m128 a_hi  = _mm_movehl_ps( a, a );
    __m128 b_hi  = _mm_movehl_ps( b_neg, b_neg );
    __m128 t     = _mm_fmadd_ps( a_hi, b_hi, s );
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );
#else
    __m128 p     = _mm_mul_ps( a, b_neg );
    __m128 q     = _mm_and_ps( cc, helpers::mask_xy_ps() );
    __m128 s     = _mm_sub_ps( p, q );
    __m128 s_hi  = _mm_movehl_ps( s, s );
    __m128 t     = _mm_add_ps( s, s_hi );
    __m128 t_odd = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    return _mm_cvtss_f32( _mm_add_ss( t, t_odd ) );
#endif
  }

  inline fp32 det4f_extract( const mat4f &m ) {
    avx::mat4f_regs r = avx::m4_load( m );
#if defined( VECMATH_HAS_AVX512 )
    return det4f_rows(
      _mm512_castps512_ps128( r.z ), _mm512_extractf32x4_ps( r.z, 1 ),
      _mm512_extractf32x4_ps( r.z, 2 ), _mm512_extractf32x4_ps( r.z, 3 )
    );
#else
    return det4f_rows(
      _mm256_castps256_ps128( r.lo ), _mm256_extractf128_ps( r.lo, 1 ),
      _mm256_castps256_ps128( r.hi ), _mm256_extractf128_ps( r.hi, 1 )
    );
#endif
  }

  // --- mat3f -----------------------------------------------------------------------------------
  //
  // The library holds rows 0 and 1 in one ymm and row 2 in an xmm. With 64-byte alignment and the
  // padding, at v4 the whole matrix fits one zmm [ r0 | r1 | r2 | pad ] that never crosses a cache
  // line; a zmm load only takes its data from a zmm store, so every writer must store it so (the
  // candidates' negation does).

  inline void neg3f_lib( mat3f &r, const mat3f &m ) { r = -m; }

  // Row 2 of m as the library reads it, and rows 0-2 out of one ymm + xmm or one zmm.
  inline fp32 det3f_rows( __m128 r0, __m128 r1, __m128 r2 ) {
    __m128 ed = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) );
    __m128 ba = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 2, 0, 1 ) );
    __m128 hg = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 2, 0, 1 ) );
    __m128 cc = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 2, 2, 2 ) );
    __m128 ff = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 2, 2, 2, 2 ) );
    __m128 ii = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 2, 2, 2, 2 ) );
    __m128 pa = _mm_mul_ps( r0, ed );
    __m128 pb = _mm_mul_ps( cc, r1 );
    __m128 pc = _mm_mul_ps( ba, ff );
    __m128 qc = _mm_mul_ps( pc, r2 );
#if defined( VECMATH_HAS_FMA )
    __m128 pa1 = _mm_shuffle_ps( pa, pa, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 pb1 = _mm_shuffle_ps( pb, pb, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 pc1 = _mm_shuffle_ps( pc, pc, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 s   = _mm_fmadd_ss( pa, ii, qc );
    s          = _mm_fmadd_ss( pb, hg, s );
    s          = _mm_fnmadd_ss( pb1, r2, s );
    s          = _mm_fnmadd_ss( pa1, ii, s );
    s          = _mm_fnmadd_ss( pc1, hg, s );
#else
    __m128 qa  = _mm_mul_ps( pa, ii );
    __m128 qb  = _mm_mul_ps( pb, hg );
    __m128 qa1 = _mm_shuffle_ps( qa, qa, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 qb1 = _mm_shuffle_ps( qb, qb, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 qc1 = _mm_shuffle_ps( qc, qc, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m128 s   = _mm_add_ss( qa, qc );
    s          = _mm_add_ss( qb, s );
    s          = _mm_sub_ss( s, qb1 );
    s          = _mm_sub_ss( s, qa1 );
    s          = _mm_sub_ss( s, qc1 );
#endif
    return _mm_cvtss_f32( s );
  }

  // Rows 0 and 1 from the 32-byte load the other operations use, row 2 by itself.
  inline fp32 det3f_extract( const mat3f &m ) {
    __m256 r01 = avx::m3f_load01( m );
    return det3f_rows( _mm256_castps256_ps128( r01 ), _mm256_extractf128_ps( r01, 1 ), m._r[2].s );
  }

#if defined( VECMATH_HAS_AVX512 )
  inline __m512 m3f_load( const mat3f &m ) {
    return _mm512_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
  }

  // The candidates store straight into the destination: a mat3f returned by value would be
  // copied by the library's operator=, with 32 + 16-byte stores a zmm load cannot take data from.
  inline void m3f_store( mat3f &r, const __m512 &z ) {
    _mm512_storeu_ps( helpers::assume_aligned<64>( r._r[0].a ), z );
  }

  // Ones in x, y, z of rows 0-2, zero in w and in the padding.
  inline __m512 m3f_mask_zmm() {
    return _mm512_castsi512_ps(
      _mm512_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0, -1, -1, -1, 0, 0, 0, 0, 0 )
    );
  }

  // The candidates' writer for the fresh mode: one zmm store, the padding negated with the rest.
  inline void neg3f_zmm( mat3f &r, const mat3f &m ) {
    __m512 sign = _mm512_castsi512_ps( _mm512_setr_epi32(
      (int)0x80000000, (int)0x80000000, (int)0x80000000, 0, (int)0x80000000, (int)0x80000000,
      (int)0x80000000, 0, (int)0x80000000, (int)0x80000000, (int)0x80000000, 0, 0, 0, 0, 0
    ) );
    m3f_store( r, _mm512_xor_ps( m3f_load( m ), sign ) );
  }

  inline fp32 det3f_extract_zmm( const mat3f &m ) {
    __m512 z = m3f_load( m );
    return det3f_rows(
      _mm512_castps512_ps128( z ), _mm512_extractf32x4_ps( z, 1 ), _mm512_extractf32x4_ps( z, 2 )
    );
  }

  // a + b in one zmm; the padding is a's plus b's.
  inline void add3f_zmm( mat3f &r, const mat3f &a, const mat3f &b ) {
    m3f_store( r, _mm512_add_ps( m3f_load( a ), m3f_load( b ) ) );
  }

  // a * b with all three rows of a in one zmm: x0 b[0] + x1 b[1] + x2 b[2] in each 128-bit block,
  // the rows of b broadcast to the four blocks from memory, as avx::m3f_product01 for two rows.
  inline void mul3f_zmm( mat3f &r, const mat3f &a, const mat3f &b ) {
    __m512 ra  = m3f_load( a );
    __m512 x0  = _mm512_permute_ps( ra, 0x00 );
    __m512 x1  = _mm512_permute_ps( ra, 0x55 );
    __m512 x2  = _mm512_permute_ps( ra, 0xAA );
    __m512 b0  = _mm512_broadcast_f32x4( b._r[0].s );
    __m512 b1  = _mm512_broadcast_f32x4( b._r[1].s );
    __m512 b2  = _mm512_broadcast_f32x4( b._r[2].s );
    __m512 sum = _mm512_fmadd_ps( x0, b0, _mm512_mul_ps( x1, b1 ) );
    sum        = _mm512_fmadd_ps( x2, b2, sum );
    m3f_store( r, _mm512_and_ps( sum, m3f_mask_zmm() ) );
  }

  // The library's inverse with the rows read from one zmm or from 16-byte loads, all three
  // divided in one zmm [ a0 | a1 | a2 | 1 ] / [ det | det | det | 1 ] and stored with one zmm
  // store.
  template <bool FromZmm> inline void inv3f_zmm( mat3f &r, const mat3f &m ) {
    __m128 r0, r1, r2;
    if( FromZmm ) {
      __m512 z = m3f_load( m );
      r0       = _mm512_castps512_ps128( z );
      r1       = _mm512_extractf32x4_ps( z, 1 );
      r2       = _mm512_extractf32x4_ps( z, 2 );
    } else {
      r0 = m._r[0].s;
      r1 = m._r[1].s;
      r2 = m._r[2].s;
    }
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 d0      = _mm_fmsub_ps( r1_rot2, r2, _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1      = _mm_fmsub_ps( r2_rot2, r0, _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2      = _mm_fmsub_ps( r0_rot2, r1, _mm_mul_ps( r0, r1_rot2 ) );
    __m128 c0      = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 c1      = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 c2      = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 q01     = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
    __m128 q       = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );
    __m128 det     = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    det            = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );
    __m128 c2l  = _mm_unpacklo_ps( c2, zero );
    __m128 c2h  = _mm_unpackhi_ps( c2, zero );
    __m128 a0   = _mm_movelh_ps( c01l, c2l );
    __m128 a1   = _mm_movehl_ps( c2l, c01l );
    __m128 a2   = _mm_movelh_ps( c01h, c2h );
    __m128 one  = _mm_set1_ps( 1.f );
    __m512 num  = _mm512_insertf32x8(
      _mm512_castps256_ps512( avx::m3f_from_rows( a0, a1 ) ), avx::m3f_from_rows( a2, one ), 1
    );
    __m512 den = _mm512_insertf32x8(
      _mm512_castps256_ps512( avx::m3f_from_rows( det, det ) ), avx::m3f_from_rows( det, one ), 1
    );
    m3f_store( r, _mm512_div_ps( num, den ) );
  }

  // --- mat2 (double): one zmm instead of two ymm -----------------------------------------------

  inline __m512d m2_load( const mat2 &m ) {
    return _mm512_loadu_pd( helpers::assume_aligned<64>( m._r[0].a ) );
  }

  inline void m2_store( mat2 &r, const __m512d &z ) {
    _mm512_storeu_pd( helpers::assume_aligned<64>( r._r[0].a ), z );
  }

  inline void neg2_lib( mat2 &r, const mat2 &m ) { r = -m; }

  inline void neg2_zmm( mat2 &r, const mat2 &m ) {
    __m512d sign = _mm512_setr_pd( -0.0, -0.0, 0.0, 0.0, -0.0, -0.0, 0.0, 0.0 );
    m2_store( r, _mm512_xor_pd( m2_load( m ), sign ) );
  }

  inline void add2_zmm( mat2 &r, const mat2 &a, const mat2 &b ) {
    m2_store( r, _mm512_add_pd( m2_load( a ), m2_load( b ) ) );
  }

  // --- mat3 (double): zmm + ymm, or two zmm over the padding -----------------------------------

  inline void neg3_lib( mat3 &r, const mat3 &m ) { r = -m; }

  inline void neg3_zy( mat3 &r, const mat3 &m ) {
    __m512d sign = _mm512_setr_pd( -0.0, -0.0, -0.0, 0.0, -0.0, -0.0, -0.0, 0.0 );
    _mm512_storeu_pd(
      helpers::assume_aligned<64>( r._r[0].a ),
      _mm512_xor_pd( _mm512_loadu_pd( helpers::assume_aligned<64>( m._r[0].a ) ), sign )
    );
    r._r[2].s = _mm256_xor_pd( m._r[2].s, avx::signs_xyz_pd() );
  }

  inline void neg3_zz( mat3 &r, const mat3 &m ) {
    __m512d       sign = _mm512_setr_pd( -0.0, -0.0, -0.0, 0.0, -0.0, -0.0, -0.0, 0.0 );
    double       *o    = helpers::assume_aligned<64>( r._r[0].a );
    const double *i    = helpers::assume_aligned<64>( m._r[0].a );
    _mm512_storeu_pd( o, _mm512_xor_pd( _mm512_loadu_pd( i ), sign ) );
    _mm512_storeu_pd( o + 8, _mm512_xor_pd( _mm512_loadu_pd( i + 8 ), sign ) );
  }

  inline void add3_zy( mat3 &r, const mat3 &a, const mat3 &b ) {
    const double *pa = helpers::assume_aligned<64>( a._r[0].a );
    const double *pb = helpers::assume_aligned<64>( b._r[0].a );
    _mm512_storeu_pd(
      helpers::assume_aligned<64>( r._r[0].a ),
      _mm512_add_pd( _mm512_loadu_pd( pa ), _mm512_loadu_pd( pb ) )
    );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
  }

  // The padding is a's plus b's.
  inline void add3_zz( mat3 &r, const mat3 &a, const mat3 &b ) {
    double       *o  = helpers::assume_aligned<64>( r._r[0].a );
    const double *pa = helpers::assume_aligned<64>( a._r[0].a );
    const double *pb = helpers::assume_aligned<64>( b._r[0].a );
    _mm512_storeu_pd( o, _mm512_add_pd( _mm512_loadu_pd( pa ), _mm512_loadu_pd( pb ) ) );
    _mm512_storeu_pd(
      o + 8, _mm512_add_pd( _mm512_loadu_pd( pa + 8 ), _mm512_loadu_pd( pb + 8 ) )
    );
  }

  // --- mat4 (double) determinant: rows out of the two zmm ---------------------------------------

  inline fp64 det4_rows( __m256d r0, __m256d r1, __m256d r2, __m256d r3 ) {
    __m256d r0_rot = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m256d r1_rot = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m256d r2_rot = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m256d r3_rot = _mm256_permute4x64_pd( r3, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    __m256d a      = _mm256_fmsub_pd( r0, r1_rot, _mm256_mul_pd( r0_rot, r1 ) );
    __m256d b      = _mm256_fmsub_pd( r2, r3_rot, _mm256_mul_pd( r2_rot, r3 ) );
    __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 );
    __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 );
    __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 );
    __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 );
    __m256d c      = _mm256_fmsub_pd( r02_lo, r13_hi, _mm256_mul_pd( r02_hi, r13_lo ) );
    __m256d signs  = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d b_rot  = _mm256_permute2f128_pd( b, b, 0x01 );
    __m256d b_neg  = _mm256_xor_pd( b_rot, signs );
    __m256d c_rev  = _mm256_permute4x64_pd( c, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    __m256d cc     = _mm256_mul_pd( c, c_rev );
    __m256d s      = _mm256_fmsub_pd( a, b_neg, cc );
    __m128d a_hi   = _mm256_extractf128_pd( a, 1 );
    __m128d b_hi   = _mm256_extractf128_pd( b_neg, 1 );
    __m128d t      = _mm_fmadd_pd( a_hi, b_hi, _mm256_castpd256_pd128( s ) );
    __m128d t_odd  = _mm_unpackhi_pd( t, t );
    return _mm_cvtsd_f64( _mm_add_sd( t, t_odd ) );
  }

  inline fp64 det4_extract( const mat4 &m ) {
    avx::mat4_regs r = avx::m4_load( m );
    return det4_rows(
      _mm512_castpd512_pd256( r.z0 ), _mm512_extractf64x4_pd( r.z0, 1 ),
      _mm512_castpd512_pd256( r.z1 ), _mm512_extractf64x4_pd( r.z1, 1 )
    );
  }
#endif

} // namespace cand
