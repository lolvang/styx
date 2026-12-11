// Candidate AVX, FMA and AVX-512 versions of float operations whose library code is the sse code
// copied into src/vecmath/avx/ (vec3f, quatf, mat3f). Each must give the library's bits: the same
// products and sums, fused the same way, only the registers or the instructions differ. See
// README.md.
#pragma once

#include "../../src/styx.h"

#if !defined( VECMATH_HAS_AVX )
#error "avx_float needs level avx or higher"
#endif

namespace cand {
  using namespace styx;

  // --- mat3f helpers --------------------------------------------------------------------------
  //
  // A mat3f is three 16-byte rows, 16-byte aligned. The candidates hold rows 0 and 1 in one ymm
  // [ r0 | r1 ] and row 2 in an xmm. A 32-byte access of rows 0-1 crosses a cache line when the
  // matrix starts 48 bytes into one (one matrix in four in an array).

  // [ r0 | r1 ] with one 32-byte load: stalls when the rows were just written by 16-byte stores.
  inline __m256 rows01_load( const mat3f &m ) { return _mm256_loadu_ps( m._r[0].a ); }

  // [ r0 | r1 ] from two 16-byte loads and an insert: no store-forwarding risk, one more shuffle.
  inline __m256 rows01_insert( const mat3f &m ) {
    return _mm256_insertf128_ps( _mm256_castps128_ps256( m._r[0].s ), m._r[1].s, 1 );
  }

  inline void rows01_store( mat3f &m, const __m256 &r ) { _mm256_storeu_ps( m._r[0].a, r ); }

  inline __m256 mask_xyz_ps8() {
    return _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0 ) );
  }

  // --- mat3f a + b: rows 0-1 in one ymm ---------------------------------------------------------

  inline mat3f add_ymm( const mat3f &a, const mat3f &b ) {
    mat3f r;
    rows01_store( r, _mm256_add_ps( rows01_load( a ), rows01_load( b ) ) );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    return r;
  }

  // --- mat3f a * b: rows 0 and 1 of the product in one ymm --------------------------------------
  //
  // As avx::mat3f_row on both rows at once: x0 b[0] + x1 b[1] + x2 b[2] (with FMA
  // fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )), the elements of each row broadcast inside its
  // half, the rows of b broadcast to both halves from memory.
  inline __m256 rows01_times( const __m256 &x, const mat3f &b ) {
    __m256 x0 = _mm256_permute_ps( x, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    __m256 x1 = _mm256_permute_ps( x, _MM_SHUFFLE( 1, 1, 1, 1 ) );
    __m256 x2 = _mm256_permute_ps( x, _MM_SHUFFLE( 2, 2, 2, 2 ) );
    __m256 b0 = _mm256_broadcast_ps( &b._r[0].s );
    __m256 b1 = _mm256_broadcast_ps( &b._r[1].s );
    __m256 b2 = _mm256_broadcast_ps( &b._r[2].s );
#if defined( VECMATH_HAS_FMA )
    __m256 sum = _mm256_fmadd_ps( x0, b0, _mm256_mul_ps( x1, b1 ) );
    sum        = _mm256_fmadd_ps( x2, b2, sum );
#else
    __m256 sum = _mm256_mul_ps( x0, b0 );
    sum        = _mm256_add_ps( sum, _mm256_mul_ps( x1, b1 ) );
    sum        = _mm256_add_ps( sum, _mm256_mul_ps( x2, b2 ) );
#endif
    return _mm256_and_ps( sum, mask_xyz_ps8() );
  }

  inline mat3f mul_ymm_load( const mat3f &a, const mat3f &b ) {
    mat3f  r;
    __m256 r01 = rows01_times( rows01_load( a ), b );
    __m128 r2  = avx::mat3f_row( a._r[2].s, b );
    rows01_store( r, r01 );
    r._r[2].s = r2;
    return r;
  }

  inline mat3f mul_ymm_insert( const mat3f &a, const mat3f &b ) {
    mat3f  r;
    __m256 r01 = rows01_times( rows01_insert( a ), b );
    __m128 r2  = avx::mat3f_row( a._r[2].s, b );
    rows01_store( r, r01 );
    r._r[2].s = r2;
    return r;
  }

  // --- mat3f inverse ----------------------------------------------------------------------------
  //
  // The library's formula (src/vecmath/avx/mat3f_avx.inl): d_i = rot2( x ) y - x rot2( y ) for
  // ( x, y ) = ( r1, r2 ), ( r2, r0 ), ( r0, r1 ), c_i = rot2( d_i ), det = ( c0 r0 + c1 r1 ) +
  // c2 r2 in lane 0, then the transpose of c0..c2 divided by [ det det det 1 ].

  // The transposed rows divided in one ymm and one xmm (2 divisions instead of 3).
  inline mat3f inverse_div2( const mat3f &m ) {
    __m128 r0      = m._r[0].s;
    __m128 r1      = m._r[1].s;
    __m128 r2      = m._r[2].s;
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#if defined( VECMATH_HAS_FMA )
    __m128 d0 = _mm_fmsub_ps( r1_rot2, r2, _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_fmsub_ps( r2_rot2, r0, _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_fmsub_ps( r0_rot2, r1, _mm_mul_ps( r0, r1_rot2 ) );
#else
    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
#endif
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#if defined( VECMATH_HAS_FMA )
    __m128 q01 = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
#else
    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
#endif
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );
    __m128 c2l  = _mm_unpacklo_ps( c2, zero );
    __m128 c2h  = _mm_unpackhi_ps( c2, zero );
    __m128 a0   = _mm_movelh_ps( c01l, c2l );
    __m128 a1   = _mm_movehl_ps( c2l, c01l );
    __m128 a2   = _mm_movelh_ps( c01h, c2h );
    __m256 a01  = _mm256_insertf128_ps( _mm256_castps128_ps256( a0 ), a1, 1 );
    __m256 det2 = _mm256_insertf128_ps( _mm256_castps128_ps256( det ), det, 1 );
    mat3f  r;
    rows01_store( r, _mm256_div_ps( a01, det2 ) );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }

  // As inverse_div2, and the first two crosses in one ymm: [ d0 | d1 ] from [ r1 | r2 ] and
  // [ r2 | r0 ].
  inline mat3f inverse_pair( const mat3f &m ) {
    __m128 r0  = m._r[0].s;
    __m128 r1  = m._r[1].s;
    __m128 r2  = m._r[2].s;
    __m256 x   = _mm256_insertf128_ps( _mm256_castps128_ps256( r1 ), r2, 1 ); // [ r1 | r2 ]
    __m256 y   = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r0, 1 ); // [ r2 | r0 ]
    __m256 xr  = _mm256_permute_ps( x, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m256 yr  = _mm256_permute_ps( y, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r0r = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 r1r = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#if defined( VECMATH_HAS_FMA )
    __m256 d01 = _mm256_fmsub_ps( xr, y, _mm256_mul_ps( x, yr ) );
    __m128 d2  = _mm_fmsub_ps( r0r, r1, _mm_mul_ps( r0, r1r ) );
#else
    __m256 d01 = _mm256_sub_ps( _mm256_mul_ps( xr, y ), _mm256_mul_ps( x, yr ) );
    __m128 d2  = _mm_sub_ps( _mm_mul_ps( r0r, r1 ), _mm_mul_ps( r0, r1r ) );
#endif
    __m256 c01 = _mm256_permute_ps( d01, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m128 c0  = _mm256_castps256_ps128( c01 );
    __m128 c1  = _mm256_extractf128_ps( c01, 1 );
    __m128 c2  = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#if defined( VECMATH_HAS_FMA )
    __m128 q01 = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
#else
    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
#endif
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) );
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );
    __m128 c2l  = _mm_unpacklo_ps( c2, zero );
    __m128 c2h  = _mm_unpackhi_ps( c2, zero );
    __m128 a0   = _mm_movelh_ps( c01l, c2l );
    __m128 a1   = _mm_movehl_ps( c2l, c01l );
    __m128 a2   = _mm_movelh_ps( c01h, c2h );
    __m256 a01  = _mm256_insertf128_ps( _mm256_castps128_ps256( a0 ), a1, 1 );
    __m256 det2 = _mm256_insertf128_ps( _mm256_castps128_ps256( det ), det, 1 );
    mat3f  r;
    rows01_store( r, _mm256_div_ps( a01, det2 ) );
    r._r[2].s = _mm_div_ps( a2, det );
    return r;
  }

#if defined( VECMATH_HAS_AVX512 )
  // As the library, with all three rows divided in one zmm [ a0 | a1 | a2 | . ] (the fourth
  // block divides 1 by 1), stored as 32 + 16 bytes.
  inline mat3f inverse_zmm( const mat3f &m ) {
    __m128 r0      = m._r[0].s;
    __m128 r1      = m._r[1].s;
    __m128 r2      = m._r[2].s;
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
    __m512 a    = _mm512_castps128_ps512( a0 );
    a           = _mm512_insertf32x4( a, a1, 1 );
    a           = _mm512_insertf32x4( a, a2, 2 );
    __m512 d    = _mm512_broadcast_f32x4( det ); // [ det | det | det | det ], w = 1
    __m512 q4   = _mm512_div_ps( a, d );
    mat3f  r;
    rows01_store( r, _mm512_castps512_ps256( q4 ) );
    r._r[2].s = _mm512_extractf32x4_ps( q4, 2 );
    return r;
  }
#endif

  // --- quatf a * b in two ymm -------------------------------------------------------------------
  //
  // The library's sum ( ro + io ) + ( jo + ko ) (avx/helpers/quatf_avx_helpers.inl), with two
  // of the four products in each ymm, b broadcast to both halves and permuted per half with
  // _mm256_permutevar_ps, then the halves added.
  //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
  // The signs go on the permuted b (-x * y is -( x * y ) exactly).
  inline __m128 quat_mul_ymm( const quatf &a, const quatf &b ) {
    __m256 av = _mm256_broadcast_ps( &a.s ); // [ a | a ]
    __m256 bv = _mm256_broadcast_ps( &b.s ); // [ b | b ], b = [ bi bj bk br ]
#if defined( VECMATH_HAS_FMA )
    // [ io | -ko in odd lanes ] = [ ai | ak ] [ b_i | sk' b_k ], then
    // fmsubadd( [ ar | aj ], [ b | sj b_j ], .. ) = [ ro + io (- in lanes 1, 3) | jo + ko ].
    // ko's odd lanes are negated before the fmsubadd subtracts them (exact).
    const __m256 s1 = _mm256_setr_ps( 0.f, 0.f, 0.f, 0.f, -0.f, -0.f, 0.f, 0.f ); // sk ^ odd
    const __m256 s2 = _mm256_setr_ps( 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, -0.f, -0.f ); // sj
    __m256       f1 = _mm256_permutevar_ps( av, _mm256_setr_epi32( 0, 0, 0, 0, 2, 2, 2, 2 ) );
    __m256       f2 = _mm256_permutevar_ps( av, _mm256_setr_epi32( 3, 3, 3, 3, 1, 1, 1, 1 ) );
    __m256       b1 = _mm256_permutevar_ps( bv, _mm256_setr_epi32( 3, 2, 1, 0, 1, 0, 3, 2 ) );
    __m256       b2 = _mm256_permutevar_ps( bv, _mm256_setr_epi32( 0, 1, 2, 3, 2, 3, 0, 1 ) );
    __m256       p  = _mm256_mul_ps( f1, _mm256_xor_ps( b1, s1 ) );
    __m256       s  = _mm256_fmsubadd_ps( f2, _mm256_xor_ps( b2, s2 ), p );
#else
    // [ io | jo ] and [ ro | ko ], each with its signs, added: [ ro + io | ko + jo ].
    const __m256 s1 = _mm256_setr_ps( 0.f, -0.f, 0.f, -0.f, 0.f, 0.f, -0.f, -0.f ); // si | sj
    const __m256 s2 = _mm256_setr_ps( 0.f, 0.f, 0.f, 0.f, -0.f, 0.f, 0.f, -0.f );   // 0 | sk
    __m256       f1 = _mm256_permutevar_ps( av, _mm256_setr_epi32( 0, 0, 0, 0, 1, 1, 1, 1 ) );
    __m256       f2 = _mm256_permutevar_ps( av, _mm256_setr_epi32( 3, 3, 3, 3, 2, 2, 2, 2 ) );
    __m256       b1 = _mm256_permutevar_ps( bv, _mm256_setr_epi32( 3, 2, 1, 0, 2, 3, 0, 1 ) );
    __m256       b2 = _mm256_permutevar_ps( bv, _mm256_setr_epi32( 0, 1, 2, 3, 1, 0, 3, 2 ) );
    __m256       p1 = _mm256_mul_ps( f1, _mm256_xor_ps( b1, s1 ) );
    __m256       p2 = _mm256_mul_ps( f2, _mm256_xor_ps( b2, s2 ) );
    __m256       s  = _mm256_add_ps( p2, p1 );
#endif
    return _mm_add_ps( _mm256_castps256_ps128( s ), _mm256_extractf128_ps( s, 1 ) );
  }

  inline quatf quat_mul_ymm_q( const quatf &a, const quatf &b ) {
    return quatf( quat_mul_ymm( a, b ) );
  }

  // The library's quatf_mul with the a elements broadcast from memory (_mm_broadcast_ss, a load
  // with no shuffle) instead of _mm_set_ps1.
  inline quatf quat_mul_bcast( const quatf &a, const quatf &b ) {
    const __m128 sign_j = _mm_setr_ps( 0.f, 0.f, -0.f, -0.f );
    const __m128 sign_k = _mm_setr_ps( -0.f, 0.f, 0.f, -0.f );
#if defined( VECMATH_HAS_FMA )
    __m128 b_i = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    __m128 b_j = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m128 b_k = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 io  = _mm_mul_ps( _mm_broadcast_ss( &a.i ), b_i );
    __m128 ko  = _mm_mul_ps( _mm_xor_ps( _mm_broadcast_ss( &a.k ), sign_k ), b_k );
    __m128 s0  = _mm_fmsubadd_ps( _mm_broadcast_ss( &a.r ), b.s, io );
    __m128 s1  = _mm_fmadd_ps( _mm_xor_ps( _mm_broadcast_ss( &a.j ), sign_j ), b_j, ko );
    return quatf( _mm_add_ps( s0, s1 ) );
#else
    const __m128 sign_i = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    __m128       io     = _mm_mul_ps( _mm_broadcast_ss( &a.i ), b.s );
    __m128       jo     = _mm_mul_ps( _mm_broadcast_ss( &a.j ), b.s );
    __m128       ko     = _mm_mul_ps( _mm_broadcast_ss( &a.k ), b.s );
    __m128       ro     = _mm_mul_ps( _mm_broadcast_ss( &a.r ), b.s );
    io                  = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    jo                  = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    ko                  = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    io                  = _mm_xor_ps( io, sign_i );
    jo                  = _mm_xor_ps( jo, sign_j );
    ko                  = _mm_xor_ps( ko, sign_k );
    return quatf( _mm_add_ps( _mm_add_ps( ro, io ), _mm_add_ps( jo, ko ) ) );
#endif
  }

  // --- AVX-512 masks on vec3f -------------------------------------------------------------------
#if defined( VECMATH_HAS_AVX512 )
  // v * s with w cleared by the write mask instead of an and.
  inline vec3f scale_mask( const vec3f &v, fp32 s ) {
    vec3f r;
    r.s = _mm_maskz_mul_ps( 0x7, v.s, _mm_set1_ps( s ) );
    return r;
  }

  // sgn as one ternary-logic op: ( a & signs ) | ones, imm 0xEA = ( A & B ) | C.
  inline vec3f sgn_ternary( const vec3f &a ) {
    __m128i r = _mm_ternarylogic_epi32(
      _mm_castps_si128( a.s ), _mm_castps_si128( helpers::signs_xyz_ps() ),
      _mm_castps_si128( helpers::ones_xyz_ps() ), 0xEA
    );
    vec3f v;
    v.s = _mm_castsi128_ps( r );
    return v;
  }

  // v * s, then w cleared by a zero-masked move: the form one generic helper would give.
  inline vec3f scale_keep( const vec3f &v, fp32 s ) {
    vec3f r;
    r.s = _mm_maskz_mov_ps( 0x7, _mm_mul_ps( v.s, _mm_set1_ps( s ) ) );
    return r;
  }
#endif

  // The library's vec3f v *= s as a function (mul, and with the xyz mask).
  inline vec3f scale_lib( const vec3f &v, fp32 s ) {
    vec3f r = v;
    r *= s;
    return r;
  }

} // namespace cand
