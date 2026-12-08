// The library's mat4 (double) inverse at v3 and its mat4f inverse at every level, with the
// shorter critical path that the v4 mat4 inverse got on 2026-12-08 (explorations/mat4_inverse_zmm,
// the "short" form). Each keeps every arithmetic operation of the library's version, with the same
// operands, so it must give the same bits; only the shuffles move:
//   - |M| multiplies x2 x3 and z2 z3 in the lanes they are in by row 0 shuffled ahead of time
//     ([ . . -m01 m00 ] and [ . . -m03 m02 ]), so its sum lands in lane 3 and one broadcast follows
//   - the rows are formed while 1 / |M| is computed, and multiplied by it last
//   - mat4 (ymm) and mat4f (zmm): the shuffled inputs of D#C and A#B come from the rows, not
//     from the blocks after they are built
// The library's versions: src/vecmath/avx/mat4_avx.inl, avx/mat4f_avx.inl, sse/mat4f_sse.inl.
// See README.md.
#pragma once

#include "../../src/styx.h"

namespace path {
  using namespace styx;

  inline const char *level_name() {
#if defined( VECMATH_HAS_AVX512 )
    return "v4";
#elif defined( VECMATH_HAS_AVX2 )
    return "v3";
#elif defined( VECMATH_HAS_AVX )
    return "avx";
#elif defined( VECMATH_HAS_SSE4 )
    return "v2";
#elif defined( VECMATH_HAS_SSE2 )
    return "v1";
#else
    return "scalar";
#endif
  }

#if defined( VECMATH_HAS_AVX2 )
  // The library's v3 mat4 inverse (the #else of avx/mat4_avx.inl's AVX-512 one), shortened.
  inline mat4 inverse_ymm( const mat4 &M ) {
    __m256d r0 = _mm256_loadu_pd( M._r[0].a );           // [ m00 m01 m02 m03 ]
    __m256d r1 = _mm256_loadu_pd( M._r[1].a );           // [ m10 m11 m12 m13 ]
    __m256d r2 = _mm256_loadu_pd( M._r[2].a );           // [ m20 m21 m22 m23 ]
    __m256d r3 = _mm256_loadu_pd( M._r[3].a );           // [ m30 m31 m32 m33 ]
    __m256d A  = _mm256_permute2f128_pd( r0, r1, 0x20 ); // [ m00 m01 m10 m11 ]
    __m256d B  = _mm256_permute2f128_pd( r0, r1, 0x31 ); // [ m02 m03 m12 m13 ]
    __m256d C  = _mm256_permute2f128_pd( r2, r3, 0x20 ); // [ m20 m21 m30 m31 ]
    __m256d D  = _mm256_permute2f128_pd( r2, r3, 0x31 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants, as the library
    __m256d r02_even = _mm256_unpacklo_pd( r0, r2 ); // [ m00 m20 m02 m22 ]
    __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 ); // [ m11 m31 m13 m33 ]
    __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 ); // [ m01 m21 m03 m23 ]
    __m256d r13_even = _mm256_unpacklo_pd( r1, r3 ); // [ m10 m30 m12 m32 ]
    __m256d det_sub  = _mm256_fmsub_pd( r02_even, r13_odd, _mm256_mul_pd( r02_odd, r13_even ) );
    __m256d det_a    = _mm256_permute4x64_pd( det_sub, 0x00 );
    __m256d det_c    = _mm256_permute4x64_pd( det_sub, 0x55 );
    __m256d det_b    = _mm256_permute4x64_pd( det_sub, 0xAA );
    __m256d det_d    = _mm256_permute4x64_pd( det_sub, 0xFF );

    // D#C and A#B as avx2::mat2_adj_mul( D, C ) and ( A, B ): fmsub( a3300, b, a1122 b2301 ),
    // with a3300 and b2301 from the rows' halves, a1122 from the block
    // clang-format off
    __m256d d3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r2, r3, 0x13 ), 0x3 ); // [ m33 m33 m22 m22 ]
    __m256d c2301 = _mm256_permute2f128_pd( r2, r3, 0x02 );                           // [ m30 m31 m20 m21 ]
    __m256d a3300 = _mm256_permute_pd( _mm256_permute2f128_pd( r0, r1, 0x02 ), 0x3 ); // [ m11 m11 m00 m00 ]
    __m256d b2301 = _mm256_permute2f128_pd( r0, r1, 0x13 );                           // [ m12 m13 m02 m03 ]
    // clang-format on
    __m256d d_c = _mm256_fmsub_pd( d3300, C, _mm256_mul_pd( _mm256_permute_pd( D, 0x3 ), c2301 ) );
    __m256d a_b = _mm256_fmsub_pd( a3300, B, _mm256_mul_pd( _mm256_permute_pd( A, 0x3 ), b2301 ) );
    __m256d x   = _mm256_fmsub_pd( det_d, A, avx2::mat2_mul( B, d_c ) );
    __m256d y   = _mm256_fmsub_pd( det_b, C, avx2::mat2_mul_adj( D, a_b ) );
    __m256d z   = _mm256_fmsub_pd( det_c, B, avx2::mat2_mul_adj( A, d_c ) );
    __m256d w   = _mm256_fmsub_pd( det_a, D, avx2::mat2_mul( C, a_b ) );

    // |M| = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ) in lane 3, then broadcast
    __m256d signs = _mm256_setr_pd( 1.0, 1.0, -1.0, 1.0 );
    __m256d r0_x =
      _mm256_mul_pd( _mm256_permute_pd( _mm256_permute2f128_pd( r0, r0, 0x00 ), 0x4 ), signs );
    __m256d r0_z  = _mm256_mul_pd( _mm256_permute_pd( r0, 0x4 ), signs ); // [ . . -m03 m02 ]
    __m256d t_x   = _mm256_mul_pd( r0_x, x );                             // lane 2: -m01 x2
    __m256d t_z   = _mm256_mul_pd( r0_z, z );                             // lane 2: -m03 z2
    __m256d u_x   = _mm256_fmadd_pd( r0_x, x, _mm256_permute_pd( t_x, 0x5 ) );
    __m256d u_z   = _mm256_fmadd_pd( r0_z, z, _mm256_permute_pd( t_z, 0x5 ) );
    __m256d det_m = _mm256_permute4x64_pd( _mm256_add_pd( u_x, u_z ), 0xFF );

    // The rows [ x3 x1 y3 y1 ], [ x2 x0 y2 y0 ], [ z3 z1 w3 w1 ], [ z2 z0 w2 w0 ], then each
    // element times its adjugate sign / |M|: [ 1 -1 1 -1 ] in rows 0 and 2, [ -1 1 -1 1 ] in 1, 3
    __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 ); // [ x2 x3 y2 y3 ]
    __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 ); // [ x0 x1 y0 y1 ]
    __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 ); // [ z2 z3 w2 w3 ]
    __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 ); // [ z0 z1 w0 w1 ]
    __m256d rdet_odd = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ), det_m );
    __m256d rdet_evn = _mm256_permute_pd( rdet_odd, 0x5 );
    return avx::m4_result(
      avx::m4_from_rows(
        _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0xF ), rdet_odd ),
        _mm256_mul_pd( _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 ), rdet_evn ),
        _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0xF ), rdet_odd ),
        _mm256_mul_pd( _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 ), rdet_evn )
      )
    );
  }
#endif

#if defined( VECMATH_HAS_AVX512 )
  // The library's v4 mat4f inverse (avx/mat4f_avx.inl), shortened.
  inline mat4f inverse_zmm_f( const mat4f &M ) {
    __m512 m = avx::m4_load( M ).z; // [ r0 | r1 | r2 | r3 ]
    // clang-format off
    __m512 abcd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  2, 3, 6, 7,  8, 9, 12, 13,  10, 11, 14, 15 ), m );
    __m512 cbcb = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 8, 9, 12, 13,  2, 3, 6, 7,  8, 9, 12, 13,  2, 3, 6, 7 ), m );
    __m512 bdac = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 2, 3, 6, 7,  10, 11, 14, 15,  0, 1, 4, 5,  8, 9, 12, 13 ), m );
    __m512 acbd = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 0, 1, 4, 5,  8, 9, 12, 13,  2, 3, 6, 7,  10, 11, 14, 15 ), m );
    // [ D | A | D | A ] shuffled by 3 3 0 0 and 1 1 2 2, and cbcb by 2 3 0 1, each in one
    // permute from m
    __m512 a3300 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 15, 15, 10, 10,  5, 5, 0, 0,  15, 15, 10, 10,  5, 5, 0, 0 ), m );
    __m512 a1122 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 11, 11, 14, 14,  1, 1, 4, 4,  11, 11, 14, 14,  1, 1, 4, 4 ), m );
    __m512 b2301 = _mm512_permutexvar_ps(
      _mm512_setr_epi32( 12, 13, 8, 9,  6, 7, 2, 3,  12, 13, 8, 9,  6, 7, 2, 3 ), m );
    // clang-format on

    __m512 x3210 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    __m512 x1032 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 x2301 = _mm512_permute_ps( abcd, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m512 dets  = _mm512_fmsub_ps( abcd, x3210, _mm512_mul_ps( x1032, x2301 ) );
    dets         = _mm512_permute_ps( dets, 0x00 );

    __m512 adj = _mm512_fmsub_ps( a3300, cbcb, _mm512_mul_ps( a1122, b2301 ) );

    // clang-format off
    __m512i b_sel = _mm512_setr_epi32( 0, 3, 0, 3,  3, 0, 3, 0,  3, 0, 3, 0,  0, 3, 0, 3 );
    __m512  neg   = _mm512_setr_ps(
      0.f, 0.f, 0.f, 0.f,  -0.f, -0.f, -0.f, -0.f,  -0.f, -0.f, -0.f, -0.f,  0.f, 0.f, 0.f, 0.f );
    // clang-format on
    __m512 a1032    = _mm512_permute_ps( bdac, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 b2121    = _mm512_permute_ps( adj, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    __m512 b_first  = _mm512_permutevar_ps( adj, b_sel );
    __m512 p        = _mm512_xor_ps( _mm512_mul_ps( a1032, b2121 ), neg );
    __m512 products = _mm512_fmadd_ps( bdac, b_first, p );

    __m512 det_dbca = _mm512_shuffle_f32x4( dets, dets, _MM_SHUFFLE( 0, 2, 1, 3 ) );
    __m512 xyzw     = _mm512_fmsub_ps( det_dbca, acbd, products );

    // |M| = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ): the halves in lanes 3 and 11,
    // with row 0 shuffled to [ . . -m01 m00 ] in X's lane and [ . . -m03 m02 ] in Z's
    // clang-format off
    __m512 r0_xz = _mm512_mul_ps(
      _mm512_permutexvar_ps(
        _mm512_setr_epi32( 0, 0, 1, 0,  0, 0, 0, 0,  0, 0, 3, 2,  0, 0, 0, 0 ), m ),
      _mm512_setr_ps(
        1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f,  1.f, 1.f, -1.f, 1.f,  1.f, 1.f, 1.f, 1.f ) );
    // clang-format on
    __m512 t = _mm512_mul_ps( r0_xz, xyzw );
    __m512 u = _mm512_fmadd_ps( r0_xz, xyzw, _mm512_permute_ps( t, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
    __m512 det_m = _mm512_add_ps(
      _mm512_permutexvar_ps( _mm512_set1_epi32( 3 ), u ),
      _mm512_permutexvar_ps( _mm512_set1_epi32( 11 ), u )
    );

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 | z3 z1 w3 w1 | z2 z0 w2 w0 ], then each element
    // times its adjugate sign / |M|
    // clang-format off
    __m512i rows      = _mm512_setr_epi32( 3, 1, 7, 5,  2, 0, 6, 4,  11, 9, 15, 13,  10, 8, 14, 12 );
    __m512  adj_signs = _mm512_setr_ps(
      1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f,  1.f, -1.f, 1.f, -1.f,  -1.f, 1.f, -1.f, 1.f );
    // clang-format on
    avx::mat4f_regs r;
    r.z = _mm512_mul_ps( _mm512_permutexvar_ps( rows, xyzw ), _mm512_div_ps( adj_signs, det_m ) );
    return avx::m4_result( r );
  }
#endif

#if defined( VECMATH_HAS_SSE2 )
  // The library's mat4f inverse below v4 (avx/mat4f_avx.inl and sse/mat4f_sse.inl: the same
  // operations, fused when the level has FMA), shortened. Packed gathers x2 x3 z2 z3 for |M|.
  template <bool Packed = false> inline mat4f inverse_xmm_f( const mat4f &M ) {
    __m128 r0 = _mm_loadu_ps( M._r[0].a );
    __m128 r1 = _mm_loadu_ps( M._r[1].a );
    __m128 r2 = _mm_loadu_ps( M._r[2].a );
    __m128 r3 = _mm_loadu_ps( M._r[3].a );
    __m128 A  = _mm_movelh_ps( r0, r1 );
    __m128 B  = _mm_movehl_ps( r1, r0 );
    __m128 C  = _mm_movelh_ps( r2, r3 );
    __m128 D  = _mm_movehl_ps( r3, r2 );

    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) );
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) );
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) );
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) );
    __m128 det_sub  = helpers::mul_sub_ps( r02_even, r13_odd, _mm_mul_ps( r02_odd, r13_even ) );
    __m128 det_a    = _mm_shuffle_ps( det_sub, det_sub, 0x00 );
    __m128 det_b    = _mm_shuffle_ps( det_sub, det_sub, 0x55 );
    __m128 det_c    = _mm_shuffle_ps( det_sub, det_sub, 0xAA );
    __m128 det_d    = _mm_shuffle_ps( det_sub, det_sub, 0xFF );

    __m128 d_c = helpers::mat2_adj_mul( D, C );
    __m128 a_b = helpers::mat2_adj_mul( A, B );
    __m128 x   = helpers::mul_sub_ps( det_d, A, helpers::mat2_mul( B, d_c ) );
    __m128 y   = helpers::mul_sub_ps( det_b, C, helpers::mat2_mul_adj( D, a_b ) );
    __m128 z   = helpers::mul_sub_ps( det_c, B, helpers::mat2_mul_adj( A, d_c ) );
    __m128 w   = helpers::mul_sub_ps( det_a, D, helpers::mat2_mul( C, a_b ) );

    __m128 det_m;
    if constexpr( !Packed ) {
      // |M| = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ) in lane 3, then broadcast
      __m128 signs = _mm_setr_ps( 1.f, 1.f, -1.f, 1.f );
      __m128 r0_x  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 0, 1, 0, 0 ) ), signs );
      __m128 r0_z  = _mm_mul_ps( _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 3, 0, 0 ) ), signs );
      __m128 t_x   = _mm_mul_ps( r0_x, x ); // lane 2: -m01 x2
      __m128 t_z   = _mm_mul_ps( r0_z, z ); // lane 2: -m03 z2
      __m128 u_x =
        helpers::mul_add_ps( r0_x, x, _mm_shuffle_ps( t_x, t_x, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
      __m128 u_z =
        helpers::mul_add_ps( r0_z, z, _mm_shuffle_ps( t_z, t_z, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
      __m128 s = _mm_add_ps( u_x, u_z );
      det_m    = _mm_shuffle_ps( s, s, 0xFF );
    } else {
      // The same with x2 x3 z2 z3 gathered into one register first, as many operations as the
      // library: the halves land in lanes 1 and 3
      __m128 r0_s = _mm_mul_ps(
        _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 2, 3, 0, 1 ) ), _mm_setr_ps( -1.f, 1.f, -1.f, 1.f )
      );                                                             // [ -m01 m00 -m03 m02 ]
      __m128 xz = _mm_shuffle_ps( x, z, _MM_SHUFFLE( 3, 2, 3, 2 ) ); // [ x2 x3 z2 z3 ]
      __m128 t  = _mm_mul_ps( r0_s, xz );
      __m128 u = helpers::mul_add_ps( r0_s, xz, _mm_shuffle_ps( t, t, _MM_SHUFFLE( 2, 3, 0, 1 ) ) );
      det_m    = _mm_add_ps( _mm_shuffle_ps( u, u, 0x55 ), _mm_shuffle_ps( u, u, 0xFF ) );
    }

    // The rows, then each element times its adjugate sign / |M|: [ 1 -1 1 -1 ] in rows 0 and 2,
    // [ -1 1 -1 1 ] in rows 1 and 3
    __m128 rdet_odd = _mm_div_ps( _mm_setr_ps( 1.f, -1.f, 1.f, -1.f ), det_m );
    __m128 rdet_evn = _mm_shuffle_ps( rdet_odd, rdet_odd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    // clang-format off
    mat4f r;
    _mm_storeu_ps( r._r[0].a, _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ) );
    _mm_storeu_ps( r._r[1].a, _mm_mul_ps( _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn ) );
    _mm_storeu_ps( r._r[2].a, _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ), rdet_odd ) );
    _mm_storeu_ps( r._r[3].a, _mm_mul_ps( _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ), rdet_evn ) );
    // clang-format on
    return r;
  }
#endif
} // namespace path
