// The mat4 (double) and mat4f inverse with the 2x2 block products done in zmm registers, two
// blocks per zmm for double and four for float (AVX-512 plan 4.8). Each must give the library's
// bits: the same block formulas, the same products fused the same way, only the registers differ.
// The library's versions are in src/vecmath/avx/mat4_avx.inl and mat4f_avx.inl. See README.md.
#pragma once

#include "../../src/styx.h"

#if !defined( VECMATH_HAS_AVX512 )
#error "mat4_inverse_zmm needs level v4 (AVX-512)"
#endif

namespace zmm {
  using namespace styx;

  // --- mat4 (double): two 2x2 blocks per zmm ---------------------------------------------------
  //
  // A block X is [ x0 x1 x2 x3 ] = [ x0 x1 ; x2 x3 ], in one 256-bit half. The library's ymm
  // helpers (avx/helpers/mat2_blocks.inl) only shuffle inside 256 bits, so each has a zmm twin
  // that does the same in both halves at once.

  // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ], per half
  inline __m512d mat2_mul( __m512d a, __m512d b ) {
    __m512d b0303 = _mm512_permutex_pd( b, _MM_SHUFFLE( 3, 0, 3, 0 ) );
    __m512d a1032 = _mm512_permute_pd( a, 0x55 );
    __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    return _mm512_fmadd_pd( a, b0303, _mm512_mul_pd( a1032, b2121 ) );
  }

  // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ], per half
  inline __m512d mat2_adj_mul( __m512d a, __m512d b ) {
    __m512d a3300 = _mm512_permutex_pd( a, _MM_SHUFFLE( 0, 0, 3, 3 ) );
    __m512d a1122 = _mm512_permute_pd( a, 0x33 );
    __m512d b2301 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    return _mm512_fmsub_pd( a3300, b, _mm512_mul_pd( a1122, b2301 ) );
  }

  // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ], per half
  inline __m512d mat2_mul_adj( __m512d a, __m512d b ) {
    __m512d b3030 = _mm512_permutex_pd( b, _MM_SHUFFLE( 0, 3, 0, 3 ) );
    __m512d a1032 = _mm512_permute_pd( a, 0x55 );
    __m512d b2121 = _mm512_permutex_pd( b, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    return _mm512_fmsub_pd( a, b3030, _mm512_mul_pd( a1032, b2121 ) );
  }

  // Each half's determinant x0 x3 - x1 x2, fused as the library's, in all four of its lanes.
  inline __m512d mat2_dets( __m512d x ) {
    __m512d rev    = _mm512_permutex_pd( x, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // [ x3 .. ]
    __m512d pairs  = _mm512_permute_pd( x, 0x55 );                       // [ x1 .. ]
    __m512d halves = _mm512_permutex_pd( x, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ x2 .. ]
    __m512d d      = _mm512_fmsub_pd( x, rev, _mm512_mul_pd( pairs, halves ) );
    return _mm512_permutex_pd( d, 0x00 );
  }

  // Lanes 0-7 of a two-register permute index a, lanes 8-15 b.
  inline __m512i idx64( int i0, int i1, int i2, int i3, int i4, int i5, int i6, int i7 ) {
    return _mm512_setr_epi64( i0, i1, i2, i3, i4, i5, i6, i7 );
  }

  // The block pairs and the rest of the inverse, from the four block pairs.
  // Rows: z0 = [ r0 | r1 ], z1 = [ r2 | r3 ], so in a two-register index A is 0 1 4 5, B 2 3 6 7,
  // C 8 9 12 13 and D 10 11 14 15.
  inline mat4 inverse_tail( __m512d r01, __m512d DA, __m512d AD, __m512d BC, __m512d CB ) {
    __m512d det_da = mat2_dets( DA ); // [ |D| x4 | |A| x4 ]
    __m512d det_bc = mat2_dets( BC ); // [ |B| x4 | |C| x4 ]

    // X = |D|A - B(D#C) and W = |A|D - C(A#B) in one zmm, Y = |B|C - D(A#B)# and
    // Z = |C|B - A(D#C)# in the other
    __m512d dc_ab = mat2_adj_mul( DA, CB );                     // [ D#C | A#B ]
    __m512d ab_dc = _mm512_shuffle_f64x2( dc_ab, dc_ab, 0x4E ); // [ A#B | D#C ]
    __m512d xw    = _mm512_fmsub_pd( det_da, AD, mat2_mul( BC, dc_ab ) );
    __m512d yz    = _mm512_fmsub_pd( det_bc, CB, mat2_mul_adj( DA, ab_dc ) );

    // |M| = row 0 . [ x3 -x2 z3 -z2 ], fused as the library's, in every lane
    __m512d x3x2z3z2 = _mm512_permutex2var_pd( xw, idx64( 3, 2, 15, 14, 3, 2, 15, 14 ), yz );
    __m512d signs    = _mm512_setr_pd( 1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0, -1.0 );
    __m512d col0     = _mm512_mul_pd( x3x2z3z2, signs );
    __m512d r0r0     = _mm512_shuffle_f64x2( r01, r01, 0x44 ); // [ r0 | r0 ]
    __m512d t        = _mm512_mul_pd( r0r0, col0 );
    __m512d t_pairs  = _mm512_permute_pd( t, 0x55 );
    __m512d u        = _mm512_fmadd_pd( r0r0, col0, t_pairs );
    __m512d u_even   = _mm512_permute_pd( u, 0x00 );
    __m512d u_swap   = _mm512_permutex_pd( u_even, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m512d det_m    = _mm512_add_pd( u_even, u_swap );

    __m512d adj_signs = _mm512_setr_pd( 1.0, -1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0 );
    __m512d rdet      = _mm512_div_pd( adj_signs, det_m );
    xw                = _mm512_mul_pd( xw, rdet );
    yz                = _mm512_mul_pd( yz, rdet );

    // Rows [ x3 x1 y3 y1 | x2 x0 y2 y0 ] and [ z3 z1 w3 w1 | z2 z0 w2 w0 ]
    avx::mat4_regs r;
    r.z0 = _mm512_permutex2var_pd( xw, idx64( 3, 1, 11, 9, 2, 0, 10, 8 ), yz );
    r.z1 = _mm512_permutex2var_pd( xw, idx64( 15, 13, 7, 5, 14, 12, 6, 4 ), yz );
    return avx::m4_result( r );
  }

  // Every block pair by its own two-register permute from the rows.
  inline mat4 inverse_permutes( const mat4 &M ) {
    avx::mat4_regs m  = avx::m4_load( M );
    __m512d        DA = _mm512_permutex2var_pd( m.z0, idx64( 10, 11, 14, 15, 0, 1, 4, 5 ), m.z1 );
    __m512d        AD = _mm512_permutex2var_pd( m.z0, idx64( 0, 1, 4, 5, 10, 11, 14, 15 ), m.z1 );
    __m512d        BC = _mm512_permutex2var_pd( m.z0, idx64( 2, 3, 6, 7, 8, 9, 12, 13 ), m.z1 );
    __m512d        CB = _mm512_permutex2var_pd( m.z0, idx64( 8, 9, 12, 13, 2, 3, 6, 7 ), m.z1 );
    return inverse_tail( m.z0, DA, AD, BC, CB );
  }

  // Two pairs by permutes, the other two by swapping their halves.
  inline mat4 inverse_swaps( const mat4 &M ) {
    avx::mat4_regs m  = avx::m4_load( M );
    __m512d        DA = _mm512_permutex2var_pd( m.z0, idx64( 10, 11, 14, 15, 0, 1, 4, 5 ), m.z1 );
    __m512d        BC = _mm512_permutex2var_pd( m.z0, idx64( 2, 3, 6, 7, 8, 9, 12, 13 ), m.z1 );
    __m512d        AD = _mm512_shuffle_f64x2( DA, DA, 0x4E );
    __m512d        CB = _mm512_shuffle_f64x2( BC, BC, 0x4E );
    return inverse_tail( m.z0, DA, AD, BC, CB );
  }

  // --- mat4f: four 2x2 blocks per zmm ----------------------------------------------------------
  //
  // A block is one 128-bit lane. The whole matrix is one zmm, m = [ r0 | r1 | r2 | r3 ], so A is
  // elements 0 1 4 5, B 2 3 6 7, C 8 9 12 13 and D 10 11 14 15.

  inline __m512i blocks( int p, int q, int r, int s ) {
    const int at[4][4] = { { 0, 1, 4, 5 }, { 2, 3, 6, 7 }, { 8, 9, 12, 13 }, { 10, 11, 14, 15 } };
    return _mm512_setr_epi32(
      at[p][0], at[p][1], at[p][2], at[p][3], at[q][0], at[q][1], at[q][2], at[q][3], at[r][0],
      at[r][1], at[r][2], at[r][3], at[s][0], at[s][1], at[s][2], at[s][3]
    );
  }

  enum { A, B, C, D };

  inline mat4f inverse_f( const mat4f &M ) {
    __m512 m = avx::m4_load( M ).z;

    // The blocks' determinants: [ |A| x4 | |B| x4 | |C| x4 | |D| x4 ]
    __m512 abcd   = _mm512_permutexvar_ps( blocks( A, B, C, D ), m );
    __m512 rev    = _mm512_permute_ps( abcd, _MM_SHUFFLE( 0, 1, 2, 3 ) );
    __m512 pairs  = _mm512_permute_ps( abcd, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 halves = _mm512_permute_ps( abcd, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m512 dets   = _mm512_fmsub_ps( abcd, rev, _mm512_mul_ps( pairs, halves ) );
    dets          = _mm512_permute_ps( dets, 0x00 );

    // [ D#C | A#B | D#C | A#B ]: the second factor of each product below
    __m512 dada  = _mm512_permutexvar_ps( blocks( D, A, D, A ), m );
    __m512 cbcb  = _mm512_permutexvar_ps( blocks( C, B, C, B ), m );
    __m512 a3300 = _mm512_permute_ps( dada, _MM_SHUFFLE( 0, 0, 3, 3 ) );
    __m512 a1122 = _mm512_permute_ps( dada, _MM_SHUFFLE( 2, 2, 1, 1 ) );
    __m512 b2301 = _mm512_permute_ps( cbcb, _MM_SHUFFLE( 1, 0, 3, 2 ) );
    __m512 adj   = _mm512_fmsub_ps( a3300, cbcb, _mm512_mul_ps( a1122, b2301 ) );

    // The four products B(D#C), D(A#B)#, A(D#C)#, C(A#B) at once. A product with an adjugate
    // differs only in its b shuffle and in subtracting: a b - p = a b + ( -p ) to the bit, so the
    // middle lanes negate p and take [ b3 b0 b3 b0 ] where the others take [ b0 b3 b0 b3 ].
    __m512  bdac     = _mm512_permutexvar_ps( blocks( B, D, A, C ), m );
    __m512  a1032    = _mm512_permute_ps( bdac, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512  b2121    = _mm512_permute_ps( adj, _MM_SHUFFLE( 1, 2, 1, 2 ) );
    __m512i b_sel    = _mm512_setr_epi32( 0, 3, 0, 3, 3, 0, 3, 0, 3, 0, 3, 0, 0, 3, 0, 3 );
    __m512  b_first  = _mm512_permutevar_ps( adj, b_sel );
    __m512  neg_mid  = _mm512_castsi512_ps( _mm512_setr_epi32(
      0, 0, 0, 0, 1 << 31, 1 << 31, 1 << 31, 1 << 31, 1 << 31, 1 << 31, 1 << 31, 1 << 31, 0, 0, 0, 0
    ) );
    __m512  p        = _mm512_xor_ps( _mm512_mul_ps( a1032, b2121 ), neg_mid );
    __m512  products = _mm512_fmadd_ps( bdac, b_first, p );

    // [ X | Y | Z | W ] = [ |D|A | |B|C | |C|B | |A|D ] - the products
    __m512 det_dbca = _mm512_shuffle_f32x4( dets, dets, _MM_SHUFFLE( 0, 2, 1, 3 ) );
    __m512 acbd     = _mm512_permutexvar_ps( blocks( A, C, B, D ), m );
    __m512 xyzw     = _mm512_fmsub_ps( det_dbca, acbd, products );

    // |M| = row 0 . [ x3 -x2 z3 -z2 ], fused as the library's, in every lane
    __m512i col_idx = _mm512_setr_epi32( 3, 2, 11, 10, 3, 2, 11, 10, 3, 2, 11, 10, 3, 2, 11, 10 );
    __m512  signs   = _mm512_setr_ps(
      1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f
    );
    __m512 col0    = _mm512_mul_ps( _mm512_permutexvar_ps( col_idx, xyzw ), signs );
    __m512 r0      = _mm512_shuffle_f32x4( m, m, 0x00 );
    __m512 t       = _mm512_mul_ps( r0, col0 );
    __m512 t_pairs = _mm512_permute_ps( t, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m512 u       = _mm512_fmadd_ps( r0, col0, t_pairs );
    __m512 u_even  = _mm512_permute_ps( u, _MM_SHUFFLE( 2, 2, 0, 0 ) );
    __m512 u_swap  = _mm512_permute_ps( u, _MM_SHUFFLE( 0, 0, 2, 2 ) );
    __m512 det_m   = _mm512_add_ps( u_even, u_swap );

    __m512 adj_signs = _mm512_setr_ps(
      1.f, -1.f, -1.f, 1.f, 1.f, -1.f, -1.f, 1.f, 1.f, -1.f, -1.f, 1.f, 1.f, -1.f, -1.f, 1.f
    );
    xyzw = _mm512_mul_ps( xyzw, _mm512_div_ps( adj_signs, det_m ) );

    // Rows [ x3 x1 y3 y1 | x2 x0 y2 y0 | z3 z1 w3 w1 | z2 z0 w2 w0 ]
    __m512i rows = _mm512_setr_epi32( 3, 1, 7, 5, 2, 0, 6, 4, 11, 9, 15, 13, 10, 8, 14, 12 );
    avx::mat4f_regs r;
    r.z = _mm512_permutexvar_ps( rows, xyzw );
    return avx::m4_result( r );
  }
  // --- mat4 (double): a shorter critical path ---------------------------------------------------
  //
  // The library's v4 inverse (inverse_permutes above) is slower than its ymm version when each
  // inverse waits on the last: lane-crossing permutes, about 3 cycles each, sit on its critical
  // path. These keep every arithmetic operation of it, with the same operands, so the bits are the
  // same, and move the permutes off the path:
  //   - the shuffled inputs of D#C and A#B come straight from M's rows, one permute each
  //   - Y and Z are made as [ Z | Y ], so A#B and D#C need no swap of halves
  //   - |M| takes x2 x3 and z2 z3 where they are (the same lanes of xw and zy) and multiplies
  //     them by M's row 0 shuffled ahead of time, so only the final broadcast crosses lanes
  //   - the rows are formed before 1 / |M| is ready, and multiplied by it last
  // inverse_direct also makes D#C and A#B in the two shuffles the block products need, straight
  // from M's rows, so nothing permutes them after they are made.

  // The lanes of M's zmm pair [ r0 | r1 ], [ r2 | r3 ] in a two-register permute: element k of
  // block A is lane at[A][k], and so on.
  constexpr int at[4][4] = { { 0, 1, 4, 5 }, { 2, 3, 6, 7 }, { 8, 9, 12, 13 }, { 10, 11, 14, 15 } };

  // Block X in the low half and block Y in the high half, element p_k of each in lane k.
  template <int X, int Y, int p0, int p1, int p2, int p3>
  inline __m512d pick( const avx::mat4_regs &m ) {
    return _mm512_permutex2var_pd(
      m.z0,
      _mm512_setr_epi64(
        at[X][p0], at[X][p1], at[X][p2], at[X][p3], at[Y][p0], at[Y][p1], at[Y][p2], at[Y][p3]
      ),
      m.z1
    );
  }

  // The end shared by both: [ X | W ] and [ Z | Y ] to the inverse.
  inline mat4 inverse_end( const avx::mat4_regs &m, __m512d xw, __m512d zy ) {
    // |M| = fmsub( m00, x3, m01 x2 ) + fmsub( m02, z3, m03 z2 ), as the library fuses it: lane 3
    // of u_x and u_z, with row 0 shuffled to [ . . -m01 m00 ] and [ . . -m03 m02 ] beforehand
    __m512d r0_x = _mm512_mul_pd(
      _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 1, 0, 0, 0, 0, 0 ), m.z0 ),
      _mm512_setr_pd( 1.0, 1.0, -1.0, 1.0, 1.0, 1.0, 1.0, 1.0 )
    );
    __m512d r0_z = _mm512_mul_pd(
      _mm512_permutexvar_pd( _mm512_setr_epi64( 0, 0, 3, 2, 0, 0, 0, 0 ), m.z0 ),
      _mm512_setr_pd( 1.0, 1.0, -1.0, 1.0, 1.0, 1.0, 1.0, 1.0 )
    );
    __m512d t_x   = _mm512_mul_pd( r0_x, xw ); // lane 2: -m01 x2
    __m512d t_z   = _mm512_mul_pd( r0_z, zy ); // lane 2: -m03 z2
    __m512d u_x   = _mm512_fmadd_pd( r0_x, xw, _mm512_permute_pd( t_x, 0x55 ) );
    __m512d u_z   = _mm512_fmadd_pd( r0_z, zy, _mm512_permute_pd( t_z, 0x55 ) );
    __m512d det_m = _mm512_permutexvar_pd( _mm512_set1_epi64( 3 ), _mm512_add_pd( u_x, u_z ) );

    // The rows [ x3 x1 y3 y1 | x2 x0 y2 y0 ] and [ z3 z1 w3 w1 | z2 z0 w2 w0 ] while |M| is on its
    // way, then each times its adjugate sign / |M|
    __m512d row01 =
      _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 3, 1, 15, 13, 2, 0, 14, 12 ), zy );
    __m512d row23 = _mm512_permutex2var_pd( xw, _mm512_setr_epi64( 11, 9, 7, 5, 10, 8, 6, 4 ), zy );
    __m512d rdet =
      _mm512_div_pd( _mm512_setr_pd( 1.0, -1.0, 1.0, -1.0, -1.0, 1.0, -1.0, 1.0 ), det_m );
    avx::mat4_regs r;
    r.z0 = _mm512_mul_pd( row01, rdet );
    r.z1 = _mm512_mul_pd( row23, rdet );
    return avx::m4_result( r );
  }

  inline mat4 inverse_short( const mat4 &M ) {
    avx::mat4_regs m      = avx::m4_load( M );
    __m512d        AD     = pick<A, D, 0, 1, 2, 3>( m );
    __m512d        BC     = pick<B, C, 0, 1, 2, 3>( m );
    __m512d        CB     = pick<C, B, 0, 1, 2, 3>( m );
    __m512d        det_da = mat2_dets( pick<D, A, 0, 1, 2, 3>( m ) ); // [ |D| x4 | |A| x4 ]
    __m512d        det_cb = mat2_dets( CB );                          // [ |C| x4 | |B| x4 ]

    // [ D#C | A#B ] as mat2_adj_mul( DA, CB )
    __m512d dc_ab = _mm512_fmsub_pd(
      pick<D, A, 3, 3, 0, 0>( m ), CB,
      _mm512_mul_pd( pick<D, A, 1, 1, 2, 2>( m ), pick<C, B, 2, 3, 0, 1>( m ) )
    );
    __m512d xw = _mm512_fmsub_pd( det_da, AD, mat2_mul( BC, dc_ab ) );     // [ X | W ]
    __m512d zy = _mm512_fmsub_pd( det_cb, BC, mat2_mul_adj( AD, dc_ab ) ); // [ Z | Y ]
    return inverse_end( m, xw, zy );
  }

  inline mat4 inverse_direct( const mat4 &M ) {
    avx::mat4_regs m      = avx::m4_load( M );
    __m512d        AD     = pick<A, D, 0, 1, 2, 3>( m );
    __m512d        BC     = pick<B, C, 0, 1, 2, 3>( m );
    __m512d        det_da = mat2_dets( pick<D, A, 0, 1, 2, 3>( m ) ); // [ |D| x4 | |A| x4 ]
    __m512d        det_cb = mat2_dets( pick<C, B, 0, 1, 2, 3>( m ) ); // [ |C| x4 | |B| x4 ]

    // [ D#C | A#B ] in lanes 0 3 0 3 and 2 1 2 1 of each half: element k of mat2_adj_mul( DA, CB )
    // is fmsub( DA[ 3 3 0 0 ][k], CB[k], DA[ 1 1 2 2 ][k] CB[ 2 3 0 1 ][k] )
    __m512d cb_0303 = pick<C, B, 0, 3, 0, 3>( m );
    __m512d cb_2121 = pick<C, B, 2, 1, 2, 1>( m );
    __m512d p0303   = _mm512_fmsub_pd(
      pick<D, A, 3, 0, 3, 0>( m ), cb_0303, _mm512_mul_pd( pick<D, A, 1, 2, 1, 2>( m ), cb_2121 )
    );
    __m512d p2121 = _mm512_fmsub_pd(
      pick<D, A, 0, 3, 0, 3>( m ), cb_2121, _mm512_mul_pd( pick<D, A, 2, 1, 2, 1>( m ), cb_0303 )
    );
    __m512d p3030 = _mm512_permute_pd( p0303, 0x55 );

    // mat2_mul( BC, dc_ab ) and mat2_mul_adj( AD, dc_ab ) with those
    __m512d bc_mul =
      _mm512_fmadd_pd( BC, p0303, _mm512_mul_pd( _mm512_permute_pd( BC, 0x55 ), p2121 ) );
    __m512d ad_adj =
      _mm512_fmsub_pd( AD, p3030, _mm512_mul_pd( _mm512_permute_pd( AD, 0x55 ), p2121 ) );
    __m512d xw = _mm512_fmsub_pd( det_da, AD, bc_mul ); // [ X | W ]
    __m512d zy = _mm512_fmsub_pd( det_cb, BC, ad_adj ); // [ Z | Y ]
    return inverse_end( m, xw, zy );
  }
} // namespace zmm
