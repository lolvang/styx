// mat4 inverse variants compared by accuracy.cpp. All take and return row-major 4x4 matrices as
// arrays of 16 values.
//  - cofactor_*: the scalar library formula (src/vecmath/float/mat4_float.inl), copied: cofactors
//    from shared 2x2 subfactors, one division.
//  - block_*: the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD, Explained",
//    2019). M = [A B; C D] in 2x2 blocks; with # = adjugate and |.| = determinant,
//      |M| = |A||D| + |B||C| - tr( (A#B)(D#C) )
//      M^-1 = 1/|M| [ (|D|A - B(D#C))#  (|B|C - D(A#B)#)# ; (|C|B - A(D#C)#)#  (|A|D - C(A#B))# ]
//    Every 2x2 block lives in one register; no horizontal sums except the trace.
//    ROW0_DET: take |M| instead as the Laplace expansion along row 0 with the adjugate already
//    computed (m00 X#00 + m01 X#01 + m02 Z#00 + m03 Z#01), like the scalar formula. The block
//    formula cancels three ~1-sized terms down to |M|, which in float rounds to exactly 0 far more
//    often for nearly singular matrices.
#pragma once
#include <immintrin.h>

template <typename T> void cofactor_inverse( const T *m, T *r ) {
  T mA = m[0], mE = m[1], mI = m[2], mM = m[3];
  T mB = m[4], mF = m[5], mJ = m[6], mN = m[7];
  T mC = m[8], mG = m[9], mK = m[10], mO = m[11];
  T mD = m[12], mH = m[13], mL = m[14], mP = m[15];
  T tmp0 = mK * mD - mC * mL, tmp1 = mO * mH - mG * mP, tmp2 = mB * mK - mJ * mC;
  T tmp3 = mF * mO - mN * mG, tmp4 = mJ * mD - mB * mL, tmp5 = mN * mH - mF * mP;
  T c0x = mJ * tmp1 - mL * tmp3 - mK * tmp5;
  T c0y = mN * tmp0 - mP * tmp2 - mO * tmp4;
  T c0z = mD * tmp3 + mC * tmp5 - mB * tmp1;
  T c0w = mH * tmp2 + mG * tmp4 - mF * tmp0;
  T di  = T( 1 ) / ( mA * c0x + mE * c0y + mI * c0z + mM * c0w );
  T c1x = mI * tmp1, c1y = mM * tmp0, c1z = mA * tmp1, c1w = mE * tmp0;
  T c2x = mI * tmp5, c2y = mM * tmp4, c2z = mA * tmp5, c2w = mE * tmp4;
  T c3x = mI * tmp3, c3y = mM * tmp2, c3z = mA * tmp3, c3w = mE * tmp2;
  tmp0 = mI * mB - mA * mJ, tmp1 = mM * mF - mE * mN, tmp2 = mI * mD - mA * mL;
  tmp3 = mM * mH - mE * mP, tmp4 = mI * mC - mA * mK, tmp5 = mM * mG - mE * mO;
  c2x = mL * tmp1 - mJ * tmp3 + c2x, c2y = mP * tmp0 - mN * tmp2 + c2y;
  c2z = mB * tmp3 - mD * tmp1 - c2z, c2w = mF * tmp2 - mH * tmp0 - c2w;
  c3x = mJ * tmp5 - mK * tmp1 + c3x, c3y = mN * tmp4 - mO * tmp0 + c3y;
  c3z = mC * tmp1 - mB * tmp5 - c3z, c3w = mG * tmp0 - mF * tmp4 - c3w;
  c1x = mK * tmp3 - mL * tmp5 - c1x, c1y = mO * tmp2 - mP * tmp4 - c1y;
  c1z = mD * tmp5 - mC * tmp3 + c1z, c1w = mH * tmp4 - mG * tmp2 + c1w;
  T out[16] = { c0x, c1x, c2x, c3x, c0y, c1y, c2y, c3y, c0z, c1z, c2z, c3z, c0w, c1w, c2w, c3w };
  for( int i = 0; i < 16; ++i ) r[i] = out[i] * di;
}

// ---- float, SSE2 only ----
// Lanes ( v[x], v[y], v[z], v[w] ).
#define SWZ( v, x, y, z, w ) _mm_shuffle_ps( v, v, _MM_SHUFFLE( w, z, y, x ) )

// 2x2 row-major blocks, one per register: a * b, adj( a ) * b, a * adj( b ).
static inline __m128 m2_mul( __m128 a, __m128 b ) {
  return _mm_add_ps( _mm_mul_ps( a, SWZ( b, 0, 3, 0, 3 ) ),
                     _mm_mul_ps( SWZ( a, 1, 0, 3, 2 ), SWZ( b, 2, 1, 2, 1 ) ) );
}
static inline __m128 m2_adj_mul( __m128 a, __m128 b ) {
  return _mm_sub_ps( _mm_mul_ps( SWZ( a, 3, 3, 0, 0 ), b ),
                     _mm_mul_ps( SWZ( a, 1, 1, 2, 2 ), SWZ( b, 2, 3, 0, 1 ) ) );
}
static inline __m128 m2_mul_adj( __m128 a, __m128 b ) {
  return _mm_sub_ps( _mm_mul_ps( a, SWZ( b, 3, 0, 3, 0 ) ),
                     _mm_mul_ps( SWZ( a, 1, 0, 3, 2 ), SWZ( b, 2, 1, 2, 1 ) ) );
}

template <bool ROW0_DET> void block_inverse_sse( const float *m, float *r ) {
  __m128 r0 = _mm_loadu_ps( m ), r1 = _mm_loadu_ps( m + 4 ), r2 = _mm_loadu_ps( m + 8 ),
         r3 = _mm_loadu_ps( m + 12 );
  __m128 A = _mm_movelh_ps( r0, r1 ), B = _mm_movehl_ps( r1, r0 );
  __m128 C = _mm_movelh_ps( r2, r3 ), D = _mm_movehl_ps( r3, r2 );
  // ( |A|, |B|, |C|, |D| )
  __m128 det_sub = _mm_sub_ps( _mm_mul_ps( _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ),
                                           _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ) ),
                               _mm_mul_ps( _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ),
                                           _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ) ) );
  __m128 det_a = SWZ( det_sub, 0, 0, 0, 0 ), det_b = SWZ( det_sub, 1, 1, 1, 1 );
  __m128 det_c = SWZ( det_sub, 2, 2, 2, 2 ), det_d = SWZ( det_sub, 3, 3, 3, 3 );
  __m128 d_c = m2_adj_mul( D, C );
  __m128 a_b = m2_adj_mul( A, B );
  __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), m2_mul( B, d_c ) );
  __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), m2_mul( C, a_b ) );
  __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), m2_mul_adj( D, a_b ) );
  __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), m2_mul_adj( A, d_c ) );
  __m128 det_m;
  if( ROW0_DET ) { // r0 . ( X3, -X2, Z3, -Z2 )
    __m128 t = _mm_mul_ps( _mm_mul_ps( r0, _mm_shuffle_ps( x, z, _MM_SHUFFLE( 2, 3, 2, 3 ) ) ),
                           _mm_setr_ps( 1.f, -1.f, 1.f, -1.f ) );
    t        = _mm_add_ps( t, SWZ( t, 1, 0, 3, 2 ) );
    det_m    = _mm_add_ps( t, SWZ( t, 2, 3, 0, 1 ) );
  } else {
    det_m     = _mm_add_ps( _mm_mul_ps( det_a, det_d ), _mm_mul_ps( det_b, det_c ) );
    __m128 tr = _mm_mul_ps( a_b, SWZ( d_c, 0, 2, 1, 3 ) );
    tr        = _mm_add_ps( tr, SWZ( tr, 1, 0, 3, 2 ) );
    tr        = _mm_add_ps( tr, SWZ( tr, 2, 3, 0, 1 ) );
    det_m     = _mm_sub_ps( det_m, tr );
  }
  __m128 rdet = _mm_div_ps( _mm_setr_ps( 1.f, -1.f, -1.f, 1.f ), det_m );
  x = _mm_mul_ps( x, rdet ), y = _mm_mul_ps( y, rdet ), z = _mm_mul_ps( z, rdet ),
  w = _mm_mul_ps( w, rdet );
  _mm_storeu_ps( r, _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ) );
  _mm_storeu_ps( r + 4, _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ) );
  _mm_storeu_ps( r + 8, _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ) );
  _mm_storeu_ps( r + 12, _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ) );
}

// ---- double, AVX (no AVX2) ----
static inline __m256d lo_dup( __m256d v ) {
  return _mm256_permute2f128_pd( v, v, 0x00 );
} // 0 1 0 1
static inline __m256d hi_dup( __m256d v ) {
  return _mm256_permute2f128_pd( v, v, 0x11 );
} // 2 3 2 3
static inline __m256d swap_halves( __m256d v ) {
  return _mm256_permute2f128_pd( v, v, 0x01 );
} // 2 3 0 1
static inline __m256d s3300( __m256d v ) { return _mm256_permute_pd( swap_halves( v ), 0x3 ); }
static inline __m256d s1122( __m256d v ) { return _mm256_permute_pd( v, 0x3 ); }
static inline __m256d s1032( __m256d v ) { return _mm256_permute_pd( v, 0x5 ); }
static inline __m256d s0303( __m256d v ) {
  return _mm256_blend_pd( lo_dup( v ), hi_dup( v ), 0xA );
}
static inline __m256d s2121( __m256d v ) {
  return _mm256_blend_pd( hi_dup( v ), lo_dup( v ), 0xA );
}
static inline __m256d s3030( __m256d v ) { return s2121( s1032( v ) ); }
static inline __m256d s0213( __m256d v ) {
  return _mm256_blend_pd( v, s1032( swap_halves( v ) ), 0x6 );
}
static inline __m256d bcast0( __m256d v ) { return _mm256_permute_pd( lo_dup( v ), 0x0 ); }
static inline __m256d bcast1( __m256d v ) { return _mm256_permute_pd( lo_dup( v ), 0xF ); }
static inline __m256d bcast2( __m256d v ) { return _mm256_permute_pd( hi_dup( v ), 0x0 ); }
static inline __m256d bcast3( __m256d v ) { return _mm256_permute_pd( hi_dup( v ), 0xF ); }

static inline __m256d m2_mul( __m256d a, __m256d b ) {
  return _mm256_add_pd( _mm256_mul_pd( a, s0303( b ) ), _mm256_mul_pd( s1032( a ), s2121( b ) ) );
}
static inline __m256d m2_adj_mul( __m256d a, __m256d b ) {
  return _mm256_sub_pd( _mm256_mul_pd( s3300( a ), b ),
                        _mm256_mul_pd( s1122( a ), swap_halves( b ) ) );
}
static inline __m256d m2_mul_adj( __m256d a, __m256d b ) {
  return _mm256_sub_pd( _mm256_mul_pd( a, s3030( b ) ), _mm256_mul_pd( s1032( a ), s2121( b ) ) );
}

template <bool ROW0_DET> void block_inverse_avx( const double *m, double *r ) {
  __m256d r0 = _mm256_loadu_pd( m ), r1 = _mm256_loadu_pd( m + 4 );
  __m256d r2 = _mm256_loadu_pd( m + 8 ), r3 = _mm256_loadu_pd( m + 12 );
  __m256d A = _mm256_permute2f128_pd( r0, r1, 0x20 ), B = _mm256_permute2f128_pd( r0, r1, 0x31 );
  __m256d C = _mm256_permute2f128_pd( r2, r3, 0x20 ), D = _mm256_permute2f128_pd( r2, r3, 0x31 );
  // ( |A|, |C|, |B|, |D| )
  __m256d det_sub =
    _mm256_sub_pd( _mm256_mul_pd( _mm256_unpacklo_pd( r0, r2 ), _mm256_unpackhi_pd( r1, r3 ) ),
                   _mm256_mul_pd( _mm256_unpackhi_pd( r0, r2 ), _mm256_unpacklo_pd( r1, r3 ) ) );
  __m256d det_a = bcast0( det_sub ), det_c = bcast1( det_sub ), det_b = bcast2( det_sub ),
          det_d = bcast3( det_sub );
  __m256d d_c   = m2_adj_mul( D, C );
  __m256d a_b   = m2_adj_mul( A, B );
  __m256d x     = _mm256_sub_pd( _mm256_mul_pd( det_d, A ), m2_mul( B, d_c ) );
  __m256d w     = _mm256_sub_pd( _mm256_mul_pd( det_a, D ), m2_mul( C, a_b ) );
  __m256d y     = _mm256_sub_pd( _mm256_mul_pd( det_b, C ), m2_mul_adj( D, a_b ) );
  __m256d z     = _mm256_sub_pd( _mm256_mul_pd( det_c, B ), m2_mul_adj( A, d_c ) );
  __m256d det_m;
  if( ROW0_DET ) { // r0 . ( X3, -X2, Z3, -Z2 )
    __m256d v = _mm256_permute_pd( _mm256_permute2f128_pd( x, z, 0x31 ), 0x5 ); // X3 X2 Z3 Z2
    __m256d t = _mm256_mul_pd( _mm256_mul_pd( r0, v ), _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 ) );
    t         = _mm256_hadd_pd( t, t );
    det_m     = _mm256_add_pd( t, swap_halves( t ) );
  } else {
    det_m      = _mm256_add_pd( _mm256_mul_pd( det_a, det_d ), _mm256_mul_pd( det_b, det_c ) );
    __m256d tr = _mm256_mul_pd( a_b, s0213( d_c ) );
    tr         = _mm256_hadd_pd( tr, tr );
    tr         = _mm256_add_pd( tr, swap_halves( tr ) );
    det_m      = _mm256_sub_pd( det_m, tr );
  }
  __m256d rdet = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ), det_m );
  x = _mm256_mul_pd( x, rdet ), y = _mm256_mul_pd( y, rdet ), z = _mm256_mul_pd( z, rdet ),
  w         = _mm256_mul_pd( w, rdet );
  __m256d p = _mm256_permute2f128_pd( x, y, 0x31 ),
          q = _mm256_permute2f128_pd( x, y, 0x20 );          // X2 X3 Y2 Y3 / X0 X1 Y0 Y1
  _mm256_storeu_pd( r, _mm256_shuffle_pd( p, q, 0xF ) );     // X3 X1 Y3 Y1
  _mm256_storeu_pd( r + 4, _mm256_shuffle_pd( p, q, 0x0 ) ); // X2 X0 Y2 Y0
  p = _mm256_permute2f128_pd( z, w, 0x31 ), q = _mm256_permute2f128_pd( z, w, 0x20 );
  _mm256_storeu_pd( r + 8, _mm256_shuffle_pd( p, q, 0xF ) );
  _mm256_storeu_pd( r + 12, _mm256_shuffle_pd( p, q, 0x0 ) );
}
