// mat4 (double) determinant and inverse on AVX: the library's 2x2 block method, the sse code's
// paired scalar formulas on the halves of the rows (x2), and the same formulas four to a ymm
// register (y). See README.md.
//
// The rows are [ a e i m ], [ b f j n ], [ c g k o ], [ d h l p ], as named in the scalar code.
#pragma once
#include <immintrin.h>

struct M {
  __m256d r[4];
};

// ---------------------------------------------------------------------------------------------
// The cofactor formulas src/vecmath/scalar/mat4_double.inl used until 2026-12-04, on plain doubles.

inline double det_scalar( const double *x ) {
  // clang-format off
  double a = x[0],  e = x[1],  i = x[2],  m = x[3];
  double b = x[4],  f = x[5],  j = x[6],  n = x[7];
  double c = x[8],  g = x[9],  k = x[10], o = x[11];
  double d = x[12], h = x[13], l = x[14], p = x[15];
  // clang-format on
  double t0 = ( ( k * d ) - ( c * l ) );
  double t1 = ( ( o * h ) - ( g * p ) );
  double t2 = ( ( b * k ) - ( j * c ) );
  double t3 = ( ( f * o ) - ( n * g ) );
  double t4 = ( ( j * d ) - ( b * l ) );
  double t5 = ( ( n * h ) - ( f * p ) );
  double dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
  double dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
  double dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
  double dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
  return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
}

inline void inv_scalar( const double *x, double *out ) {
  // clang-format off
  double mA = x[0],  mE = x[1],  mI = x[2],  mM = x[3];
  double mB = x[4],  mF = x[5],  mJ = x[6],  mN = x[7];
  double mC = x[8],  mG = x[9],  mK = x[10], mO = x[11];
  double mD = x[12], mH = x[13], mL = x[14], mP = x[15];
  // clang-format on
  double tmp0 = ( ( mK * mD ) - ( mC * mL ) );
  double tmp1 = ( ( mO * mH ) - ( mG * mP ) );
  double tmp2 = ( ( mB * mK ) - ( mJ * mC ) );
  double tmp3 = ( ( mF * mO ) - ( mN * mG ) );
  double tmp4 = ( ( mJ * mD ) - ( mB * mL ) );
  double tmp5 = ( ( mN * mH ) - ( mF * mP ) );
  double c0x  = ( ( ( mJ * tmp1 ) - ( mL * tmp3 ) ) - ( mK * tmp5 ) );
  double c0y  = ( ( ( mN * tmp0 ) - ( mP * tmp2 ) ) - ( mO * tmp4 ) );
  double c0z  = ( ( ( mD * tmp3 ) + ( mC * tmp5 ) ) - ( mB * tmp1 ) );
  double c0w  = ( ( ( mH * tmp2 ) + ( mG * tmp4 ) ) - ( mF * tmp0 ) );
  double di   = ( 1.0 / ( ( ( ( mA * c0x ) + ( mE * c0y ) ) + ( mI * c0z ) ) + ( mM * c0w ) ) );
  double c1x  = mI * tmp1;
  double c1y  = mM * tmp0;
  double c1z  = mA * tmp1;
  double c1w  = mE * tmp0;
  double c2x  = mI * tmp5;
  double c2y  = mM * tmp4;
  double c2z  = mA * tmp5;
  double c2w  = mE * tmp4;
  double c3x  = mI * tmp3;
  double c3y  = mM * tmp2;
  double c3z  = mA * tmp3;
  double c3w  = mE * tmp2;
  tmp0        = ( ( mI * mB ) - ( mA * mJ ) );
  tmp1        = ( ( mM * mF ) - ( mE * mN ) );
  tmp2        = ( ( mI * mD ) - ( mA * mL ) );
  tmp3        = ( ( mM * mH ) - ( mE * mP ) );
  tmp4        = ( ( mI * mC ) - ( mA * mK ) );
  tmp5        = ( ( mM * mG ) - ( mE * mO ) );
  c2x         = ( ( ( mL * tmp1 ) - ( mJ * tmp3 ) ) + c2x );
  c2y         = ( ( ( mP * tmp0 ) - ( mN * tmp2 ) ) + c2y );
  c2z         = ( ( ( mB * tmp3 ) - ( mD * tmp1 ) ) - c2z );
  c2w         = ( ( ( mF * tmp2 ) - ( mH * tmp0 ) ) - c2w );
  c3x         = ( ( ( mJ * tmp5 ) - ( mK * tmp1 ) ) + c3x );
  c3y         = ( ( ( mN * tmp4 ) - ( mO * tmp0 ) ) + c3y );
  c3z         = ( ( ( mC * tmp1 ) - ( mB * tmp5 ) ) - c3z );
  c3w         = ( ( ( mG * tmp0 ) - ( mF * tmp4 ) ) - c3w );
  c1x         = ( ( ( mK * tmp3 ) - ( mL * tmp5 ) ) - c1x );
  c1y         = ( ( ( mO * tmp2 ) - ( mP * tmp4 ) ) - c1y );
  c1z         = ( ( ( mD * tmp5 ) - ( mC * tmp3 ) ) + c1z );
  c1w         = ( ( ( mH * tmp4 ) - ( mG * tmp2 ) ) + c1w );
  // clang-format off
  double r[16] = { c0x * di, c1x * di, c2x * di, c3x * di,
                   c0y * di, c1y * di, c2y * di, c3y * di,
                   c0z * di, c1z * di, c2z * di, c3z * di,
                   c0w * di, c1w * di, c2w * di, c3w * di };
  // clang-format on
  for( int q = 0; q < 16; ++q ) {
    out[q] = r[q];
  }
}

// ( ( p0 + p1 ) + p2 ) + p3 in the low lane.
inline __m128d sum4_sd( const __m128d &lo, const __m128d &hi ) {
  __m128d s = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) );
  s         = _mm_add_sd( s, hi );
  return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) );
}

inline __m128d sum4_sd( const __m256d &p ) {
  return sum4_sd( _mm256_castpd256_pd128( p ), _mm256_extractf128_pd( p, 1 ) );
}

// ---------------------------------------------------------------------------------------------
// The library's avx code (src/vecmath/avx/mat4_avx.inl), AVX2 branch where it has one.

inline double det_block( const M &M_ ) {
  __m256d r0 = M_.r[0];
  __m256d r1 = M_.r[1];
  __m256d r2 = M_.r[2];
  __m256d r3 = M_.r[3];
#if defined( __AVX2__ )
  __m256d r0_rot = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 0, 3, 2, 1 ) );
  __m256d r1_rot = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 0, 3, 2, 1 ) );
  __m256d r2_rot = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 0, 3, 2, 1 ) );
  __m256d r3_rot = _mm256_permute4x64_pd( r3, _MM_SHUFFLE( 0, 3, 2, 1 ) );
#else
  __m256d r0_rot = _mm256_shuffle_pd( r0, _mm256_permute2f128_pd( r0, r0, 0x01 ), 0x5 );
  __m256d r1_rot = _mm256_shuffle_pd( r1, _mm256_permute2f128_pd( r1, r1, 0x01 ), 0x5 );
  __m256d r2_rot = _mm256_shuffle_pd( r2, _mm256_permute2f128_pd( r2, r2, 0x01 ), 0x5 );
  __m256d r3_rot = _mm256_shuffle_pd( r3, _mm256_permute2f128_pd( r3, r3, 0x01 ), 0x5 );
#endif
  __m256d a      = _mm256_sub_pd( _mm256_mul_pd( r0, r1_rot ), _mm256_mul_pd( r0_rot, r1 ) );
  __m256d b      = _mm256_sub_pd( _mm256_mul_pd( r2, r3_rot ), _mm256_mul_pd( r2_rot, r3 ) );
  __m256d r02_lo = _mm256_permute2f128_pd( r0, r2, 0x20 );
  __m256d r02_hi = _mm256_permute2f128_pd( r0, r2, 0x31 );
  __m256d r13_lo = _mm256_permute2f128_pd( r1, r3, 0x20 );
  __m256d r13_hi = _mm256_permute2f128_pd( r1, r3, 0x31 );
  __m256d c     = _mm256_sub_pd( _mm256_mul_pd( r02_lo, r13_hi ), _mm256_mul_pd( r02_hi, r13_lo ) );
  __m256d signs = _mm256_setr_pd( 0.0, -0.0, 0.0, -0.0 );
  __m256d b_rot = _mm256_permute2f128_pd( b, b, 0x01 );
  __m256d p     = _mm256_mul_pd( a, _mm256_xor_pd( b_rot, signs ) );
#if defined( __AVX2__ )
  __m256d c_rev = _mm256_permute4x64_pd( c, _MM_SHUFFLE( 0, 1, 2, 3 ) );
#else
  __m256d c_rev = _mm256_permute_pd( _mm256_permute2f128_pd( c, c, 0x01 ), 0x5 );
#endif
  __m256d q = _mm256_blend_pd( _mm256_mul_pd( c, c_rev ), _mm256_setzero_pd(), 0xC );
  __m256d s = _mm256_sub_pd( p, q );
  __m128d t = _mm_add_pd( _mm256_castpd256_pd128( s ), _mm256_extractf128_pd( s, 1 ) );
  return _mm_cvtsd_f64( _mm_add_sd( t, _mm_unpackhi_pd( t, t ) ) );
}

inline __m256d mat2_mul( __m256d a, __m256d b ) {
  __m256d b_lo  = _mm256_permute2f128_pd( b, b, 0x00 );
  __m256d b_hi  = _mm256_permute2f128_pd( b, b, 0x11 );
  __m256d b0303 = _mm256_blend_pd( b_lo, b_hi, 0xA );
  __m256d a1032 = _mm256_permute_pd( a, 0x5 );
  __m256d b2121 = _mm256_blend_pd( b_hi, b_lo, 0xA );
  return _mm256_add_pd( _mm256_mul_pd( a, b0303 ), _mm256_mul_pd( a1032, b2121 ) );
}

inline __m256d mat2_adj_mul( __m256d a, __m256d b ) {
  __m256d a2301 = _mm256_permute2f128_pd( a, a, 0x01 );
  __m256d a3300 = _mm256_permute_pd( a2301, 0x3 );
  __m256d a1122 = _mm256_permute_pd( a, 0x3 );
  __m256d b2301 = _mm256_permute2f128_pd( b, b, 0x01 );
  return _mm256_sub_pd( _mm256_mul_pd( a3300, b ), _mm256_mul_pd( a1122, b2301 ) );
}

inline __m256d mat2_mul_adj( __m256d a, __m256d b ) {
  __m256d b1032    = _mm256_permute_pd( b, 0x5 );
  __m256d b1032_lo = _mm256_permute2f128_pd( b1032, b1032, 0x00 );
  __m256d b1032_hi = _mm256_permute2f128_pd( b1032, b1032, 0x11 );
  __m256d b3030    = _mm256_blend_pd( b1032_hi, b1032_lo, 0xA );
  __m256d a1032    = _mm256_permute_pd( a, 0x5 );
  __m256d b_lo     = _mm256_permute2f128_pd( b, b, 0x00 );
  __m256d b_hi     = _mm256_permute2f128_pd( b, b, 0x11 );
  __m256d b2121    = _mm256_blend_pd( b_hi, b_lo, 0xA );
  return _mm256_sub_pd( _mm256_mul_pd( a, b3030 ), _mm256_mul_pd( a1032, b2121 ) );
}

inline M inv_block( const M &M_ ) {
  __m256d r0       = M_.r[0];
  __m256d r1       = M_.r[1];
  __m256d r2       = M_.r[2];
  __m256d r3       = M_.r[3];
  __m256d A        = _mm256_permute2f128_pd( r0, r1, 0x20 );
  __m256d B        = _mm256_permute2f128_pd( r0, r1, 0x31 );
  __m256d C        = _mm256_permute2f128_pd( r2, r3, 0x20 );
  __m256d D        = _mm256_permute2f128_pd( r2, r3, 0x31 );
  __m256d r02_even = _mm256_unpacklo_pd( r0, r2 );
  __m256d r13_odd  = _mm256_unpackhi_pd( r1, r3 );
  __m256d r02_odd  = _mm256_unpackhi_pd( r0, r2 );
  __m256d r13_even = _mm256_unpacklo_pd( r1, r3 );
  __m256d det_sub =
    _mm256_sub_pd( _mm256_mul_pd( r02_even, r13_odd ), _mm256_mul_pd( r02_odd, r13_even ) );
#if defined( __AVX2__ )
  __m256d det_a = _mm256_permute4x64_pd( det_sub, 0x00 );
  __m256d det_c = _mm256_permute4x64_pd( det_sub, 0x55 );
  __m256d det_b = _mm256_permute4x64_pd( det_sub, 0xAA );
  __m256d det_d = _mm256_permute4x64_pd( det_sub, 0xFF );
#else
  __m256d det_lo = _mm256_permute2f128_pd( det_sub, det_sub, 0x00 );
  __m256d det_hi = _mm256_permute2f128_pd( det_sub, det_sub, 0x11 );
  __m256d det_a  = _mm256_permute_pd( det_lo, 0x0 );
  __m256d det_c  = _mm256_permute_pd( det_lo, 0xF );
  __m256d det_b  = _mm256_permute_pd( det_hi, 0x0 );
  __m256d det_d  = _mm256_permute_pd( det_hi, 0xF );
#endif
  __m256d d_c      = mat2_adj_mul( D, C );
  __m256d a_b      = mat2_adj_mul( A, B );
  __m256d x        = _mm256_sub_pd( _mm256_mul_pd( det_d, A ), mat2_mul( B, d_c ) );
  __m256d y        = _mm256_sub_pd( _mm256_mul_pd( det_b, C ), mat2_mul_adj( D, a_b ) );
  __m256d z        = _mm256_sub_pd( _mm256_mul_pd( det_c, B ), mat2_mul_adj( A, d_c ) );
  __m256d w        = _mm256_sub_pd( _mm256_mul_pd( det_a, D ), mat2_mul( C, a_b ) );
  __m256d xz_hi    = _mm256_permute2f128_pd( x, z, 0x31 );
  __m256d x3x2z3z2 = _mm256_permute_pd( xz_hi, 0x5 );
  __m256d signs    = _mm256_setr_pd( 1.0, -1.0, 1.0, -1.0 );
  __m256d t        = _mm256_mul_pd( r0, _mm256_mul_pd( x3x2z3z2, signs ) );
  t                = _mm256_hadd_pd( t, t );
  __m256d det_m    = _mm256_add_pd( t, _mm256_permute2f128_pd( t, t, 0x01 ) );
  __m256d rdet     = _mm256_div_pd( _mm256_setr_pd( 1.0, -1.0, -1.0, 1.0 ), det_m );
  x                = _mm256_mul_pd( x, rdet );
  y                = _mm256_mul_pd( y, rdet );
  z                = _mm256_mul_pd( z, rdet );
  w                = _mm256_mul_pd( w, rdet );
  __m256d xy_hi    = _mm256_permute2f128_pd( x, y, 0x31 );
  __m256d xy_lo    = _mm256_permute2f128_pd( x, y, 0x20 );
  __m256d zw_hi    = _mm256_permute2f128_pd( z, w, 0x31 );
  __m256d zw_lo    = _mm256_permute2f128_pd( z, w, 0x20 );
  M       r;
  r.r[0] = _mm256_shuffle_pd( xy_hi, xy_lo, 0xF );
  r.r[1] = _mm256_shuffle_pd( xy_hi, xy_lo, 0x0 );
  r.r[2] = _mm256_shuffle_pd( zw_hi, zw_lo, 0xF );
  r.r[3] = _mm256_shuffle_pd( zw_hi, zw_lo, 0x0 );
  return r;
}

// ---------------------------------------------------------------------------------------------
// x2: the sse code (src/vecmath/sse/mat4_sse.inl) on the 128-bit halves of the rows.

inline __m128d lo( const __m256d &x ) { return _mm256_castpd256_pd128( x ); }
inline __m128d hi( const __m256d &x ) { return _mm256_extractf128_pd( x, 1 ); }
inline __m128d swap( const __m128d &x ) { return _mm_shuffle_pd( x, x, 0x1 ); }

struct cof_x2 {
  __m128d t01_sw, t23_sw, t45_sw, dxy, dzw;
};

inline cof_x2 first_cofactors_x2(
  __m128d bf, __m128d jn, __m128d cg, __m128d ko, __m128d dh, __m128d lp
) {
  __m128d t01 = _mm_sub_pd( _mm_mul_pd( ko, dh ), _mm_mul_pd( cg, lp ) );
  __m128d t23 = _mm_sub_pd( _mm_mul_pd( bf, ko ), _mm_mul_pd( jn, cg ) );
  __m128d t45 = _mm_sub_pd( _mm_mul_pd( jn, dh ), _mm_mul_pd( bf, lp ) );
  cof_x2  c;
  c.t01_sw = swap( t01 );
  c.t23_sw = swap( t23 );
  c.t45_sw = swap( t45 );
  c.dxy    = _mm_sub_pd( _mm_mul_pd( jn, c.t01_sw ), _mm_mul_pd( lp, c.t23_sw ) );
  c.dxy    = _mm_sub_pd( c.dxy, _mm_mul_pd( ko, c.t45_sw ) );
  c.dzw    = _mm_add_pd( _mm_mul_pd( dh, c.t23_sw ), _mm_mul_pd( cg, c.t45_sw ) );
  c.dzw    = _mm_sub_pd( c.dzw, _mm_mul_pd( bf, c.t01_sw ) );
  return c;
}

inline double det_x2( const M &m ) {
  cof_x2 c = first_cofactors_x2(
    lo( m.r[1] ), hi( m.r[1] ), lo( m.r[2] ), hi( m.r[2] ), lo( m.r[3] ), hi( m.r[3] )
  );
  return _mm_cvtsd_f64(
    sum4_sd( _mm_mul_pd( lo( m.r[0] ), c.dxy ), _mm_mul_pd( hi( m.r[0] ), c.dzw ) )
  );
}

inline M inv_x2( const M &m ) {
  __m128d ae = lo( m.r[0] ), im = hi( m.r[0] );
  __m128d bf = lo( m.r[1] ), jn = hi( m.r[1] );
  __m128d cg = lo( m.r[2] ), ko = hi( m.r[2] );
  __m128d dh = lo( m.r[3] ), lp = hi( m.r[3] );
  cof_x2  c  = first_cofactors_x2( bf, jn, cg, ko, dh, lp );
  __m128d d  = sum4_sd( _mm_mul_pd( ae, c.dxy ), _mm_mul_pd( im, c.dzw ) );
  d          = _mm_div_sd( _mm_set_sd( 1.0 ), d );
  __m128d di = _mm_unpacklo_pd( d, d );

  __m128d u01_sw = swap( _mm_sub_pd( _mm_mul_pd( im, bf ), _mm_mul_pd( ae, jn ) ) );
  __m128d u23_sw = swap( _mm_sub_pd( _mm_mul_pd( im, dh ), _mm_mul_pd( ae, lp ) ) );
  __m128d u45_sw = swap( _mm_sub_pd( _mm_mul_pd( im, cg ), _mm_mul_pd( ae, ko ) ) );

  __m128d c2xy = _mm_sub_pd( _mm_mul_pd( lp, u01_sw ), _mm_mul_pd( jn, u23_sw ) );
  c2xy         = _mm_add_pd( c2xy, _mm_mul_pd( im, c.t45_sw ) );
  __m128d c2zw = _mm_sub_pd( _mm_mul_pd( bf, u23_sw ), _mm_mul_pd( dh, u01_sw ) );
  c2zw         = _mm_sub_pd( c2zw, _mm_mul_pd( ae, c.t45_sw ) );
  __m128d c3xy = _mm_sub_pd( _mm_mul_pd( jn, u45_sw ), _mm_mul_pd( ko, u01_sw ) );
  c3xy         = _mm_add_pd( c3xy, _mm_mul_pd( im, c.t23_sw ) );
  __m128d c3zw = _mm_sub_pd( _mm_mul_pd( cg, u01_sw ), _mm_mul_pd( bf, u45_sw ) );
  c3zw         = _mm_sub_pd( c3zw, _mm_mul_pd( ae, c.t23_sw ) );
  __m128d c1xy = _mm_sub_pd( _mm_mul_pd( ko, u23_sw ), _mm_mul_pd( lp, u45_sw ) );
  c1xy         = _mm_sub_pd( c1xy, _mm_mul_pd( im, c.t01_sw ) );
  __m128d c1zw = _mm_sub_pd( _mm_mul_pd( dh, u45_sw ), _mm_mul_pd( cg, u23_sw ) );
  c1zw         = _mm_add_pd( c1zw, _mm_mul_pd( ae, c.t01_sw ) );

  M r;
  r.r[0] = _mm256_set_m128d(
    _mm_mul_pd( _mm_unpacklo_pd( c2xy, c3xy ), di ),
    _mm_mul_pd( _mm_unpacklo_pd( c.dxy, c1xy ), di )
  );
  r.r[1] = _mm256_set_m128d(
    _mm_mul_pd( _mm_unpackhi_pd( c2xy, c3xy ), di ),
    _mm_mul_pd( _mm_unpackhi_pd( c.dxy, c1xy ), di )
  );
  r.r[2] = _mm256_set_m128d(
    _mm_mul_pd( _mm_unpacklo_pd( c2zw, c3zw ), di ),
    _mm_mul_pd( _mm_unpacklo_pd( c.dzw, c1zw ), di )
  );
  r.r[3] = _mm256_set_m128d(
    _mm_mul_pd( _mm_unpackhi_pd( c2zw, c3zw ), di ),
    _mm_mul_pd( _mm_unpackhi_pd( c.dzw, c1zw ), di )
  );
  return r;
}

// ---------------------------------------------------------------------------------------------
// y: the same formulas four to a ymm register. A minus sign moved onto a factor (x - y z as
// x + ( -y ) z) gives the same bits: ( -y ) z = -( y z ) exactly, and x + ( -w ) = x - w.
// AVX instructions only, so the one version serves the avx, v3 and v4 levels.

struct cof_y {
  __m256d t3210;            // [ t1 t0 t3 t2 ]
  __m256d t3254;            // [ t3 t2 t5 t4 ]
  __m256d kobf, lpcg, kodh; // rows' halves reused by inverse
  __m256d d;                // [ dx dy dz dw ]
};

inline cof_y first_cofactors_y( const M &m ) {
  const __m256d &r1 = m.r[1], &r2 = m.r[2], &r3 = m.r[3];
  cof_y          c;
  c.kobf       = _mm256_permute2f128_pd( r2, r1, 0x21 ); // [ k o b f ]
  __m256d dhko = _mm256_permute2f128_pd( r3, r2, 0x30 ); // [ d h k o ]
  __m256d cgjn = _mm256_blend_pd( r2, r1, 0xC );         // [ c g j n ]
  c.lpcg       = _mm256_permute2f128_pd( r3, r2, 0x21 ); // [ l p c g ]
  c.kodh       = _mm256_permute2f128_pd( r2, r3, 0x21 ); // [ k o d h ]
  __m256d jnbf = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ j n b f ]
  __m256d cglp = _mm256_blend_pd( r2, r3, 0xC );         // [ c g l p ]
  // [ t0 t1 t2 t3 ] and [ t2 t3 t4 t5 ]
  __m256d t0123 = _mm256_sub_pd( _mm256_mul_pd( c.kobf, dhko ), _mm256_mul_pd( cgjn, c.lpcg ) );
  __m256d t2345 = _mm256_sub_pd( _mm256_mul_pd( r1, c.kodh ), _mm256_mul_pd( jnbf, cglp ) );
  c.t3210       = _mm256_permute_pd( t0123, 0x5 );                  // [ t1 t0 t3 t2 ]
  c.t3254       = _mm256_permute_pd( t2345, 0x5 );                  // [ t3 t2 t5 t4 ]
  __m256d t5410 = _mm256_permute2f128_pd( c.t3254, c.t3210, 0x21 ); // [ t5 t4 t1 t0 ]
  __m256d jndh  = _mm256_permute2f128_pd( r1, r3, 0x21 );           // [ j n d h ]
  __m256d nlpcg = _mm256_xor_pd( c.lpcg, _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 ) ); // [ -l -p c g ]
  // dx = ( j t1 - l t3 ) - k t5, dy = ( n t0 - p t2 ) - o t4,
  // dz = ( d t3 + c t5 ) - b t1, dw = ( h t2 + g t4 ) - f t0
  c.d = _mm256_add_pd( _mm256_mul_pd( jndh, c.t3210 ), _mm256_mul_pd( nlpcg, c.t3254 ) );
  c.d = _mm256_sub_pd( c.d, _mm256_mul_pd( c.kobf, t5410 ) );
  return c;
}

inline double det_y( const M &m ) {
  cof_y c = first_cofactors_y( m );
  return _mm_cvtsd_f64( sum4_sd( _mm256_mul_pd( m.r[0], c.d ) ) );
}

inline M inv_y( const M &m ) {
  const __m256d &r0 = m.r[0], &r1 = m.r[1], &r2 = m.r[2], &r3 = m.r[3];
  cof_y          c = first_cofactors_y( m );
  __m128d        d = sum4_sd( _mm256_mul_pd( r0, c.d ) );
  d                = _mm_div_sd( _mm_set_sd( 1.0 ), d );
  d                = _mm_unpacklo_pd( d, d );
  __m256d di       = _mm256_insertf128_pd( _mm256_castpd128_pd256( d ), d, 1 );

  // [ u0 u1 u2 u3 ] and [ u4 u5 . . ]
  __m256d imim  = _mm256_permute2f128_pd( r0, r0, 0x11 ); // [ i m i m ]
  __m256d aeae  = _mm256_permute2f128_pd( r0, r0, 0x00 ); // [ a e a e ]
  __m256d bfdh  = _mm256_permute2f128_pd( r1, r3, 0x20 ); // [ b f d h ]
  __m256d jnlp  = _mm256_permute2f128_pd( r1, r3, 0x31 ); // [ j n l p ]
  __m256d u0123 = _mm256_sub_pd( _mm256_mul_pd( imim, bfdh ), _mm256_mul_pd( aeae, jnlp ) );
  __m256d u45   = _mm256_sub_pd( _mm256_mul_pd( imim, r2 ), _mm256_mul_pd( aeae, c.kodh ) );
  __m256d u1032 = _mm256_permute_pd( u0123, 0x5 );                  // [ u1 u0 u3 u2 ]
  __m256d u54   = _mm256_permute_pd( u45, 0x5 );                    // [ u5 u4 . . ]
  __m256d u3210 = _mm256_permute2f128_pd( u1032, u1032, 0x01 );     // [ u3 u2 u1 u0 ]
  __m256d u5410 = _mm256_permute2f128_pd( u54, u1032, 0x20 );       // [ u5 u4 u1 u0 ]
  __m256d u1054 = _mm256_permute2f128_pd( u1032, u54, 0x20 );       // [ u1 u0 u5 u4 ]
  __m256d u3254 = _mm256_permute2f128_pd( u1032, u54, 0x21 );       // [ u3 u2 u5 u4 ]
  __m256d u5432 = _mm256_permute2f128_pd( u54, u1032, 0x30 );       // [ u5 u4 u3 u2 ]
  __m256d t5454 = _mm256_permute2f128_pd( c.t3254, c.t3254, 0x11 ); // [ t5 t4 t5 t4 ]
  __m256d t3232 = _mm256_permute2f128_pd( c.t3254, c.t3254, 0x00 ); // [ t3 t2 t3 t2 ]
  __m256d t1010 = _mm256_permute2f128_pd( c.t3210, c.t3210, 0x00 ); // [ t1 t0 t1 t0 ]

  __m256d lpbf   = _mm256_permute2f128_pd( r3, r1, 0x21 );                        // [ l p b f ]
  __m256d jndh   = _mm256_permute2f128_pd( r1, r3, 0x21 );                        // [ j n d h ]
  __m256d jncg   = _mm256_permute2f128_pd( r1, r2, 0x21 );                        // [ j n c g ]
  __m256d imae   = _mm256_permute2f128_pd( r0, r0, 0x01 );                        // [ i m a e ]
  __m256d im_nae = _mm256_xor_pd( imae, _mm256_setr_pd( 0.0, 0.0, -0.0, -0.0 ) ); // [ i m -a -e ]
  __m256d nim_ae = _mm256_xor_pd( imae, _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 ) ); // [ -i -m a e ]

  // c2x = ( l u1 - j u3 ) + i t5, c2y = ( p u0 - n u2 ) + m t4,
  // c2z = ( b u3 - d u1 ) - a t5, c2w = ( f u2 - h u0 ) - e t4
  __m256d c2 = _mm256_sub_pd( _mm256_mul_pd( lpbf, u1032 ), _mm256_mul_pd( jndh, u3210 ) );
  c2         = _mm256_add_pd( c2, _mm256_mul_pd( im_nae, t5454 ) );
  // c3x = ( j u5 - k u1 ) + i t3, c3y = ( n u4 - o u0 ) + m t2,
  // c3z = ( c u1 - b u5 ) - a t3, c3w = ( g u0 - f u4 ) - e t2
  __m256d c3 = _mm256_sub_pd( _mm256_mul_pd( jncg, u5410 ), _mm256_mul_pd( c.kobf, u1054 ) );
  c3         = _mm256_add_pd( c3, _mm256_mul_pd( im_nae, t3232 ) );
  // c1x = ( k u3 - l u5 ) - i t1, c1y = ( o u2 - p u4 ) - m t0,
  // c1z = ( d u5 - c u3 ) + a t1, c1w = ( h u4 - g u2 ) + e t0
  __m256d c1 = _mm256_sub_pd( _mm256_mul_pd( c.kodh, u3254 ), _mm256_mul_pd( c.lpcg, u5432 ) );
  c1         = _mm256_add_pd( c1, _mm256_mul_pd( nim_ae, t1010 ) );

  // Row k of the inverse is [ c0k c1k c2k c3k ] / det: a transpose of c0 = d, c1, c2, c3.
  __m256d c0 = _mm256_mul_pd( c.d, di );
  c1         = _mm256_mul_pd( c1, di );
  c2         = _mm256_mul_pd( c2, di );
  c3         = _mm256_mul_pd( c3, di );
  __m256d e0 = _mm256_unpacklo_pd( c0, c1 ); // [ c0x c1x c0z c1z ]
  __m256d e1 = _mm256_unpacklo_pd( c2, c3 ); // [ c2x c3x c2z c3z ]
  __m256d o0 = _mm256_unpackhi_pd( c0, c1 ); // [ c0y c1y c0w c1w ]
  __m256d o1 = _mm256_unpackhi_pd( c2, c3 ); // [ c2y c3y c2w c3w ]
  M       r;
  r.r[0] = _mm256_permute2f128_pd( e0, e1, 0x20 );
  r.r[1] = _mm256_permute2f128_pd( o0, o1, 0x20 );
  r.r[2] = _mm256_permute2f128_pd( e0, e1, 0x31 );
  r.r[3] = _mm256_permute2f128_pd( o0, o1, 0x31 );
  return r;
}
