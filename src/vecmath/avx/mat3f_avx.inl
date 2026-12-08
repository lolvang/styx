#pragma once

// mat3f from the avx level up: rows 0 and 1 in one ymm, [ r0 | r1 ], row 2 in an xmm below v4,
// the whole matrix in one zmm at v4 (avx::mat3f_regs), w +0 in every row. Every operation that
// writes a matrix stores it whole, as the whole-matrix loads read it
// (avx/helpers/mat3f_avx_helpers.inl says why); determinant, m * v, v * m and, below v4, transpose
// and inverse read rows with 16-byte loads inside it. At v4 transpose and inverse (and m * v on
// MSVC) work on the whole matrix in its zmm: MSVC keeps a mat3f value in a zmm, and every row read
// was a vextractf32x4 (chains, MSVC v4: polar decomposition 19.1 -> 11.1 ns, normal matrix
// 6.3 -> 4.2; clang polar 14.7 -> 9.7). A row written through operator()( n ) is a
// 16-byte store: correct, but the next whole-matrix load waits for it. Same bits as
// sse/mat3f_sse.inl.

#include "helpers/mat3f_avx_helpers.inl"

namespace styx {

  inline mat3f::mat3f( fp32 s ) {
    avx::m3f_store( *this, _mm256_setr_ps( s, s, s, 0, s, s, s, 0 ), _mm_setr_ps( s, s, s, 0 ) );
  }

  // clang-format off
  inline mat3f::mat3f(
    fp32 m00, fp32 m01, fp32 m02,
    fp32 m10, fp32 m11, fp32 m12,
    fp32 m20, fp32 m21, fp32 m22
  ) {
    avx::m3f_store( *this, _mm256_setr_ps(
      m00, m01, m02, 0,
      m10, m11, m12, 0
    ), _mm_setr_ps(
      m20, m21, m22, 0
    ) );
  }
  // clang-format on

  inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
    __m256 r01 = _mm256_and_ps( avx::m3f_from_rows( r0.s, r1.s ), avx::m3f_mask_xyz() );
    avx::m3f_store( *this, r01, helpers::keep_xyz_ps( r2.s ) );
  }

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    __m256 r01 = _mm256_and_ps( avx::m3f_from_rows( r0, r1 ), avx::m3f_mask_xyz() );
    avx::m3f_store( *this, r01, helpers::keep_xyz_ps( r2 ) );
  }

  // Each element rounded from double, as ( fp32 ) does.
  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    __m256 r01 = avx::m3f_from_rows( _mm256_cvtpd_ps( r0.s ), _mm256_cvtpd_ps( r1.s ) );
    avx::m3f_store(
      *this, _mm256_and_ps( r01, avx::m3f_mask_xyz() ),
      helpers::keep_xyz_ps( _mm256_cvtpd_ps( r2.s ) )
    );
  }

  // Copies are written as every other mat3f: without this, MSVC copies a mat3f as three 16-byte
  // moves, and the next whole-matrix load waits (benchmarks/mixed: a * b of a copied input, 1.06
  // against 3.83 ns).
  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    avx::m3f_store( *this, avx::m3f_load( o ) );
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    avx::m3f_store( *this, avx::m3f_load( o ) );
    return *this;
  }

  // Whole matrix: w and the padding are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f &mat3f::operator+=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_add( avx::m3f_load( *this ), avx::m3f_load( o ) ) );
    return *this;
  }

  inline mat3f &mat3f::operator-=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_sub( avx::m3f_load( *this ), avx::m3f_load( o ) ) );
    return *this;
  }

  // avx::m3f_product computes every row before anything is stored, so a *= a works.
  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    avx::m3f_store( *this, avx::m3f_product( *this, o ) );
    return *this;
  }

  // Whole matrix times or over s, w and the padding cleared to +0.
  inline mat3f &mat3f::operator*=( fp32 o ) {
    avx::mat3f_regs r = avx::m3f_mul( avx::m3f_load( *this ), avx::m3f_set1( o ) );
    avx::m3f_store( *this, avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
    return *this;
  }

  inline mat3f &mat3f::operator/=( fp32 o ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( *this ), avx::m3f_set1( o ) );
    avx::m3f_store( *this, avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
    return *this;
  }

  inline vec3f mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }

  inline void mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32 mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    return avx::m3f_result( _mm256_setr_ps( 1, 0, 0, 0, 0, 1, 0, 0 ), _mm_setr_ps( 0, 0, 1, 0 ) );
  }

  // All four lanes of every row, as the scalar version (w is +0 in both); NaN compares unequal.
  inline bool operator==( const mat3f &a, const mat3f &b ) {
    __m128 e0 = _mm_cmpeq_ps( a._r[0].s, b._r[0].s );
    __m128 e1 = _mm_cmpeq_ps( a._r[1].s, b._r[1].s );
    __m128 e2 = _mm_cmpeq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_and_ps( _mm_and_ps( e0, e1 ), e2 ) ) == 0xF;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    __m128 n0 = _mm_cmpneq_ps( a._r[0].s, b._r[0].s );
    __m128 n1 = _mm_cmpneq_ps( a._r[1].s, b._r[1].s );
    __m128 n2 = _mm_cmpneq_ps( a._r[2].s, b._r[2].s );
    return _mm_movemask_ps( _mm_or_ps( _mm_or_ps( n0, n1 ), n2 ) ) != 0;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x, y and z only: w stays +0.
  inline mat3f operator-( const mat3f &m ) {
    return avx::m3f_result( avx::m3f_xor( avx::m3f_load( m ), avx::m3f_signs_xyz() ) );
  }

  // Whole matrix: w and the padding are +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_add( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_sub( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_product( a, b ) );
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.s = avx::mat3f_row( v.s, m );
    return r;
  }

#if defined( VECMATH_HAS_AVX512 ) && defined( _MSC_VER ) && !defined( __clang__ )
  // MSVC: as the FMA version below, with the columns from one vpermps of the whole matrix: reading
  // the rows one by one made MSVC extract them from the zmm it keeps a mat3f in (vextractf32x4),
  // and the shuffles of the 4x4 transpose came on top. clang reads the rows well, and the vpermps
  // made its m * v alone 1.5x slower (0.44 -> 0.65 ns), so it keeps the FMA version.
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    __m512  t   = _mm512_permutexvar_ps( idx, avx::m3f_load( m ).z ); // [ c0 | c1 | c2 | 0 ]
    __m128  c0  = _mm512_castps512_ps128( t );
    __m128  c1  = _mm512_extractf32x4_ps( t, 1 );
    __m128  c2  = _mm512_extractf32x4_ps( t, 2 );
    __m128  x   = _mm_broadcast_ss( &v.a[0] );
    __m128  y   = _mm_broadcast_ss( &v.a[1] );
    __m128  zz  = _mm_broadcast_ss( &v.a[2] );
    __m128  sum = _mm_fmadd_ps( c0, x, _mm_mul_ps( c1, y ) );
    sum         = _mm_fmadd_ps( c2, zz, sum );
    vec3f r;
    r.s = _mm_and_ps( sum, helpers::mask_xyz_ps() ); // w = +0
    return r;
  }
#elif defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].z, v.z, fmadd( m[i].x, v.x, m[i].y v.y ) ), as in the scalar
  // version: transpose m (with a zero fourth row) and multiply-add its columns by the elements of v
  // broadcast from memory, the same shuffles as transposing the products. w is 0 * v.x .., -0 or
  // NaN for negative or infinite elements, so it is cleared to +0.
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    __m128 c0   = _mm_movelh_ps( m01l, m2l );              // [ m00 m10 m20 0 ]
    __m128 c1   = _mm_movehl_ps( m2l, m01l );              // [ m01 m11 m21 0 ]
    __m128 c2   = _mm_movelh_ps( m01h, m2h );              // [ m02 m12 m22 0 ]
    __m128 x    = _mm_broadcast_ss( &v.a[0] );             // [ v0 v0 v0 v0 ]
    __m128 y    = _mm_broadcast_ss( &v.a[1] );             // [ v1 v1 v1 v1 ]
    __m128 z    = _mm_broadcast_ss( &v.a[2] );             // [ v2 v2 v2 v2 ]
    __m128 sum  = _mm_fmadd_ps( c0, x, _mm_mul_ps( c1, y ) );
    sum         = _mm_fmadd_ps( c2, z, sum );
    __m128 mask = helpers::mask_xyz_ps();
    vec3f  r;
    r.s = _mm_and_ps( sum, mask ); // w = +0
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    __m128 zero = _mm_setzero_ps();
    __m128 p0   = _mm_mul_ps( m._r[0].s, v.s ); // [ p0x p0y p0z 0 ]
    __m128 p1   = _mm_mul_ps( m._r[1].s, v.s ); // [ p1x p1y p1z 0 ]
    __m128 p2   = _mm_mul_ps( m._r[2].s, v.s ); // [ p2x p2y p2z 0 ]
    __m128 p01l = _mm_unpacklo_ps( p0, p1 );    // [ p0x p1x p0y p1y ]
    __m128 p01h = _mm_unpackhi_ps( p0, p1 );    // [ p0z p1z 0 0 ]
    __m128 p2l  = _mm_unpacklo_ps( p2, zero );  // [ p2x 0 p2y 0 ]
    __m128 p2h  = _mm_unpackhi_ps( p2, zero );  // [ p2z 0 0 0 ]
    __m128 x    = _mm_movelh_ps( p01l, p2l );   // [ p0x p1x p2x 0 ]
    __m128 y    = _mm_movehl_ps( p2l, p01l );   // [ p0y p1y p2y 0 ]
    __m128 z    = _mm_movelh_ps( p01h, p2h );   // [ p0z p1z p2z 0 ]
    vec3f  r;
    r.s = _mm_add_ps( _mm_add_ps( x, y ), z ); // ( x + y ) + z
    return r;
  }
#endif

  // Whole matrix times or over s, or over b (each element as in the scalar version), w and the
  // padding cleared.
  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    avx::mat3f_regs r = avx::m3f_mul( avx::m3f_load( m ), avx::m3f_set1( v ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( a ), avx::m3f_load( b ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    avx::mat3f_regs r = avx::m3f_div( avx::m3f_load( m ), avx::m3f_set1( s ) );
    return avx::m3f_result( avx::m3f_and( r, avx::m3f_mask_xyz_regs() ) );
  }

#if defined( VECMATH_HAS_AVX512 )
  // One vpermps on the whole matrix: w and the padding come from +0 lanes.
  inline mat3f transpose( const mat3f &m ) {
    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    return avx::m3f_result( avx::m3f_regs_z( _mm512_permutexvar_ps( idx, avx::m3f_load( m ).z ) ) );
  }
#else
  // The rows with a zero fourth row, transposed as a 4x4.
  inline mat3f transpose( const mat3f &m ) {
    __m128 zero = _mm_setzero_ps();
    __m128 m01l = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // [ m00 m10 m01 m11 ]
    __m128 m01h = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // [ m02 m12 0 0 ]
    __m128 m2l  = _mm_unpacklo_ps( m._r[2].s, zero );      // [ m20 0 m21 0 ]
    __m128 m2h  = _mm_unpackhi_ps( m._r[2].s, zero );      // [ m22 0 0 0 ]
    __m128 t0   = _mm_movelh_ps( m01l, m2l );              // [ m00 m10 m20 0 ]
    __m128 t1   = _mm_movehl_ps( m2l, m01l );              // [ m01 m11 m21 0 ]
    __m128 t2   = _mm_movelh_ps( m01h, m2h );              // [ m02 m12 m22 0 ]
    return avx::m3f_result( avx::m3f_from_rows( t0, t1 ), t2 );
  }
#endif

  // The scalar version's chain, with rows [ a b c ] [ d e f ] [ g h i ]:
  //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
  // added in the same order (with FMA each product fused into the sum, the first into ( b f ) g).
  // The six products of two elements are made two at a time in lanes 0 and 1; the sum is serial,
  // in lane 0.
  inline fp32 determinant( const mat3f &m ) {
    __m128 r0 = m._r[0].s;                                           // [ a b .. ]
    __m128 r1 = m._r[1].s;                                           // [ d e .. ]
    __m128 r2 = m._r[2].s;                                           // [ g h .. ]
    __m128 ed = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ e d .. ]
    __m128 ba = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ b a .. ]
    __m128 hg = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ h g .. ]
    __m128 cc = _mm_set1_ps( m._r[0].z );                            // [ c c .. ]
    __m128 ff = _mm_set1_ps( m._r[1].z );                            // [ f f .. ]
    __m128 ii = _mm_set1_ps( m._r[2].z );                            // [ i i .. ]
    __m128 pa = _mm_mul_ps( r0, ed );                                // [ ae bd .. ]
    __m128 pb = _mm_mul_ps( cc, r1 );                                // [ cd ce .. ]
    __m128 pc = _mm_mul_ps( ba, ff );                                // [ bf af .. ]
    __m128 qc = _mm_mul_ps( pc, r2 );                                // [ bfg afh .. ]
#if defined( VECMATH_HAS_FMA )
    __m128 pa1 = _mm_shuffle_ps( pa, pa, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ bd .. ]
    __m128 pb1 = _mm_shuffle_ps( pb, pb, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ ce .. ]
    __m128 pc1 = _mm_shuffle_ps( pc, pc, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ af .. ]
    __m128 s   = _mm_fmadd_ss( pa, ii, qc );                          // ae i + bfg
    s          = _mm_fmadd_ss( pb, hg, s );                           // + cd h
    s          = _mm_fnmadd_ss( pb1, r2, s );                         // - ce g
    s          = _mm_fnmadd_ss( pa1, ii, s );                         // - bd i
    s          = _mm_fnmadd_ss( pc1, hg, s );                         // - af h
#else
    __m128 qa  = _mm_mul_ps( pa, ii );                                // [ aei bdi .. ]
    __m128 qb  = _mm_mul_ps( pb, hg );                                // [ cdh ceg .. ]
    __m128 qa1 = _mm_shuffle_ps( qa, qa, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ bdi .. ]
    __m128 qb1 = _mm_shuffle_ps( qb, qb, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ ceg .. ]
    __m128 qc1 = _mm_shuffle_ps( qc, qc, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ afh .. ]
    __m128 s   = _mm_add_ss( qa, qc );                                // aei + bfg
    s          = _mm_add_ss( qb, s );                                 // cdh + ..
    s          = _mm_sub_ss( s, qb1 );                                // - ceg
    s          = _mm_sub_ss( s, qa1 );                                // - bdi
    s          = _mm_sub_ss( s, qc1 );                                // - afh
#endif
    return _mm_cvtss_f32( s );
  }

  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version, with FMA fused as its dot and cross (det = fmadd( c0x, m00, c1x m10 ) +
  // c2x m20, rot2( a ) b - a rot2( b ) = fmsub( rot2( a ), b, a rot2( b ) )). With
  // rot2( x ) = [ x2 x0 x1 ]:
  //   cross( a, b ) = rot2( rot2( a ) b - a rot2( b ) )
  // Lane 3 of c0..c2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. Rows 0 and 1 are divided in one ymm, as they are stored: with three xmm divisions
  // MSVC put the insert for the store between them, 5% slower (explorations/avx_float). aij below
  // is det times element ij of the inverse.
#if defined( VECMATH_HAS_AVX512 )
  // The same operations on the whole matrix in one zmm, the three rows at once: the neighbour rows
  // by block shuffles ([ r1 | r2 | r0 ] and [ r2 | r0 | r1 ]), rot2 within each block, the
  // determinant's products added block to block, and the transpose by one masked vpermps.
  inline mat3f inverse( const mat3f &m ) {
    __m512 z  = avx::m3f_load( m ).z;                                    // [ r0 | r1 | r2 | 0 ]
    __m512 a  = _mm512_shuffle_f32x4( z, z, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ r1 | r2 | r0 | 0 ]
    __m512 b  = _mm512_shuffle_f32x4( z, z, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ r2 | r0 | r1 | 0 ]
    __m512 ar = _mm512_permute_ps( a, _MM_SHUFFLE( 3, 1, 0, 2 ) );       // rot2 of each row
    __m512 br = _mm512_permute_ps( b, _MM_SHUFFLE( 3, 1, 0, 2 ) );
    __m512 d  = _mm512_fmsub_ps( ar, b, _mm512_mul_ps( a, br ) );  // [ d0 | d1 | d2 | 0 ]
    __m512 c  = _mm512_permute_ps( d, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ c0 | c1 | c2 | 0 ]

    __m512 p   = _mm512_mul_ps( c, z ); // [ c0 r0 | c1 r1 | c2 r2 | 0 ]
    __m512 p1  = _mm512_shuffle_f32x4( p, p, _MM_SHUFFLE( 0, 0, 0, 1 ) ); // c1 r1 in block 0
    __m512 p2  = _mm512_shuffle_f32x4( p, p, _MM_SHUFFLE( 0, 0, 0, 2 ) ); // c2 r2 in block 0
    __m512 q   = _mm512_add_ps( _mm512_fmadd_ps( c, z, p1 ), p2 );        // [ det .. ]
    __m512 det = _mm512_broadcastss_ps( _mm512_castps512_ps128( q ) );
    det        = _mm512_mask_blend_ps( 0xF888, det, _mm512_set1_ps( 1.f ) ); // 1 in w and padding

    __m512i idx = _mm512_setr_epi32( 0, 4, 8, 3, 1, 5, 9, 7, 2, 6, 10, 11, 12, 13, 14, 15 );
    __m512  t   = _mm512_maskz_permutexvar_ps( 0x0777, idx, c ); // aij, +0 in w and padding
    return avx::m3f_result( avx::m3f_regs_z( _mm512_div_ps( t, det ) ) );
  }
#else
  inline mat3f inverse( const mat3f &m ) {
    __m128 r0      = m._r[0].s;                                           // [ m00 m01 m02 0 ]
    __m128 r1      = m._r[1].s;                                           // [ m10 m11 m12 0 ]
    __m128 r2      = m._r[2].s;                                           // [ m20 m21 m22 0 ]
    __m128 r0_rot2 = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 0 ]
    __m128 r1_rot2 = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 0 ]
    __m128 r2_rot2 = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 0 ]

#if defined( VECMATH_HAS_FMA )
    __m128 d0 = _mm_fmsub_ps( r1_rot2, r2, _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_fmsub_ps( r2_rot2, r0, _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_fmsub_ps( r0_rot2, r1, _mm_mul_ps( r0, r1_rot2 ) );
#else
    __m128 d0 = _mm_sub_ps( _mm_mul_ps( r1_rot2, r2 ), _mm_mul_ps( r1, r2_rot2 ) );
    __m128 d1 = _mm_sub_ps( _mm_mul_ps( r2_rot2, r0 ), _mm_mul_ps( r2, r0_rot2 ) );
    __m128 d2 = _mm_sub_ps( _mm_mul_ps( r0_rot2, r1 ), _mm_mul_ps( r0, r1_rot2 ) );
#endif
    __m128 c0 = _mm_shuffle_ps( d0, d0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r1, r2 )
    __m128 c1 = _mm_shuffle_ps( d1, d1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r2, r0 )
    __m128 c2 = _mm_shuffle_ps( d2, d2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // cross( r0, r1 )

#if defined( VECMATH_HAS_FMA )
    __m128 q01 = _mm_fmadd_ps( c0, r0, _mm_mul_ps( c1, r1 ) );
#else
    __m128 q01 = _mm_add_ps( _mm_mul_ps( c0, r0 ), _mm_mul_ps( c1, r1 ) );
#endif
    __m128 q   = _mm_add_ps( q01, _mm_mul_ps( c2, r2 ) );           // [ det .. .. .. ]
    __m128 det = _mm_shuffle_ps( q, q, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ det det det det ]
    det        = _mm_blend_ps( det, _mm_set1_ps( 1.f ), 0x8 );      // [ det det det 1 ]

    __m128 zero = _mm_setzero_ps();
    __m128 c01l = _mm_unpacklo_ps( c0, c1 );   // [ a00 a01 a10 a11 ]
    __m128 c01h = _mm_unpackhi_ps( c0, c1 );   // [ a20 a21 .. .. ]
    __m128 c2l  = _mm_unpacklo_ps( c2, zero ); // [ a02 0 a12 0 ]
    __m128 c2h  = _mm_unpackhi_ps( c2, zero ); // [ a22 0 .. 0 ]
    __m128 a0   = _mm_movelh_ps( c01l, c2l );  // [ a00 a01 a02 0 ]
    __m128 a1   = _mm_movehl_ps( c2l, c01l );  // [ a10 a11 a12 0 ]
    __m128 a2   = _mm_movelh_ps( c01h, c2h );  // [ a20 a21 a22 0 ]
    __m256 i01  = _mm256_div_ps( avx::m3f_from_rows( a0, a1 ), avx::m3f_from_rows( det, det ) );
    return avx::m3f_result( i01, _mm_div_ps( a2, det ) );
  }
#endif

  // Whole matrix: w and the padding are +0 in both, and +0 +0 = +0.
  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    return avx::m3f_result( avx::m3f_mul( avx::m3f_load( a ), avx::m3f_load( b ) ) );
  }

} // namespace styx
