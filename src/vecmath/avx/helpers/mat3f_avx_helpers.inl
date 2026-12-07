#pragma once

// The helpers of avx/mat3f_avx.inl: a mat3f as rows 0 and 1 in one ymm, [ r0 | r1 ], and row 2 in
// an xmm below v4, and as one zmm [ r0 | r1 | r2 | padding ] at v4; w is +0 in every row, and the
// padding +0. Namespace styx::avx, not part of the API.
//
// Every operation that writes a mat3f stores it the way the whole-matrix loads read it: below v4
// rows 0 and 1 with one 32-byte store and row 2 with one 16-byte store, at v4 all 64 bytes with
// one zmm store. A load takes its data straight from a pending store only when one store wrote
// all of it: a 32-byte load of rows written by two 16-byte stores waits (explorations/avx_float:
// a * b after a negation that stored three rows, 1.96 against 5.76 ns), and so does a zmm load of
// a matrix written by a 32-byte and a 16-byte store (explorations/wide_aligned: 4-7 ns). Single
// rows, and rows 0-1, are read with narrower loads inside those stores, which don't wait.
//
// The zmm layout at v4 (explorations/wide_aligned): a + b 0.41 -> 0.21 ns, a * b 0.78 -> 0.51.
// The padding goes through the element-wise arithmetic; every writer keeps it +0 (the and-masks
// below clear it with w), so it never holds a denormal.
namespace styx {
  namespace avx {

#if defined( VECMATH_HAS_AVX512 )
    struct mat3f_regs {
      __m512 z; // [ r0 | r1 | r2 | padding ]
    };
#else
    struct mat3f_regs {
      __m256 r01; // [ r0 | r1 ]
      __m128 r2;
    };
#endif

    // Rows 0 and 1 of m (mat3f is 64-byte aligned; helpers::assume_aligned says why the intrinsic
    // is the unaligned one).
    inline __m256 m3f_load01( const mat3f &m ) {
      return _mm256_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
    }

    // The whole matrix.
    inline mat3f_regs m3f_load( const mat3f &m ) {
      mat3f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_loadu_ps( helpers::assume_aligned<64>( m._r[0].a ) );
#else
      r.r01 = m3f_load01( m );
      r.r2  = m._r[2].s;
#endif
      return r;
    }

    // r01 = [ r0 | r1 ] and r2 put together (padding +0).
    inline mat3f_regs m3f_regs_of( const __m256 &r01, const __m128 &r2 ) {
      mat3f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_insertf32x8( _mm512_castps256_ps512( r01 ), _mm256_zextps128_ps256( r2 ), 1 );
#else
      r.r01 = r01;
      r.r2  = r2;
#endif
      return r;
    }

    // Stores r into m whole.
    inline void m3f_store( mat3f &m, const mat3f_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      _mm512_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.z );
#else
      _mm256_storeu_ps( helpers::assume_aligned<64>( m._r[0].a ), r.r01 );
      _mm_store_ps( m._r[2].a, r.r2 );
#endif
    }

    // Stores r01 = [ r0 | r1 ] and r2 into m.
    inline void m3f_store( mat3f &m, const __m256 &r01, const __m128 &r2 ) {
      m3f_store( m, m3f_regs_of( r01, r2 ) );
    }

    // A new matrix stored from r, or from r01 and r2.
    inline mat3f m3f_result( const mat3f_regs &r ) {
      mat3f m;
      m3f_store( m, r );
      return m;
    }

    inline mat3f m3f_result( const __m256 &r01, const __m128 &r2 ) {
      mat3f m;
      m3f_store( m, r01, r2 );
      return m;
    }

    // Element-wise a + b, a - b, a b, a / b, a & b and a ^ b on the whole matrix, padding included.
#if defined( VECMATH_HAS_AVX512 )
    inline mat3f_regs m3f_regs_z( const __m512 &z ) {
      mat3f_regs r;
      r.z = z;
      return r;
    }

    inline mat3f_regs m3f_add( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_add_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_sub( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_sub_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_mul( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_mul_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_div( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_div_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_and( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_and_ps( a.z, b.z ) );
    }
    inline mat3f_regs m3f_xor( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_z( _mm512_xor_ps( a.z, b.z ) );
    }

    // s in every element.
    inline mat3f_regs m3f_set1( fp32 s ) { return m3f_regs_z( _mm512_set1_ps( s ) ); }

    // All ones in x, y and z of every row, +0 in w and the padding (and-mask).
    inline mat3f_regs m3f_mask_xyz_regs() {
      return m3f_regs_z( _mm512_castsi512_ps(
        _mm512_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0, -1, -1, -1, 0, 0, 0, 0, 0 )
      ) );
    }

    // -0 in x, y and z of every row, +0 in w and the padding (xor flips the signs).
    inline mat3f_regs m3f_signs_xyz() {
      const int s = (int)0x80000000;
      return m3f_regs_z(
        _mm512_castsi512_ps( _mm512_setr_epi32( s, s, s, 0, s, s, s, 0, s, s, s, 0, 0, 0, 0, 0 ) )
      );
    }
#else
    inline mat3f_regs m3f_regs_y( const __m256 &r01, const __m128 &r2 ) {
      mat3f_regs r;
      r.r01 = r01;
      r.r2  = r2;
      return r;
    }

    inline mat3f_regs m3f_add( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_add_ps( a.r01, b.r01 ), _mm_add_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_sub( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_sub_ps( a.r01, b.r01 ), _mm_sub_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_mul( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_mul_ps( a.r01, b.r01 ), _mm_mul_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_div( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_div_ps( a.r01, b.r01 ), _mm_div_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_and( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_and_ps( a.r01, b.r01 ), _mm_and_ps( a.r2, b.r2 ) );
    }
    inline mat3f_regs m3f_xor( const mat3f_regs &a, const mat3f_regs &b ) {
      return m3f_regs_y( _mm256_xor_ps( a.r01, b.r01 ), _mm_xor_ps( a.r2, b.r2 ) );
    }

    // s in every element.
    inline mat3f_regs m3f_set1( fp32 s ) {
      return m3f_regs_y( _mm256_set1_ps( s ), _mm_set1_ps( s ) );
    }

    // All ones in x, y and z of every row, +0 in w (and-mask).
    inline mat3f_regs m3f_mask_xyz_regs() {
      return m3f_regs_y(
        _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0 ) ),
        helpers::mask_xyz_ps()
      );
    }

    // -0 in x, y and z of every row, +0 in w (xor flips the signs).
    inline mat3f_regs m3f_signs_xyz() {
      __m128 sign = helpers::signs_xyz_ps();
      return m3f_regs_y( _mm256_set_m128( sign, sign ), sign );
    }
#endif

    // [ r0 | r1 ].
    inline __m256 m3f_from_rows( const __m128 &r0, const __m128 &r1 ) {
      return _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
    }

    // All ones in x, y and z of both rows, +0 in w (and-mask for the unused lane).
    inline __m256 m3f_mask_xyz() {
      return _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, -1, 0, -1, -1, -1, 0 ) );
    }

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN
    // for negative or infinite elements, so it is cleared to +0. Lanes below: x is [ x0 x1 x2 .. ],
    // row k of b is b[k] = [ bk0 bk1 bk2 0 ].
    inline __m128 mat3f_row( const __m128 &x, const mat3f &b ) {
      __m128 x0 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ x0 x0 x0 x0 ]
      __m128 x1 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ x1 x1 x1 x1 ]
      __m128 x2 = _mm_shuffle_ps( x, x, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ x2 x2 x2 x2 ]
#if defined( VECMATH_HAS_FMA )
      __m128 sum = _mm_fmadd_ps( x0, b._r[0].s, _mm_mul_ps( x1, b._r[1].s ) );
      sum        = _mm_fmadd_ps( x2, b._r[2].s, sum );
#else
      __m128 sum = _mm_mul_ps( x0, b._r[0].s );                    // x0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x1, b._r[1].s ) ); // + x1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
      __m128 mask = helpers::mask_xyz_ps();
      return _mm_and_ps( sum, mask ); // w = +0
    }

    // Rows 0 and 1 of a * b at once: each row of a times b as mat3f_row does, the two rows in the
    // two halves ( [ a00 x4 | a10 x4 ] times [ b0 | b0 ], and so on), 1.3-1.6 times the
    // throughput of two mat3f_row (explorations/avx_float).
    inline __m256 m3f_product01( const mat3f &a, const mat3f &b ) {
      __m256 ra = m3f_load01( a );               // [ a0 | a1 ]
      __m256 x0 = _mm256_permute_ps( ra, 0x00 ); // [ a00 x4 | a10 x4 ]
      __m256 x1 = _mm256_permute_ps( ra, 0x55 ); // [ a01 x4 | a11 x4 ]
      __m256 x2 = _mm256_permute_ps( ra, 0xAA ); // [ a02 x4 | a12 x4 ]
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
      return _mm256_and_ps( sum, m3f_mask_xyz() );
    }

#if defined( VECMATH_HAS_AVX512 )
    // a * b with all three rows of a in one zmm: each row times b as mat3f_row does, the rows in
    // the first three 128-bit blocks, the rows of b broadcast to every block from memory; w and
    // the padding cleared to +0.
    inline mat3f_regs m3f_product( const mat3f &a, const mat3f &b ) {
      __m512 ra  = m3f_load( a ).z;               // [ a0 | a1 | a2 | 0 ]
      __m512 x0  = _mm512_permute_ps( ra, 0x00 ); // [ ai0 x4 ] in block i
      __m512 x1  = _mm512_permute_ps( ra, 0x55 ); // [ ai1 x4 ]
      __m512 x2  = _mm512_permute_ps( ra, 0xAA ); // [ ai2 x4 ]
      __m512 b0  = _mm512_broadcast_f32x4( b._r[0].s );
      __m512 b1  = _mm512_broadcast_f32x4( b._r[1].s );
      __m512 b2  = _mm512_broadcast_f32x4( b._r[2].s );
      __m512 sum = _mm512_fmadd_ps( x0, b0, _mm512_mul_ps( x1, b1 ) );
      sum        = _mm512_fmadd_ps( x2, b2, sum );
      return m3f_and( m3f_regs_z( sum ), m3f_mask_xyz_regs() );
    }
#else
    // a * b: rows 0 and 1 in one ymm (m3f_product01), row 2 as mat3f_row.
    inline mat3f_regs m3f_product( const mat3f &a, const mat3f &b ) {
      return m3f_regs_of( m3f_product01( a, b ), mat3f_row( a._r[2].s, b ) );
    }
#endif

  } // namespace avx
} // namespace styx
