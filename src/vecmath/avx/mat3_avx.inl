#pragma once

namespace styx {

  // x with w cleared to +0: after an operation that turns the zero lane into -0 or NaN (0 s for
  // negative or infinite s, 0 / s, 0 / 0).
  inline __m256d mat3_xyz( const __m256d &x ) {
    return _mm256_blend_pd( x, _mm256_setzero_pd(), 0x8 );
  }

  // Lane-wise x == y (ordered: false for NaN) and x != y (unordered: true for NaN), as the scalar
  // == and !=.
  inline __m256d mat3_cmp_eq( const __m256d &x, const __m256d &y ) {
    return _mm256_cmp_pd( x, y, _CMP_EQ_OQ );
  }
  inline __m256d mat3_cmp_neq( const __m256d &x, const __m256d &y ) {
    return _mm256_cmp_pd( x, y, _CMP_NEQ_UQ );
  }

  // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element of
  // x broadcast from memory and multiplied by a whole row of b, added in the same order as the
  // scalar version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or
  // NaN for negative or infinite elements, so it is cleared to +0.
  // Lanes below: row k of b is b[k] = [ bk0 bk1 bk2 0 ].
  inline __m256d mat3_avx_row( const fp64 *x, const mat3 &b ) {
    __m256d x0 = _mm256_broadcast_sd( &x[0] ); // [ x0 x0 x0 x0 ]
    __m256d x1 = _mm256_broadcast_sd( &x[1] ); // [ x1 x1 x1 x1 ]
    __m256d x2 = _mm256_broadcast_sd( &x[2] ); // [ x2 x2 x2 x2 ]
#if defined( VECMATH_HAS_FMA )
    __m256d sum = _mm256_fmadd_pd( x0, b._r[0].s, _mm256_mul_pd( x1, b._r[1].s ) );
    sum         = _mm256_fmadd_pd( x2, b._r[2].s, sum );
#else
    __m256d sum = _mm256_mul_pd( x0, b._r[0].s );                       // x0 * b[0]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( x1, b._r[1].s ) ); // + x1 * b[1]
    sum         = _mm256_add_pd( sum, _mm256_mul_pd( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
    return _mm256_blend_pd( sum, _mm256_setzero_pd(), 0x8 ); // w = +0
  }


  // clang-format off
    inline mat3::mat3( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3::mat3(
      fp64 m00, fp64 m01, fp64 m02,
      fp64 m10, fp64 m11, fp64 m12,
      fp64 m20, fp64 m21, fp64 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3::mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3::mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].x = fp64( lane( r0, 0 ) );
    _r[0].y = fp64( lane( r0, 1 ) );
    _r[0].z = fp64( lane( r0, 2 ) );
    _r[0].w = 0;
    _r[1].x = fp64( lane( r1, 0 ) );
    _r[1].y = fp64( lane( r1, 1 ) );
    _r[1].z = fp64( lane( r1, 2 ) );
    _r[1].w = 0;
    _r[2].x = fp64( lane( r2, 0 ) );
    _r[2].y = fp64( lane( r2, 1 ) );
    _r[2].z = fp64( lane( r2, 2 ) );
    _r[2].w = 0;
  }

  inline mat3::mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].s = r0.s;
    _r[0].w = 0;
    _r[1].s = r1.s;
    _r[1].w = 0;
    _r[2].s = r2.s;
    _r[2].w = 0;
  }

  inline mat3 &mat3::operator=( const mat3 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 &mat3::operator+=( const mat3 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    return *this;
  }

  inline mat3 &mat3::operator-=( const mat3 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    return *this;
  }

  // Row i of a * b is row i of a times b (mat3_avx_row); every row is computed before any is
  // stored, so a *= a works.
  inline mat3 &mat3::operator*=( const mat3 &o ) {
    __m256d r0 = mat3_avx_row( _r[0].a, o );
    __m256d r1 = mat3_avx_row( _r[1].a, o );
    __m256d r2 = mat3_avx_row( _r[2].a, o );
    _r[0].s    = r0;
    _r[1].s    = r1;
    _r[2].s    = r2;
    return *this;
  }

  // Whole rows times or over s, w cleared to +0 (mat3_xyz).
  inline mat3 &mat3::operator*=( fp64 o ) {
    __m256d s = _mm256_set1_pd( o );
    _r[0].s   = mat3_xyz( _mm256_mul_pd( _r[0].s, s ) );
    _r[1].s   = mat3_xyz( _mm256_mul_pd( _r[1].s, s ) );
    _r[2].s   = mat3_xyz( _mm256_mul_pd( _r[2].s, s ) );
    return *this;
  }

  inline mat3 &mat3::operator/=( fp64 o ) {
    __m256d s = _mm256_set1_pd( o );
    _r[0].s   = mat3_xyz( _mm256_div_pd( _r[0].s, s ) );
    _r[1].s   = mat3_xyz( _mm256_div_pd( _r[1].s, s ) );
    _r[2].s   = mat3_xyz( _mm256_div_pd( _r[2].s, s ) );
    return *this;
  }

  inline vec3 &mat3::operator()( uint32 n ) { return *( (vec3 *)&_r[n] ); }

  inline fp64 &mat3::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat3 mat3::identity() {
    mat3 r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  // All four lanes of every row, as the scalar version (w is +0 in both); NaN compares unequal.
  inline bool operator==( const mat3 &a, const mat3 &b ) {
    __m256d e0 = mat3_cmp_eq( a._r[0].s, b._r[0].s );
    __m256d e1 = mat3_cmp_eq( a._r[1].s, b._r[1].s );
    __m256d e2 = mat3_cmp_eq( a._r[2].s, b._r[2].s );
    return _mm256_movemask_pd( _mm256_and_pd( _mm256_and_pd( e0, e1 ), e2 ) ) == 0xF;
  }

  inline bool operator!=( const mat3 &a, const mat3 &b ) {
    __m256d n0 = mat3_cmp_neq( a._r[0].s, b._r[0].s );
    __m256d n1 = mat3_cmp_neq( a._r[1].s, b._r[1].s );
    __m256d n2 = mat3_cmp_neq( a._r[2].s, b._r[2].s );
    return _mm256_movemask_pd( _mm256_or_pd( _mm256_or_pd( n0, n1 ), n2 ) ) != 0;
  }

  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  // -x as the scalar version (a sign flip, so -( +0 ) = -0), on x, y and z only: w stays +0.
  inline mat3 operator-( const mat3 &m ) {
    __m256d sign = _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 );
    mat3    r;
    r._r[0].s = _mm256_xor_pd( m._r[0].s, sign );
    r._r[1].s = _mm256_xor_pd( m._r[1].s, sign );
    r._r[2].s = _mm256_xor_pd( m._r[2].s, sign );
    return r;
  }

  // Whole rows: w is +0 in both, and +0 + +0 = +0 - +0 = +0.
  inline mat3 operator+( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3 operator-( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    return r;
  }

  inline mat3 operator*( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = mat3_avx_row( a._r[0].a, b );
    r._r[1].s = mat3_avx_row( a._r[1].a, b );
    r._r[2].s = mat3_avx_row( a._r[2].a, b );
    return r;
  }

  inline vec3 operator*( const vec3 &v, const mat3 &m ) {
    vec3 r;
    r.s = mat3_avx_row( v.a, m );
    return r;
  }

#if defined( VECMATH_HAS_FMA )
  // Element i of m * v is fmadd( m[i].z, v.z, fmadd( m[i].x, v.x, m[i].y v.y ) ), as in the scalar
  // version. An FMA needs its factors in the transposed layout, a plain product can be transposed
  // after the multiply: columns 0 and 2 of m (one unpack pair gives both) are multiply-added with
  // the broadcast v.x and v.z into the products m[i].y v.y, taken from the rows times v. 7
  // shuffles, as transposing all three products. w is 0 v.x + .., -0 or NaN for negative or
  // infinite elements, so it is cleared to +0.
  // Slower than the plain version before FMA with clang (2026-12-05, simd_paths single mode:
  // 0.60 -> 0.84 ns; MSVC 0.65 -> 0.68 ns): clang reloads the rows for the column shuffles and the
  // loads limit it. The bench takes a new matrix per call; with one matrix for many vectors the
  // transpose can be hoisted. The vec3 dot form, fmadd( x, vx, y vy ) + z vz, was 0.72 ns on clang
  // and 0.77 ns on MSVC. To be replaced or improved.
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );            // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );            // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );            // [ p2x p2y p2z 0 ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );               // [ p0y p1y 0 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );             // [ p2y 0 0 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 );  // [ p0y p1y p2y 0 ]
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m2l  = _mm256_unpacklo_pd( m._r[2].s, zero );      // [ m20 0 m22 0 ]
    __m256d c0   = _mm256_permute2f128_pd( m01l, m2l, 0x20 );  // [ m00 m10 m20 0 ]
    __m256d c2   = _mm256_permute2f128_pd( m01l, m2l, 0x31 );  // [ m02 m12 m22 0 ]
    __m256d vx   = _mm256_broadcast_sd( &v.a[0] );             // [ v0 v0 v0 v0 ]
    __m256d vz   = _mm256_broadcast_sd( &v.a[2] );             // [ v2 v2 v2 v2 ]
    __m256d sum  = _mm256_fmadd_pd( c2, vz, _mm256_fmadd_pd( c0, vx, y ) );
    vec3    r;
    r.s = _mm256_blend_pd( sum, zero, 0x8 ); // w = +0
    return r;
  }
#else
  // Element i of m * v is dot( m[i], v ): multiply every row by v, transpose the three products
  // (with a zero fourth row) and add the transposed rows, so each element is
  // ( pix + piy ) + piz as in the scalar version, and w is 0. No horizontal sums.
  // Lanes below: pi = m[i] * v = [ pix piy piz 0 ].
  inline vec3 operator*( const mat3 &m, const vec3 &v ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d p0   = _mm256_mul_pd( m._r[0].s, v.s );           // [ p0x p0y p0z 0 ]
    __m256d p1   = _mm256_mul_pd( m._r[1].s, v.s );           // [ p1x p1y p1z 0 ]
    __m256d p2   = _mm256_mul_pd( m._r[2].s, v.s );           // [ p2x p2y p2z 0 ]
    __m256d p01l = _mm256_unpacklo_pd( p0, p1 );              // [ p0x p1x p0z p1z ]
    __m256d p01h = _mm256_unpackhi_pd( p0, p1 );              // [ p0y p1y 0 0 ]
    __m256d p2l  = _mm256_unpacklo_pd( p2, zero );            // [ p2x 0 p2z 0 ]
    __m256d p2h  = _mm256_unpackhi_pd( p2, zero );            // [ p2y 0 0 0 ]
    __m256d x    = _mm256_permute2f128_pd( p01l, p2l, 0x20 ); // [ p0x p1x p2x 0 ]
    __m256d y    = _mm256_permute2f128_pd( p01h, p2h, 0x20 ); // [ p0y p1y p2y 0 ]
    __m256d z    = _mm256_permute2f128_pd( p01l, p2l, 0x31 ); // [ p0z p1z p2z 0 ]
    vec3    r;
    r.s = _mm256_add_pd( _mm256_add_pd( x, y ), z ); // ( x + y ) + z
    return r;
  }
#endif

  // Whole rows times or over s, or over b (each element as in the scalar version), w cleared.
  inline mat3 operator*( const mat3 &m, const fp64 v ) {
    __m256d s = _mm256_set1_pd( v );
    mat3    r;
    r._r[0].s = mat3_xyz( _mm256_mul_pd( m._r[0].s, s ) );
    r._r[1].s = mat3_xyz( _mm256_mul_pd( m._r[1].s, s ) );
    r._r[2].s = mat3_xyz( _mm256_mul_pd( m._r[2].s, s ) );
    return r;
  }

  inline mat3 operator*( const fp64 v, const mat3 &m ) { return m * v; }

  inline mat3 operator/( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = mat3_xyz( _mm256_div_pd( a._r[0].s, b._r[0].s ) );
    r._r[1].s = mat3_xyz( _mm256_div_pd( a._r[1].s, b._r[1].s ) );
    r._r[2].s = mat3_xyz( _mm256_div_pd( a._r[2].s, b._r[2].s ) );
    return r;
  }

  inline mat3 operator/( const mat3 &m, const fp64 &s ) {
    __m256d sv = _mm256_set1_pd( s );
    mat3    r;
    r._r[0].s = mat3_xyz( _mm256_div_pd( m._r[0].s, sv ) );
    r._r[1].s = mat3_xyz( _mm256_div_pd( m._r[1].s, sv ) );
    r._r[2].s = mat3_xyz( _mm256_div_pd( m._r[2].s, sv ) );
    return r;
  }

  // The rows with a zero fourth row, transposed as a 4x4.
  inline mat3 transpose( const mat3 &m ) {
    __m256d zero = _mm256_setzero_pd();
    __m256d m01l = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s ); // [ m00 m10 m02 m12 ]
    __m256d m01h = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s ); // [ m01 m11 0 0 ]
    __m256d m2l  = _mm256_unpacklo_pd( m._r[2].s, zero );      // [ m20 0 m22 0 ]
    __m256d m2h  = _mm256_unpackhi_pd( m._r[2].s, zero );      // [ m21 0 0 0 ]
    mat3    r;
    r._r[0].s = _mm256_permute2f128_pd( m01l, m2l, 0x20 ); // [ m00 m10 m20 0 ]
    r._r[1].s = _mm256_permute2f128_pd( m01h, m2h, 0x20 ); // [ m01 m11 m21 0 ]
    r._r[2].s = _mm256_permute2f128_pd( m01l, m2l, 0x31 ); // [ m02 m12 m22 0 ]
    return r;
  }

  // The scalar version's chain, with rows [ a b c ] [ d e f ] [ g h i ]:
  //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
  // added in the same order (with FMA each product fused into the sum, the first into ( b f ) g).
  // The six products of two elements are made two at a time on the low halves of the rows; the sum
  // is serial, in lane 0.
  inline fp64 determinant( const mat3 &m ) {
    __m128d r0 = _mm256_castpd256_pd128( m._r[0].s ); // [ a b ]
    __m128d r1 = _mm256_castpd256_pd128( m._r[1].s ); // [ d e ]
    __m128d r2 = _mm256_castpd256_pd128( m._r[2].s ); // [ g h ]
    __m128d ed = _mm_shuffle_pd( r1, r1, 1 );         // [ e d ]
    __m128d ba = _mm_shuffle_pd( r0, r0, 1 );         // [ b a ]
    __m128d hg = _mm_shuffle_pd( r2, r2, 1 );         // [ h g ]
    __m128d cc = _mm_loaddup_pd( &m._r[0].z );        // [ c c ]
    __m128d ff = _mm_loaddup_pd( &m._r[1].z );        // [ f f ]
    __m128d ii = _mm_loaddup_pd( &m._r[2].z );        // [ i i ]
    __m128d pa = _mm_mul_pd( r0, ed );                // [ ae bd ]
    __m128d pb = _mm_mul_pd( cc, r1 );                // [ cd ce ]
    __m128d pc = _mm_mul_pd( ba, ff );                // [ bf af ]
    __m128d qc = _mm_mul_pd( pc, r2 );                // [ bfg afh ]
#if defined( VECMATH_HAS_FMA )
    __m128d s = _mm_fmadd_sd( pa, ii, qc );                        // ae i + bfg
    s         = _mm_fmadd_sd( pb, hg, s );                         // + cd h
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pb, pb ), r2, s ); // - ce g
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pa, pa ), ii, s ); // - bd i
    s         = _mm_fnmadd_sd( _mm_unpackhi_pd( pc, pc ), hg, s ); // - af h
#else
    __m128d qa = _mm_mul_pd( pa, ii );                       // [ aei bdi ]
    __m128d qb = _mm_mul_pd( pb, hg );                       // [ cdh ceg ]
    __m128d s  = _mm_add_sd( qa, qc );                       // aei + bfg
    s          = _mm_add_sd( qb, s );                        // cdh + ..
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qb, qb ) ); // - ceg
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qa, qa ) ); // - bdi
    s          = _mm_sub_sd( s, _mm_unpackhi_pd( qc, qc ) ); // - afh
#endif
    return _mm_cvtsd_f64( s );
  }

#if defined( VECMATH_HAS_AVX2 )
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = fmadd( c0x, m00, c1x m10 ) + c2x m20. Same products, sums and divisions in the same order
  // as the scalar version, fused as its dot and cross (AVX2 always comes with FMA). With
  // rot2( x ) = [ x2 x0 x1 ], di = fmsub( rot2( a ), b, a rot2( b ) ) is cross( a, b ) rotated by
  // one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    __m256d r0      = m._r[0].s;                                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                                              // [ m20 m21 m22 0 ]
    __m256d r0_rot2 = _mm256_permute4x64_pd( r0, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m02 m00 m01 .. ]
    __m256d r1_rot2 = _mm256_permute4x64_pd( r1, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m12 m10 m11 .. ]
    __m256d r2_rot2 = _mm256_permute4x64_pd( r2, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_fmsub_pd( r1_rot2, r2, _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_fmsub_pd( r2_rot2, r0, _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_fmsub_pd( r0_rot2, r1, _mm256_mul_pd( r0, r1_rot2 ) );

    // det in lane 2, from the first column broadcast from memory (a load, no shuffle)
    __m256d m00 = _mm256_broadcast_sd( &m._r[0].x ); // [ m00 m00 m00 m00 ]
    __m256d m10 = _mm256_broadcast_sd( &m._r[1].x ); // [ m10 m10 m10 m10 ]
    __m256d m20 = _mm256_broadcast_sd( &m._r[2].x ); // [ m20 m20 m20 m20 ]
    __m256d q01 = _mm256_fmadd_pd( d0, m00, _mm256_mul_pd( d1, m10 ) );
    __m256d q   = _mm256_add_pd( q01, _mm256_mul_pd( d2, m20 ) );        // [ .. .. det .. ]
    __m256d det = _mm256_permute4x64_pd( q, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ det det det det ]
    det         = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 );    // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }
#else
  // Rows of the inverse are the crosses of m's columns over the determinant, i.e. the transpose of
  // c0 = cross( r1, r2 ), c1 = cross( r2, r0 ), c2 = cross( r0, r1 ) of m's rows, divided by
  // det = ( c0x m00 + c1x m10 ) + c2x m20. Same products, sums and divisions in the same order as
  // the scalar version. With rot2( x ) = [ x2 x0 x1 ], di = rot2( a ) b - a rot2( b ) is
  // cross( a, b ) rotated by one, [ ciy ciz cix ]: its transpose holds rows 1, 2, 0 of the inverse.
  // Lane 3 of d0..d2 is "don't care": the transpose takes w from a zero row. The finished rows are
  // divided by [ det det det 1 ] (w = 0 / 1 = +0), so only the stores wait on the slow divisions;
  // dividing before the transpose left the shuffles waiting too, and the loop fell behind the
  // divider. aij below is det times element ij of the inverse.
  inline mat3 inverse( const mat3 &m ) {
    // rot2 from the row and its halves swapped (no 4-lane permute in avx)
    __m256d r0      = m._r[0].s;                              // [ m00 m01 m02 0 ]
    __m256d r1      = m._r[1].s;                              // [ m10 m11 m12 0 ]
    __m256d r2      = m._r[2].s;                              // [ m20 m21 m22 0 ]
    __m256d r0_sw   = _mm256_permute2f128_pd( r0, r0, 0x01 ); // [ m02 0 m00 m01 ]
    __m256d r0_rot2 = _mm256_shuffle_pd( r0_sw, r0, 0x4 );    // [ m02 m00 m01 .. ]
    __m256d r1_sw   = _mm256_permute2f128_pd( r1, r1, 0x01 ); // [ m12 0 m10 m11 ]
    __m256d r1_rot2 = _mm256_shuffle_pd( r1_sw, r1, 0x4 );    // [ m12 m10 m11 .. ]
    __m256d r2_sw   = _mm256_permute2f128_pd( r2, r2, 0x01 ); // [ m22 0 m20 m21 ]
    __m256d r2_rot2 = _mm256_shuffle_pd( r2_sw, r2, 0x4 );    // [ m22 m20 m21 .. ]

    __m256d d0 = _mm256_sub_pd( _mm256_mul_pd( r1_rot2, r2 ), _mm256_mul_pd( r1, r2_rot2 ) );
    __m256d d1 = _mm256_sub_pd( _mm256_mul_pd( r2_rot2, r0 ), _mm256_mul_pd( r2, r0_rot2 ) );
    __m256d d2 = _mm256_sub_pd( _mm256_mul_pd( r0_rot2, r1 ), _mm256_mul_pd( r0, r1_rot2 ) );

    // det in lane 2, from the first column broadcast from memory (a load, no shuffle)
    __m256d m00  = _mm256_broadcast_sd( &m._r[0].x ); // [ m00 m00 m00 m00 ]
    __m256d m10  = _mm256_broadcast_sd( &m._r[1].x ); // [ m10 m10 m10 m10 ]
    __m256d m20  = _mm256_broadcast_sd( &m._r[2].x ); // [ m20 m20 m20 m20 ]
    __m256d q01  = _mm256_add_pd( _mm256_mul_pd( d0, m00 ), _mm256_mul_pd( d1, m10 ) );
    __m256d q    = _mm256_add_pd( q01, _mm256_mul_pd( d2, m20 ) );     // [ .. .. det .. ]
    __m256d q_hi = _mm256_permute2f128_pd( q, q, 0x11 );               // [ det .. det .. ]
    __m256d det  = _mm256_permute_pd( q_hi, 0x0 );                     // [ det det det det ]
    det          = _mm256_blend_pd( det, _mm256_set1_pd( 1.0 ), 0x8 ); // [ det det det 1 ]

    __m256d zero = _mm256_setzero_pd();
    __m256d d01l = _mm256_unpacklo_pd( d0, d1 );              // [ a10 a11 a00 a01 ]
    __m256d d01h = _mm256_unpackhi_pd( d0, d1 );              // [ a20 a21 .. .. ]
    __m256d d2l  = _mm256_unpacklo_pd( d2, zero );            // [ a12 0 a02 0 ]
    __m256d d2h  = _mm256_unpackhi_pd( d2, zero );            // [ a22 0 .. 0 ]
    __m256d a0   = _mm256_permute2f128_pd( d01l, d2l, 0x31 ); // [ a00 a01 a02 0 ]
    __m256d a1   = _mm256_permute2f128_pd( d01l, d2l, 0x20 ); // [ a10 a11 a12 0 ]
    __m256d a2   = _mm256_permute2f128_pd( d01h, d2h, 0x20 ); // [ a20 a21 a22 0 ]
    mat3    r;
    r._r[0].s = _mm256_div_pd( a0, det );
    r._r[1].s = _mm256_div_pd( a1, det );
    r._r[2].s = _mm256_div_pd( a2, det );
    return r;
  }
#endif

  // Whole rows: w is +0 in both, and +0 +0 = +0.
  inline mat3 per_elem_mul( const mat3 &a, const mat3 &b ) {
    mat3 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    return r;
  }

} // namespace styx
