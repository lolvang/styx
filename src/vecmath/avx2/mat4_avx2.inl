#pragma once

namespace styx {
  inline mat4::mat4( fp64 s ) {
    __m256d ss = _mm256_set1_pd( s );
    _r[0].s    = ss;
    _r[1].s    = ss;
    _r[2].s    = ss;
    _r[3].s    = ss;
  }

  // clang-format off
  inline mat4::mat4( 
    fp64 m00, fp64 m01, fp64 m02, fp64 m03, 
    fp64 m10, fp64 m11, fp64 m12, fp64 m13,
    fp64 m20, fp64 m21, fp64 m22, fp64 m23, 
    fp64 m30, fp64 m31, fp64 m32, fp64 m33 
  ) {
    _r[0].s = _mm256_set_pd( m03, m02, m01, m00 );
    _r[1].s = _mm256_set_pd( m13, m12, m11, m10 );
    _r[2].s = _mm256_set_pd( m23, m22, m21, m20 );
    _r[3].s = _mm256_set_pd( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4::mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4::mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = _mm256_cvtps_pd( r0 );
    _r[1].s = _mm256_cvtps_pd( r1 );
    _r[2].s = _mm256_cvtps_pd( r2 );
    _r[3].s = _mm256_cvtps_pd( r3 );
  }

  inline mat4::mat4( const vec_union &r0, const vec_union &r1, const vec_union &r2,
                     const vec_union &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4 &mat4::operator=( const mat4 &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  inline mat4 &mat4::operator+=( const mat4 &o ) {
    _r[0].s = _mm256_add_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_add_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_add_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_add_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator-=( const mat4 &o ) {
    _r[0].s = _mm256_sub_pd( _r[0].s, o._r[0].s );
    _r[1].s = _mm256_sub_pd( _r[1].s, o._r[1].s );
    _r[2].s = _mm256_sub_pd( _r[2].s, o._r[2].s );
    _r[3].s = _mm256_sub_pd( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4 &mat4::operator*=( const mat4 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat4 &mat4::operator*=( fp64 o ) {
    __m256d os = _mm256_set1_pd( o );
    _r[0].s    = _mm256_mul_pd( _r[0].s, os );
    _r[1].s    = _mm256_mul_pd( _r[1].s, os );
    _r[2].s    = _mm256_mul_pd( _r[2].s, os );
    _r[3].s    = _mm256_mul_pd( _r[3].s, os );
    return *this;
  }

  inline mat4 &mat4::operator/=( fp64 o ) {
    __m256d n = _mm256_set1_pd( 1 / o );
    _r[0].s   = _mm256_mul_pd( _r[0].s, n );
    _r[1].s   = _mm256_mul_pd( _r[1].s, n );
    _r[2].s   = _mm256_mul_pd( _r[2].s, n );
    _r[3].s   = _mm256_mul_pd( _r[3].s, n );
    return *this;
  }

  inline vec4 &mat4::operator()( uint32 n ) { return *( (vec4 *)&_r[n] ); }

  inline fp64 &mat4::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4 mat4::identity() {
    mat4 r;
    r._r[0].s = _mm256_set_pd( 0, 0, 0, 1 );
    r._r[1].s = _mm256_set_pd( 0, 0, 1, 0 );
    r._r[2].s = _mm256_set_pd( 0, 1, 0, 0 );
    r._r[3].s = _mm256_set_pd( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) == 0;
  }

  inline bool operator!=( const mat4 &a, const mat4 &b ) {
    __m256d t0 = _mm256_cmp_pd( a._r[0].s, b._r[0].s, _CMP_NEQ_OQ );
    __m256d t1 = _mm256_cmp_pd( a._r[1].s, b._r[1].s, _CMP_NEQ_OQ );
    __m256d t2 = _mm256_cmp_pd( a._r[2].s, b._r[2].s, _CMP_NEQ_OQ );
    __m256d t3 = _mm256_cmp_pd( a._r[3].s, b._r[3].s, _CMP_NEQ_OQ );
    t0         = _mm256_or_pd( t0, t1 );
    t1         = _mm256_or_pd( t2, t3 );
    t3         = _mm256_or_pd( t0, t1 );
    return _mm256_movemask_pd( t3 ) != 0;
  }

  inline bool close( const mat4 &a, const mat4 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4 operator+( const mat4 &m ) { return m; }

  inline mat4 operator-( const mat4 &m ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[0].s );
    r._r[1].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[1].s );
    r._r[2].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[2].s );
    r._r[3].s = _mm256_sub_pd( _mm256_setzero_pd(), m._r[3].s );
    return r;
  }

  inline mat4 operator+( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_add_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_add_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_add_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_add_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4 operator-( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_sub_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_sub_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_sub_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_sub_pd( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4 operator*( const mat4 &a, const mat4 &b ) {
    mat4 r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m256d x   = _mm256_broadcast_sd( &a._r[i].a[0] );                // [ a0 a0 a0 a0 ]
      __m256d y   = _mm256_broadcast_sd( &a._r[i].a[1] );                // [ a1 a1 a1 a1 ]
      __m256d z   = _mm256_broadcast_sd( &a._r[i].a[2] );                // [ a2 a2 a2 a2 ]
      __m256d w   = _mm256_broadcast_sd( &a._r[i].a[3] );                // [ a3 a3 a3 a3 ]
      __m256d sum = _mm256_mul_pd( x, b._r[0].s );                       // a0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( y, b._r[1].s ) ); // + a1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( z, b._r[2].s ) ); // + a2 * b[2]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( w, b._r[3].s ) ); // + a3 * b[3]
      r._r[i].s   = sum;
    }
    return r;
  }

  inline vec4 operator*( const vec4 &v, const mat4 &m ) {
    mat4    mt = transpose( m );
    vec4    r;
    __m256d ab = _mm256_mul_pd( v.s, mt._r[0].s );       //[A B C D]
    __m256d tx = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tx );               // AC BD CA DB
    tx         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( v.s, mt._r[1].s );       //[A B C D]
    __m256d ty = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, ty );               // AC BD CA DB
    ty         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( v.s, mt._r[2].s );       //[A B C D]
    __m256d tz = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tz );               // AC BD CA DB
    tz         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( v.s, mt._r[3].s );       //[A B C D]
    __m256d tw = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tw );               // AC BD CA DB
    tw         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    r.s = _mm256_set_pd( _mm_cvtsd_f64( _mm256_castpd256_pd128( tw ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( tz ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( ty ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( tx ) ) );
    return r;
  }

  inline vec4 operator*( const mat4 &m, const vec4 &v ) {
    vec4    r;
    __m256d ab = _mm256_mul_pd( m._r[0].s, v.s );        //[A B C D]
    __m256d tx = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tx );               // AC BD CA DB
    tx         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( m._r[1].s, v.s );        //[A B C D]
    __m256d ty = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, ty );               // AC BD CA DB
    ty         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( m._r[2].s, v.s );        //[A B C D]
    __m256d tz = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tz );               // AC BD CA DB
    tz         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    ab         = _mm256_mul_pd( m._r[3].s, v.s );        //[A B C D]
    __m256d tw = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, tw );               // AC BD CA DB
    tw         = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB

    r.s = _mm256_set_pd( _mm_cvtsd_f64( _mm256_castpd256_pd128( tw ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( tz ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( ty ) ),
                         _mm_cvtsd_f64( _mm256_castpd256_pd128( tx ) ) );
    return r;
  }

  inline mat4 operator*( const mat4 &m, const fp64 v ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( m._r[0].s, vs );
    r._r[1].s  = _mm256_mul_pd( m._r[1].s, vs );
    r._r[2].s  = _mm256_mul_pd( m._r[2].s, vs );
    r._r[3].s  = _mm256_mul_pd( m._r[3].s, vs );
    return r;
  }

  inline mat4 operator*( const fp64 v, const mat4 &m ) {
    mat4    r;
    __m256d vs = _mm256_set1_pd( v );
    r._r[0].s  = _mm256_mul_pd( vs, m._r[0].s );
    r._r[1].s  = _mm256_mul_pd( vs, m._r[1].s );
    r._r[2].s  = _mm256_mul_pd( vs, m._r[2].s );
    r._r[3].s  = _mm256_mul_pd( vs, m._r[3].s );
    return r;
  }

  inline mat4 operator/( const mat4 &m, const fp64 &s ) {
    mat4    r;
    __m256d n = _mm256_set1_pd( 1 / s );
    r._r[0].s = _mm256_mul_pd( m._r[0].s, n );
    r._r[1].s = _mm256_mul_pd( m._r[1].s, n );
    r._r[2].s = _mm256_mul_pd( m._r[2].s, n );
    r._r[3].s = _mm256_mul_pd( m._r[3].s, n );
    return r;
  }

  inline mat4 transpose( const mat4 &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    mat4    r;
    __m256d t0 = _mm256_unpacklo_pd( m._r[0].s, m._r[1].s );   // A E B F
    __m256d t1 = _mm256_unpacklo_pd( m._r[2].s, m._r[3].s );   // I M J N
    __m256d t2 = _mm256_unpackhi_pd( m._r[0].s, m._r[1].s );   // C G D H
    __m256d t3 = _mm256_unpackhi_pd( m._r[2].s, m._r[3].s );   // K O L P
    r._r[0].s  = _mm256_permute2f128_pd( t0, t1, 0b00100000 ); // A E I M
    r._r[1].s  = _mm256_permute2f128_pd( t2, t3, 0b00100000 ); // B F J N
    r._r[2].s  = _mm256_permute2f128_pd( t0, t1, 0b00110001 ); // C G K O
    r._r[3].s  = _mm256_permute2f128_pd( t2, t3, 0b00110001 ); // D H L P
    return r;
  }

  inline fp64 determinant( const mat4 &mat ) {
    vec4    c3, co;
    vec3    r0, r1, r2, r3, x01, x23;
    __m256d inv_s;
    fp64    v0, v1, v2, v3;
    inv_s = _mm256_set_pd( 0.0, -0.0, 0.0, -0.0 );
    c3    = vec4( mat._r[0].w, mat._r[1].w, mat._r[2].w, mat._r[3].w );
    c3.s  = _mm256_xor_pd( c3.s, inv_s );
    r0    = vec3( mat._r[0].s );
    r1    = vec3( mat._r[1].s );
    r2    = vec3( mat._r[2].s );
    r3    = vec3( mat._r[3].s );
    x01   = cross( r0, r1 );
    x23   = cross( r2, r3 );
    v0    = dot( r1, x23 );
    v1    = dot( r0, x23 );
    v2    = dot( r3, x01 );
    v3    = dot( r2, x01 );
    co    = vec4( v0, v1, v2, v3 );
    return dot( c3, co );
  }

  inline mat4 inverse( const mat4 &M ) {
    vec3 r00( _mm256_permute4x64_pd( M._r[0].s, _MM_SHUFFLE( 0, 3, 2, 1 ) ) );
    vec3 r10( _mm256_permute4x64_pd( M._r[1].s, _MM_SHUFFLE( 0, 3, 2, 1 ) ) );
    vec3 r20( _mm256_permute4x64_pd( M._r[2].s, _MM_SHUFFLE( 0, 3, 2, 1 ) ) );
    vec3 r30( _mm256_permute4x64_pd( M._r[3].s, _MM_SHUFFLE( 0, 3, 2, 1 ) ) );

    vec3 r01( _mm256_permute4x64_pd( M._r[0].s, _MM_SHUFFLE( 1, 3, 2, 0 ) ) );
    vec3 r11( _mm256_permute4x64_pd( M._r[1].s, _MM_SHUFFLE( 1, 3, 2, 0 ) ) );
    vec3 r21( _mm256_permute4x64_pd( M._r[2].s, _MM_SHUFFLE( 1, 3, 2, 0 ) ) );
    vec3 r31( _mm256_permute4x64_pd( M._r[3].s, _MM_SHUFFLE( 1, 3, 2, 0 ) ) );

    vec3 r02( _mm256_shuffle_pd( M._r[0].s, M._r[0].s, 0b0110 ) );
    vec3 r12( _mm256_shuffle_pd( M._r[1].s, M._r[1].s, 0b0110 ) );
    vec3 r22( _mm256_shuffle_pd( M._r[2].s, M._r[2].s, 0b0110 ) );
    vec3 r32( _mm256_shuffle_pd( M._r[3].s, M._r[3].s, 0b0110 ) );

    vec3 r03( M._r[0].s );
    vec3 r13( M._r[1].s );
    vec3 r23( M._r[2].s );
    vec3 r33( M._r[3].s );

    __m256d invo = _mm256_set_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d inve = _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 );

    vec3 x001 = cross( r00, r10 );
    vec3 x023 = cross( r20, r30 );
    vec4 C0( dot( r10, x023 ), dot( r00, x023 ), dot( r30, x001 ), dot( r20, x001 ) );
    C0.s = _mm256_xor_pd( C0.s, inve );

    vec3 x101 = cross( r01, r11 );
    vec3 x123 = cross( r21, r31 );
    vec4 C1( dot( r11, x123 ), dot( r01, x123 ), dot( r31, x101 ), dot( r21, x101 ) );
    C1.s = _mm256_xor_pd( C1.s, invo );

    vec3 x201 = cross( r02, r12 );
    vec3 x223 = cross( r22, r32 );
    vec4 C2( dot( r12, x223 ), dot( r02, x223 ), dot( r32, x201 ), dot( r22, x201 ) );
    C2.s = _mm256_xor_pd( C2.s, inve );

    vec3 x301 = cross( r03, r13 );
    vec3 x323 = cross( r23, r33 );
    vec4 C3( dot( r13, x323 ), dot( r03, x323 ), dot( r33, x301 ), dot( r23, x301 ) );
    C3.s = _mm256_xor_pd( C3.s, invo );

    __m256d t1 = _mm256_unpackhi_pd( M._r[0].s, M._r[1].s );    // C G D H
    __m256d t2 = _mm256_unpackhi_pd( M._r[2].s, M._r[3].s );    // K O L P
    vec4    c3( _mm256_permute2f128_pd( t1, t2, 0b00110001 ) ); // D H L P
    fp64    det_inv = 1 / dot( c3, C3 );
    mat4    adj( C0, C1, C2, C3 );
    return det_inv * adj;
  }

  inline mat4 per_elem_mul( const mat4 &a, const mat4 &b ) {
    mat4 r;
    r._r[0].s = _mm256_mul_pd( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm256_mul_pd( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm256_mul_pd( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm256_mul_pd( a._r[3].s, b._r[3].s );
    return r;
  }
} // namespace styx
