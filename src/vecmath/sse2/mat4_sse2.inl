#pragma once

namespace styx {
  inline mat4f::mat4f( fp32 s ) {
    __m128 ss = _mm_set_ps1( s );
    _r[0].s   = ss;
    _r[1].s   = ss;
    _r[2].s   = ss;
    _r[3].s   = ss;
  }

  // clang-format off
  inline mat4f::mat4f( 
    fp32 m00, fp32 m01, fp32 m02, fp32 m03, 
    fp32 m10, fp32 m11, fp32 m12, fp32 m13, 
    fp32 m20, fp32 m21, fp32 m22, fp32 m23, 
    fp32 m30, fp32 m31, fp32 m32, fp32 m33 
  ) {                         
    _r[0].s = _mm_set_ps( m03, m02, m01, m00 );
    _r[1].s = _mm_set_ps( m13, m12, m11, m10 );
    _r[2].s = _mm_set_ps( m23, m22, m21, m20 );
    _r[3].s = _mm_set_ps( m33, m32, m31, m30 );
  }
  // clang-format on

  inline mat4f::mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 ) {
    _r[0].s = r0.s;
    _r[1].s = r1.s;
    _r[2].s = r2.s;
    _r[3].s = r3.s;
  }

  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // clang-format off
  inline mat4f::mat4f(const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3) {
    _r[0].x = (fp32)r0.a[0]; _r[0].y = (fp32)r0.a[1];
    _r[0].z = (fp32)r0.a[2]; _r[0].w = (fp32)r0.a[3];
    _r[1].x = (fp32)r1.a[0]; _r[1].y = (fp32)r1.a[1];
    _r[1].z = (fp32)r1.a[2]; _r[1].w = (fp32)r1.a[3];
    _r[2].x = (fp32)r2.a[0]; _r[2].y = (fp32)r2.a[1];
    _r[2].z = (fp32)r2.a[2]; _r[2].w = (fp32)r2.a[3];
    _r[3].x = (fp32)r3.a[0]; _r[3].y = (fp32)r3.a[1];
    _r[3].z = (fp32)r3.a[2]; _r[3].w = (fp32)r3.a[3];
  }
  // clang-format on

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }


  inline mat4f &mat4f::operator+=( const mat4f &o ) {
    _r[0].s = _mm_add_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_add_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_add_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_add_ps( _r[3].s, o._r[3].s );
    return *this;
  }

  inline mat4f &mat4f::operator-=( const mat4f &o ) {
    _r[0].s = _mm_sub_ps( _r[0].s, o._r[0].s );
    _r[1].s = _mm_sub_ps( _r[1].s, o._r[1].s );
    _r[2].s = _mm_sub_ps( _r[2].s, o._r[2].s );
    _r[3].s = _mm_sub_ps( _r[3].s, o._r[3].s );
    return *this;
  }


  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    *this = *this * o;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      __m128 os = _mm_set_ps1(o);
      _r[0].s = _mm_mul_ps(_r[0].s, os);
      _r[1].s = _mm_mul_ps(_r[1].s, os);
      _r[2].s = _mm_mul_ps(_r[2].s, os);
      _r[3].s = _mm_mul_ps(_r[3].s, os);      
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      __m128 invo = _mm_set_ps1(1/o);
      _r[0].s = _mm_mul_ps(_r[0].s, invo);
      _r[1].s = _mm_mul_ps(_r[1].s, invo);
      _r[2].s = _mm_mul_ps(_r[2].s, invo);
      _r[3].s = _mm_mul_ps(_r[3].s, invo);      
      return *this;
    }
  // clang-format on

  inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

  inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

  inline mat4f mat4f::identity() {
    mat4f r;
    r._r[0].s = _mm_set_ps( 0, 0, 0, 1 );
    r._r[1].s = _mm_set_ps( 0, 0, 1, 0 );
    r._r[2].s = _mm_set_ps( 0, 1, 0, 0 );
    r._r[3].s = _mm_set_ps( 1, 0, 0, 0 );
    return r;
  }

  inline bool operator==( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[0].s, b._r[0].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[1].s, b._r[1].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[2].s, b._r[2].s ) ) == 0x0f ) != 0 ) &&
           ( ( _mm_movemask_ps( _mm_cmpeq_ps( a._r[3].s, b._r[3].s ) ) == 0x0f ) != 0 );
  }

  inline bool operator!=( const mat4f &a, const mat4f &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[0].s, b._r[0].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[1].s, b._r[1].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[2].s, b._r[2].s ) ) ) != 0 ) ||
           ( ( _mm_movemask_ps( _mm_cmpneq_ps( a._r[3].s, b._r[3].s ) ) ) != 0 );
  }

  inline bool close( const mat4f &a, const mat4f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[0].w, b._r[0].w ) &&
           close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y ) &&
           close( a._r[1].z, b._r[1].z ) && close( a._r[1].w, b._r[1].w ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z ) && close( a._r[2].w, b._r[2].w ) &&
           close( a._r[3].x, b._r[3].x ) && close( a._r[3].y, b._r[3].y ) &&
           close( a._r[3].z, b._r[3].z ) && close( a._r[3].w, b._r[3].w );
  }

  inline mat4f operator+( const mat4f &m ) { return m; }

  inline mat4f operator-( const mat4f &m ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( _mm_setzero_ps(), m._r[0].s );
    r._r[1].s = _mm_sub_ps( _mm_setzero_ps(), m._r[1].s );
    r._r[2].s = _mm_sub_ps( _mm_setzero_ps(), m._r[2].s );
    r._r[3].s = _mm_sub_ps( _mm_setzero_ps(), m._r[3].s );
    return r;
  }

  inline mat4f operator+( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_add_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_add_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_add_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_add_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  inline mat4f operator-( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_sub_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_sub_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_sub_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_sub_ps( a._r[3].s, b._r[3].s );
    return r;
  }

  // Row i of the result is a[i].x * b[0] + a[i].y * b[1] + a[i].z * b[2] + a[i].w * b[3]: broadcast
  // each element of a's row and multiply-add whole rows of b. No transpose and no horizontal sums,
  // and the sums are added in the same order as the scalar version.
  // Lanes below: row i of a is [ a0 a1 a2 a3 ], row k of b is b[k].
  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f r;
    for( uint32 i = 0; i < 4; ++i ) {
      __m128 row = a._r[i].s;                                             // [ a0 a1 a2 a3 ]
      __m128 x   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ a0 a0 a0 a0 ]
      __m128 y   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ a1 a1 a1 a1 ]
      __m128 z   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 2, 2, 2, 2 ) ); // [ a2 a2 a2 a2 ]
      __m128 w   = _mm_shuffle_ps( row, row, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ a3 a3 a3 a3 ]
      __m128 sum = _mm_mul_ps( x, b._r[0].s );                            // a0 * b[0]
      sum        = _mm_add_ps( sum, _mm_mul_ps( y, b._r[1].s ) );         // + a1 * b[1]
      sum        = _mm_add_ps( sum, _mm_mul_ps( z, b._r[2].s ) );         // + a2 * b[2]
      sum        = _mm_add_ps( sum, _mm_mul_ps( w, b._r[3].s ) );         // + a3 * b[3]
      r._r[i].s  = sum;
    }
    return r;
  }

  inline vec4f operator*( const vec4f &v, const mat4f &m ) {
    mat4f  mt = transpose( m );
    vec4f  r;
    __m128 tmpx  = _mm_mul_ps( v.s, mt._r[0].s );
    __m128 shufx = _mm_shuffle_ps( tmpx, tmpx, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsx = _mm_add_ps( tmpx, shufx );
    shufx        = _mm_movehl_ps( shufx, sumsx );
    sumsx        = _mm_add_ss( sumsx, shufx );
    r.x          = _mm_cvtss_f32( sumsx );
    __m128 tmpy  = _mm_mul_ps( v.s, mt._r[1].s );
    __m128 shufy = _mm_shuffle_ps( tmpy, tmpy, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsy = _mm_add_ps( tmpy, shufy );
    shufy        = _mm_movehl_ps( shufy, sumsy );
    sumsy        = _mm_add_ss( sumsy, shufy );
    r.y          = _mm_cvtss_f32( sumsy );
    __m128 tmpz  = _mm_mul_ps( v.s, mt._r[2].s );
    __m128 shufz = _mm_shuffle_ps( tmpz, tmpz, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsz = _mm_add_ps( tmpz, shufz );
    shufz        = _mm_movehl_ps( shufz, sumsz );
    sumsz        = _mm_add_ss( sumsz, shufz );
    r.z          = _mm_cvtss_f32( sumsz );
    __m128 tmpw  = _mm_mul_ps( v.s, mt._r[3].s );
    __m128 shufw = _mm_shuffle_ps( tmpw, tmpw, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsw = _mm_add_ps( tmpw, shufw );
    shufw        = _mm_movehl_ps( shufw, sumsw );
    sumsw        = _mm_add_ss( sumsw, shufw );
    r.w          = _mm_cvtss_f32( sumsw );
    return r;
  }

  inline vec4f operator*( const mat4f &m, const vec4f &v ) {
    vec4f  r;
    __m128 tmpx  = _mm_mul_ps( m._r[0].s, v.s );
    __m128 shufx = _mm_shuffle_ps( tmpx, tmpx, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsx = _mm_add_ps( tmpx, shufx );
    shufx        = _mm_movehl_ps( shufx, sumsx );
    sumsx        = _mm_add_ss( sumsx, shufx );
    r.x          = _mm_cvtss_f32( sumsx );
    __m128 tmpy  = _mm_mul_ps( m._r[1].s, v.s );
    __m128 shufy = _mm_shuffle_ps( tmpy, tmpy, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsy = _mm_add_ps( tmpy, shufy );
    shufy        = _mm_movehl_ps( shufy, sumsy );
    sumsy        = _mm_add_ss( sumsy, shufy );
    r.y          = _mm_cvtss_f32( sumsy );
    __m128 tmpz  = _mm_mul_ps( m._r[2].s, v.s );
    __m128 shufz = _mm_shuffle_ps( tmpz, tmpz, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsz = _mm_add_ps( tmpz, shufz );
    shufz        = _mm_movehl_ps( shufz, sumsz );
    sumsz        = _mm_add_ss( sumsz, shufz );
    r.z          = _mm_cvtss_f32( sumsz );
    __m128 tmpw  = _mm_mul_ps( m._r[3].s, v.s );
    __m128 shufw = _mm_shuffle_ps( tmpw, tmpw, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sumsw = _mm_add_ps( tmpw, shufw );
    shufw        = _mm_movehl_ps( shufw, sumsw );
    sumsw        = _mm_add_ss( sumsw, shufw );
    r.w          = _mm_cvtss_f32( sumsw );
    return r;
  }

  inline mat4f operator*( const mat4f &m, const fp32 v ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( m._r[0].s, vs );
    r._r[1].s = _mm_mul_ps( m._r[1].s, vs );
    r._r[2].s = _mm_mul_ps( m._r[2].s, vs );
    r._r[3].s = _mm_mul_ps( m._r[3].s, vs );
    return r;
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    mat4f  r;
    __m128 vs = _mm_set_ps1( v );
    r._r[0].s = _mm_mul_ps( vs, m._r[0].s );
    r._r[1].s = _mm_mul_ps( vs, m._r[1].s );
    r._r[2].s = _mm_mul_ps( vs, m._r[2].s );
    r._r[3].s = _mm_mul_ps( vs, m._r[3].s );
    return r;
  }

  inline mat4f operator/( const mat4f &m, const fp32 &s ) {
    __m128 invs = _mm_set_ps1( 1 / s );
    return mat4f( _mm_mul_ps( m._r[0].s, invs ), _mm_mul_ps( m._r[1].s, invs ),
                  _mm_mul_ps( m._r[2].s, invs ), _mm_mul_ps( m._r[3].s, invs ) );
  }

  inline mat4f transpose( const mat4f &m ) {
    // m =
    // A B C D
    // E F G H
    // I J K L
    // M N O P
    __m128 t0 = _mm_unpacklo_ps( m._r[0].s, m._r[1].s ); // A E B F
    __m128 t1 = _mm_unpacklo_ps( m._r[2].s, m._r[3].s ); // I M J N
    __m128 t2 = _mm_unpackhi_ps( m._r[0].s, m._r[1].s ); // C G D H
    __m128 t3 = _mm_unpackhi_ps( m._r[2].s, m._r[3].s ); // K O L P
    return mat4f( _mm_movelh_ps( t0, t1 ),               // A E I M
                  _mm_movehl_ps( t1, t0 ),               // B F J N
                  _mm_movelh_ps( t2, t3 ),               // C G K O
                  _mm_movehl_ps( t3, t2 )                // D H L P
    );
  }

  inline fp32 determinant( const mat4f &mat ) {
    /*
    vec3f r0  = vec3f( mat._r[0].s );
    vec3f r1  = vec3f( mat._r[1].s );
    vec3f r2  = vec3f( mat._r[2].s );
    vec3f r3  = vec3f( mat._r[3].s );
    vec3f x01 = cross( r0, r1 );
    vec3f x23 = cross( r2, r3 );
    fp32  cod = -mat._r[0].w * dot( r1, x23 );
    fp32  coh = mat._r[1].w * dot( r0, x23 );
    fp32  col = -mat._r[2].w * dot( r3, x01 );
    fp32  cop = mat._r[3].w * dot( r2, x01 );
    return cod + coh + col + cop;
    */
    __m128 maskv = _mm_castsi128_ps( _mm_set_epi32( 0, 0xffffffff, 0xffffffff, 0xffffffff ) );
    __m128 inv_s = _mm_set_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 c3    = _mm_set_ps( mat._r[3].w, mat._r[2].w, mat._r[1].w, mat._r[0].w );
    c3           = _mm_xor_ps( c3, inv_s );
    __m128 r0    = _mm_and_ps( mat._r[0].s, maskv );
    __m128 r1    = _mm_and_ps( mat._r[1].s, maskv );
    __m128 r2    = _mm_and_ps( mat._r[2].s, maskv );
    __m128 r3    = _mm_and_ps( mat._r[3].s, maskv );
    __m128 t1    = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r00 r02 r01 ]
    __m128 t2    = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r10 r12 r11 ]
    __m128 t3    = _mm_mul_ps( r0, t2 ); // [ 0 r02*r01 r01*r12 r00*r11 ]
    __m128 t4    = _mm_mul_ps( r1, t1 ); // [ 0 r12*r00 r11*r02 r10*r01 ]
    __m128 t5    = _mm_sub_ps( t3, t4 ); // [ 0 r02*r01-r12*r00 r01*r12-r11*r02 r00*r11-r10*r01 ]
    __m128 x01   = _mm_shuffle_ps( t5, t5, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 t50 t52 t51 ]
    t1           = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r20 r22 r21 ]
    t2           = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r30 r32 r31 ]
    t3           = _mm_mul_ps( r2, t2 ); // [ 0 r22*r30 r21*r32 r20*r31 ]
    t4           = _mm_mul_ps( r3, t1 ); // [ 0 r32*r20 r31*r22 r30*r21]
    t5           = _mm_sub_ps( t3, t4 );
    __m128 x23   = _mm_shuffle_ps( t5, t5, _MM_SHUFFLE( 3, 0, 2, 1 ) );
    t1           = _mm_mul_ps( r1, x23 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v0    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r0, x23 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v1    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r3, x01 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v2    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r2, x01 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v3    = _mm_add_ss( t4, t3 );
    __m128 co    = _mm_set_ps( _mm_cvtss_f32( v3 ), _mm_cvtss_f32( v2 ), _mm_cvtss_f32( v1 ),
                            _mm_cvtss_f32( v0 ) );
    t1           = _mm_mul_ps( c3, co );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    t5           = _mm_add_ss( t3, t4 );
    return _mm_cvtss_f32( t5 );
  }

  namespace detail {
    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ].

    // a * b = [ a0b0+a1b2  a0b1+a1b3  a2b0+a3b2  a2b1+a3b3 ]
    inline __m128 mat2_mul( __m128 a, __m128 b ) {
      __m128 b0303 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_add_ps( _mm_mul_ps( a, b0303 ), _mm_mul_ps( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m128 mat2_adj_mul( __m128 a, __m128 b ) {
      __m128 a3300 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m128 a1122 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 1, 1 ) ); // [ a1 a1 a2 a2 ]
      __m128 b2301 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a3300, b ), _mm_mul_ps( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m128 mat2_mul_adj( __m128 a, __m128 b ) {
      __m128 b3030 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return _mm_sub_ps( _mm_mul_ps( a, b3030 ), _mm_mul_ps( a1032, b2121 ) );
    }
  } // namespace detail

  // Inverse by the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE SIMD,
  // Explained", 2019): with M = [ A B ; C D ] in 2x2 blocks, # = adjugate and |.| = determinant,
  //   M^-1 = 1/|M| [ ( |D|A - B(D#C) )#   ( |B|C - D(A#B)# )# ]
  //                [ ( |C|B - A(D#C)# )#  ( |A|D - C(A#B) )#  ]
  // Each 2x2 block is one register. |M| is the expansion along row 0 with the adjugate's first
  // column, as in the scalar version: the block formula |A||D| + |B||C| - tr( (A#B)(D#C) ) rounds
  // to exactly 0 far more often for nearly singular float matrices. Accuracy measured against the
  // scalar version: explorations/mat4_inverse.
  // Lanes below: M's elements are mRC (row R, column C); a 2x2 block X is [ x0 x1 x2 x3 ] =
  // [ x0 x1 ; x2 x3 ].
  inline mat4f inverse( const mat4f &M ) {
    __m128 r0 = M._r[0].s;               // [ m00 m01 m02 m03 ]
    __m128 r1 = M._r[1].s;               // [ m10 m11 m12 m13 ]
    __m128 r2 = M._r[2].s;               // [ m20 m21 m22 m23 ]
    __m128 r3 = M._r[3].s;               // [ m30 m31 m32 m33 ]
    __m128 A  = _mm_movelh_ps( r0, r1 ); // [ m00 m01 m10 m11 ]
    __m128 B  = _mm_movehl_ps( r1, r0 ); // [ m02 m03 m12 m13 ]
    __m128 C  = _mm_movelh_ps( r2, r3 ); // [ m20 m21 m30 m31 ]
    __m128 D  = _mm_movehl_ps( r3, r2 ); // [ m22 m23 m32 m33 ]

    // The blocks' determinants
    __m128 r02_even = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m00 m02 m20 m22 ]
    __m128 r13_odd  = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m11 m13 m31 m33 ]
    __m128 r02_odd  = _mm_shuffle_ps( r0, r2, _MM_SHUFFLE( 3, 1, 3, 1 ) ); // [ m01 m03 m21 m23 ]
    __m128 r13_even = _mm_shuffle_ps( r1, r3, _MM_SHUFFLE( 2, 0, 2, 0 ) ); // [ m10 m12 m30 m32 ]
    __m128 det_sub  = _mm_sub_ps( _mm_mul_ps( r02_even, r13_odd ),
                                  _mm_mul_ps( r02_odd, r13_even ) ); // [ |A| |B| |C| |D| ]
    __m128 det_a    = _mm_shuffle_ps( det_sub, det_sub, 0x00 );      // [ |A| |A| |A| |A| ]
    __m128 det_b    = _mm_shuffle_ps( det_sub, det_sub, 0x55 );      // [ |B| |B| |B| |B| ]
    __m128 det_c    = _mm_shuffle_ps( det_sub, det_sub, 0xAA );      // [ |C| |C| |C| |C| ]
    __m128 det_d    = _mm_shuffle_ps( det_sub, det_sub, 0xFF );      // [ |D| |D| |D| |D| ]

    // The four blocks of |M| M^-1, each before its adjugate (X = [ x0 x1 x2 x3 ] and so on):
    // X = |D|A - B(D#C),  Y = |B|C - D(A#B)#,  Z = |C|B - A(D#C)#,  W = |A|D - C(A#B)
    __m128 d_c = detail::mat2_adj_mul( D, C );
    __m128 a_b = detail::mat2_adj_mul( A, B );
    __m128 x   = _mm_sub_ps( _mm_mul_ps( det_d, A ), detail::mat2_mul( B, d_c ) );
    __m128 y   = _mm_sub_ps( _mm_mul_ps( det_b, C ), detail::mat2_mul_adj( D, a_b ) );
    __m128 z   = _mm_sub_ps( _mm_mul_ps( det_c, B ), detail::mat2_mul_adj( A, d_c ) );
    __m128 w   = _mm_sub_ps( _mm_mul_ps( det_a, D ), detail::mat2_mul( C, a_b ) );

    // |M| = row 0 . column 0 of the adjugate, which is [ x3 -x2 z3 -z2 ]
    __m128 x3x2z3z2 = _mm_shuffle_ps( x, z, _MM_SHUFFLE( 2, 3, 2, 3 ) ); // [ x3 x2 z3 z2 ]
    __m128 signs    = _mm_setr_ps( 1.f, -1.f, 1.f, -1.f );               // [ 1 -1 1 -1 ]
    __m128 t        = _mm_mul_ps( r0, _mm_mul_ps( x3x2z3z2, signs ) );   // [ t0 t1 t2 t3 ]
    __m128 t_pairs  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ t1 t0 t3 t2 ]
    t               = _mm_add_ps( t, t_pairs );                          // [ t01 t01 t23 t23 ]
    __m128 t_halves = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ t23 t23 t01 t01 ]
    __m128 det_m    = _mm_add_ps( t, t_halves );                         // [ |M| |M| |M| |M| ]

    // The adjugate's signs and 1 / |M|: X becomes [ x0 -x1 -x2 x3 ] / |M| and so on; the
    // shuffles then swap x0 and x3, completing each block's adjugate, while forming the rows.
    __m128 adj_signs = _mm_setr_ps( 1.f, -1.f, -1.f, 1.f ); // [ 1 -1 -1 1 ]
    __m128 rdet      = _mm_div_ps( adj_signs, det_m );      // [ 1 -1 -1 1 ] / |M|
    x                = _mm_mul_ps( x, rdet );
    y                = _mm_mul_ps( y, rdet );
    z                = _mm_mul_ps( z, rdet );
    w                = _mm_mul_ps( w, rdet );
    mat4f r;
    r._r[0].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ x3 x1 y3 y1 ]
    r._r[1].s = _mm_shuffle_ps( x, y, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ x2 x0 y2 y0 ]
    r._r[2].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 1, 3, 1, 3 ) ); // [ z3 z1 w3 w1 ]
    r._r[3].s = _mm_shuffle_ps( z, w, _MM_SHUFFLE( 0, 2, 0, 2 ) ); // [ z2 z0 w2 w0 ]
    return r;
  }

  inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
    mat4f r;
    r._r[0].s = _mm_mul_ps( a._r[0].s, b._r[0].s );
    r._r[1].s = _mm_mul_ps( a._r[1].s, b._r[1].s );
    r._r[2].s = _mm_mul_ps( a._r[2].s, b._r[2].s );
    r._r[3].s = _mm_mul_ps( a._r[3].s, b._r[3].s );
    return r;
  }

} // namespace styx
