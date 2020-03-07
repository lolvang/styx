#pragma once

namespace styx {


  // clang-format off
    inline mat4f::mat4f(fp32 s) {
      _r[0].s = _mm_set_ps1(s);
      _r[1].s = _mm_set_ps1(s);
      _r[2].s = _mm_set_ps1(s);
      _r[3].s = _mm_set_ps1(s);      
    }

    inline mat4f::mat4f(
      fp32 m00, fp32 m01, fp32 m02, fp32 m03,
      fp32 m10, fp32 m11, fp32 m12, fp32 m13,
      fp32 m20, fp32 m21, fp32 m22, fp32 m23,
      fp32 m30, fp32 m31, fp32 m32, fp32 m33
    ) {
      _r[0].s = _mm_set_ps(  m03,m02,m01,m00);
      _r[1].s = _mm_set_ps(  m13,m12,m11,m10);
      _r[2].s = _mm_set_ps(  m23,m22,m21,m20);
      _r[3].s = _mm_set_ps(  m33,m32,m31,m30);      
    }

    inline mat4f::mat4f(const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3) {
      _r[0].s = r0.s;
      _r[1].s = r1.s;
      _r[2].s = r2.s;
      _r[3].s = r3.s;      
    }
  // clang-format on
  inline mat4f::mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 ) {
    _r[0].s = r0;
    _r[1].s = r1;
    _r[2].s = r2;
    _r[3].s = r3;
  }

  // clang-format off
    inline mat4f::mat4f(const __m256d &r0, const __m256d &r1, const __m256d &r2, const __m256d &r3) {
      _r[0].x = (fp32)r0.m256d_f64[0]; _r[0].y = (fp32)r0.m256d_f64[1];
      _r[0].z = (fp32)r0.m256d_f64[2]; _r[0].w = (fp32)r0.m256d_f64[3];
      _r[1].x = (fp32)r1.m256d_f64[0]; _r[1].y = (fp32)r1.m256d_f64[1];
      _r[1].z = (fp32)r1.m256d_f64[2]; _r[1].w = (fp32)r1.m256d_f64[3];
      _r[2].x = (fp32)r2.m256d_f64[0]; _r[2].y = (fp32)r2.m256d_f64[1];
      _r[2].z = (fp32)r2.m256d_f64[2]; _r[2].w = (fp32)r2.m256d_f64[3];
      _r[3].x = (fp32)r3.m256d_f64[0]; _r[3].y = (fp32)r3.m256d_f64[1];
      _r[3].z = (fp32)r3.m256d_f64[2]; _r[3].w = (fp32)r3.m256d_f64[3];
    }
  // clang-format on

  inline mat4f &mat4f::operator=( const mat4f &o ) {
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    _r[3] = o._r[3];
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator+=(const mat4f &o) {
      _r[0].s = _mm_add_ps(_r[0].s, o._r[0].s);
      _r[1].s = _mm_add_ps(_r[1].s, o._r[1].s);
      _r[2].s = _mm_add_ps(_r[2].s, o._r[2].s);
      _r[3].s = _mm_add_ps(_r[3].s, o._r[3].s);      
      return *this;
    }

    inline mat4f & mat4f::operator-=(const mat4f &o) {
      _r[0].s = _mm_sub_ps(_r[0].s, o._r[0].s);
      _r[1].s = _mm_sub_ps(_r[1].s, o._r[1].s);
      _r[2].s = _mm_sub_ps(_r[2].s, o._r[2].s);
      _r[3].s = _mm_sub_ps(_r[3].s, o._r[3].s);      
      return *this;
    }
  // clang-format on

  inline mat4f &mat4f::operator*=( const mat4f &o ) {
    mat4f ot = transpose( o );
    mat4f r;
    for( auto i = 0; i < 4; ++i ) {
      for( auto j = 0; j < 4; ++j ) {
        __m128 tmp   = _mm_mul_ps( _r[i].s, ot._r[j].s );
        __m128 shuf  = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
        __m128 sums  = _mm_add_ps( tmp, shuf );
        shuf         = _mm_movehl_ps( shuf, sums );
        sums         = _mm_add_ss( sums, shuf );
        r._r[i].a[j] = _mm_cvtss_f32( sums );
      }
    }
    _r[0].s = r._r[0].s;
    _r[1].s = r._r[1].s;
    _r[2].s = r._r[2].s;
    _r[3].s = r._r[3].s;
    return *this;
  }

  // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      _r[0].s = _mm_mul_ps(_r[0].s, _mm_set_ps1(o));
      _r[1].s = _mm_mul_ps(_r[1].s, _mm_set_ps1(o));
      _r[2].s = _mm_mul_ps(_r[2].s, _mm_set_ps1(o));
      _r[3].s = _mm_mul_ps(_r[3].s, _mm_set_ps1(o));      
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

  inline mat4f operator*( const mat4f &a, const mat4f &b ) {
    mat4f bt = transpose( b );
    mat4f r;
    for( auto i = 0; i < 4; ++i ) {
      for( auto j = 0; j < 4; ++j ) {
        __m128 tmp   = _mm_mul_ps( a._r[i].s, bt._r[j].s );
        __m128 shuf  = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
        __m128 sums  = _mm_add_ps( tmp, shuf );
        shuf         = _mm_movehl_ps( shuf, sums );
        sums         = _mm_add_ss( sums, shuf );
        r._r[i].a[j] = _mm_cvtss_f32( sums );
      }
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
    mat4f r;
    r._r[0].s = _mm_mul_ps( m._r[0].s, _mm_set_ps1( v ) );
    r._r[1].s = _mm_mul_ps( m._r[1].s, _mm_set_ps1( v ) );
    r._r[2].s = _mm_mul_ps( m._r[2].s, _mm_set_ps1( v ) );
    r._r[3].s = _mm_mul_ps( m._r[3].s, _mm_set_ps1( v ) );
    return r;
  }

  inline mat4f operator*( const fp32 v, const mat4f &m ) {
    return mat4f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                  m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                  m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                  m._r[3].w * v );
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

  inline mat4f inverse( const mat4f &M ) {
    __m128 r00s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r00( r00s );
    __m128 r10s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r10( r10s );
    __m128 r20s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r20( r20s );
    __m128 r30s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r30( r30s );

    __m128 r01s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r01( r01s );
    __m128 r11s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r11( r11s );
    __m128 r21s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r21( r21s );
    __m128 r31s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r31( r31s );

    __m128 r02s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r02( r02s );
    __m128 r12s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r12( r12s );
    __m128 r22s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r22( r22s );
    __m128 r32s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r32( r32s );

    vec3f r03( M._r[0].s );
    vec3f r13( M._r[1].s );
    vec3f r23( M._r[2].s );
    vec3f r33( M._r[3].s );

    __m128 invo = _mm_set_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 inve = _mm_set_ps( -0.f, 0.f, -0.f, 0.f );

    vec3f x001 = cross( r00, r10 );
    vec3f x023 = cross( r20, r30 );
    vec4f C0( dot( r10, x023 ), dot( r00, x023 ), dot( r30, x001 ), dot( r20, x001 ) );
    C0.s = _mm_xor_ps( C0.s, inve );

    vec3f x101 = cross( r01, r11 );
    vec3f x123 = cross( r21, r31 );
    vec4f C1( dot( r11, x123 ), dot( r01, x123 ), dot( r31, x101 ), dot( r21, x101 ) );
    C1.s = _mm_xor_ps( C1.s, invo );

    vec3f x201 = cross( r02, r12 );
    vec3f x223 = cross( r22, r32 );
    vec4f C2( dot( r12, x223 ), dot( r02, x223 ), dot( r32, x201 ), dot( r22, x201 ) );
    C2.s = _mm_xor_ps( C2.s, inve );

    vec3f x301 = cross( r03, r13 );
    vec3f x323 = cross( r23, r33 );
    vec4f C3( dot( r13, x323 ), dot( r03, x323 ), dot( r33, x301 ), dot( r23, x301 ) );
    C3.s = _mm_xor_ps( C3.s, invo );

    __m128 t1 = _mm_unpackhi_ps( M._r[0].s, M._r[1].s ); // C G D H
    __m128 t2 = _mm_unpackhi_ps( M._r[2].s, M._r[3].s ); // K O L P
    __m128 c3 = _mm_movehl_ps( t2, t1 );

    t1             = _mm_mul_ps( c3, C3.s );
    t2             = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 t3      = _mm_add_ps( t1, t2 );
    __m128 t4      = _mm_movehl_ps( t2, t3 );
    __m128 t5      = _mm_add_ss( t3, t4 );
    fp32   det     = _mm_cvtss_f32( t5 );
    fp32   det_inv = ( 1 / det );

    mat4f adj( C0, C1, C2, C3 );
    return det_inv * adj;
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
