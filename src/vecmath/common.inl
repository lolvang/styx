#pragma once

// What needs nothing of the level it is built for: element access, close, != and the like, written
// once for the scalar, sse, avx and neon code. Included after the level's own files, whose
// operators and constructors it uses.

namespace styx {

  // ---- vec2, vec3, vec4 and quat ---------------------------------------------------------------

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }
  inline bool operator!=( const vec2 &a, const vec2 &b ) { return !( a == b ); }
  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }
  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  inline fp32        vec2f::operator()( uint32 n ) const { return a[n]; }
  inline vec_union_f vec2f::to128() const { return *this; }
  inline bool        operator!=( const vec2f &a, const vec2f &b ) { return !( a == b ); }
  inline bool        close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }
  inline fp32 len_sqr( const vec2f &a ) { return dot( a, a ); }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }
  inline bool operator!=( const vec3 &a, const vec3 &b ) { return !( a == b ); }
  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }
  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline fp32        vec3f::operator()( uint32 n ) const { return a[n]; }
  inline vec_union_f vec3f::to128() const { return *this; }
  inline bool        operator!=( const vec3f &a, const vec3f &b ) { return !( a == b ); }
  inline bool        close( const vec3f &a, const vec3f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }
  inline fp32 len_sqr( const vec3f &a ) { return dot( a, a ); }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }
  inline bool operator!=( const vec4 &a, const vec4 &b ) { return !( a == b ); }
  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }
  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }

  inline fp32        vec4f::operator()( uint32 n ) const { return a[n]; }
  inline vec_union_f vec4f::to128() const { return *this; }
  inline bool        operator!=( const vec4f &a, const vec4f &b ) { return !( a == b ); }
  inline bool        close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }
  inline fp32 len_sqr( const vec4f &a ) { return dot( a, a ); }

  inline fp64 quat::operator()( uint32 n ) const { return a[n]; }
  inline bool operator!=( const quat &a, const quat &b ) { return !( a == b ); }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }

  inline fp32        quatf::operator()( uint32 n ) const { return a[n]; }
  inline vec_union_f quatf::to128() const { return *this; }
  inline bool        operator!=( const quatf &a, const quatf &b ) { return !( a == b ); }
  inline bool        close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }
  inline fp32 len_sqr( const quatf &a ) { return dot( a, a ); }

  // ---- The rotations quat and quatf make -------------------------------------------------------

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    const sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, 0, sc.sin, sc.cos );
  }

  // ---- mat2, mat3 and mat4 ---------------------------------------------------------------------

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }
  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }
  inline bool operator!=( const mat2 &a, const mat2 &b ) { return !( a == b ); }
  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }
  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline void  mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32  mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }
  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }
  inline bool  operator!=( const mat2f &a, const mat2f &b ) { return !( a == b ); }
  inline bool  close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }
  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline vec3 mat3::operator()( uint32 n ) const { return *( (const vec3 *)&_r[n] ); }
  inline void mat3::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat3::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }
  inline mat3 mat3::identity() { return mat3( 1, 0, 0, 0, 1, 0, 0, 0, 1 ); }
  inline bool operator!=( const mat3 &a, const mat3 &b ) { return !( a == b ); }
  inline bool close( const mat3 &a, const mat3 &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }
  inline mat3 operator*( const fp64 v, const mat3 &m ) { return m * v; }

  inline vec3f mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }
  inline void  mat3f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }
  inline mat3f mat3f::identity() { return mat3f( 1, 0, 0, 0, 1, 0, 0, 0, 1 ); }
  inline bool  operator!=( const mat3f &a, const mat3f &b ) { return !( a == b ); }
  inline bool  close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }
  inline mat3f operator*( const fp32 v, const mat3f &m ) { return m * v; }

  inline vec4 mat4::operator()( uint32 n ) const { return *( (const vec4 *)&_r[n] ); }
  inline void mat4::set( uint32 row, uint32 col, fp64 v ) { _r[row].a[col] = v; }
  inline fp64 mat4::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }
  inline mat4 mat4::identity() { return mat4( 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ); }
  inline bool operator!=( const mat4 &a, const mat4 &b ) { return !( a == b ); }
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
  inline mat4 operator*( const fp64 v, const mat4 &m ) { return m * v; }

  inline vec4f mat4f::operator()( uint32 n ) const { return *( (const vec4f *)&_r[n] ); }
  inline void  mat4f::set( uint32 row, uint32 col, fp32 v ) { _r[row].a[col] = v; }
  inline fp32  mat4f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }
  inline mat4f mat4f::identity() { return mat4f( 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ); }
  inline bool  operator!=( const mat4f &a, const mat4f &b ) { return !( a == b ); }
  inline bool  close( const mat4f &a, const mat4f &b ) {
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
  inline mat4f operator*( const fp32 v, const mat4f &m ) { return m * v; }

  // ---- Determinant of 3 x 3 --------------------------------------------------------------------

  // For the levels where a chain of products and sums gains nothing in SIMD registers.
  namespace helpers {
    // With m's rows [ a b c ] [ d e f ] [ g h i ], added in this order, fused with VECMATH_HAS_FMA:
    //   ( a e ) i + ( b f ) g + ( c d ) h - ( c e ) g - ( b d ) i - ( a f ) h
    template <typename T, typename M> inline T determinant3( const M &m ) {
      const T a = m._r[0].x, b = m._r[0].y, c = m._r[0].z;
      const T d = m._r[1].x, e = m._r[1].y, f = m._r[1].z;
      const T g = m._r[2].x, h = m._r[2].y, i = m._r[2].z;
      T       s = fmadd( a * e, i, b * f * g );
      s         = fmadd( c * d, h, s );
      s         = fnmadd( c * e, g, s );
      s         = fnmadd( b * d, i, s );
      return fnmadd( a * f, h, s );
    }
  } // namespace helpers

#if !defined( VECMATH_HAS_AVX )
  inline fp64 determinant( const mat3 &m ) { return helpers::determinant3<fp64>( m ); }
#endif
#if !defined( VECMATH_HAS_SSE2 )
  inline fp32 determinant( const mat3f &m ) { return helpers::determinant3<fp32>( m ); }
#endif

} // namespace styx
