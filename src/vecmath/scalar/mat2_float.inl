#pragma once

// mat2f in the scalar build: the four elements a[2 * row + col], one at a time.

namespace styx {

  // clang-format off
  inline mat2f::mat2f( fp32 s ) {
    _m.a[0] = s; _m.a[1] = s;
    _m.a[2] = s; _m.a[3] = s;
  }

  inline mat2f::mat2f(
    fp32 m00, fp32 m01,
    fp32 m10, fp32 m11
  ) {
    _m.a[0] = m00; _m.a[1] = m01;
    _m.a[2] = m10; _m.a[3] = m11;
  }

  inline mat2f::mat2f( const vec2f &r0, const vec2f &r1 ) {
    _m.a[0] = r0.x; _m.a[1] = r0.y;
    _m.a[2] = r1.x; _m.a[3] = r1.y;
  }

  inline mat2f::mat2f( const __m128 &r0, const __m128 &r1 ) {
    _m.a[0] = lane( r0, 0 ); _m.a[1] = lane( r0, 1 );
    _m.a[2] = lane( r1, 0 ); _m.a[3] = lane( r1, 1 );
  }

  inline mat2f::mat2f( const vec_union &r0, const vec_union &r1 ) {
    _m.a[0] = fp32( r0.a[0] ); _m.a[1] = fp32( r0.a[1] );
    _m.a[2] = fp32( r1.a[0] ); _m.a[3] = fp32( r1.a[1] );
  }
  // clang-format on

  inline mat2f &mat2f::operator=( const mat2f &o ) {
    VECMATH_CHECK_ALIGN( mat2f );
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] = o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator+=( const mat2f &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] += o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator-=( const mat2f &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] -= o._m.a[i];
    }
    return *this;
  }

  inline mat2f &mat2f::operator*=( const mat2f &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat2f &mat2f::operator*=( fp32 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] *= o;
    }
    return *this;
  }

  inline mat2f &mat2f::operator/=( fp32 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] /= o;
    }
    return *this;
  }

  inline vec2f mat2f::operator()( uint32 n ) const { return vec2f( _m.a[2 * n], _m.a[2 * n + 1] ); }

  inline void mat2f::set( uint32 row, uint32 col, fp32 v ) { _m.a[2 * row + col] = v; }
  inline fp32 mat2f::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2f mat2f::identity() { return mat2f( 1, 0, 0, 1 ); }

  inline bool operator==( const mat2f &a, const mat2f &b ) {
    return a._m.a[0] == b._m.a[0] && a._m.a[1] == b._m.a[1] && a._m.a[2] == b._m.a[2] &&
           a._m.a[3] == b._m.a[3];
  }

  inline bool operator!=( const mat2f &a, const mat2f &b ) {
    return a._m.a[0] != b._m.a[0] || a._m.a[1] != b._m.a[1] || a._m.a[2] != b._m.a[2] ||
           a._m.a[3] != b._m.a[3];
  }

  inline bool close( const mat2f &a, const mat2f &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2f operator-( const mat2f &m ) {
    return mat2f( -m._m.a[0], -m._m.a[1], -m._m.a[2], -m._m.a[3] );
  }

  inline mat2f operator+( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] + b._m.a[0], a._m.a[1] + b._m.a[1], a._m.a[2] + b._m.a[2], a._m.a[3] + b._m.a[3]
    );
  }

  inline mat2f operator-( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] - b._m.a[0], a._m.a[1] - b._m.a[1], a._m.a[2] - b._m.a[2], a._m.a[3] - b._m.a[3]
    );
  }

  // Element ( i, j ) is fmadd( a[i][0], b[0][j], a[i][1] b[1][j] ).
  inline mat2f operator*( const mat2f &a, const mat2f &b ) {
    // clang-format off
    return mat2f(
      helpers::fmadd( a._m.a[0], b._m.a[0], a._m.a[1] * b._m.a[2] ), helpers::fmadd( a._m.a[0], b._m.a[1], a._m.a[1] * b._m.a[3] ),
      helpers::fmadd( a._m.a[2], b._m.a[0], a._m.a[3] * b._m.a[2] ), helpers::fmadd( a._m.a[2], b._m.a[1], a._m.a[3] * b._m.a[3] )
    );
    // clang-format on
  }

  inline vec2f operator*( const vec2f &v, const mat2f &m ) {
    return vec2f(
      helpers::fmadd( v.x, m._m.a[0], v.y * m._m.a[2] ),
      helpers::fmadd( v.x, m._m.a[1], v.y * m._m.a[3] )
    );
  }

  inline vec2f operator*( const mat2f &m, const vec2f &v ) {
    return vec2f(
      helpers::fmadd( m._m.a[0], v.x, m._m.a[1] * v.y ),
      helpers::fmadd( m._m.a[2], v.x, m._m.a[3] * v.y )
    );
  }

  inline mat2f operator*( const mat2f &m, const fp32 v ) {
    return mat2f( m._m.a[0] * v, m._m.a[1] * v, m._m.a[2] * v, m._m.a[3] * v );
  }

  inline mat2f operator*( const fp32 v, const mat2f &m ) { return m * v; }

  inline mat2f operator/( const mat2f &m, const fp32 &s ) {
    return mat2f( m._m.a[0] / s, m._m.a[1] / s, m._m.a[2] / s, m._m.a[3] / s );
  }

  inline mat2f transpose( const mat2f &m ) {
    return mat2f( m._m.a[0], m._m.a[2], m._m.a[1], m._m.a[3] );
  }

  inline fp32 determinant( const mat2f &m ) {
    return helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
  }

  inline mat2f inverse( const mat2f &m ) {
    fp32 det = helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
    return mat2f( m._m.a[3], -m._m.a[1], -m._m.a[2], m._m.a[0] ) / det;
  }

  inline mat2f per_elem_mul( const mat2f &a, const mat2f &b ) {
    return mat2f(
      a._m.a[0] * b._m.a[0], a._m.a[1] * b._m.a[1], a._m.a[2] * b._m.a[2], a._m.a[3] * b._m.a[3]
    );
  }

} // namespace styx
