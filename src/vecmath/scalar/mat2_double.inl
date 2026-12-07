#pragma once

// mat2 (double) in the scalar build: the four elements a[2 * row + col], one at a time.

namespace styx {

  // clang-format off
  inline mat2::mat2( fp64 s ) {
    _m.a[0] = s; _m.a[1] = s;
    _m.a[2] = s; _m.a[3] = s;
  }

  inline mat2::mat2(
    fp64 m00, fp64 m01,
    fp64 m10, fp64 m11
  ) {
    _m.a[0] = m00; _m.a[1] = m01;
    _m.a[2] = m10; _m.a[3] = m11;
  }

  inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
    _m.a[0] = r0.x; _m.a[1] = r0.y;
    _m.a[2] = r1.x; _m.a[3] = r1.y;
  }

  inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
    _m.a[0] = fp64( lane( r0, 0 ) ); _m.a[1] = fp64( lane( r0, 1 ) );
    _m.a[2] = fp64( lane( r1, 0 ) ); _m.a[3] = fp64( lane( r1, 1 ) );
  }

  inline mat2::mat2( const vec_union &r0, const vec_union &r1 ) {
    _m.a[0] = r0.a[0]; _m.a[1] = r0.a[1];
    _m.a[2] = r1.a[0]; _m.a[3] = r1.a[1];
  }
  // clang-format on

  inline mat2 &mat2::operator=( const mat2 &o ) {
    VECMATH_CHECK_ALIGN( mat2 );
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] = o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator+=( const mat2 &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] += o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator-=( const mat2 &o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] -= o._m.a[i];
    }
    return *this;
  }

  inline mat2 &mat2::operator*=( const mat2 &o ) {
    *this = *this * o;
    return *this;
  }

  inline mat2 &mat2::operator*=( fp64 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] *= o;
    }
    return *this;
  }

  inline mat2 &mat2::operator/=( fp64 o ) {
    for( uint32 i = 0; i < 4; ++i ) {
      _m.a[i] /= o;
    }
    return *this;
  }

  inline vec2 mat2::operator()( uint32 n ) const { return vec2( _m.a[2 * n], _m.a[2 * n + 1] ); }

  inline void mat2::set( uint32 row, uint32 col, fp64 v ) { _m.a[2 * row + col] = v; }
  inline fp64 mat2::operator()( uint32 row, uint32 col ) const { return _m.a[2 * row + col]; }

  inline mat2 mat2::identity() { return mat2( 1, 0, 0, 1 ); }

  inline bool operator==( const mat2 &a, const mat2 &b ) {
    return a._m.a[0] == b._m.a[0] && a._m.a[1] == b._m.a[1] && a._m.a[2] == b._m.a[2] &&
           a._m.a[3] == b._m.a[3];
  }

  inline bool operator!=( const mat2 &a, const mat2 &b ) {
    return a._m.a[0] != b._m.a[0] || a._m.a[1] != b._m.a[1] || a._m.a[2] != b._m.a[2] ||
           a._m.a[3] != b._m.a[3];
  }

  inline bool close( const mat2 &a, const mat2 &b ) {
    return close( a._m.a[0], b._m.a[0] ) && close( a._m.a[1], b._m.a[1] ) &&
           close( a._m.a[2], b._m.a[2] ) && close( a._m.a[3], b._m.a[3] );
  }

  inline mat2 operator-( const mat2 &m ) {
    return mat2( -m._m.a[0], -m._m.a[1], -m._m.a[2], -m._m.a[3] );
  }

  inline mat2 operator+( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] + b._m.a[0], a._m.a[1] + b._m.a[1], a._m.a[2] + b._m.a[2], a._m.a[3] + b._m.a[3]
    );
  }

  inline mat2 operator-( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] - b._m.a[0], a._m.a[1] - b._m.a[1], a._m.a[2] - b._m.a[2], a._m.a[3] - b._m.a[3]
    );
  }

  // Element ( i, j ) is fmadd( a[i][0], b[0][j], a[i][1] b[1][j] ).
  inline mat2 operator*( const mat2 &a, const mat2 &b ) {
    // clang-format off
    return mat2(
      helpers::fmadd( a._m.a[0], b._m.a[0], a._m.a[1] * b._m.a[2] ), helpers::fmadd( a._m.a[0], b._m.a[1], a._m.a[1] * b._m.a[3] ),
      helpers::fmadd( a._m.a[2], b._m.a[0], a._m.a[3] * b._m.a[2] ), helpers::fmadd( a._m.a[2], b._m.a[1], a._m.a[3] * b._m.a[3] )
    );
    // clang-format on
  }

  inline vec2 operator*( const vec2 &v, const mat2 &m ) {
    return vec2(
      helpers::fmadd( v.x, m._m.a[0], v.y * m._m.a[2] ),
      helpers::fmadd( v.x, m._m.a[1], v.y * m._m.a[3] )
    );
  }

  inline vec2 operator*( const mat2 &m, const vec2 &v ) {
    return vec2(
      helpers::fmadd( m._m.a[0], v.x, m._m.a[1] * v.y ),
      helpers::fmadd( m._m.a[2], v.x, m._m.a[3] * v.y )
    );
  }

  inline mat2 operator*( const mat2 &m, const fp64 v ) {
    return mat2( m._m.a[0] * v, m._m.a[1] * v, m._m.a[2] * v, m._m.a[3] * v );
  }

  inline mat2 operator*( const fp64 v, const mat2 &m ) { return m * v; }

  inline mat2 operator/( const mat2 &m, const fp64 &s ) {
    return mat2( m._m.a[0] / s, m._m.a[1] / s, m._m.a[2] / s, m._m.a[3] / s );
  }

  inline mat2 transpose( const mat2 &m ) {
    return mat2( m._m.a[0], m._m.a[2], m._m.a[1], m._m.a[3] );
  }

  inline fp64 determinant( const mat2 &m ) {
    return helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
  }

  inline mat2 inverse( const mat2 &m ) {
    fp64 det = helpers::fmsub( m._m.a[0], m._m.a[3], m._m.a[1] * m._m.a[2] );
    return mat2( m._m.a[3], -m._m.a[1], -m._m.a[2], m._m.a[0] ) / det;
  }

  inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
    return mat2(
      a._m.a[0] * b._m.a[0], a._m.a[1] * b._m.a[1], a._m.a[2] * b._m.a[2], a._m.a[3] * b._m.a[3]
    );
  }

} // namespace styx
