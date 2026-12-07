#pragma once

namespace styx {


  // clang-format off
    inline mat3f::mat3f( fp32 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = 0;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = 0;
    }

    inline mat3f::mat3f(
      fp32 m00, fp32 m01, fp32 m02,
      fp32 m10, fp32 m11, fp32 m12,
      fp32 m20, fp32 m21, fp32 m22
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = 0;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = 0;
    }

    inline mat3f::mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = 0;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = 0;
    }
  // clang-format on

  inline mat3f::mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
    _r[0].s = r0;
    _r[0].w = 0;
    _r[1].s = r1;
    _r[1].w = 0;
    _r[2].s = r2;
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 ) {
    _r[0].x = fp32( r0.a[0] );
    _r[0].y = fp32( r0.a[1] );
    _r[0].z = fp32( r0.a[2] );
    _r[0].w = 0;
    _r[1].x = fp32( r1.a[0] );
    _r[1].y = fp32( r1.a[1] );
    _r[1].z = fp32( r1.a[2] );
    _r[1].w = 0;
    _r[2].x = fp32( r2.a[0] );
    _r[2].y = fp32( r2.a[1] );
    _r[2].z = fp32( r2.a[2] );
    _r[2].w = 0;
  }

  inline mat3f::mat3f( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
  }

  inline mat3f &mat3f::operator=( const mat3f &o ) {
    VECMATH_CHECK_ALIGN( mat3f );
    _r[0] = o._r[0];
    _r[1] = o._r[1];
    _r[2] = o._r[2];
    return *this;
  }

  // clang-format off
    inline mat3f &mat3f::operator+=( const mat3f &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z;
      return *this;
    }

    inline mat3f &mat3f::operator-=( const mat3f &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z;
      return *this;
    }
  // clang-format on

  inline mat3f &mat3f::operator*=( const mat3f &o ) {
    mat3f r;
    r._r[0].a[3] = 0;
    r._r[1].a[3] = 0;
    r._r[2].a[3] = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          _r[i].a[2], o._r[2].a[j],
          helpers::fmadd( _r[i].a[0], o._r[0].a[j], _r[i].a[1] * o._r[1].a[j] )
        );
      }
    }
    *this = r;
    return *this;
  }

  // clang-format off
    inline mat3f & mat3f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o;
      return *this;
    }

    inline mat3f & mat3f::operator/=(fp32 o) {
      _r[0].x /= o; _r[0].y /= o; _r[0].z /= o;
      _r[1].x /= o; _r[1].y /= o; _r[1].z /= o;
      _r[2].x /= o; _r[2].y /= o; _r[2].z /= o;
      return *this;
    }
  // clang-format on

  inline vec3f       &mat3f::operator()( uint32 n ) { return *( (vec3f *)&_r[n] ); }
  inline const vec3f &mat3f::operator()( uint32 n ) const { return *( (const vec3f *)&_r[n] ); }

  inline fp32 &mat3f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }
  inline fp32  mat3f::operator()( uint32 row, uint32 col ) const { return _r[row].a[col]; }

  inline mat3f mat3f::identity() {
    mat3f r( 0 );
    r._r[0].x = 1;
    r._r[1].y = 1;
    r._r[2].z = 1;
    return r;
  }

  inline bool operator==( const mat3f &a, const mat3f &b ) {
    return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
           a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
           a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
           a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w;
  }

  inline bool operator!=( const mat3f &a, const mat3f &b ) {
    return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
           a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
           a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
           a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w;
  }

  inline bool close( const mat3f &a, const mat3f &b ) {
    return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
           close( a._r[0].z, b._r[0].z ) && close( a._r[1].x, b._r[1].x ) &&
           close( a._r[1].y, b._r[1].y ) && close( a._r[1].z, b._r[1].z ) &&
           close( a._r[2].x, b._r[2].x ) && close( a._r[2].y, b._r[2].y ) &&
           close( a._r[2].z, b._r[2].z );
  }

  inline mat3f operator-( const mat3f &m ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = -m._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator+( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator-( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator*( const mat3f &a, const mat3f &b ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = helpers::fmadd(
          a._r[i].a[2], b._r[2].a[j],
          helpers::fmadd( a._r[i].a[0], b._r[0].a[j], a._r[i].a[1] * b._r[1].a[j] )
        );
      }
    }
    return r;
  }

  inline vec3f operator*( const vec3f &v, const mat3f &m ) {
    vec3f r;
    r.x = helpers::fmadd( v.z, m._r[2].x, helpers::fmadd( v.x, m._r[0].x, v.y * m._r[1].x ) );
    r.y = helpers::fmadd( v.z, m._r[2].y, helpers::fmadd( v.x, m._r[0].y, v.y * m._r[1].y ) );
    r.z = helpers::fmadd( v.z, m._r[2].z, helpers::fmadd( v.x, m._r[0].z, v.y * m._r[1].z ) );
    r.w = 0;
    return r;
  }

  inline vec3f operator*( const mat3f &m, const vec3f &v ) {
    vec3f r;
    r.x = helpers::fmadd( m._r[0].z, v.z, helpers::fmadd( m._r[0].x, v.x, m._r[0].y * v.y ) );
    r.y = helpers::fmadd( m._r[1].z, v.z, helpers::fmadd( m._r[1].x, v.x, m._r[1].y * v.y ) );
    r.z = helpers::fmadd( m._r[2].z, v.z, helpers::fmadd( m._r[2].x, v.x, m._r[2].y * v.y ) );
    r.w = 0;
    return r;
  }

  inline mat3f operator*( const mat3f &m, const fp32 v ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator*( const fp32 v, const mat3f &m ) {
    return mat3f(
      m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[1].x * v, m._r[1].y * v, m._r[1].z * v,
      m._r[2].x * v, m._r[2].y * v, m._r[2].z * v
    );
  }

  inline mat3f operator/( const mat3f &a, const mat3f &b ) {
    mat3f r( 0 );
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = a._r[i].a[j] / b._r[i].a[j];
      }
    }
    return r;
  }

  inline mat3f operator/( const mat3f &m, const fp32 &s ) {
    // clang-format off
      return mat3f(
        m._r[0].x/s, m._r[0].y/s, m._r[0].z/s,
        m._r[1].x/s, m._r[1].y/s, m._r[1].z/s,
        m._r[2].x/s, m._r[2].y/s, m._r[2].z/s
      );
    // clang-format on
  }

  inline mat3f transpose( const mat3f &m ) {
    mat3f r;
    r._r[0].w = 0;
    r._r[1].w = 0;
    r._r[2].w = 0;
    for( uint32 i = 0; i < 3; ++i ) {
      for( uint32 j = 0; j < 3; ++j ) {
        r._r[i].a[j] = m._r[j].a[i];
      }
    }
    return r;
  }

  inline fp32 determinant( const mat3f &m ) {
    // clang-format off
      fp32 a = m._r[0].x; fp32 b = m._r[0].y; fp32 c = m._r[0].z;
      fp32 d = m._r[1].x; fp32 e = m._r[1].y; fp32 f = m._r[1].z;
      fp32 g = m._r[2].x; fp32 h = m._r[2].y; fp32 i = m._r[2].z;
      fp32 s = helpers::fmadd( a*e, i, b*f*g );
      s = helpers::fmadd( c*d, h, s );
      s = helpers::fnmadd( c*e, g, s );
      s = helpers::fnmadd( b*d, i, s );
      return helpers::fnmadd( a*f, h, s );
    // clang-format on
  }

  inline mat3f inverse( const mat3f &m ) {
    vec3f x0  = vec3f( m._r[0].x, m._r[1].x, m._r[2].x );
    vec3f x1  = vec3f( m._r[0].y, m._r[1].y, m._r[2].y );
    vec3f x2  = vec3f( m._r[0].z, m._r[1].z, m._r[2].z );
    fp32  det = dot( x0, cross( x1, x2 ) );
    return mat3f( cross( x1, x2 ), cross( x2, x0 ), cross( x0, x1 ) ) / det;
  }

  inline mat3f per_elem_mul( const mat3f &a, const mat3f &b ) {
    // clang-format off
      return mat3f(
        a._r[0].x*b._r[0].x, a._r[0].y*b._r[0].y, a._r[0].z*b._r[0].z,
        a._r[1].x*b._r[1].x, a._r[1].y*b._r[1].y, a._r[1].z*b._r[1].z,
        a._r[2].x*b._r[2].x, a._r[2].y*b._r[2].y, a._r[2].z*b._r[2].z
      );
    // clang-format on
  }

} // namespace styx
