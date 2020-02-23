#pragma once
#define VECMATH_AVX2
#include "../mat2.h"
// TODO: whole file uses fp64 implementation, implement avx2 version
namespace styx {
  namespace vecmath {
    using math::close;
    // clang-format off
    inline mat2::mat2( fp64 s ){
      _r[0].x = s; _r[0].y = s; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = s; _r[1].y = s; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2(
      fp64 m00, fp64 m01,
      fp64 m10, fp64 m11
    ){
      _r[0].x = m00; _r[0].y = m01; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = 0; _r[1].w = 0;
    }

    inline mat2::mat2( const vec2 &r0, const vec2 &r1 ) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = 0; _r[0].w = 0;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = 0; _r[1].w = 0;
    }
    // clang-format on

    inline mat2::mat2( const __m128 &r0, const __m128 &r1 ) {
      _r[0].x = fp64( r0.m128_f32[0] );
      _r[0].y = fp64( r0.m128_f32[1] );
      _r[0].z = 0;
      _r[0].w = 0;
      _r[1].x = fp64( r1.m128_f32[0] );
      _r[1].y = fp64( r1.m128_f32[1] );
      _r[1].z = 0;
      _r[1].w = 0;
    }

    inline mat2::mat2( const __m256d &r0, const __m256d &r1 ) {
      _r[0].s = r0;
      _r[0].z = 0;
      _r[0].w = 0;
      _r[1].s = r1;
      _r[1].w = 0;
      _r[1].z = 0;
    }

    inline mat2 &mat2::operator=( const mat2 &o ) {
      _r[0] = o._r[0];
      _r[1] = o._r[1];
      return *this;
    }

    // clang-format off
    inline mat2 &mat2::operator+=( const mat2 &o ) {
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y;
      return *this;
    }

    inline mat2 &mat2::operator-=( const mat2 &o ) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y;
      return *this;
    }
    // clang-format on

    inline mat2 &mat2::operator*=( const mat2 &o ) {
      mat2 r;
      r._r[0].a[3] = 0;
      r._r[1].a[3] = 0;
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j];
        }
      }
      *this = r;
      return *this;
    }

    // clang-format off
    inline mat2 & mat2::operator*=(fp64 o) {
      _r[0].x *= o; _r[0].y *= o;
      _r[1].x *= o; _r[1].y *= o;
      return *this;
    }

    inline mat2 & mat2::operator/=(fp64 o) {
      _r[0].x /= o; _r[0].y /= o;
      _r[1].x /= o; _r[1].y /= o;
      return *this;
    }
    // clang-format on

    inline vec2 &mat2::operator()( uint32 n ) { return *( (vec2 *)&_r[n] ); }

    inline fp64 &mat2::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

    inline mat2 mat2::identity() {
      mat2 r( 0 );
      r._r[0].x = 1;
      r._r[1].y = 1;
      return r;
    }

    inline bool operator==( const mat2 &a, const mat2 &b ) {
      return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[1].x == b._r[1].x &&
             a._r[1].y == b._r[1].y;
    }

    inline bool operator!=( const mat2 &a, const mat2 &b ) {
      return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[1].x != b._r[1].x ||
             a._r[1].y != b._r[1].y;
    }

    inline bool close( const mat2 &a, const mat2 &b ) {
      return close( a._r[0].x, b._r[0].x ) && close( a._r[0].y, b._r[0].y ) &&
             close( a._r[1].x, b._r[1].x ) && close( a._r[1].y, b._r[1].y );
    }

    inline mat2 operator-( const mat2 &m ) {
      mat2 r( 0 );
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = -m._r[i].a[j];
        }
      }
      return r;
    }

    inline mat2 operator+( const mat2 &a, const mat2 &b ) {
      mat2 r( 0 );
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
        }
      }
      return r;
    }

    inline mat2 operator-( const mat2 &a, const mat2 &b ) {
      mat2 r( 0 );
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
        }
      }
      return r;
    }

    inline mat2 operator*( const mat2 &a, const mat2 &b ) {
      mat2 r;
      r._r[0].w = 0;
      r._r[1].w = 0;
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j];
        }
      }
      return r;
    }

    inline vec2 operator*( const vec2 &v, const mat2 &m ) {
      vec2 r;
      r.x = v.x * m._r[0].x + v.y * m._r[1].x;
      r.y = v.x * m._r[0].y + v.y * m._r[1].y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2 operator*( const mat2 &m, const vec2 &v ) {
      vec2 r;
      r.x = m._r[0].x * v.x + m._r[0].y * v.y;
      r.y = m._r[1].x * v.x + m._r[1].y * v.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline mat2 operator*( const mat2 &m, const fp64 v ) {
      return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
    }

    inline mat2 operator*( const fp64 v, const mat2 &m ) {
      return mat2( m._r[0].x * v, m._r[0].y * v, m._r[1].x * v, m._r[1].y * v );
    }

    inline mat2 operator/( const mat2 &m, const fp64 &s ) {
      return mat2( m._r[0].x / s, m._r[0].y / s, m._r[1].x / s, m._r[1].y / s );
    }

    inline mat2 transpose( const mat2 &m ) {
      mat2 r;
      for( auto i = 0; i < 2; ++i ) {
        for( auto j = 0; j < 2; ++j ) {
          r._r[i].a[j] = m._r[j].a[i];
        }
      }
      return r;
    }

    inline fp64 determinant( const mat2 &m ) {
      return m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
    }

    inline mat2 inverse( const mat2 &m ) {
      fp64 det = m._r[0].x * m._r[1].y - m._r[0].y * m._r[1].x;
      return mat2( m._r[1].y, -m._r[0].y, -m._r[1].x, m._r[0].x ) / det;
    }

    inline mat2 per_elem_mul( const mat2 &a, const mat2 &b ) {
      return mat2( a._r[0].x * b._r[0].x, a._r[0].y * b._r[0].y, a._r[1].x * b._r[1].x,
                   a._r[1].y * b._r[1].y );
    }

  } // namespace vecmath
} // namespace styx
