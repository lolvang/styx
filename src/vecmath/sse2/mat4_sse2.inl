#pragma once
#define VECMATH_SSE2
#include "../mat4f.h"
// TODO: whole file uses fp32 implementation, implement sse2 version
namespace styx {
  namespace vecmath {
    using math::close;
    // clang-format off
    inline mat4f::mat4f(fp32 s) {
      _r[0].x = s; _r[0].y = s; _r[0].z = s; _r[0].w = s;
      _r[1].x = s; _r[1].y = s; _r[1].z = s; _r[1].w = s;
      _r[2].x = s; _r[2].y = s; _r[2].z = s; _r[2].w = s;
      _r[3].x = s; _r[3].y = s; _r[3].z = s; _r[3].w = s;
    }

    inline mat4f::mat4f(
      fp32 m00, fp32 m01, fp32 m02, fp32 m03,
      fp32 m10, fp32 m11, fp32 m12, fp32 m13,
      fp32 m20, fp32 m21, fp32 m22, fp32 m23,
      fp32 m30, fp32 m31, fp32 m32, fp32 m33
    ) {
      _r[0].x = m00; _r[0].y = m01; _r[0].z = m02; _r[0].w = m03;
      _r[1].x = m10; _r[1].y = m11; _r[1].z = m12; _r[1].w = m13;
      _r[2].x = m20; _r[2].y = m21; _r[2].z = m22; _r[2].w = m23;
      _r[3].x = m30; _r[3].y = m31; _r[3].z = m32; _r[3].w = m33;
    }

    inline mat4f::mat4f(const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3) {
      _r[0].x = r0.x; _r[0].y = r0.y; _r[0].z = r0.z; _r[0].w = r0.w;
      _r[1].x = r1.x; _r[1].y = r1.y; _r[1].z = r1.z; _r[1].w = r1.w;
      _r[2].x = r2.x; _r[2].y = r2.y; _r[2].z = r2.z; _r[2].w = r2.w;
      _r[3].x = r3.x; _r[3].y = r3.y; _r[3].z = r3.z; _r[3].w = r3.w;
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
      _r[0].x += o._r[0].x; _r[0].y += o._r[0].y; _r[0].z += o._r[0].z; _r[0].w += o._r[0].w;
      _r[1].x += o._r[1].x; _r[1].y += o._r[1].y; _r[1].z += o._r[1].z; _r[1].w += o._r[1].w;
      _r[2].x += o._r[2].x; _r[2].y += o._r[2].y; _r[2].z += o._r[2].z; _r[2].w += o._r[2].w;
      _r[3].x += o._r[3].x; _r[3].y += o._r[3].y; _r[3].z += o._r[3].z; _r[3].w += o._r[3].w;
      return *this;
    }

    inline mat4f & mat4f::operator-=(const mat4f &o) {
      _r[0].x -= o._r[0].x; _r[0].y -= o._r[0].y; _r[0].z -= o._r[0].z; _r[0].w -= o._r[0].w;
      _r[1].x -= o._r[1].x; _r[1].y -= o._r[1].y; _r[1].z -= o._r[1].z; _r[1].w -= o._r[1].w;
      _r[2].x -= o._r[2].x; _r[2].y -= o._r[2].y; _r[2].z -= o._r[2].z; _r[2].w -= o._r[2].w;
      _r[3].x -= o._r[3].x; _r[3].y -= o._r[3].y; _r[3].z -= o._r[3].z; _r[3].w -= o._r[3].w;
      return *this;
    }
    // clang-format on

    inline mat4f &mat4f::operator*=( const mat4f &o ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = _r[i].a[0] * o._r[0].a[j] + _r[i].a[1] * o._r[1].a[j] +
                         _r[i].a[2] * o._r[2].a[j] + _r[i].a[3] * o._r[3].a[j];
        }
      }
      *this = r;
      return *this;
    }

    // clang-format off
    inline mat4f & mat4f::operator*=(fp32 o) {
      _r[0].x *= o; _r[0].y *= o; _r[0].z *= o; _r[0].w *= o;
      _r[1].x *= o; _r[1].y *= o; _r[1].z *= o; _r[1].w *= o;
      _r[2].x *= o; _r[2].y *= o; _r[2].z *= o; _r[2].w *= o;
      _r[3].x *= o; _r[3].y *= o; _r[3].z *= o; _r[3].w *= o;
      return *this;
    }

    inline mat4f & mat4f::operator/=(fp32 o) {
      fp32 n = 1/o;
      _r[0].x *= n; _r[0].y *= n; _r[0].z *= n; _r[0].w *= n;
      _r[1].x *= n; _r[1].y *= n; _r[1].z *= n; _r[1].w *= n;
      _r[2].x *= n; _r[2].y *= n; _r[2].z *= n; _r[2].w *= n;
      _r[3].x *= n; _r[3].y *= n; _r[3].z *= n; _r[3].w *= n;
      return *this;
    }
    // clang-format on

    inline vec4f &mat4f::operator()( uint32 n ) { return *( (vec4f *)&_r[n] ); }

    inline fp32 &mat4f::operator()( uint32 row, uint32 col ) { return _r[row].a[col]; }

    inline mat4f mat4f::identity() {
      mat4f r( 0 );
      r._r[0].x = 1;
      r._r[1].y = 1;
      r._r[2].z = 1;
      r._r[3].w = 1;
      return r;
    }

    inline bool operator==( const mat4f &a, const mat4f &b ) {
      return a._r[0].x == b._r[0].x && a._r[0].y == b._r[0].y && a._r[0].z == b._r[0].z &&
             a._r[0].w == b._r[0].w && a._r[1].x == b._r[1].x && a._r[1].y == b._r[1].y &&
             a._r[1].z == b._r[1].z && a._r[1].w == b._r[1].w && a._r[2].x == b._r[2].x &&
             a._r[2].y == b._r[2].y && a._r[2].z == b._r[2].z && a._r[2].w == b._r[2].w &&
             a._r[3].x == b._r[3].x && a._r[3].y == b._r[3].y && a._r[3].z == b._r[3].z &&
             a._r[3].w == b._r[3].w;
    }

    inline bool operator!=( const mat4f &a, const mat4f &b ) {
      return a._r[0].x != b._r[0].x || a._r[0].y != b._r[0].y || a._r[0].z != b._r[0].z ||
             a._r[0].w != b._r[0].w || a._r[1].x != b._r[1].x || a._r[1].y != b._r[1].y ||
             a._r[1].z != b._r[1].z || a._r[1].w != b._r[1].w || a._r[2].x != b._r[2].x ||
             a._r[2].y != b._r[2].y || a._r[2].z != b._r[2].z || a._r[2].w != b._r[2].w ||
             a._r[3].x != b._r[3].x || a._r[3].y != b._r[3].y || a._r[3].z != b._r[3].z ||
             a._r[3].w != b._r[3].w;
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

    inline mat4f operator-( const mat4f &m ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = -m._r[i].a[j];
        }
      }
      return r;
    }

    inline mat4f operator+( const mat4f &a, const mat4f &b ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = a._r[i].a[j] + b._r[i].a[j];
        }
      }
      return r;
    }

    inline mat4f operator-( const mat4f &a, const mat4f &b ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = a._r[i].a[j] - b._r[i].a[j];
        }
      }
      return r;
    }

    inline mat4f operator*( const mat4f &a, const mat4f &b ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = a._r[i].a[0] * b._r[0].a[j] + a._r[i].a[1] * b._r[1].a[j] +
                         a._r[i].a[2] * b._r[2].a[j] + a._r[i].a[3] * b._r[3].a[j];
        }
      }
      return r;
    }

    inline vec4f operator*( const vec4f &v, const mat4f &m ) {
      vec4f r;
      r.x = v.x * m._r[0].x + v.y * m._r[1].x + v.z * m._r[2].x + v.w * m._r[3].x;
      r.y = v.x * m._r[0].y + v.y * m._r[1].y + v.z * m._r[2].y + v.w * m._r[3].y;
      r.z = v.x * m._r[0].z + v.y * m._r[1].z + v.z * m._r[2].z + v.w * m._r[3].z;
      r.w = v.x * m._r[0].w + v.y * m._r[1].w + v.z * m._r[2].w + v.w * m._r[3].w;
      return r;
    }

    inline vec4f operator*( const mat4f &m, const vec4f &v ) {
      vec4f r;
      r.x = m._r[0].x * v.x + m._r[0].y * v.y + m._r[0].z * v.z + m._r[0].w * v.w;
      r.y = m._r[1].x * v.x + m._r[1].y * v.y + m._r[1].z * v.z + m._r[1].w * v.w;
      r.z = m._r[2].x * v.x + m._r[2].y * v.y + m._r[2].z * v.z + m._r[2].w * v.w;
      r.w = m._r[3].x * v.x + m._r[3].y * v.y + m._r[3].z * v.z + m._r[3].w * v.w;
      return r;
    }

    inline mat4f operator*( const mat4f &m, const fp32 v ) {
      return mat4f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                    m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                    m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                    m._r[3].w * v );
    }

    inline mat4f operator*( const fp32 v, const mat4f &m ) {
      return mat4f( m._r[0].x * v, m._r[0].y * v, m._r[0].z * v, m._r[0].w * v, m._r[1].x * v,
                    m._r[1].y * v, m._r[1].z * v, m._r[1].w * v, m._r[2].x * v, m._r[2].y * v,
                    m._r[2].z * v, m._r[2].w * v, m._r[3].x * v, m._r[3].y * v, m._r[3].z * v,
                    m._r[3].w * v );
    }

    inline mat4f operator/( const mat4f &m, const fp32 &s ) {
      // clang-format off
      fp32 n = 1/s;
      return mat4f(
        m._r[0].x*n, m._r[0].y*n, m._r[0].z*n, m._r[0].w*n,
        m._r[1].x*n, m._r[1].y*n, m._r[1].z*n, m._r[1].w*n,
        m._r[2].x*n, m._r[2].y*n, m._r[2].z*n, m._r[2].w*n,
        m._r[3].x*n, m._r[3].y*n, m._r[3].z*n, m._r[3].w*n
      );
      // clang-format on
    }

    inline mat4f transpose( const mat4f &m ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = m._r[j].a[i];
        }
      }
      return r;
    }

    inline fp32 determinant( const mat4f &mat ) {
      auto a  = mat._r[0].x;
      auto e  = mat._r[0].y;
      auto i  = mat._r[0].z;
      auto m  = mat._r[0].w;
      auto b  = mat._r[1].x;
      auto f  = mat._r[1].y;
      auto j  = mat._r[1].z;
      auto n  = mat._r[1].w;
      auto c  = mat._r[2].x;
      auto g  = mat._r[2].y;
      auto k  = mat._r[2].z;
      auto o  = mat._r[2].w;
      auto d  = mat._r[3].x;
      auto h  = mat._r[3].y;
      auto l  = mat._r[3].z;
      auto p  = mat._r[3].w;
      auto t0 = ( ( k * d ) - ( c * l ) );
      auto t1 = ( ( o * h ) - ( g * p ) );
      auto t2 = ( ( b * k ) - ( j * c ) );
      auto t3 = ( ( f * o ) - ( n * g ) );
      auto t4 = ( ( j * d ) - ( b * l ) );
      auto t5 = ( ( n * h ) - ( f * p ) );
      auto dx = ( ( ( j * t1 ) - ( l * t3 ) ) - ( k * t5 ) );
      auto dy = ( ( ( n * t0 ) - ( p * t2 ) ) - ( o * t4 ) );
      auto dz = ( ( ( d * t3 ) + ( c * t5 ) ) - ( b * t1 ) );
      auto dw = ( ( ( h * t2 ) + ( g * t4 ) ) - ( f * t0 ) );
      return ( ( ( ( a * dx ) + ( e * dy ) ) + ( i * dz ) ) + ( m * dw ) );
    }

    inline mat4f inverse( const mat4f &mat ) {
      auto mA   = mat._r[0].x;
      auto mE   = mat._r[0].y;
      auto mI   = mat._r[0].z;
      auto mM   = mat._r[0].w;
      auto mB   = mat._r[1].x;
      auto mF   = mat._r[1].y;
      auto mJ   = mat._r[1].z;
      auto mN   = mat._r[1].w;
      auto mC   = mat._r[2].x;
      auto mG   = mat._r[2].y;
      auto mK   = mat._r[2].z;
      auto mO   = mat._r[2].w;
      auto mD   = mat._r[3].x;
      auto mH   = mat._r[3].y;
      auto mL   = mat._r[3].z;
      auto mP   = mat._r[3].w;
      auto tmp0 = ( ( mK * mD ) - ( mC * mL ) );
      auto tmp1 = ( ( mO * mH ) - ( mG * mP ) );
      auto tmp2 = ( ( mB * mK ) - ( mJ * mC ) );
      auto tmp3 = ( ( mF * mO ) - ( mN * mG ) );
      auto tmp4 = ( ( mJ * mD ) - ( mB * mL ) );
      auto tmp5 = ( ( mN * mH ) - ( mF * mP ) );
      auto c0x  = ( ( ( mJ * tmp1 ) - ( mL * tmp3 ) ) - ( mK * tmp5 ) );
      auto c0y  = ( ( ( mN * tmp0 ) - ( mP * tmp2 ) ) - ( mO * tmp4 ) );
      auto c0z  = ( ( ( mD * tmp3 ) + ( mC * tmp5 ) ) - ( mB * tmp1 ) );
      auto c0w  = ( ( ( mH * tmp2 ) + ( mG * tmp4 ) ) - ( mF * tmp0 ) );
      auto di   = ( 1.0f / ( ( ( ( mA * c0x ) + ( mE * c0y ) ) + ( mI * c0z ) ) + ( mM * c0w ) ) );
      auto c1x  = mI * tmp1;
      auto c1y  = mM * tmp0;
      auto c1z  = mA * tmp1;
      auto c1w  = mE * tmp0;
      auto c2x  = mI * tmp5;
      auto c2y  = mM * tmp4;
      auto c2z  = mA * tmp5;
      auto c2w  = mE * tmp4;
      auto c3x  = mI * tmp3;
      auto c3y  = mM * tmp2;
      auto c3z  = mA * tmp3;
      auto c3w  = mE * tmp2;
      tmp0      = ( ( mI * mB ) - ( mA * mJ ) );
      tmp1      = ( ( mM * mF ) - ( mE * mN ) );
      tmp2      = ( ( mI * mD ) - ( mA * mL ) );
      tmp3      = ( ( mM * mH ) - ( mE * mP ) );
      tmp4      = ( ( mI * mC ) - ( mA * mK ) );
      tmp5      = ( ( mM * mG ) - ( mE * mO ) );
      c2x       = ( ( ( mL * tmp1 ) - ( mJ * tmp3 ) ) + c2x );
      c2y       = ( ( ( mP * tmp0 ) - ( mN * tmp2 ) ) + c2y );
      c2z       = ( ( ( mB * tmp3 ) - ( mD * tmp1 ) ) - c2z );
      c2w       = ( ( ( mF * tmp2 ) - ( mH * tmp0 ) ) - c2w );
      c3x       = ( ( ( mJ * tmp5 ) - ( mK * tmp1 ) ) + c3x );
      c3y       = ( ( ( mN * tmp4 ) - ( mO * tmp0 ) ) + c3y );
      c3z       = ( ( ( mC * tmp1 ) - ( mB * tmp5 ) ) - c3z );
      c3w       = ( ( ( mG * tmp0 ) - ( mF * tmp4 ) ) - c3w );
      c1x       = ( ( ( mK * tmp3 ) - ( mL * tmp5 ) ) - c1x );
      c1y       = ( ( ( mO * tmp2 ) - ( mP * tmp4 ) ) - c1y );
      c1z       = ( ( ( mD * tmp5 ) - ( mC * tmp3 ) ) + c1z );
      c1w       = ( ( ( mH * tmp4 ) - ( mG * tmp2 ) ) + c1w );
      // clang-format off
      return mat4f(
        c0x * di, c1x * di, c2x * di, c3x * di,
        c0y * di, c1y * di, c2y * di, c3y * di,
        c0z * di, c1z * di, c2z * di, c3z * di,
        c0w * di, c1w * di, c2w * di, c3w * di
      );
      // clang-format on
    }

    inline mat4f per_elem_mul( const mat4f &a, const mat4f &b ) {
      mat4f r;
      for( auto i = 0; i < 4; ++i ) {
        for( auto j = 0; j < 4; ++j ) {
          r._r[i].a[j] = a._r[i].a[j] * b._r[i].a[j];
        }
      }
      return r;
    }

  } // namespace vecmath
} // namespace styx
