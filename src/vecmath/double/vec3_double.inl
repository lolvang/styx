#pragma once
#define VECMATH_DOUBLE
#include "../vec3.h"
#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {
  namespace vecmath {
    using math::close;
    inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = 0;
    }
    inline vec3::vec3( fp64 v ) {
      x = v;
      y = v;
      z = v;
      w = 0;
    }
    inline vec3::vec3( const __m128 &d ) {
      x = (fp64)d.m128_f32[0];
      y = (fp64)d.m128_f32[1];
      z = (fp64)d.m128_f32[2];
      w = 0;
    }
    inline vec3::vec3( const __m256d &d ) {
      s = d;
      w = 0;
    }

    inline vec3 &vec3::operator=( const vec3 &o ) {
      x = o.x;
      y = o.y;
      z = o.z;
      return *this;
    }
    inline vec3 &vec3::operator=( const __m128 &o ) {
      x = (fp64)o.m128_f32[0];
      y = (fp64)o.m128_f32[1];
      z = (fp64)o.m128_f32[2];
      return *this;
    }
    inline vec3 &vec3::operator=( const __m256d &o ) {
      s = o;
      w = 0;
      return *this;
    }
    inline vec3 &vec3::operator+=( const vec3 &o ) {
      x += o.x;
      y += o.y;
      z += o.z;
      return *this;
    }
    inline vec3 &vec3::operator+=( const fp64 v ) {
      x += v;
      y += v;
      z += v;
      return *this;
    }

    inline vec3 &vec3::operator-=( const vec3 &o ) {
      x -= o.x;
      y -= o.y;
      z -= o.z;
      return *this;
    }
    inline vec3 &vec3::operator-=( const fp64 v ) {
      x -= v;
      y -= v;
      z -= v;
      return *this;
    }
    inline vec3 &vec3::operator*=( const vec3 &o ) {
      x *= o.x;
      y *= o.y;
      z *= o.z;
      return *this;
    }
    inline vec3 &vec3::operator*=( fp64 o ) {
      x *= o;
      y *= o;
      z *= o;
      return *this;
    }
    inline vec3 &vec3::operator/=( const vec3 &o ) {
      x /= o.x;
      y /= o.y;
      z /= o.z;
      return *this;
    }
    inline vec3 &vec3::operator/=( fp64 o ) {
      x /= o;
      y /= o;
      z /= o;
      return *this;
    }


    inline __m128 vec3::to128() const {
      __m128 ret;
      ret.m128_f32[0] = (float)x;
      ret.m128_f32[1] = (float)y;
      ret.m128_f32[2] = (float)z;
      ret.m128_f32[3] = 0;
      return ret;
    }
    inline __m256d vec3::to256d() const { return s; }

    inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec3 &a, const vec3 &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }

    inline bool operator!=( const vec3 &a, const vec3 &b ) {
      return a.x != b.x || a.y != b.y || a.z != b.z;
    }

    inline bool close( const vec3 &a, const vec3 &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
    }

    inline vec3 operator-( const vec3 &v ) {
      vec3 r;
      r.x = -v.x;
      r.y = -v.y;
      r.z = -v.z;
      r.w = 0;
      return r;
    }


    inline vec3 operator+( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = a.x + b.x;
      ret.y = a.y + b.y;
      ret.z = a.z + b.z;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator+( const vec3 &v, const fp64 s ) {
      vec3 ret;
      ret.x = v.x + s;
      ret.y = v.y + s;
      ret.z = v.z + s;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator+( const fp64 o, const vec3 &v ) {
      vec3 ret;
      ret.x = o + v.x;
      ret.y = o + v.y;
      ret.z = o + v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3 operator-( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = a.x - b.x;
      ret.y = a.y - b.y;
      ret.z = a.z - b.z;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator-( const vec3 &v, const fp64 o ) {
      vec3 ret;
      ret.x = v.x - o;
      ret.y = v.y - o;
      ret.z = v.z - o;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator-( const fp64 o, const vec3 &v ) {
      vec3 ret;
      ret.x = o - v.x;
      ret.y = o - v.y;
      ret.z = o - v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3 operator*( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = a.x * b.x;
      ret.y = a.y * b.y;
      ret.z = a.z * b.z;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator*( const vec3 &v, const fp64 o ) {
      vec3 ret;
      ret.x = v.x * o;
      ret.y = v.y * o;
      ret.z = v.z * o;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator*( const fp64 o, const vec3 &v ) {
      vec3 ret;
      ret.x = o * v.x;
      ret.y = o * v.y;
      ret.z = o * v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3 operator/( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = a.x / b.x;
      ret.y = a.y / b.y;
      ret.z = a.z / b.z;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator/( const vec3 &v, const fp64 o ) {
      vec3 ret;
      ret.x = v.x / o;
      ret.y = v.y / o;
      ret.z = v.z / o;
      ret.w = 0;
      return ret;
    }

    inline vec3 operator/( const fp64 o, const vec3 &v ) {
      vec3 ret;
      ret.x = o / v.x;
      ret.y = o / v.y;
      ret.z = o / v.z;
      ret.w = 0;
      return ret;
    }

    inline fp64 dot( const vec3 &a, const vec3 &b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }

    inline vec3 cross( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = a.y * b.z - a.z * b.y;
      ret.y = a.z * b.x - a.x * b.z;
      ret.z = a.x * b.y - a.y * b.x;
      ret.w = 0;
      return ret;
    }

    inline fp64 len( const vec3 &a ) { return sqrt( a.x * a.x + a.y * a.y + a.z * a.z ); }

    inline fp64 len_sqr( const vec3 &a ) { return a.x * a.x + a.y * a.y + a.z * a.z; }

    inline vec3 norm( const vec3 &a ) {
      vec3 ret;
      fp64 b = sqrt( a.x * a.x + a.y * a.y + a.z * a.z );

      ret.x = a.x / b;
      ret.y = a.y / b;
      ret.z = a.z / b;
      ret.w = 0;
      return ret;
    }
    inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
      vec3 ret;
      ret.x = clamp( a.x, min.x, max.x );
      ret.y = clamp( a.y, min.y, max.y );
      ret.z = clamp( a.z, min.z, max.z );
      ret.w = 0;
      return ret;
    }
    inline vec3 emin( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = min_define( a.x, b.x );
      ret.y = min_define( a.y, b.y );
      ret.z = min_define( a.z, b.z );
      ret.w = 0;
      return ret;
    }
    inline vec3 emax( const vec3 &a, const vec3 &b ) {
      vec3 ret;
      ret.x = max_define( a.x, b.x );
      ret.y = max_define( a.y, b.y );
      ret.z = max_define( a.z, b.z );
      ret.w = 0;
      return ret;
    }
    inline vec3 sgn( const vec3 &a ) {
      using std::copysign;
      return vec3( copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ) );
    }
  } // namespace vecmath
} // namespace styx