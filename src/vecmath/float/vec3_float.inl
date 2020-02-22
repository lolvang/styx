#pragma once
#define VECMATH_FLOAT
#include "../vec3f.h"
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
    inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = 0;
    }
    inline vec3f::vec3f( fp32 s ) {
      x = s;
      y = s;
      z = s;
      w = 0;
    }
    inline vec3f::vec3f( const __m128 &d ) {
      s = d;
      w = 0;
    }
    inline vec3f::vec3f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = (fp32)d.m256d_f64[2];
      w = 0;
    }

    inline vec3f &vec3f::operator=( const vec3f &o ) {
      x = o.x;
      y = o.y;
      z = o.z;
      return *this;
    }
    inline vec3f &vec3f::operator=( const __m128 &o ) {
      s = o;
      w = 0;
      return *this;
    }
    inline vec3f &vec3f::operator=( const __m256d &o ) {
      x = (fp32)o.m256d_f64[0];
      y = (fp32)o.m256d_f64[1];
      z = (fp32)o.m256d_f64[2];
      return *this;
    }
    inline vec3f &vec3f::operator+=( const vec3f &o ) {
      x += o.x;
      y += o.y;
      z += o.z;
      return *this;
    }
    inline vec3f &vec3f::operator+=( const fp32 o ) {
      x += o;
      y += o;
      z += o;
      return *this;
    }
    inline vec3f &vec3f::operator-=( const vec3f &o ) {
      x -= o.x;
      y -= o.y;
      z -= o.z;
      return *this;
    }
    inline vec3f &vec3f::operator-=( const fp32 o ) {
      x -= o;
      y -= o;
      z -= o;
      return *this;
    }
    inline vec3f &vec3f::operator*=( const vec3f &o ) {
      x *= o.x;
      y *= o.y;
      z *= o.z;
      return *this;
    }
    inline vec3f &vec3f::operator*=( fp32 o ) {
      x *= o;
      y *= o;
      z *= o;
      return *this;
    }
    inline vec3f &vec3f::operator/=( const vec3f &o ) {
      x /= o.x;
      y /= o.y;
      z /= o.z;
      return *this;
    }
    inline vec3f &vec3f::operator/=( fp32 o ) {
      x /= o;
      y /= o;
      z /= o;
      return *this;
    }


    inline __m128  vec3f::to128() const { return s; }
    inline __m256d vec3f::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = x;
      ret.m256d_f64[1] = y;
      ret.m256d_f64[2] = z;
      ret.m256d_f64[3] = 0;
      return ret;
    }

    inline fp32 vec3f::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec3f &a, const vec3f &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }

    inline bool operator!=( const vec3f &a, const vec3f &b ) {
      return a.x != b.x || a.y != b.y || a.z != b.z;
    }

    inline bool close( const vec3f &a, const vec3f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
    }

    inline vec3f operator-( const vec3f &v ) {
      vec3f r;
      r.x = -v.x;
      r.y = -v.y;
      r.z = -v.z;
      r.w = 0;
      return r;
    }


    inline vec3f operator+( const vec3f &a, const vec3f &b ) {
      vec3f r;
      r.x = a.x + b.x;
      r.y = a.y + b.y;
      r.z = a.z + b.z;
      r.w = 0;
      return r;
    }

    inline vec3f operator+( const vec3f &v, const fp32 o ) {
      vec3f ret;
      ret.x = v.x + o;
      ret.y = v.y + o;
      ret.z = v.z + o;
      ret.w = 0;
      return ret;
    }

    inline vec3f operator+( const fp32 o, const vec3f &v ) {
      vec3f ret;
      ret.x = o + v.x;
      ret.y = o + v.y;
      ret.z = o + v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3f operator-( const vec3f &a, const vec3f &b ) {
      vec3f r;
      r.x = a.x - b.x;
      r.y = a.y - b.y;
      r.z = a.z - b.z;
      r.w = 0;
      return r;
    }

    inline vec3f operator-( const vec3f &v, const fp32 o ) {
      vec3f ret;
      ret.x = v.x - o;
      ret.y = v.y - o;
      ret.z = v.z - o;
      ret.w = 0;
      return ret;
    }

    inline vec3f operator-( const fp32 o, const vec3f &v ) {
      vec3f ret;
      ret.x = o - v.x;
      ret.y = o - v.y;
      ret.z = o - v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3f operator*( const vec3f &a, const vec3f &b ) {
      vec3f ret;
      ret.x = a.x * b.x;
      ret.y = a.y * b.y;
      ret.z = a.z * b.z;
      ret.w = 0;
      return ret;
    }

    inline vec3f operator*( const vec3f &v, const fp32 o ) {
      vec3f ret;
      ret.x = v.x * o;
      ret.y = v.y * o;
      ret.z = v.z * o;
      ret.w = 0;
      return ret;
    }

    inline vec3f operator*( const fp32 o, const vec3f &v ) {
      vec3f ret;
      ret.x = o * v.x;
      ret.y = o * v.y;
      ret.z = o * v.z;
      ret.w = 0;
      return ret;
    }


    inline vec3f operator/( const vec3f &a, const vec3f &b ) {
      vec3f r;
      r.x = a.x / b.x;
      r.y = a.y / b.y;
      r.z = a.z / b.z;
      r.w = 0;
      return r;
    }

    inline vec3f operator/( const vec3f &v, const fp32 o ) {
      vec3f ret;
      ret.x = v.x / o;
      ret.y = v.y / o;
      ret.z = v.z / o;
      ret.w = 0;
      return ret;
    }

    inline vec3f operator/( const fp32 o, const vec3f &v ) {
      vec3f ret;
      ret.x = o / v.x;
      ret.y = o / v.y;
      ret.z = o / v.z;
      ret.w = 0;
      return ret;
    }


    inline fp32 dot( const vec3f &a, const vec3f &b ) { return a.x * b.x + a.y * b.y + a.z * b.z; }

    inline vec3f cross( const vec3f &a, const vec3f &b ) {
      vec3f ret;
      ret.x = a.y * b.z - a.z * b.y;
      ret.y = a.z * b.x - a.x * b.z;
      ret.z = a.x * b.y - a.y * b.x;
      ret.w = 0;
      return ret;
    }

    inline fp32 len( const vec3f &a ) { return sqrtf( a.x * a.x + a.y * a.y + a.z * a.z ); }

    inline fp32 len_sqr( const vec3f &a ) { return a.x * a.x + a.y * a.y + a.z * a.z; }

    inline vec3f norm( const vec3f &a ) {
      vec3f ret;
      fp32  b = sqrtf( a.x * a.x + a.y * a.y + a.z * a.z );

      ret.x = a.x / b;
      ret.y = a.y / b;
      ret.z = a.z / b;
      ret.w = 0;
      return ret;
    }
    inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
      vec3f r;
      r.x = clampf( a.x, min.x, max.x );
      r.y = clampf( a.y, min.y, max.y );
      r.z = clampf( a.z, min.z, max.z );
      r.w = 0;
      return r;
    }
    inline vec3f emin( const vec3f &a, const vec3f &b ) {
      vec3f ret;
      ret.x = min_define( a.x, b.x );
      ret.y = min_define( a.y, b.y );
      ret.z = min_define( a.z, b.z );
      ret.w = 0;
      return ret;
    }
    inline vec3f emax( const vec3f &a, const vec3f &b ) {
      vec3f ret;
      ret.x = max_define( a.x, b.x );
      ret.y = max_define( a.y, b.y );
      ret.z = max_define( a.z, b.z );
      ret.w = 0;
      return ret;
    }
    inline vec3f sgn( const vec3f &a ) {
      using std::copysign;
      return vec3f( copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ) );
    }
  } // namespace vecmath
} // namespace styx